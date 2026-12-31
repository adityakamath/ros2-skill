#!/usr/bin/env python3
"""``profile context``: the whole robot stack in one compact answer, loaded with the skill.

The command creates the profile when there is none and brings it up to date when it is incomplete or its sources
changed, then prints everything an agent needs to know about the stack. It runs once per session (SKILL.md injects
it), so nothing else has to read the profile again. It never fails: problems are reported inside the JSON.

Also the profile's obstacle-sensing upkeep that motion commands rely on, and ``profile set-obstacle``.
"""

import argparse
import contextlib
import fcntl
import importlib.util
import io
import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime

from ros2skill.profile import profile as robot_profile
from ros2skill.profile import range_sources
from ros2skill.core import memory
from ros2skill.motion.core import filtered_odom_of, odom_topic_of
from ros2skill.core.utils import output
from ros2skill.paths import CLI_PATH

_SOURCE_PATTERNS = ("package.xml", ".launch.py", ".launch.xml", ".launch", ".yaml", ".yml", ".urdf", ".xacro", ".srdf",
                    ".py", ".cpp", ".hpp")
_SKIP_DIRS = {".git", "build", "install", "log", "node_modules", "__pycache__"}


# ---------------------------------------------------------------------------
# Keeping the profile current
# ---------------------------------------------------------------------------

def newest_source_mtime(workspace):
    """Newest modification time of any file the profile is built from, 0 when there is no workspace."""
    newest = 0.0
    for root, dirs, files in os.walk(os.path.join(workspace or "", "src")):
        dirs[:] = [d for d in dirs if d not in _SKIP_DIRS]
        for name in files:
            if name.endswith(_SOURCE_PATTERNS):
                try:
                    newest = max(newest, os.stat(os.path.join(root, name)).st_mtime)
                except OSError:
                    pass
    return newest


def sources_changed(profile):
    stamp = profile.get("source_stamp")
    if stamp is None:
        try:
            stamp = datetime.fromisoformat(profile["generated_at"]).timestamp()
        except (KeyError, TypeError, ValueError):
            return False
    return newest_source_mtime(profile.get("workspace")) > stamp + 1e-3


def _run_scan(command, **fields):
    """Run ``profile scan|rescan`` quietly and wait. Returns an error string or None."""
    args = argparse.Namespace(workspace=None, name=None, packages=None, allow_live=False, robot_type=None,
                              namespace=None, transport=None, launch_file=None, skip_daemon_check=True)
    for key, value in fields.items():
        setattr(args, key, value)
    buffer = io.StringIO()
    try:
        with contextlib.redirect_stdout(buffer):
            command(args)
    except SystemExit:
        pass
    except Exception as exc:
        return f"{type(exc).__name__}: {exc}"
    try:
        result = json.loads(buffer.getvalue())
    except ValueError:
        return None
    return result.get("error") if isinstance(result, dict) else None


_SCAN_MARKER = ".scan.json"
_SCAN_STALE_S = 900.0   # a scan marker older than this is a crashed scan


def _scan_marker():
    return robot_profile._PROFILES_DIR / _SCAN_MARKER


def background_scan_running():
    """``{"pid", "started", "command"}`` of a profile scan running in the background, else None."""
    try:
        info = json.loads(_scan_marker().read_text(encoding="utf-8"))
        pid, started = int(info["pid"]), float(info["started"])
        if time.time() - started > _SCAN_STALE_S:
            return None
        os.kill(pid, 0)
        with open(f"/proc/{pid}/cmdline", "rb") as handle:
            if b"ros2_cli" not in handle.read():
                return None
        return info
    except (OSError, ValueError, KeyError, TypeError):
        return None


def start_background_scan(command, argv):
    """Run ``profile <command> <argv...>`` as a detached process, unless one already runs. Returns its marker info,
    or None when it could not be started. The check, the start and the marker happen under one cross-process lock, so
    two callers (two sessions loading the skill together) never both start a scan."""
    cli = str(CLI_PATH)
    try:
        robot_profile._PROFILES_DIR.mkdir(parents=True, exist_ok=True)
        with open(robot_profile._PROFILES_DIR / ".scan.lock", "a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            running = background_scan_running()
            if running:
                return running
            with open(robot_profile._PROFILES_DIR / "scan.log", "ab") as log:
                child = subprocess.Popen([sys.executable, cli, "profile", command, *argv], stdin=subprocess.DEVNULL,
                                         stdout=log, stderr=log, start_new_session=True,
                                         env=dict(os.environ, ROS2_SKILL_NO_AUTOSTART="1"))
            info = {"pid": child.pid, "started": time.time(), "command": command}
            _scan_marker().write_text(json.dumps(info), encoding="utf-8")
            return info
    except OSError:
        return None


def _background_allowed(wait):
    return not wait and not os.environ.get("ROS2_SKILL_NO_AUTOSTART")


def _sensing_version(profile):
    return ((profile.get("summary") or {}).get("obstacle_sensing") or {}).get("version", 0)


def _ros_available():
    """True when rclpy can be imported. Asking ros2_utils instead would end the process when it cannot."""
    try:
        return importlib.util.find_spec("rclpy") is not None
    except (ImportError, ValueError):
        return False


def _rescan_argv(profile):
    """``profile rescan`` arguments that reproduce the profile's own scan, an empty package filter included."""
    argv = ["--name", profile.get("robot_name") or "robot", "--packages", ",".join(profile.get("pkg_filter") or [])]
    if profile.get("workspace"):
        argv += ["--workspace", profile["workspace"]]
    return argv


def _fast_sensing(profile):
    """The obstacle-sensing section from what the profile already holds, without reading the workspace.

    Marked ``incomplete``: it lacks what only the workspace says (YAML sources, collision monitor). A later non-quick
    call completes it with a scan, whose section replaces this one and carries no such mark."""
    summary = profile.get("summary") or {}
    frames = summary.get("tf_frames") or {}
    sensing = range_sources.build([], lambda _p: None, [], summary.get("lidar_config"), summary.get("kinematics"),
                                       frames.get("base_frame"), frames.get("urdf_links"))
    sensing["incomplete"] = True
    return sensing


def _needs_workspace_scan(profile):
    """True when the obstacle-sensing section is missing, from an older version, or only the quick version."""
    sensing = (profile.get("summary") or {}).get("obstacle_sensing") or {}
    return sensing.get("version", 0) < range_sources.VERSION or bool(sensing.get("incomplete"))


def ensure_current(check_sources=True, wait=True, quick=False):
    """Return ``(profile or None, what was changed, problem)``, creating or updating the profile as needed.

    A workspace scan takes minutes on a big workspace, so unless *wait* it runs in the background: the caller gets the
    profile that exists now and *what was changed* says a refresh is under way. *quick* (a motion command) never
    scans: an old profile lacking obstacle sensing gets it from what the profile and the running graph know.
    """
    background = _background_allowed(wait)
    profile = robot_profile.load_profile_record()
    wanted = os.environ.get("ROS2_SKILL_PROFILE") or os.environ.get("ROS2_SKILL_PROFILE_NAME")
    if not profile:
        if background and robot_profile._discover_workspace(None)[1] != "not_found":
            info = start_background_scan("scan", ["--name", wanted] if wanted else [])
            if info:
                return None, None, (f"the profile is being built in the background (started "
                                    f"{int(time.time() - info['started'])} s ago, a few minutes): discover live meanwhile, "
                                    "then run `profile context` again")
        if quick:   # a motion command never waits for a scan: it goes on without a profile (the guard asks the graph)
            return None, None, "no profile yet: run `profile context` to build one"
        problem = _run_scan(robot_profile.cmd_profile_scan, name=wanted, packages=None)
        profile = robot_profile.load_profile_record()
        if not profile and robot_profile._discover_workspace(None)[1] == "not_found":
            if not _ros_available():
                return None, None, "no ROS 2 workspace found, and ROS 2 is not sourced so the running graph cannot be read"
            problem = _run_scan(robot_profile.cmd_profile_scan, name=wanted, allow_live=True)
            profile = robot_profile.load_profile_record()
        return profile, "created" if profile else None, None if profile else (problem or "no profile could be built")

    name = profile.get("robot_name") or "robot"
    workspace = profile.get("workspace")
    have_workspace = bool(workspace) and os.path.isdir(workspace)
    outdated = _needs_workspace_scan(profile)
    changed_sources = bool(check_sources and have_workspace and sources_changed(profile))
    if background and have_workspace and (changed_sources or (outdated and not quick)):
        info = start_background_scan("rescan", _rescan_argv(profile))
        if info:
            return profile, ("refreshing: a rescan runs in the background (" +
                             ("sources changed" if changed_sources else "obstacle sensing is new") +
                             "); this is the previous scan"), None
    if changed_sources:
        problem = _run_scan(robot_profile.cmd_profile_rescan, name=name, packages=",".join(profile.get("pkg_filter") or []))
        fresh = robot_profile.load_profile_record()
        return fresh or profile, None if problem else "rescanned: sources changed", problem
    if outdated and (not quick or _sensing_version(profile) < range_sources.VERSION):
        try:
            if have_workspace and not quick and not background:   # add only the missing section; the rest stays
                sensing = robot_profile._run_static_scan(workspace, profile.get("ros_distro") or "unknown",
                                                        pkg_filter=",".join(profile.get("pkg_filter") or []) or None
                                                        )["obstacle_sensing"]
            else:
                sensing = _fast_sensing(profile)

            def add(current):
                current.setdefault("summary", {})["obstacle_sensing"] = sensing

            profile = robot_profile.update_profile(name, add) or profile
        except Exception as exc:
            return profile, None, f"could not add obstacle sensing: {type(exc).__name__}: {exc}"
        return profile, "added obstacle sensing", None
    return profile, None, None


def save_live_sources(graph):
    """Merge the range topics the running graph publishes into the profile. Returns True when it changed."""
    profile = robot_profile.load_profile_record(readonly=True)
    if not profile or not graph:
        return False
    changed = []

    def merge(current):
        sensing = (current.get("summary") or {}).get("obstacle_sensing")
        if sensing is None or not range_sources.merge_live(sensing, graph):
            return False
        changed.append(True)

    robot_profile.update_profile(profile.get("robot_name") or "robot", merge)
    return bool(changed)


def published_topics(node):
    """``{topic: type}`` for the topics somebody publishes, as *node* sees the graph."""
    return {name: types[0] for name, types in node.get_topic_names_and_types()
            if types and node.count_publishers(name) > 0}


def _daemon_graph():
    """The published topics as the fast daemon sees them, None when it is not up."""
    from ros2skill.core.utils import try_fastd

    served = try_fastd("published_topics", {}, timeout=3.0)
    return served["topics"] if served and isinstance(served.get("topics"), dict) else None


def _live_graph(timeout=2.0):
    """The running graph's published topics: from the fast daemon if up, else a short look of our own."""
    served = _daemon_graph()
    if served is not None:
        return served
    if not _ros_available():
        return {}
    try:
        from ros2skill.core.utils import ROS2CLI, ros2_context
        with ros2_context():
            node = ROS2CLI("skill_profile_context")
            try:
                graph, since, end = {}, time.monotonic(), time.monotonic() + timeout
                while time.monotonic() < end:
                    seen = published_topics(node)
                    if seen != graph:
                        graph, since = seen, time.monotonic()
                    elif graph and time.monotonic() - since > 0.5:
                        break
                    time.sleep(0.1)
                return graph
            finally:
                node.destroy_node()
    except (Exception, SystemExit):   # a broken ROS environment, or no graph
        return {}


# ---------------------------------------------------------------------------
# The compact context
# ---------------------------------------------------------------------------

def _pick(source, *keys):
    return {k: source[k] for k in keys if source.get(k) not in (None, [], {}, "")}


def compact_context(profile):
    """Everything about the stack an agent needs for a session, without the bulk. Pure."""
    s = profile.get("summary") or {}
    vel_types = {v.get("topic"): v.get("type") for v in s.get("velocity_topics") or []}
    cmd = s.get("cmd_vel_topic")
    sensing = s.get("obstacle_sensing") or {}
    overrides = profile.get("obstacle_overrides") or {}
    ignored = set(overrides.get("ignore_sources") or [])
    ranges = range_sources.drop_derived(sensing.get("sources"))
    ranges += [x for x in overrides.get("add_sources") or [] if x["topic"] not in {r["topic"] for r in ranges}]
    monitor = sensing.get("collision_monitor")
    nav2 = s.get("nav2_config") or {}
    cameras = [m["link"] for m in s.get("sensor_mounts") or [] if "camera" in str(m.get("sensor_type"))]
    launch = list(s.get("launch_files") or [])
    detail = profile.get("detail") or {}
    robot_packages = set(profile.get("pkg_filter") or [])
    if len(launch) > 15 and robot_packages:   # a workspace with driver submodules: list the robot's own launch files
        own = [f for f in launch if any(p in str((detail.get(f) or {}).get("package", "")).lower() for p in robot_packages)]
        launch = own or launch
    out = {
        "robot": profile.get("robot_name"), "profile_generated": profile.get("generated_at"),
        "ros_distro": profile.get("ros_distro"), "workspace": profile.get("workspace"),
        **_pick(profile, "namespace", "transport"),
        **_pick(s, "robot_type", "robot_features", "drive_type"),
        "velocity": {k: v for k, v in {
            "cmd_vel_topic": cmd, "msg_type": vel_types.get(cmd) or next(iter(vel_types.values()), None),
            "other_topics": {t: ty for t, ty in vel_types.items() if t != cmd},
            "chain": s.get("velocity_chain")}.items() if v},
        "limits": (s.get("safety_limits") or {}).get("binding"),
        "odom_topic": filtered_odom_of(s) or odom_topic_of(s),
        **({"odom_fallback_topic": odom_topic_of(s)} if filtered_odom_of(s) and odom_topic_of(s) != filtered_odom_of(s) else {}),
        "frames": _pick(s.get("tf_frames") or {}, "map_frame", "odom_frame", "base_frame"),
        "sensor_frames": [m["link"] for m in s.get("sensor_mounts") or []],
        "obstacle_stop": {k: v for k, v in {
            "sources": [{"topic": x["topic"], "type": x["type"], **({"seen_live": True} if x.get("seen_live") else {})}
                        for x in ranges if x["topic"] not in ignored],
            "declared_without_range_sensors": overrides.get("no_range_sensors"),
            "ignored_sources": sorted(ignored),
            "footprint_radius_m": overrides.get("footprint_radius_m") or sensing.get("footprint_radius_m"),
            "base_frame": sensing.get("base_frame"),
            "collision_monitor": _pick(monitor, "cmd_vel_in", "cmd_vel_out", "state_topic", "polygons", "enabled")
            if monitor else None,
            "confirmed_live": sensing.get("live_verified", False)}.items() if v not in (None, [])},
        **_pick(s, "lidar_scan_topic", "gps_topics", "joint_command_topics"),
        "cameras": cameras,
        "controllers": s.get("active_controllers"),
        "conditional_controllers": s.get("conditional_controllers") or None,
        "estop": s.get("estop_config"),
        "toggles": s.get("toggles"),
        "services": {k: v.get("service") for k, v in (s.get("robot_services") or {}).items()},
        "launch_managers": s.get("launch_managers"),
        "graph_services": s.get("graph_services"),
        "teleop": _pick(s.get("teleop_config") or {}, "cmd_vel_topic", "joy_topic", "deadman_buttons"),
        "nav2": _pick(nav2, "controller_plugins", "planner_plugins", "behavior_plugins") or bool(s.get("has_nav2")),
        "localization": (s.get("localization_config") or {}).get("method"),
        "maps": sorted({m.get("path") for m in s.get("maps") or [] if m.get("type") == "occupancy" and m.get("path")}),
        "hardware_fitted": sorted(k for k, v in (s.get("hardware_fitted") or {}).items() if v),
        "capabilities": sorted(s.get("capabilities") or {}) if isinstance(s.get("capabilities"), dict) else None,
        "launch_files": launch,
        "annotations": [a.get("note") for a in profile.get("annotations") or []],
        **_pick(profile, "safety_overrides", "camera_rotation_overrides"),
    }
    out["imu_topics"] = [t.get("topic") if isinstance(t, dict) else t for t in s.get("imu_topics") or []]
    return _clean({k: v for k, v in out.items() if v not in (None, [], {}, "")})


_CONTROL = re.compile(r"[\x00-\x1f\x7f-\x9f\u2028\u2029]+")
_MAX_TEXT, _MAX_NOTE = 300, 1000


def _clean(value, limit=_MAX_TEXT, key=None):
    """The context goes into an agent's prompt, and much of it is read from workspace files (topic names, launch files,
    descriptions) that may come from anywhere: no control characters or line breaks, and a bounded length per string.
    Annotations are the user's own words and get more room."""
    if isinstance(value, str):
        text = _CONTROL.sub(" ", value).strip()
        return text if len(text) <= limit else text[:limit - 1] + "…"
    if isinstance(value, dict):
        return {k: _clean(v, _MAX_NOTE if k == "annotations" else limit, k) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v, _MAX_NOTE if key == "annotations" else limit, key) for v in value]
    return value


_USE = ("Static facts about this robot for the whole session: do not run `profile show`, `topics find|type`, "
        "`tf list` or `services find` for anything here, and read `annotations` as instructions about the robot. "
        "`notes` are records of known configurations and facts: reuse them, but they never override the user. "
        "Live state (controllers active, odometry, battery) is still read live. Run `profile context` again only "
        "after a rescan.")


def cmd_profile_context(args):
    try:
        profile, changed, problem = ensure_current(wait=bool(getattr(args, "wait", False)))
        # an unconfirmed profile is worth a short look at the graph; a confirmed one only takes what the daemon knows
        graph = None if not profile else _daemon_graph() if _sensing_confirmed(profile) else _live_graph()
        if graph and save_live_sources(graph):
            profile = robot_profile.load_profile_record() or profile
        if not profile:
            output({"robot": None, "profile_problem": problem,
                    "use": "No profile: discover live (Path B), or run `profile scan --workspace <path>`."})
            return
        result = {"use": _USE, **compact_context(profile)}
        if changed:
            result["profile_refreshing" if str(changed).startswith("refreshing") else "profile_updated"] = changed
        if problem:
            result["profile_problem"] = problem
    except (Exception, SystemExit) as exc:   # the skill must load whatever happens here
        result = {"robot": None, "profile_problem": f"{type(exc).__name__}: {exc}",
                  "use": "Profile context unavailable: use `profile show`, or discover live."}
    try:
        notes = memory.context_notes()
        if notes:
            result["notes"] = _clean(notes, _MAX_NOTE)
    except Exception:   # the skill must load whatever happens here
        pass
    print(json.dumps(result, separators=(",", ":"), ensure_ascii=False, default=str))


def _sensing_confirmed(profile):
    return bool(((profile.get("summary") or {}).get("obstacle_sensing") or {}).get("live_verified"))


def cmd_profile_set_obstacle(args):
    """Store what the scan cannot know about obstacle sensing; kept across rescans."""
    profile = robot_profile.load_profile_record(profile_name=args.name) if args.name else robot_profile.load_profile_record()
    if not profile:
        output({"error": "No profile found to update.", "hint": "Run: profile context"})
        return
    added_sources = []
    for spec in getattr(args, "add_source", None) or []:
        source = range_sources.source_from_spec(spec)
        if source is None:
            output({"error": f"--add-source takes scan:TOPIC, pointcloud:TOPIC or depth:TOPIC, not '{spec}'"})
            return
        added_sources.append(source)
    if args.radius is not None and args.radius <= 0:
        output({"error": "--radius must be positive (metres from the base centre to the furthest part)"})
        return

    def apply(current):
        overrides = {} if args.clear else dict(current.get("obstacle_overrides") or {})
        if args.radius is not None:
            overrides["footprint_radius_m"] = args.radius
        if args.max_height is not None:
            overrides["max_height_m"] = args.max_height
        if getattr(args, "no_sensors", False):
            overrides["no_range_sensors"] = True
        if added_sources:
            added = {x["topic"]: x for x in overrides.get("add_sources") or []}
            added.update({x["topic"]: x for x in added_sources})
            overrides["add_sources"] = list(added.values())
        if args.ignore_source:
            ignored = set(overrides.get("ignore_sources") or [])
            ignored.update(range_sources.normalise(t) for t in args.ignore_source)
            overrides["ignore_sources"] = sorted(ignored)
        current["obstacle_overrides"] = overrides

    saved = robot_profile.update_profile(profile.get("robot_name") or "robot", apply) or profile
    output({"success": True, "robot_name": saved.get("robot_name"), "obstacle_overrides": saved.get("obstacle_overrides"),
            "obstacle_stop": compact_context(saved).get("obstacle_stop")})


def guard_inputs():
    """``(summary, obstacle_overrides)`` for a motion command, building the sensing section once if it is missing.

    The normal case is a cached profile read: no scan, no ROS. A section not yet checked against a running stack is
    completed from the fast daemon's view of the graph when that is up (milliseconds), never by looking here.
    """
    from ros2skill.core.utils import try_fastd

    profile = robot_profile.load_profile_record(readonly=True)
    if not os.environ.get("ROS2_SKILL_NO_AUTOPROFILE"):   # set by the unit tests
        if not profile or _sensing_version(profile) < range_sources.VERSION:
            profile, _changed, _problem = ensure_current(check_sources=False, wait=False, quick=True)
        if profile and not _sensing_confirmed(profile):
            served = try_fastd("published_topics", {}, timeout=2.0)
            if served and save_live_sources(served.get("topics")):
                profile = robot_profile.load_profile_record(readonly=True)
    if not profile:
        return {}, {}
    return profile.get("summary") or {}, profile.get("obstacle_overrides") or {}

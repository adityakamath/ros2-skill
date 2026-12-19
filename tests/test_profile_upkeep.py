#!/usr/bin/env python3
"""Profile upkeep for the obstacle stop: no lost updates, scans that do not block, and the daemon's keepers."""

import contextlib
import io
import json
import multiprocessing
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from ros2skill.profile import profile as robot_profile  # noqa: E402
from ros2skill.profile import context  # noqa: E402


class ProfileDir(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name) / "profiles"
        patcher = patch.object(robot_profile, "_PROFILES_DIR", self.dir)
        patcher.start()
        self.addCleanup(patcher.stop)
        robot_profile._RECORD_CACHE.clear()

    def write(self, name="bot", **extra):
        profile = {"robot_name": name, "summary": {"robot_type": "mobile_base",
                                      "obstacle_sensing": {"version": 1, "sources": [], "live_verified": False}},
                   **extra}
        robot_profile._save_profile(profile, name=name)
        return profile


class TestPackageFilter(ProfileDir):
    """A rescan never leaves a profile scoped to packages that do not exist."""

    def rescan(self, **fields):
        args = types.SimpleNamespace(**{"name": None, "workspace": None, "packages": None, "launch_file": None,
                                        "allow_live": False, "robot_type": None, "namespace": None,
                                        "transport": None, **fields})
        with patch.object(robot_profile, "cmd_profile_scan") as scan:
            robot_profile.cmd_profile_rescan(args)
        return scan.call_args[0][0]

    def test_no_name_and_no_profile_passes_no_placeholder_name(self):
        self.assertIsNone(self.rescan().name)

    def test_no_name_with_two_profiles_rescans_the_one_in_use(self):
        self.write("alpha", pkg_filter=["alpha"])
        self.write("beta", pkg_filter=["beta"])
        in_use = robot_profile.load_profile_record()["robot_name"]
        args = self.rescan()
        self.assertEqual((args.name, args.packages), (in_use, in_use))

    def test_a_filter_that_matches_nothing_scans_the_whole_workspace(self):
        workspace = self.dir.parent / "ws"
        package = workspace / "src" / "bot_bringup"
        package.mkdir(parents=True)
        (package / "package.xml").write_text("<package><name>bot_bringup</name></package>")
        args = types.SimpleNamespace(name="robot", workspace=str(workspace), packages=None, allow_live=False,
                                     robot_type=None, namespace=None, transport=None, skip_daemon_check=True)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            robot_profile.cmd_profile_scan(args)
        report = json.loads(out.getvalue())
        self.assertEqual(report["primary_packages"], ["bot_bringup"])
        self.assertEqual(report["pkg_filter"], [])
        self.assertIn("pkg_filter_warning", report)


class TestNoLostUpdates(ProfileDir):
    def test_a_scan_that_writes_without_overrides_keeps_what_a_person_stored(self):
        self.write(annotations=[{"note": "dock left"}], obstacle_overrides={"footprint_radius_m": 0.25})
        robot_profile._save_profile({"robot_name": "bot", "summary": {"fresh": True}}, name="bot")   # what a scan writes
        saved = robot_profile._load_profile("bot")
        self.assertEqual(saved["obstacle_overrides"], {"footprint_radius_m": 0.25})
        self.assertEqual(saved["annotations"], [{"note": "dock left"}])
        self.assertTrue(saved["summary"]["fresh"])

    def test_clearing_overrides_on_purpose_is_not_undone(self):
        self.write(obstacle_overrides={"footprint_radius_m": 0.25})
        profile = robot_profile._load_profile("bot")
        profile["obstacle_overrides"] = {}
        robot_profile._save_profile(profile, name="bot")
        self.assertEqual(robot_profile._load_profile("bot")["obstacle_overrides"], {})

    def test_concurrent_read_modify_write_loses_nothing(self):
        self.write()

        def add(index):
            def mutate(profile):
                profile.setdefault("added", []).append(index)
                time.sleep(0.002)
            robot_profile.update_profile("bot", mutate)

        threads = [threading.Thread(target=add, args=(i,)) for i in range(25)]
        [t.start() for t in threads]
        [t.join() for t in threads]
        self.assertEqual(sorted(robot_profile._load_profile("bot")["added"]), list(range(25)))

    def test_update_that_changes_nothing_writes_nothing(self):
        self.write()
        before = (self.dir / "bot_profile.json").stat().st_mtime_ns
        self.assertIsNotNone(robot_profile.update_profile("bot", lambda p: False))
        self.assertEqual((self.dir / "bot_profile.json").stat().st_mtime_ns, before)
        self.assertIsNone(robot_profile.update_profile("nobody", lambda p: None))

    def test_the_lock_is_reentrant(self):
        with robot_profile.profile_lock():
            with robot_profile.profile_lock():
                self.write()

    def test_set_obstacle_and_live_source_merge_do_not_overwrite_each_other(self):
        self.write()
        args = types.SimpleNamespace(name=None, clear=False, radius=0.22, max_height=None, ignore_source=None,
                                     add_source=None, no_sensors=False)
        graph = {"/scan": "sensor_msgs/msg/LaserScan"}
        results = []

        def merge():
            results.append(context.save_live_sources(graph))

        with patch.object(robot_profile, "load_profile_record", lambda *a, **k: robot_profile._load_profile("bot")):
            thread = threading.Thread(target=merge)
            thread.start()
            with contextlib.redirect_stdout(io.StringIO()):
                context.cmd_profile_set_obstacle(args)
            thread.join()
        saved = robot_profile._load_profile("bot")
        self.assertEqual(saved["obstacle_overrides"]["footprint_radius_m"], 0.22)
        self.assertEqual([s["topic"] for s in saved["summary"]["obstacle_sensing"]["sources"]], ["/scan"])


class TestCommandsEditTheLatestProfile(ProfileDir):
    def test_annotate_waits_for_a_change_in_progress_and_keeps_it(self):
        self.write(obstacle_overrides={"footprint_radius_m": 0.2})
        inside = threading.Event()

        def slow_change(profile):
            profile["obstacle_overrides"] = {"footprint_radius_m": 0.25}
            inside.set()
            time.sleep(0.15)   # the annotate command starts while this is still being written

        changer = threading.Thread(target=lambda: robot_profile.update_profile("bot", slow_change))
        changer.start()
        inside.wait(2)
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                robot_profile.cmd_profile_annotate(types.SimpleNamespace(text="dock is left", name="bot"))
            except SystemExit:
                pass
        changer.join()
        saved = robot_profile._load_profile("bot")
        self.assertEqual(saved["obstacle_overrides"], {"footprint_radius_m": 0.25})
        self.assertEqual([a["note"] for a in saved["annotations"]], ["dock is left"])

    def test_a_scan_commit_keeps_what_was_stored_while_it_ran(self):
        self.write(obstacle_overrides={"footprint_radius_m": 0.2}, annotations=[{"note": "old"}])
        started_with = robot_profile._load_profile("bot")                   # what a scan reads first
        self.assertEqual(started_with["obstacle_overrides"]["footprint_radius_m"], 0.2)
        robot_profile.update_profile("bot", lambda p: p.update(obstacle_overrides={"footprint_radius_m": 0.3},
                                                              annotations=[{"note": "old"}, {"note": "new"}]))
        fresh = {"robot_name": "bot", "summary": {"scanned": True}}      # what the scan finally writes: no user keys
        robot_profile._save_profile(fresh, name="bot")
        saved = robot_profile._load_profile("bot")
        self.assertEqual(saved["obstacle_overrides"]["footprint_radius_m"], 0.3)
        self.assertEqual(len(saved["annotations"]), 2)


class TestBackgroundScans(ProfileDir):
    def setUp(self):
        super().setUp()
        self.ws = Path(self.dir).parent / "ws"
        (self.ws / "src").mkdir(parents=True)
        patcher = patch.dict(os.environ, {"ROS2_SKILL_NO_AUTOSTART": ""})
        patcher.start()
        self.addCleanup(patcher.stop)

    def stale_profile(self, **extra):
        profile = self.write(workspace=str(self.ws), pkg_filter=["bot"], source_stamp=1.0, **extra)
        (self.ws / "src" / "package.xml").write_text("<package/>")   # newer than the stamp
        robot_profile._RECORD_CACHE.clear()
        return profile

    def test_changed_sources_serve_the_old_profile_at_once_and_rescan_in_the_background(self):
        self.stale_profile()
        started = []
        info = {"pid": 4242, "started": time.time(), "command": "rescan"}
        with patch.object(context, "start_background_scan", lambda command, argv: started.append((command, argv)) or info), \
                patch.object(context, "_run_scan", side_effect=AssertionError("must not wait for a scan")):
            profile, changed, problem = context.ensure_current(wait=False)
        self.assertEqual(profile["robot_name"], "bot")
        self.assertTrue(changed.startswith("refreshing"))
        self.assertIsNone(problem)
        self.assertEqual(started[0][0], "rescan")

    def test_wait_scans_synchronously_and_keeps_the_package_filter(self):
        self.stale_profile()
        calls = []
        with patch.object(context, "_run_scan", lambda command, **fields: calls.append(fields)), \
                patch.object(context, "start_background_scan", side_effect=AssertionError("wait means wait")):
            _profile, changed, _problem = context.ensure_current(wait=True)
        self.assertEqual(changed, "rescanned: sources changed")
        self.assertEqual(calls[0]["packages"], "bot")

    def test_an_empty_package_filter_is_passed_on_as_empty_not_derived_from_the_name(self):
        self.write(workspace=str(self.ws), pkg_filter=[], source_stamp=1.0)
        (self.ws / "src" / "package.xml").write_text("<package/>")
        robot_profile._RECORD_CACHE.clear()
        calls = []
        with patch.object(context, "_run_scan", lambda command, **fields: calls.append(fields)):
            context.ensure_current(wait=True)
        self.assertEqual(calls[0]["packages"], "")
        self.assertEqual(context._rescan_argv({"robot_name": "warehouse", "pkg_filter": [], "workspace": "/w"}),
                         ["--name", "warehouse", "--packages", "", "--workspace", "/w"])

    def test_a_missing_profile_starts_a_background_build_and_says_so(self):
        info = {"pid": 4242, "started": time.time() - 5, "command": "scan"}
        started = []
        with patch.object(robot_profile, "_discover_workspace", lambda *a: (str(self.ws), "found")), \
                patch.object(context, "start_background_scan", lambda command, argv: started.append(command) or info), \
                patch.object(context, "_run_scan", side_effect=AssertionError("must not wait for a scan")):
            profile, changed, problem = context.ensure_current(wait=False)
        self.assertIsNone(profile)
        self.assertIn("being built in the background", problem)
        self.assertEqual(started, ["scan"])

    def test_the_command_reports_a_refresh_under_way(self):
        self.stale_profile()
        info = {"pid": 4242, "started": time.time(), "command": "rescan"}
        buffer = io.StringIO()
        with patch.object(context, "start_background_scan", lambda command, argv: info), \
                patch.object(context, "_live_graph", lambda timeout=2.0: {}), \
                patch.object(context, "_daemon_graph", lambda: None), contextlib.redirect_stdout(buffer):
            context.cmd_profile_context(types.SimpleNamespace())
        result = json.loads(buffer.getvalue())
        self.assertIn("profile_refreshing", result)
        self.assertEqual(result["robot"], "bot")

    def test_callers_racing_to_start_a_scan_start_one(self):
        started = []

        def slow_popen(*args, **kwargs):
            started.append(args)
            time.sleep(0.05)   # long enough for the other callers to reach the check
            return types.SimpleNamespace(pid=os.getpid())

        def running():   # the marker file is the truth; this process is not a ros2_cli, so skip the /proc check
            try:
                return json.loads(context._scan_marker().read_text())
            except (OSError, ValueError):
                return None

        results = []
        with patch.object(context.subprocess, "Popen", slow_popen), patch.object(context, "background_scan_running", running):
            threads = [threading.Thread(target=lambda: results.append(context.start_background_scan("rescan", ["--name", "bot"])))
                       for _ in range(6)]
            [t.start() for t in threads]
            [t.join() for t in threads]
        self.assertEqual(len(started), 1)
        self.assertEqual(len({r["started"] for r in results}), 1)   # everyone was told about the same scan

    def test_a_dead_or_old_marker_is_not_a_running_scan(self):
        self.dir.mkdir(parents=True, exist_ok=True)
        marker = self.dir / ".scan.json"
        marker.write_text(json.dumps({"pid": 2 ** 22 + 12345, "started": time.time(), "command": "scan"}))
        self.assertIsNone(context.background_scan_running())
        marker.write_text(json.dumps({"pid": os.getpid(), "started": time.time() - 5000, "command": "scan"}))
        self.assertIsNone(context.background_scan_running())
        marker.write_text("not json")
        self.assertIsNone(context.background_scan_running())

    def test_a_motion_command_never_scans_for_an_older_profile(self):
        record = self.stale_profile()
        record["summary"].pop("obstacle_sensing")
        robot_profile._save_profile(record, name="bot")
        robot_profile._RECORD_CACHE.clear()
        with patch.object(context, "_run_scan", side_effect=AssertionError("scan")), \
                patch.object(context, "start_background_scan", side_effect=AssertionError("background scan")), \
                patch.object(robot_profile, "_run_static_scan", side_effect=AssertionError("workspace read")):
            profile, changed, _problem = context.ensure_current(check_sources=False, wait=False, quick=True)
        self.assertEqual(changed, "added obstacle sensing")
        self.assertTrue(profile["summary"]["obstacle_sensing"]["incomplete"])
        # the next ordinary call completes it: a background rescan, because nothing else changed
        started = []
        info = {"pid": 1, "started": time.time(), "command": "rescan"}
        with patch.object(context, "start_background_scan", lambda command, argv: started.append(command) or info):
            _p, refreshing, _problem = context.ensure_current(wait=False)
        self.assertEqual(started, ["rescan"])
        self.assertTrue(refreshing.startswith("refreshing"))
        # a motion command meanwhile does not rebuild it again
        with patch.object(context, "_fast_sensing", side_effect=AssertionError("rebuilt")):
            self.assertEqual(context.ensure_current(check_sources=False, wait=False, quick=True)[1], None)


class TestDaemonKeepers(unittest.TestCase):
    def test_the_guard_keeper_warms_the_guard_and_saves_what_the_graph_shows(self):
        from ros2skill.fastd import daemon as fastd_daemon
        calls = []
        stop = RuntimeError("one round is enough")

        def sleep(_seconds):
            raise stop

        from ros2skill.fastd import host
        with patch.object(host, "keep_guard_warm", lambda tf: calls.append(("warm", tf))), \
                patch.object(fastd_daemon, "_handle_published_topics", lambda node, p: {"topics": {"/scan": "x"}}), \
                patch.object(fastd_daemon, "_TF_BUFFER", "tf", create=True), \
                patch("ros2skill.profile.context.save_live_sources", lambda topics: calls.append(("save", topics))), \
                patch.object(fastd_daemon.time, "sleep", sleep):
            with self.assertRaises(RuntimeError):
                fastd_daemon._guard_keeper(object(), threading.Lock())
        self.assertEqual(calls, [("save", {"/scan": "x"}), ("warm", "tf")])

    def test_the_guard_keeper_survives_a_failing_round(self):
        from ros2skill.fastd import daemon as fastd_daemon
        rounds = []

        def sleep(_seconds):
            rounds.append(1)
            if len(rounds) == 2:
                raise RuntimeError("stop the loop")

        def broken(node, params):
            raise OSError("graph unavailable")

        with patch.object(fastd_daemon, "_handle_published_topics", broken), patch.object(fastd_daemon.time, "sleep", sleep), \
                contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(RuntimeError):
                fastd_daemon._guard_keeper(object(), threading.Lock())
        self.assertEqual(len(rounds), 2)

    def test_a_stale_daemon_is_stopped_and_replaced(self):
        from ros2skill.fastd import motion as fastd_motion
        ran, started = [], []
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(fastd_motion, "_FASTD_SOCKET", os.path.join(tmp, "fastd.sock")), \
                patch.dict(os.environ, {"ROS2_SKILL_NO_AUTOSTART": ""}), \
                patch("subprocess.run", lambda argv, **k: ran.append(argv[-2:])), \
                patch.object(fastd_motion, "maybe_autostart", lambda *a: started.append(a)):
            Path(tmp, "starting").write_text("1")
            fastd_motion.restart_stale_daemon()
            self.assertFalse(Path(tmp, "starting").exists())
        self.assertEqual(ran, [["daemon-fast", "stop"]])
        self.assertEqual(len(started), 1)

    def test_it_leaves_the_daemon_alone_when_starting_is_switched_off(self):
        from ros2skill.fastd import motion as fastd_motion
        with patch.dict(os.environ, {"ROS2_SKILL_NO_AUTOSTART": "1"}), \
                patch("subprocess.run", side_effect=AssertionError("must not stop it")):
            fastd_motion.restart_stale_daemon()

    def test_an_old_daemon_that_does_not_know_guarded_moves_is_replaced_and_the_move_runs_locally(self):
        from ros2skill.fastd import motion as fastd_motion
        plan = {"dry_run": False, "euclidean": True, "rotate_angle": None, "operator": "delta", "threshold": 0.3,
                "msg_data": {}, "field_paths": ["pose.pose.position"], "use_degrees": False, "clamp_notices": [],
                "safety_action": "ok", "safety_warning": None, "guard": {"active": True, "sensing": {}, "move": {}}}
        args = types.SimpleNamespace(topic="/cmd_vel", msg_type=None, monitor="/odom", monitor_msg_type=None, timeout=5,
                                     rate=None, slow_last=None, slow_factor=0.25)
        restarted = []
        with patch.object(fastd_motion, "_request", lambda *a: ("ok", {"error": "Unknown fastd op: guarded_move"})), \
                patch.object(fastd_motion, "restart_stale_daemon", lambda: restarted.append(1)):
            self.assertIsNone(fastd_motion.try_publish_until(args, plan))
        self.assertEqual(restarted, [1])

    def test_keep_guard_warm_only_subscribes_when_something_can_be_guarded(self):
        from ros2skill.fastd import host as motion_host
        sensing = {"base_frame": "base_footprint", "sources": [{"type": "scan", "topic": "/scan"}], "footprint_radius_m": 0.17}
        profile = {"summary": {"cmd_vel_topic": "/cmd_vel", "obstacle_sensing": sensing}}
        hosts = []

        class Host:
            guard = types.SimpleNamespace(drop_idle_heavy=lambda: hosts.append("dropped"))

        with patch("ros2skill.profile.profile.load_profile_record", lambda **k: profile), \
                patch.object(motion_host, "_guard_host", lambda s, tf, keeper=False: hosts.append("host") or Host()):
            self.assertTrue(motion_host.keep_guard_warm("tf"))
        self.assertEqual(hosts, ["host", "dropped"])
        hosts.clear()
        with patch("ros2skill.profile.profile.load_profile_record", lambda **k: {"summary": {"cmd_vel_topic": "/cmd_vel"}}), \
                patch.object(motion_host, "_guard_host", side_effect=AssertionError("nothing to guard")):
            self.assertFalse(motion_host.keep_guard_warm("tf"))


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""ROS 2 Skill CLI — see references/COMMANDS.md for full command reference."""

import argparse
import os
import re
import sys

# ---------------------------------------------------------------------------
# Shared infrastructure (re-exported for backward compatibility with tests
# and callers that do: import ros2_cli; ros2_cli.output(...)
# ---------------------------------------------------------------------------
from ros2skill.core.utils import (  # noqa: F401 – intentional re-exports
    get_msg_type,
    get_action_type,
    get_srv_type,
    get_msg_error,
    msg_to_dict,
    dict_to_msg,
    output,
    parse_node_param,
    ROS2CLI,
    ros2_context,
)

# ---------------------------------------------------------------------------
# Domain modules — imported lazily (see DISPATCH / main() below).
#
# Domain modules are NOT imported here. Several (ros2_topic, ros2_service,
# ros2_action, ros2_doctor, ros2_system, ros2_preflight, ros2_nav2) import
# rclpy submodules at their own top level, and rclpy's first import costs
# ~0.7-0.9s — paid by *every* CLI invocation if these were imported eagerly,
# regardless of which command actually ran. DISPATCH instead stores
# (module_name, function_name) strings; main() imports only the one module
# needed for the invoked (command, subcommand) pair, after argparse has
# already determined what that is.
# ---------------------------------------------------------------------------
import importlib

# ---------------------------------------------------------------------------
# Built-in commands that don't need rclpy
# ---------------------------------------------------------------------------

def cmd_version(args):
    domain_id = int(os.environ.get('ROS_DOMAIN_ID', 0))
    distro = os.environ.get('ROS_DISTRO', 'unknown')
    # find_spec() only locates the module (cheap); actually importing rclpy
    # costs ~0.7-0.9s and "is it installed" doesn't require running its
    # module-init code.
    import importlib.util
    rclpy_available = importlib.util.find_spec("rclpy") is not None
    output({"version": "2", "distro": distro, "domain_id": domain_id, "rclpy_available": rclpy_available})


def cmd_context(args):
    """Compact session-start graph summary: topics, services, actions, nodes."""
    limit = getattr(args, "limit", 50) or 50
    try:
        with ros2_context():
            node = ROS2CLI()
            all_topics = node.get_topic_names()
            all_services = node.get_service_names()
            all_topic_types = node.get_topic_names_and_types()
            node_info = node.get_node_names_and_namespaces()

        topic_names = [n for n, _ in all_topics]
        topic_types = [t[0] if t else "" for _, t in all_topics]

        # Derive actions from topic names containing /_action/
        actions = []
        seen = set()
        for name, _ in all_topic_types:
            if '/_action/' in name:
                action_name = name.split('/_action/')[0]
                if action_name not in seen:
                    seen.add(action_name)
                    actions.append(action_name)

        service_names = [n for n, _ in all_services]
        node_names = [f"{ns.rstrip('/')}/{n}" for n, ns in node_info]

        total_topics = len(topic_names)
        truncated = limit > 0 and total_topics > limit
        if truncated:
            topic_names = topic_names[:limit]
            topic_types = topic_types[:limit]

        result = {
            "topics": topic_names,
            "topic_types": topic_types,
            "services": service_names,
            "actions": actions,
            "nodes": node_names,
            "counts": {
                "topics": total_topics,
                "services": len(service_names),
                "actions": len(actions),
                "nodes": len(node_names),
            },
        }
        if truncated:
            result["topics_truncated"] = True
            result["topics_shown"] = limit
        if getattr(args, "include_schemas", False):
            schemas = {}
            for _, types in all_topic_types:
                for type_str in types:
                    if type_str and type_str not in schemas:
                        try:
                            from ros2skill.ros.interface import _expand_fields
                            cls = get_msg_type(type_str)
                            if cls is not None:
                                fields = dict(cls.get_fields_and_field_types())
                                schemas[type_str] = _expand_fields(fields, depth=1)
                        except Exception:
                            schemas[type_str] = {}
            result["schemas"] = schemas
        output(result)
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Sub-subcommand routers (nav2 map / nav2 mode)
# ---------------------------------------------------------------------------

def cmd_nav2_map(args):
    """Route ``nav2 map`` to the correct map lifecycle handler."""
    from ros2skill.nav.nav2 import (
        cmd_nav2_map_list, cmd_nav2_map_save, cmd_nav2_map_load, cmd_nav2_map_delete, cmd_nav2_map_show,
    )
    sub = getattr(args, "map_subcommand", None)
    handlers = {
        "list":   cmd_nav2_map_list,
        "save":   cmd_nav2_map_save,
        "load":   cmd_nav2_map_load,
        "delete": cmd_nav2_map_delete,
        "show":   cmd_nav2_map_show,
    }
    h = handlers.get(sub)
    if h:
        return h(args)
    output({"error": "Usage: nav2 map <list|save|load|delete|show>"})


def cmd_nav2_mode(args):
    """Route ``nav2 mode`` to the correct mode handler."""
    from ros2skill.nav.nav2 import cmd_nav2_mode_get, cmd_nav2_mode_set
    sub = getattr(args, "mode_subcommand", None)
    handlers = {
        "get": cmd_nav2_mode_get,
        "set": cmd_nav2_mode_set,
    }
    h = handlers.get(sub)
    if h:
        return h(args)
    output({"error": "Usage: nav2 mode <get|set>"})


def cmd_nav2_mission(args):
    """Route ``nav2 mission`` to the correct mission handler."""
    from ros2skill.nav.nav2 import (
        cmd_nav2_mission_run, cmd_nav2_mission_pause,
        cmd_nav2_mission_resume, cmd_nav2_mission_cancel,
        cmd_nav2_mission_status,
    )
    sub = getattr(args, "mission_subcommand", None)
    handlers = {
        "run": cmd_nav2_mission_run,
        "pause": cmd_nav2_mission_pause,
        "resume": cmd_nav2_mission_resume,
        "cancel": cmd_nav2_mission_cancel,
        "status": cmd_nav2_mission_status,
    }
    h = handlers.get(sub)
    if h:
        return h(args)
    output({"error": "Usage: nav2 mission <run|pause|resume|cancel|status>"})


def cmd_nav2_place(args):
    """Route ``nav2 place`` to the correct place-memory handler."""
    from ros2skill.nav.nav2 import (
        cmd_nav2_place_save, cmd_nav2_place_list,
        cmd_nav2_place_go, cmd_nav2_place_delete,
    )
    sub = getattr(args, "place_subcommand", None)
    handlers = {
        "save": cmd_nav2_place_save,
        "list": cmd_nav2_place_list,
        "go": cmd_nav2_place_go,
        "delete": cmd_nav2_place_delete,
    }
    h = handlers.get(sub)
    if h:
        return h(args)
    output({"error": "Usage: nav2 place <save|list|go|delete>"})


def cmd_safety_geofence(args):
    """Route safety geofence subcommands."""
    from ros2skill.core.safety import cmd_safety_geofence_enable, cmd_safety_geofence_disable
    sub = getattr(args, "geofence_subcommand", None)
    handlers = {
        "enable": cmd_safety_geofence_enable,
        "disable": cmd_safety_geofence_disable,
    }
    h = handlers.get(sub)
    if h:
        return h(args)
    output({"error": "Usage: safety geofence <enable|disable>"})


def cmd_safety_heartbeat(args):
    """Route safety heartbeat subcommands."""
    from ros2skill.core.safety import (
        cmd_safety_heartbeat_start, cmd_safety_heartbeat_stop,
        cmd_safety_heartbeat_ping, cmd_safety_heartbeat_status,
    )
    sub = getattr(args, "heartbeat_subcommand", None)
    handlers = {
        "start": cmd_safety_heartbeat_start,
        "stop": cmd_safety_heartbeat_stop,
        "ping": cmd_safety_heartbeat_ping,
        "status": cmd_safety_heartbeat_status,
    }
    h = handlers.get(sub)
    if h:
        return h(args)
    output({"error": "Usage: safety heartbeat <start|stop|ping|status>"})


# ---------------------------------------------------------------------------
# Parser helpers
# ---------------------------------------------------------------------------

def _add_subscribe_args(p):
    """Add the shared arguments for the subscribe / echo subparsers."""
    p.add_argument("topic", nargs="?", help="Topic name to subscribe to (e.g. /cmd_vel)")
    p.add_argument("--msg-type", dest="msg_type", default=None,
                   help="Message type (auto-detected if not provided)")
    p.add_argument("--duration", type=float, default=None,
                   help="Subscribe for duration (seconds)")
    p.add_argument("--max-messages", "--max-msgs", dest="max_messages", type=int, default=100,
                   help="Max messages to collect")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout (seconds) when waiting for a single message (default: 5)")
    p.add_argument("--throttle-rate-ms", dest="throttle_rate_ms", type=int, default=None,
                   help="Skip messages arriving faster than N ms (e.g. 100 for 10 Hz on a "
                        "100 Hz topic). Useful to reduce output size on high-frequency topics.")
    p.add_argument("--max-bytes", dest="max_bytes", type=int, default=None,
                   help="Stop collecting when total JSON-serialised output exceeds N bytes")


def _add_wait_flags(p):
    p.add_argument("--wait-clear", dest="wait_clear", type=float, default=None, metavar="SECONDS",
                   help="When an obstacle stops a move part way, wait this long for it to go, then carry on (default 10; 0 ends the move at once)")
    p.add_argument("--clear-for", dest="clear_for", type=float, default=None, metavar="SECONDS",
                   help="The path must stay free this long before the move resumes (default 1)")


def _add_obstacle_flags(p, until=False):
    """The obstacle-stop options shared by every command that drives the base with a velocity."""
    g = p.add_argument_group("obstacle stop (on by default for base velocity commands with linear motion)")
    g.add_argument("--obstacle-stop", dest="obstacle_stop", type=float, default=None, metavar="CLEARANCE",
                   help="Free distance in metres to keep from an obstacle (default 0.15); also refuses to run "
                        "if the move cannot be guarded")
    if until:
        g.add_argument("--until-obstacle", dest="until_obstacle", action="store_true", default=False,
                       help="Drive until an obstacle: stopping for one is success. The distance condition "
                            "(--euclidean --delta N) is the longest the robot may travel looking for it")
    if until:
        _add_wait_flags(g)
    g.add_argument("--no-obstacle-stop", dest="no_obstacle_stop", action="store_true", default=False,
                   help="Drive without obstacle detection. Only when the user asks for that")
    g.add_argument("--robot-radius", dest="robot_radius", type=float, default=None,
                   help="Footprint radius in metres, when the profile has none")


def build_parser():
    argparse._ = lambda text: text  # skip gettext lookups (~0.06 s over 700 calls); output is English only
    parser = argparse.ArgumentParser(
        prog="ros2_cli.py",
        description="ROS 2 Skill CLI - Control ROS 2 robots directly via rclpy",
        epilog=(
            "Exit codes:\n"
            "  0  Success — command completed, output is valid JSON\n"
            "  1  Command error — ROS 2 call failed, timeout, or node unreachable; "
            "output JSON contains an 'error' key\n"
            "  2  Invalid arguments — bad flag values or missing required arguments "
            "(argparse default)\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--timeout", type=float, default=None, dest="global_timeout",
        metavar="SECONDS",
        help="Global timeout override in seconds — overrides the per-command default "
             "for any command that supports --timeout",
    )
    parser.add_argument(
        "--retries", type=int, default=1, dest="global_retries",
        metavar="N",
        help="Number of attempts for service/action calls before giving up "
             "(default: 1, no retry)",
    )
    sub = parser.add_subparsers(dest="command")

    sub.add_parser("version", help="Detect ROS 2 version")

    p = sub.add_parser("context", help="Compact session-start summary: topics, services, actions, nodes")
    p.add_argument("--limit", type=int, default=50,
                   help="Max topics to return (default: 50; 0 = unlimited)")
    p.add_argument("--include-schemas", dest="include_schemas", action="store_true", default=False,
                   help="Expand topic type schemas into the output")

    p = sub.add_parser("plan", help="Compile a goal (e.g. 'move forward 1 m then turn left 90') into CLI commands; executes nothing")
    p.add_argument("goal", nargs="+", help="Goal text; steps separated by 'then' or ';'")
    p.add_argument("--run", action="store_true", default=False,
                   help="Execute the plan in one process: mode switch, pre-motion check, command, stop and verify (a failed step ends the run with zero velocity; the e-stop is never engaged)")
    _add_wait_flags(p)
    p.add_argument("--on-stand", action="store_true", default=False,
                   help="Wheels off the ground: use raw wheel odometry everywhere (the IMU does not move, so filtered odometry "
                        "and Nav2 spin cannot see the motion)")

    p = sub.add_parser("notes", help="Free-form robot memory that persists across sessions and profiles: remember / recall / forget")
    nsub = p.add_subparsers(dest="subcommand", required=True)
    nr = nsub.add_parser("remember", help="Store a note")
    nr.add_argument("text", nargs="+", help="The note")
    nr.add_argument("--tag", action="append", default=[], help="Tag (repeatable), e.g. dock, map")
    nq = nsub.add_parser("recall", help="List notes, newest first; every query word must match")
    nq.add_argument("query", nargs="*", help="Words to match (none lists all)")
    nq.add_argument("--tag", default=None, help="Only notes with this tag")
    nq.add_argument("--limit", type=int, default=20, help="Maximum notes (default 20)")
    nf = nsub.add_parser("forget", help="Delete a note by id")
    nf.add_argument("id", type=int, help="Note id from `notes recall`")
    np = nsub.add_parser("prune", help="Remove duplicate and old automatic notes (also done on each new note)")
    np.add_argument("--dry-run", action="store_true", default=False, help="Only list what would be removed")

    p = sub.add_parser("stop-check", help="On a stand: time to stop after a silent publisher, unselected input ignored, e-stop; spins the wheels")
    p.add_argument("--on-stand", action="store_true", default=False, help="Required: confirms the wheels are off the ground")
    p.add_argument("--speed", type=float, default=0.1, help="m/s, capped by the safety limits (default: 0.1)")

    p = sub.add_parser("record", help="Record command, odometry, IMU and joint signals while another command runs")
    p.add_argument("--topics", nargs="+", metavar="TOPIC[:FIELD]", help="Extra topics to record")
    p.add_argument("--duration", type=float, help="Record for this long without running a command")
    p.add_argument("--settle", type=float, default=2.0, help="Seconds recorded after the command ends (default: 2)")
    p.add_argument("inner", metavar="command", nargs=argparse.REMAINDER, help="-- followed by the CLI command to run, e.g. -- plan \"...\" --run")

    p = sub.add_parser("explore", help="Drive to unexplored edges of the map; without --run only show the next goals")
    p.add_argument("--run", action="store_true", default=False, help="Send the goals to Nav2 (moves the robot; floor only)")
    p.add_argument("--max-goals", type=int, default=20, help="Stop after this many goals (default: 20)")
    p.add_argument("--duration", type=float, default=600.0, help="Stop after this many seconds (default: 600)")
    p.add_argument("--goal-timeout", type=float, default=90.0, help="Seconds per goal (default: 90)")
    p.add_argument("--drive", choices=["auto", "nav2", "teleop"], default="auto", help="auto (default): Nav2 goals, teleop input if Nav2 is not active")
    p.add_argument("--clearance", type=float, default=0.08, help="teleop drive: obstacle stop distance from the footprint (default: 0.08)")
    p.add_argument("--min-gap-percent", type=float, default=150.0,
                   help="Skip areas only reachable through a gap narrower than this percent of the footprint diameter (default: 150; 0: off)")
    p.add_argument("--return-home", action="store_true", default=False, help="When exploration ends, drive back to the start pose")
    p.add_argument("--switch-at", type=float, default=0.6, help="Send the next goal this far (m) before the current one (default: 0.6)")
    p.add_argument("--save", metavar="NAME", help="Save the map under NAME at the end")

    p = sub.add_parser("braking", help="Measure the base's coast distance and use it for the slow-down zone of publish-until")
    bsub = p.add_subparsers(dest="subcommand", required=True)
    bsub.add_parser("show", help="Show the stored measurement")
    bsub.add_parser("clear", help="Delete the stored measurement (back to the 0.5 m/s² default)")
    bm = bsub.add_parser("measure", help="Drive short moves with the decel zone off and store v²/(2·coast); moves the robot")
    bm.add_argument("--distance", type=float, default=0.4, help="Metres per run (0.1-1.0, default 0.4)")
    bm.add_argument("--speed", type=float, default=0.2, help="m/s (0.05-0.5, default 0.2; still capped by the safety limits)")
    bm.add_argument("--runs", type=int, default=2, help="Runs, alternating forward and back (default 2)")

    p = sub.add_parser("snapshot", help="Read-only robot state in one call: LiDAR sectors, pose, tilt, battery, ToF, depth, wheels, e-stop/mode, controllers, Nav2 nodes, diagnostics")
    p.add_argument("--only", default=None, help="Comma-separated subset: scan,imu,odom,battery,tof,depth,joints,diagnostics,state,controllers")
    p.add_argument("--window", type=float, default=1.5, help="Max seconds to wait for sensors (default: 1.5; returns early once all have reported)")
    p.add_argument("--rates", action="store_true", default=False, help="Hold the whole window and report each topic's rate in Hz")

    p = sub.add_parser("look", help="Capture a camera frame (picks the colour camera) and save it; --diff S captures a second frame S seconds later and reports whether the view changed")
    p.add_argument("--topic", default=None, help="Image topic (default: the colour camera)")
    p.add_argument("--output", default="look.jpg", help="Output filename in .artifacts/ (default: look.jpg)")
    p.add_argument("--diff", type=float, default=None, help="Seconds before a second capture; reports changed_pixels_pct and changed")
    p.add_argument("--timeout", type=float, default=5.0, help="Seconds to wait for each frame")
    p.add_argument("--no-profile", dest="no_profile", action="store_true", default=False, help="Skip profile camera rotation")

    def _pursuit_args(p, what):
        g = p.add_argument_group("target (one kind)")
        g.add_argument("--color", default=None, help="red, orange, yellow, green, cyan, blue, purple, pink (combine with --shape to need both)")
        g.add_argument("--hsv", default=None, help="Custom colour range h_lo,h_hi,s_min,v_min (OpenCV hue 0-179)")
        g.add_argument("--shape", default=None, choices=["circle", "triangle", "square", "rectangle"], help="Outline shape (inside the colour when --color is given, else from image edges)")
        g.add_argument("--marker", default=None, metavar="FAMILY[:DICT]", help="Fiducial marker: aruco[:4x4_50|5x5_100|6x6_250|...] or apriltag[:36h11|25h9|16h5]")
        g.add_argument("--marker-id", dest="marker_id", type=int, default=None, help="Only the marker with this id")
        g.add_argument("--template", default=None, help="Reference image of the target (matched at several scales)")
        g.add_argument("--detector", default=None, metavar="FILE.py:FUNC", help="Your own detector: FUNC(bgr_image) -> None or (u, v, bottom_row, width_px)")
        p.add_argument("--duration", type=float, default=60.0, help=f"{what} for at most this many seconds (default 60)")
        p.add_argument("--topic", default=None, help="Velocity topic (default: the profile's)")
        p.add_argument("--max-vel", dest="max_vel", type=float, default=None)
        p.add_argument("--max-ang", dest="max_ang", type=float, default=None)
        p.add_argument("--image-topic", dest="image_topic", default=None, help="Colour image topic (default: the colour camera)")
        p.add_argument("--info-topic", dest="info_topic", default=None, help="camera_info topic (default: next to the image)")
        p.add_argument("--trace", action="store_true", default=False,
                       help="Include what the controller saw and commanded every quarter second (bearing, turn rate, target width) in the result")
        p.add_argument("--no-search", dest="no_search", action="store_true", default=False,
                       help="Do not turn to look for the target when it is not in view (default: turn towards where it was last seen, up to one full turn, then stop)")
        p.add_argument("--search-turns", dest="search_turns", type=float, default=1.0,
                       help="Give up and stop after searching this many full turns (default 1)")
        p.add_argument("--search-speed", dest="search_speed", type=float, default=0.4, help="Turning speed while searching, rad/s (default 0.4)")
        p.add_argument("--no-obstacle-stop", dest="no_obstacle_stop", action="store_true", default=False, help="Drive without obstacle detection. Only when the user asks for that")

    p = sub.add_parser("track", help="Track a visual target: find it (turning on the spot to search) and point the camera at it until it is centred "
                       "within a tolerance. Does not drive; `follow` is track plus driving to a distance")
    _pursuit_args(p, "Track")
    p.add_argument("--tolerance", type=float, default=3.0, help="Centred when the target is within this many degrees of the image centre (default 3)")
    p.add_argument("--hold", action="store_true", default=False, help="Keep it centred as it moves, until --duration (default: finish once aligned)")

    p = sub.add_parser("follow", help="Follow a visual target: track it and drive towards it until it is --distance away (forward, sideways and turn together), "
                       "then keep that distance. Target: --color, --hsv, --shape, --marker, --template or --detector")
    _pursuit_args(p, "Follow")
    p.add_argument("--distance", type=float, default=0.5, help="Safe distance to keep from the target, metres (default 0.5)")
    p.add_argument("--until-reached", dest="until_reached", action="store_true", default=False,
                   help="Approach: end (success) once the target is at --distance and centred for a second, instead of keeping the distance until --duration")
    p.add_argument("--reverse", action="store_true", default=True,
                   help="Back away when closer than --distance (guarded like any driving; the default)")
    p.add_argument("--no-reverse", dest="no_reverse", action="store_true", default=False,
                   help="Never back away: only drive towards the target")
    p.add_argument("--size", type=float, default=None, help="Real width of the target in metres: distance from its apparent size when depth is unusable")
    p.add_argument("--camera-height", dest="camera_height", type=float, default=None, help="Camera height above the floor, metres: distance from the floor line under the target")
    p.add_argument("--speed", type=float, default=0.15, help="Linear speed cap, m/s (default 0.15; the profile limit still applies)")
    p.add_argument("--drive", choices=["auto", "holonomic", "differential"], default="auto", help="Whether the base can strafe (default: from the profile)")
    p.add_argument("--depth-topic", dest="depth_topic", default=None,
                   help="Depth image topic, registered to the colour image: a pixel of one must be the same scene point in the other (default: the profile's depth source)")
    p.add_argument("--no-depth", dest="no_depth", action="store_true", default=False)

    stop = sub.add_parser("stop", help="Routine stop: publish zero velocity on every velocity topic and optionally verify; does not latch the e-stop service")
    stop.add_argument("--topic", dest="topic", default=None, help="Zero only this velocity topic (default: every velocity topic)")
    stop.add_argument("--verify-odom-topic", dest="verify_odom_topic", default=None,
                      help="Wait until velocity reads back as zero on this odom topic and report the final position")
    stop.add_argument("--verify-timeout", dest="verify_timeout", type=float, default=5.0,
                      help="Max seconds to wait for the robot to be stationary (default: 5)")
    stop.add_argument("--velocity-threshold", dest="velocity_threshold", type=float, default=0.01,
                      help="Max speed (m/s, rad/s) that counts as stationary (default: 0.01)")

    estop = sub.add_parser("estop", help="Emergency stop: engage the SetBool e-stop service if present, then publish zero velocity on every velocity topic")
    estop.add_argument("--topic", dest="topic", default=None,
                       help="Zero only this velocity topic (default: every velocity topic)")
    estop.add_argument("--release", action="store_true", default=False,
                       help="Release an engaged e-stop service once the emergency is over: refused while a motion command "
                            "runs or the robot is not confirmed stationary (zero velocity is sent and verified first)")
    estop.add_argument("--service", default=None, help="E-stop SetBool service for --release (default: the profile's)")
    estop.add_argument("--no-service", dest="no_service", action="store_true", default=False,
                       help="Skip the e-stop service; only publish zero velocity")
    estop.add_argument("--verify-odom-topic", dest="verify_odom_topic", default=None,
                       help="If given, also confirm velocity reads back as zero on this odom topic "
                            "in the same node/process (avoids a second 'topics subscribe' call)")
    estop.add_argument("--verify-timeout", dest="verify_timeout", type=float, default=5.0,
                       help="Max seconds to wait for the verify odom message (default: 5)")
    estop.add_argument("--velocity-threshold", dest="velocity_threshold", type=float, default=0.01,
                       help="Max |linear| (m/s) and |angular.z| (rad/s) to call it stationary (default: 0.01)")

    # ------------------------------------------------------------------
    # topics
    # ------------------------------------------------------------------
    topics = sub.add_parser("topics", help="Topic operations")
    tsub = topics.add_subparsers(dest="subcommand")
    p = tsub.add_parser("list", help="List all topics")
    p.add_argument("--limit", type=int, default=50,
                   help="Max topics to return (default: 50; 0 = unlimited)")
    p = tsub.add_parser("ls", help="Alias for list")
    p.add_argument("--limit", type=int, default=50,
                   help="Max topics to return (default: 50; 0 = unlimited)")
    p = tsub.add_parser("type", help="Get topic message type")
    p.add_argument("topic", help="Topic name (e.g. /cmd_vel)")
    p = tsub.add_parser("details", help="Get topic details")
    p.add_argument("topic", help="Topic name (e.g. /cmd_vel)")
    p = tsub.add_parser("message", help="Get message structure")
    p.add_argument("message_type", help="Message type (e.g. geometry_msgs/msg/Twist)")
    p = tsub.add_parser("message-structure", help="Alias for message")
    p.add_argument("message_type", help="Message type (e.g. geometry_msgs/msg/Twist)")
    p = tsub.add_parser("message-struct", help="Alias for message")
    p.add_argument("message_type", help="Message type (e.g. geometry_msgs/msg/Twist)")
    _add_subscribe_args(tsub.add_parser("subscribe", help="Subscribe to a topic"))
    _add_subscribe_args(tsub.add_parser("echo", help="Echo topic messages (alias for subscribe)"))
    p = tsub.add_parser("echo-once", help="Subscribe and return the first message, then exit")
    p.add_argument("topic", nargs="?", help="Topic name (e.g. /odom)")
    p.add_argument("--msg-type", dest="msg_type", default=None,
                   help="Message type (auto-detected if not provided)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Max wait time in seconds (default: 5)")
    p = tsub.add_parser("depth-point",
                        help="Read depth at pixel (u, v) from a depth image topic")
    p.add_argument("--topic", required=True,
                   help="Depth image topic (e.g. /camera/depth/image_rect_raw)")
    p.add_argument("--u", type=int, required=True,
                   help="Pixel column (x), 0-indexed from left")
    p.add_argument("--v", type=int, required=True,
                   help="Pixel row (y), 0-indexed from top")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Max wait time in seconds (default: 5)")
    p = tsub.add_parser("capture-image", help="Capture image from ROS 2 topic")
    p.add_argument("--topic", required=True,
                   help="ROS 2 image topic (e.g., /camera/image_raw/compressed)")
    p.add_argument("--output", required=True, help="Output filename (saved in .artifacts/)")
    p.add_argument("--timeout", type=float, default=5.0, help="Seconds to wait for image")
    p.add_argument("--type", choices=["auto", "compressed", "raw"], default="auto",
                   help="Image type: compressed, raw, or auto")
    p.add_argument("--no-profile", dest="no_profile", action="store_true",
                   help="Skip profile-driven camera orientation correction "
                        "(use when the detected rotation is wrong for this specific capture)")
    p.add_argument("--inline", action="store_true", default=False,
                   help="Also return the image as base64-encoded data in the JSON output "
                        "(in addition to saving to --output). Eliminates a follow-up file read "
                        "for multimodal LLM pipelines.")
    p = tsub.add_parser("info", help="Alias for details (ros2 topic info)")
    p.add_argument("topic", help="Topic name (e.g. /cmd_vel)")
    p = tsub.add_parser("hz", help="Measure topic publish rate")
    p.add_argument("topic", nargs="?", help="Topic name (e.g. /cmd_vel)")
    p.add_argument("--window", type=int, default=10,
                   help="Number of inter-message intervals to sample (default: 10)")
    p.add_argument("--duration", type=float, default=None,
                   help="Sample for this many seconds instead of a message count (overrides --window)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Max wait time in seconds (default: 10)")
    p = tsub.add_parser("find", help="Find topics by message type")
    p.add_argument("msg_type", nargs="?", help="Message type to search for (e.g. geometry_msgs/msg/Twist)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p.add_argument("--ignore-profile", dest="ignore_profile", action="store_true",
                   help="Override the Path A guard: run live discovery even "
                        "when the loaded profile already has this field. "
                        "Use only for legitimate Path B / debug needs.")
    p = tsub.add_parser("bw", help="Measure topic bandwidth (Lyrical: multiple topics or --all)")
    p.add_argument("topics", nargs="*", help="Topic name(s) (e.g. /odom /cmd_vel); omit with --all")
    p.add_argument("--all", dest="all", action="store_true", default=False,
                   help="Measure bandwidth for every topic in the ROS graph (Lyrical Luth+)")
    p.add_argument("--window", type=int, default=10,
                   help="Number of messages to sample per topic (default: 10)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Max wait time in seconds per topic (default: 10)")
    p = tsub.add_parser("delay", help="Measure header.stamp → wall-clock latency")
    p.add_argument("topic", nargs="?", help="Topic name (must publish messages with header.stamp)")
    p.add_argument("--window", type=int, default=10,
                   help="Number of messages to sample (default: 10)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Max wait time in seconds (default: 10)")
    p = tsub.add_parser("qos-check", help="Check QoS compatibility between publishers and subscribers")
    p.add_argument("topic", help="Topic name (e.g. /odom)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    tsub.add_parser("diag-list",
                    help="List all topics publishing DiagnosticArray messages (by type)")
    p = tsub.add_parser("diag",
                        help="Subscribe to diagnostic topics (auto-discovered by type)")
    p.add_argument("--topic", default=None,
                   help="Specific diagnostic topic (default: auto-discover all by type)")
    p.add_argument("--duration", type=float, default=None,
                   help="Collect for N seconds (default: one-shot)")
    p.add_argument("--max-messages", dest="max_messages", type=int, default=1,
                   help="Max messages per topic in --duration mode (default: 1)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Timeout waiting for messages (default: 10s)")
    tsub.add_parser("battery-list",
                    help="List all topics publishing BatteryState messages (by type)")
    p = tsub.add_parser("battery",
                        help="Subscribe to battery topics (auto-discovered by type)")
    p.add_argument("--topic", default=None,
                   help="Specific battery topic (default: auto-discover all by type)")
    p.add_argument("--duration", type=float, default=None,
                   help="Collect for N seconds (default: one-shot)")
    p.add_argument("--max-messages", dest="max_messages", type=int, default=1,
                   help="Max messages per topic in --duration mode (default: 1)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Timeout waiting for messages (default: 10s)")
    tsub.add_parser("classify",
                    help="Classify all topics into semantic roles and report capabilities")
    for _pub_name in ("publish", "pub"):
        p = tsub.add_parser(_pub_name,
                            help="Publish a message" if _pub_name == "publish"
                            else "Alias for publish")
        p.add_argument("topic", nargs="?", help="Topic name to publish to (e.g. /cmd_vel)")
        p.add_argument("msg", nargs="?", help="JSON message")
        p.add_argument("--msg-type", dest="msg_type", default=None,
                       help="Message type (auto-detected if not provided)")
        p.add_argument("--duration", "--timeout", dest="duration", type=float, default=None,
                       help="Publish repeatedly for this many seconds (--timeout is an alias)")
        p.add_argument("--rate", type=float, default=10.0,
                       help="Publish rate in Hz (default: 10)")
        p.add_argument("--retries", type=int, default=None,
                       help="Number of attempts before giving up (overrides global --retries)")
        p.add_argument("--max-vel", dest="max_vel", type=float, default=None,
                       help="Clamp linear velocity (x/y/z) to ±N m/s before publishing "
                            "(Twist / TwistStamped only; other message types unaffected)")
        p.add_argument("--max-ang", dest="max_ang", type=float, default=None,
                       help="Clamp angular.z to ±N rad/s before publishing "
                            "(Twist / TwistStamped only; other message types unaffected)")
        p.add_argument("--dry-run", dest="dry_run", action="store_true", default=False,
                       help="Validate topic type and payload without publishing")
        _add_obstacle_flags(p)
    p = tsub.add_parser("publish-sequence", help="Publish message sequence with delays")
    p.add_argument("topic", nargs="?", help="Topic name to publish to (e.g. /cmd_vel)")
    p.add_argument("messages", nargs="?", help="JSON array of messages")
    p.add_argument("durations", nargs="?",
                   help="JSON array of durations in seconds (message is repeated during each)")
    p.add_argument("--msg-type", dest="msg_type", default=None,
                   help="Message type (auto-detected if not provided)")
    p.add_argument("--rate", type=float, default=10.0,
                   help="Publish rate in Hz (default: 10)")
    p.add_argument("--max-vel", dest="max_vel", type=float, default=None,
                   help="Clamp linear velocity (x/y/z) to ±N m/s before publishing "
                        "(Twist / TwistStamped only; other message types unaffected)")
    p.add_argument("--max-ang", dest="max_ang", type=float, default=None,
                   help="Clamp angular.z to ±N rad/s before publishing "
                        "(Twist / TwistStamped only; other message types unaffected)")
    p.add_argument("--dry-run", dest="dry_run", action="store_true", default=False,
                   help="Validate topic type and payload without publishing")
    _add_obstacle_flags(p)
    p = tsub.add_parser("publish-stream", help="Publish velocity commands read from stdin (JSON lines {vx, vy, wz}) at a steady "
                        "rate, with limits, the obstacle stop and a dead-man timeout: smooth control from an outside loop")
    p.add_argument("topic", nargs="?", help="Velocity topic (Twist or TwistStamped)")
    p.add_argument("--msg-type", dest="msg_type", default=None, help="Message type (auto-detected if not provided)")
    p.add_argument("--rate", type=float, default=20.0,
                   help="Publish rate in Hz (default: 20); a slow rate is raised so the idle timeout and the obstacle stop are still checked in time")
    p.add_argument("--max-vel", dest="max_vel", type=float, default=None, help="Required. Clamp linear velocity to ±N m/s")
    p.add_argument("--max-ang", dest="max_ang", type=float, default=None, help="Required. Clamp angular.z to ±N rad/s")
    p.add_argument("--idle-timeout", dest="idle_timeout", type=float, default=0.4,
                   help="Seconds without a new command after which the robot is commanded to stop (default 0.4)")
    p.add_argument("--duration", type=float, default=60.0, help="Longest the stream may run, seconds (default 60)")
    _add_obstacle_flags(p)
    p = tsub.add_parser("publish-until",
                        help="Publish until a monitor-topic condition is met")
    p.add_argument("topic", nargs="?", help="Topic name to publish to (e.g. /cmd_vel)")
    p.add_argument("msg", nargs="?", help="JSON message to publish")
    p.add_argument("--monitor", default=None,
                   help="Topic to monitor for the stop condition (required)")
    p.add_argument("--field", nargs="+", default=None,
                   help="One or more dot-separated field paths in the monitor message "
                        "(e.g. pose.pose.position.x). Provide multiple paths with --euclidean "
                        "for N-dimensional Euclidean distance monitoring.")
    p.add_argument("--euclidean", action="store_true", default=False,
                   help="Compute Euclidean distance across all --field paths; "
                        "requires --delta as the distance threshold.")
    p.add_argument("--delta", type=float, default=None,
                   help="Stop when field changes by ±N from its value at start "
                        "(or Euclidean distance >= N with --euclidean)")
    p.add_argument("--above", type=float, default=None,
                   help="Stop when field > N (absolute threshold)")
    p.add_argument("--below", type=float, default=None,
                   help="Stop when field < N (absolute threshold)")
    p.add_argument("--equals", default=None,
                   help="Stop when field == value (numeric or string)")
    p.add_argument("--allow-single-beam", dest="allow_single_beam", action="store_true", default=False,
                   help="Allow --above/--below/--equals on one LiDAR beam (--field ranges.N); it is not an obstacle stop")
    p.add_argument("--rotate", type=float, default=None,
                   help="Rotate by N radians (or degrees with --degrees). "
                        "SIGN DETERMINES DIRECTION: positive = CCW (left), negative = CW (right). "
                        "The sign of --rotate MUST match the sign of angular.z in the message — "
                        "mismatched signs will cause the command to never stop (monitor waits for "
                        "opposite direction). Zero is the only invalid value. "
                        "Requires --monitor with an odometry topic.")
    p.add_argument("--degrees", action="store_true", default=False,
                   help="Interpret --rotate angle in degrees instead of radians")
    p.add_argument("--slow-last", dest="slow_last", type=float, default=None,
                   help="Begin decelerating when this many units remain before the target. "
                        "Units match the movement type: metres for --field/--euclidean distance, "
                        "degrees if --degrees is set, radians otherwise for --rotate. "
                        "Velocity ramps linearly from full commanded speed at --slow-last remaining "
                        "down to --slow-factor × full speed at the target.")
    p.add_argument("--slow-factor", dest="slow_factor", type=float, default=0.25,
                   help="Minimum velocity as a fraction of the commanded velocity at the end of "
                        "the decel zone (0–1, default 0.25). E.g. 0.25 means the robot finishes "
                        "at 25%% of its commanded speed.")
    p.add_argument("--rate", type=float, default=10.0,
                   help="Publish rate in Hz (default: 10)")
    p.add_argument("--timeout", type=float, default=60.0,
                   help="Safety timeout in seconds (default: 60)")
    p.add_argument("--retries", type=int, default=None,
                   help="Number of attempts before giving up (overrides global --retries)")
    p.add_argument("--msg-type", dest="msg_type", default=None,
                   help="Publish topic message type (auto-detected)")
    p.add_argument("--monitor-msg-type", dest="monitor_msg_type", default=None,
                   help="Monitor topic message type (auto-detected)")
    p.add_argument("--max-vel", dest="max_vel", type=float, default=None,
                   help="Clamp linear velocity (x/y/z) to ±N m/s before publishing "
                        "(Twist / TwistStamped only; other message types unaffected)")
    p.add_argument("--max-ang", dest="max_ang", type=float, default=None,
                   help="Clamp angular.z to ±N rad/s before publishing "
                        "(Twist / TwistStamped only; other message types unaffected)")
    p.add_argument("--dry-run", dest="dry_run", action="store_true", default=False,
                   help="Validate topic type and payload without publishing")
    _add_obstacle_flags(p, until=True)
    # ------------------------------------------------------------------
    # services
    # ------------------------------------------------------------------
    services = sub.add_parser("services", help="Service operations")
    ssub = services.add_subparsers(dest="subcommand")
    ssub.add_parser("list", help="List all services")
    ssub.add_parser("ls", help="Alias for list")
    p = ssub.add_parser("type", help="Get service type")
    p.add_argument("service", help="Service name (e.g. /add_two_ints)")
    p = ssub.add_parser("details", help="Get service details")
    p.add_argument("service", help="Service name (e.g. /add_two_ints)")
    p = ssub.add_parser("info", help="Service details; --verbose adds QoS/endpoints (Lyrical+)")
    p.add_argument("service", help="Service name (e.g. /add_two_ints)")
    p.add_argument("--verbose", "-v", action="store_true", default=False,
                   help="Include QoS profiles and endpoint node info (requires Lyrical Luth or newer)")
    p = ssub.add_parser("find", help="Find services by service type")
    p.add_argument("service_type", nargs="?", help="Service type to search for (e.g. std_srvs/srv/SetBool)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p.add_argument("--ignore-profile", dest="ignore_profile", action="store_true",
                   help="Override the Path A guard: run live discovery even "
                        "when the loaded profile already has this field. "
                        "Use only for legitimate Path B / debug needs.")
    p = ssub.add_parser("call", help="Call a service")
    p.add_argument("service", help="Service name (e.g. /add_two_ints)")
    p.add_argument("request",
                   help="JSON request, or service type when using positional service-type format")
    p.add_argument("extra_request", nargs="?", default=None,
                   help="JSON request when using /svc service_type json positional format")
    p.add_argument("--service-type", dest="service_type", default=None,
                   help="Service type (auto-detected if not provided, "
                        "e.g. std_srvs/srv/SetBool)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p.add_argument("--retries", type=int, default=None,
                   help="Number of attempts before giving up (overrides global --retries)")
    p = ssub.add_parser("echo",
                        help="Echo service events (requires service introspection enabled)")
    p.add_argument("service", help="Service name (e.g. /add_two_ints)")
    p.add_argument("--duration", type=float, default=None,
                   help="Collect events for exactly this many seconds (overrides --timeout)")
    p.add_argument("--max-messages", "--max-events", dest="max_messages", type=int, default=None,
                   help="Stop after collecting this many events "
                        "(default: unlimited within window)")
    p.add_argument("--timeout", type=float, default=30.0,
                   help="Collection window in seconds when --duration is not set (default: 30)")

    p = ssub.add_parser("state",
                        help="Current state of SetBool toggle services (e-stop, twist switch, ...) from replayed introspection events")
    p.add_argument("services", nargs="+", help="Service names (e.g. /emergency_stop /twist_switch)")
    p.add_argument("--timeout", type=float, default=2.0, help="Seconds to wait for replayed events (default: 2)")

    # ------------------------------------------------------------------
    # nodes
    # ------------------------------------------------------------------
    nodes = sub.add_parser("nodes", help="Node operations")
    nsub = nodes.add_subparsers(dest="subcommand")
    nsub.add_parser("list", help="List all nodes")
    nsub.add_parser("ls", help="Alias for list")
    p = nsub.add_parser("details", help="Get node details")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p = nsub.add_parser("info", help="Alias for details (ros2 node info)")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p = nsub.add_parser("kill", help="Terminate a node (lifecycle shutdown, else kill its process by exact name)")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p.add_argument("--confirm", action="store_true",
                   help="Safety interlock — must be set to actually kill the node")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Seconds to wait for lifecycle shutdown (default: 10)")

    # ------------------------------------------------------------------
    # lifecycle
    # ------------------------------------------------------------------
    lifecycle = sub.add_parser("lifecycle", help="Lifecycle (managed node) operations")
    lsub = lifecycle.add_subparsers(dest="subcommand")
    lsub.add_parser("nodes", help="List all managed (lifecycle) nodes")
    for _list_name in ("list", "ls"):
        p = lsub.add_parser(_list_name,
                            help="List available states and transitions"
                            if _list_name == "list" else "Alias for list")
        p.add_argument("node", nargs="?", default=None,
                       help="Node name (e.g. /my_node); if omitted, queries all managed nodes")
        p.add_argument("--timeout", type=float, default=5.0,
                       help="Timeout per node in seconds (default: 5)")
    p = lsub.add_parser("get", help="Get current lifecycle state of a managed node")
    p.add_argument("node", help="Node name (e.g. /my_lifecycle_node)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = lsub.add_parser("set", help="Trigger a lifecycle state transition")
    p.add_argument("node", help="Node name (e.g. /my_lifecycle_node)")
    p.add_argument("transition",
                   help="Transition label (e.g. configure, activate) or numeric ID")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p.add_argument("--verify", action="store_true", default=False,
                   help="Confirm the resulting state via GetState in the same node/process "
                        "(avoids a second 'lifecycle get' CLI invocation)")

    # ------------------------------------------------------------------
    # control
    # ------------------------------------------------------------------
    ctrl = sub.add_parser("control", help="Controller manager operations (ros2 control)")
    csub = ctrl.add_subparsers(dest="subcommand")

    def _add_cm_args(p):
        p.add_argument(
            "--controller-manager", dest="controller_manager",
            default="/controller_manager",
            help="Controller manager node name (default: /controller_manager)",
        )
        p.add_argument("--timeout", type=float, default=5.0,
                       help="Service call timeout in seconds (default: 5)")

    p = csub.add_parser("list-controller-types",
                        help="List available controller types and their base classes")
    _add_cm_args(p)

    p = csub.add_parser("list-controllers",
                        help="List loaded controllers, their type and status")
    _add_cm_args(p)

    p = csub.add_parser("list-hardware-components",
                        help="List available hardware components")
    _add_cm_args(p)

    p = csub.add_parser("list-hardware-interfaces",
                        help="List available command and state interfaces")
    _add_cm_args(p)

    for _name in ("load-controller", "load"):
        p = csub.add_parser(_name,
            help="Load a controller in the controller manager"
            if _name == "load-controller" else "Alias for load-controller")
        p.add_argument("name", help="Controller name")
        _add_cm_args(p)

    for _name in ("unload-controller", "unload"):
        p = csub.add_parser(_name,
            help="Unload a controller from the controller manager"
            if _name == "unload-controller" else "Alias for unload-controller")
        p.add_argument("name", help="Controller name")
        _add_cm_args(p)

    p = csub.add_parser("configure-controller",
                        help="Configure a loaded controller (unconfigured → inactive)")
    p.add_argument("name", help="Controller name")
    _add_cm_args(p)

    p = csub.add_parser("reload-controller-libraries",
                        help="Reload controller libraries")
    p.add_argument("--force-kill", dest="force_kill", action="store_true", default=False,
                   help="Force kill controllers before reloading")
    _add_cm_args(p)

    p = csub.add_parser("set-controller-state",
                        help="Adjust the state of the controller")
    p.add_argument("name", help="Controller name")
    p.add_argument("state", choices=["active", "inactive"],
                   help="Target state: active or inactive")
    _add_cm_args(p)

    p = csub.add_parser("set-hardware-component-state",
                        help="Adjust the state of the hardware component")
    p.add_argument("name", help="Hardware component name")
    p.add_argument("state", choices=["unconfigured", "inactive", "active", "finalized"],
                   help="Target lifecycle state")
    _add_cm_args(p)

    p = csub.add_parser("switch-controllers",
                        help="Switch controllers in the controller manager")
    p.add_argument("--activate", nargs="*", default=[],
                   help="Controllers to activate")
    p.add_argument("--deactivate", nargs="*", default=[],
                   help="Controllers to deactivate")
    p.add_argument("--strictness", choices=["BEST_EFFORT", "STRICT"],
                   default="BEST_EFFORT",
                   help="Switching strictness (default: BEST_EFFORT)")
    p.add_argument("--activate-asap", dest="activate_asap", action="store_true",
                   default=False,
                   help="Activate controllers as soon as possible")
    p.add_argument("--verify", action="store_true", default=False,
                   help="Confirm the requested state changes landed via a list-controllers "
                        "call in the same node/process (avoids a second CLI invocation)")
    _add_cm_args(p)

    p = csub.add_parser("view-controller-chains",
                        help="Generate a diagram of loaded chained controllers")
    p.add_argument("--output", default="controller_diagram.pdf",
                   help="Output filename saved in .artifacts/ (default: controller_diagram.pdf)")
    p.add_argument("--channel-id", dest="channel_id", default=None,
                   help="Discord channel ID; if provided, sends the PDF via discord_tools")
    p.add_argument(
        "--config",
        default=None,
        help=(
            "Path to a Discord config file; if omitted, discord_tools.py "
            "will try ~/.nanobot/config.json and then ~/.config/ros2-skill/discord_tools.json"
        ),
    )
    _add_cm_args(p)

    # ------------------------------------------------------------------
    # preflight
    # ------------------------------------------------------------------
    preflight = sub.add_parser("preflight", help="Combined pre-motion safety checks")
    pfsub = preflight.add_subparsers(dest="subcommand")

    p = pfsub.add_parser("motion",
        help="Check controller-active + odom-stationary in a single node spin "
             "(replaces separate 'control list-controllers' + 'topics subscribe' "
             "calls before a motion command)")
    p.add_argument("--controller",
                   help="Controller name to verify is active (from profile summary.active_controllers). "
                        "Omit only on a robot with no controller manager")
    p.add_argument("--odom-topic", dest="odom_topic", required=True,
                   help="Odometry topic to check for stationary state")
    p.add_argument("--controller-manager", dest="controller_manager",
                   default="/controller_manager",
                   help="Controller manager node name (default: /controller_manager)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Controller manager service call timeout in seconds (default: 5)")
    p.add_argument("--stationary-timeout", dest="stationary_timeout", type=float, default=2.0,
                   help="Max seconds to wait for one odom message (default: 2)")
    p.add_argument("--velocity-threshold", dest="velocity_threshold", type=float, default=0.01,
                   help="Max |linear| (m/s) and |angular.z| (rad/s) to call the robot stationary (default: 0.01)")
    p.add_argument("--source", choices=["teleop", "nav2"], default="teleop",
                   help="Velocity input the motion will use: teleop (topics publish*, track, follow) or nav2 (nav2 go/rotate/mission). "
                        "With a twist switch, a command on the unselected input is ignored (default: teleop)")
    p.add_argument("--verbose", action="store_true", default=False,
                   help="Include the full controller description and odometry covariances")

    p = pfsub.add_parser("joint-command",
        help="Check controller-active + current joint positions in a single node spin "
             "(replaces separate 'control list-controllers' + 'topics subscribe' "
             "calls before a joint/pan-tilt/arm position command)")
    p.add_argument("--controller", required=True,
                   help="Controller name to verify is active (from profile summary.joint_command_topics[].controller)")
    p.add_argument("--joint-state-topic", dest="joint_state_topic", default="/joint_states",
                   help="JointState topic to read current positions from (default: /joint_states)")
    p.add_argument("--joints", default=None,
                   help="Comma-separated joint names to extract (from profile summary.joint_command_topics[].joints); "
                        "omit to return every joint in the message")
    p.add_argument("--controller-manager", dest="controller_manager",
                   default="/controller_manager",
                   help="Controller manager node name (default: /controller_manager)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Controller manager service call timeout in seconds (default: 5)")
    p.add_argument("--state-timeout", dest="state_timeout", type=float, default=2.0,
                   help="Max seconds to wait for one joint_states message (default: 2)")

    # ------------------------------------------------------------------
    # params
    # ------------------------------------------------------------------
    params = sub.add_parser("params", help="Parameter operations")
    psub = params.add_subparsers(dest="subcommand")
    for _params_list_name in ("list", "ls"):
        p = psub.add_parser(_params_list_name,
                            help="List parameters for a node"
                            if _params_list_name == "list" else "Alias for list")
        p.add_argument("node", help="Node name (e.g. /turtlesim)")
        p.add_argument("--timeout", type=float, default=5.0,
                       help="Timeout in seconds (default: 5)")
    p = psub.add_parser("get", help="Get one or more parameter values")
    p.add_argument("name", help="/node_name:param_name or just /node_name")
    p.add_argument("param_name", nargs="?", default=None,
                   help="Parameter name (alternative to colon format)")
    p.add_argument("extra_names", nargs="*", default=[],
                   help="Additional parameter names to fetch in the same call")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("set", help="Set one or more parameter values (Lyrical: multi-pair + --type)")
    p.add_argument("name", help="/node_name:param_name or just /node_name")
    p.add_argument("value",
                   help="Value to set, or parameter name when using /node param value format")
    p.add_argument("extra_value", nargs="?", default=None,
                   help="Value when using /node param value format")
    p.add_argument("rest", nargs="*", default=[],
                   help="Additional param-value pairs: p2 v2 p3 v3 ... (Lyrical multi-pair)")
    p.add_argument("--type", dest="force_type", default=None,
                   choices=["bool", "int", "float", "str"],
                   help="Force parameter type, overriding heuristic inference "
                        "(mirrors Lyrical YAML !! annotations: !!bool, !!int, !!float, !!str)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p.add_argument("--verify", action="store_true", default=False,
                   help="Read back the actual value via GetParameters in the same node/process "
                        "(avoids a second 'params get' CLI invocation)")
    p = psub.add_parser("describe", help="Get parameter descriptor")
    p.add_argument("name", help="/node_name:param_name or just /node_name")
    p.add_argument("param_name", nargs="?", default=None,
                   help="Parameter name (alternative to colon format)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("dump", help="Dump all parameters of a node as JSON")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("load",
                        help="Load parameters onto a node from JSON string or file")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p.add_argument("params", help="JSON string or file path with parameters dict")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("delete", help="Delete a parameter from a node")
    p.add_argument("name", help="/node_name:param_name or just /node_name")
    p.add_argument("param_name", nargs="?", default=None,
                   help="Parameter name (alternative to colon format)")
    p.add_argument("extra_names", nargs="*", default=[],
                   help="Additional parameter names to delete")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("find", help="Search for parameters matching a pattern across all nodes")
    p.add_argument("pattern", help="Case-insensitive substring to match (use 'all' or '*' for everything)")
    p.add_argument("--node", default=None,
                   help="Limit search to a single node (e.g. /turtlesim)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Timeout per node in seconds (default: 10)")
    p = psub.add_parser("exists",
                        help="Check whether a parameter exists on a node (non-throwing)")
    p.add_argument("name", help="Node and parameter in '/node:param' format (e.g. /turtlesim:background_r)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("get-all-nodes",
                        help="Get one parameter's value from every running node that has it")
    p.add_argument("param_name", help="Parameter name to look up across all nodes (e.g. use_sim_time)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Timeout per node in seconds (default: 10)")
    p = psub.add_parser("preset-save", help="Save node parameters as a named preset")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p.add_argument("preset", help="Preset name (e.g. indoor)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = psub.add_parser("preset-load", help="Restore a named preset onto a node")
    p.add_argument("node", help="Node name (e.g. /turtlesim)")
    p.add_argument("preset", help="Preset name (e.g. indoor)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    psub.add_parser("preset-list", help="List all saved presets")
    p = psub.add_parser("preset-delete", help="Delete a saved preset")
    p.add_argument("preset", help="Preset name to delete")

    # ------------------------------------------------------------------
    # actions
    # ------------------------------------------------------------------
    actions = sub.add_parser("actions", help="Action operations")
    asub = actions.add_subparsers(dest="subcommand")
    asub.add_parser("list", help="List all actions")
    asub.add_parser("ls", help="Alias for list")
    p = asub.add_parser("details", help="Get action details")
    p.add_argument("action", help="Action server name (e.g. /turtle1/rotate_absolute)")
    p = asub.add_parser("info", help="Alias for details (ros2 action info)")
    p.add_argument("action", help="Action server name (e.g. /turtle1/rotate_absolute)")
    p = asub.add_parser("type", help="Get action server type")
    p.add_argument("action", nargs="?", help="Action server name (e.g. /turtle1/rotate_absolute)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p = asub.add_parser("send", help="Send action goal")
    p.add_argument("action", help="Action server name (e.g. /turtle1/rotate_absolute)")
    p.add_argument("goal", help="JSON goal")
    p.add_argument("--timeout", type=float, default=30.0,
                   help="Timeout in seconds (default: 30)")
    p.add_argument("--retries", type=int, default=None,
                   help="Number of attempts before giving up (overrides global --retries)")
    p.add_argument("--feedback", action="store_true", default=False,
                   help="Collect and return feedback messages alongside the result")
    p = asub.add_parser("cancel",
                        help="Cancel all in-flight goals on an action server")
    p.add_argument("action", nargs="?", help="Action server name (e.g. /turtle1/rotate_absolute)")
    p.add_argument("--goal-id", dest="goal_id", default=None,
                   help="Cancel only the goal with this UUID string (default: cancel ALL goals)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")
    p.add_argument("--retries", type=int, default=None,
                   help="Number of attempts before giving up (overrides global --retries)")
    p = asub.add_parser("status",
                        help="One-shot poll of active goal IDs and status codes for an action server")
    p.add_argument("action", nargs="?", help="Action server name (e.g. /navigate_to_pose)")
    p.add_argument("--timeout", type=float, default=3.0,
                   help="Seconds to wait for a status message (default: 3)")
    p = asub.add_parser("echo", help="Echo action feedback and status messages")
    p.add_argument("action", help="Action server name (e.g. /turtle1/rotate_absolute)")
    p.add_argument("--duration", type=float, default=None,
                   help="Collect feedback for this many seconds "
                        "(default: wait for first message)")
    p.add_argument("--max-messages", "--max-msgs", dest="max_messages", type=int, default=100,
                   help="Max feedback messages to collect when using --duration (default: 100)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout waiting for first feedback in seconds (default: 5)")
    p = asub.add_parser("find", help="Find action servers by action type")
    p.add_argument("action_type", nargs="?",
                   help="Action type to search for (e.g. turtlesim/action/RotateAbsolute)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (default: 5)")

    # ------------------------------------------------------------------
    # doctor / wtf
    # ------------------------------------------------------------------
    def _add_doctor_args(p):
        p.add_argument("--report", "-r", action="store_true", default=False,
                       help="Print all report sections in the output")
        p.add_argument("--report-failed", "-rf", dest="report_failed",
                       action="store_true", default=False,
                       help="Print report sections for failed checks only")
        p.add_argument("--issues", action="store_true", default=False,
                       help="List the incompatible QoS pairs behind a QoSCompatibilityCheck warning (adds ~6 s)")
        p.add_argument("--exclude-packages", "-ep", dest="exclude_packages",
                       action="store_true", default=False,
                       help="Skip network-bound checks (PackageCheck's version lookup and "
                            "PlatformCheck's distro-support lookup) — ~2-3x faster, "
                            "recommended for routine health checks")
        p.add_argument("--include-warnings", "-iw", dest="include_warnings",
                       action="store_true", default=False,
                       help="Treat warnings as failures in the summary")

    def _add_doctor_subs(p):
        dsub = p.add_subparsers(dest="subcommand")
        hello = dsub.add_parser("hello",
                                help="Check network connectivity between multiple hosts")
        hello.add_argument("--topic", "-t", default="/canyouhearme",
                           help="Topic to publish/subscribe on (default: /canyouhearme)")
        hello.add_argument("--timeout", "-to", dest="timeout", type=float, default=10.0,
                           help="How long to listen for responses in seconds (default: 10.0)")
        diag = dsub.add_parser("diagnostics",
                               help="Report per-component hardware health from /diagnostics_agg")
        diag.add_argument("--level", default=None, metavar="LEVEL",
                          help="Minimum level to show: ok | warn | error | stale (default: ok = show all)")
        diag.add_argument("--topic", default="/diagnostics_agg",
                          help="Diagnostics topic (default: /diagnostics_agg)")
        diag.add_argument("--timeout", dest="timeout", type=float, default=5.0,
                          help="Seconds to wait for a message (default: 5.0)")

        stack = dsub.add_parser("stack", help="Lifecycle states, topic rates, TF tree and duplicate node names in one call")
        stack.add_argument("--topics", nargs="+", metavar="TOPIC",
                           help="Topics to measure (default: the profile's LiDAR, odometry, IMU and joint states)")
        stack.add_argument("--window", type=float, default=3.0, help="Seconds to sample (default: 3.0)")

    doctor = sub.add_parser("doctor", help="Check ROS 2 system health")
    _add_doctor_args(doctor)
    _add_doctor_subs(doctor)

    wtf = sub.add_parser("wtf", help="Alias for doctor (Why The Failure)")
    _add_doctor_args(wtf)
    _add_doctor_subs(wtf)

    # ------------------------------------------------------------------
    # multicast
    # ------------------------------------------------------------------
    def _add_multicast_args(p):
        p.add_argument("--group", "-g", default="225.0.0.1",
                       help="Multicast group address (default: 225.0.0.1)")
        p.add_argument("--port", "-p", type=int, default=49150,
                       help="UDP port (default: 49150)")

    multicast = sub.add_parser("multicast", help="Send or receive UDP multicast packets")
    mcsub = multicast.add_subparsers(dest="subcommand")

    mc_send = mcsub.add_parser("send", help="Send one UDP multicast datagram")
    _add_multicast_args(mc_send)

    mc_recv = mcsub.add_parser("receive", help="Receive UDP multicast packets")
    _add_multicast_args(mc_recv)
    mc_recv.add_argument("--timeout", "-t", type=float, default=5.0,
                         help="How long to listen in seconds (default: 5.0)")

    # ------------------------------------------------------------------
    # tf
    # ------------------------------------------------------------------
    tf = sub.add_parser("tf", help="TF2 transform utilities")
    tfsub = tf.add_subparsers(dest="subcommand")

    # tf list
    p = tfsub.add_parser("list", help="List all coordinate frames")
    p.add_argument("--timeout", "-t", type=float, default=3.0,
                   help="Seconds to spin collecting TF broadcasts before reporting (default: 3.0)")
    p = tfsub.add_parser("ls", help="Alias for list")
    p.add_argument("--timeout", "-t", type=float, default=3.0,
                   help="Seconds to spin collecting TF broadcasts before reporting (default: 3.0)")

    # tf lookup <source> <target>
    p = tfsub.add_parser("lookup", help="Pose of SOURCE in the TARGET frame (robot pose on the map: lookup base_footprint map)")
    p.add_argument("source", help="Frame whose pose you want")
    p.add_argument("target", help="Frame it is expressed in")
    p.add_argument("--timeout", "-t", type=float, default=5.0, help="Timeout in seconds")
    p = tfsub.add_parser("get", help="Alias for lookup")
    p.add_argument("source", help="Source frame")
    p.add_argument("target", help="Target frame")
    p.add_argument("--timeout", "-t", type=float, default=5.0, help="Timeout in seconds")

    # tf echo <source> <target>
    p = tfsub.add_parser("echo", help="Echo transform between frames")
    p.add_argument("source", help="Source frame")
    p.add_argument("target", help="Target frame")
    p.add_argument("--timeout", "-t", type=float, default=5.0, help="Timeout per lookup")
    p.add_argument("--count", "-n", type=int, default=5, help="Number of echos")
    p.add_argument("--once", action="store_true", help="Echo once (equivalent to --count 1)")

    # tf monitor <frame>
    p = tfsub.add_parser("monitor", help="Monitor transform updates for a frame")
    p.add_argument("frame", help="Frame to monitor")
    p.add_argument("--reference-frame", "-r", dest="reference_frame", default=None,
                   help="Reference frame to look up against (default: auto-discovered root frame via tf list)")
    p.add_argument("--timeout", "-t", type=float, default=5.0, help="Timeout per lookup")
    p.add_argument("--count", "-n", type=int, default=5, help="Number of updates")

    # tf static — supports both named (--from/--to/--xyz/--rpy) and positional (x y z roll pitch yaw from to)
    p = tfsub.add_parser("static", help="Publish static transform")
    p.add_argument("--from", dest="from_frame", default=None, help="Source frame (named form)")
    p.add_argument("--to", dest="to_frame", default=None, help="Target frame (named form)")
    p.add_argument("--xyz", nargs=3, type=float, metavar=("X", "Y", "Z"), default=None, help="Translation x y z")
    p.add_argument("--rpy", nargs=3, type=float, metavar=("R", "P", "Y"), default=None, help="Rotation roll pitch yaw (radians)")
    # positional fallback: x y z roll pitch yaw from_frame to_frame
    p.add_argument("pos_args", nargs="*", help="Positional: x y z roll pitch yaw from_frame to_frame")

    # tf euler-from-quaternion <x> <y> <z> <w>
    p = tfsub.add_parser("euler-from-quaternion", help="Convert quaternion to Euler (radians)")
    p.add_argument("x", type=float, help="Quaternion x")
    p.add_argument("y", type=float, help="Quaternion y")
    p.add_argument("z", type=float, help="Quaternion z")
    p.add_argument("w", type=float, help="Quaternion w")

    # tf quaternion-from-euler <roll> <pitch> <yaw>
    p = tfsub.add_parser("quaternion-from-euler", help="Convert Euler to quaternion (radians)")
    p.add_argument("roll", type=float, help="Euler roll (radians)")
    p.add_argument("pitch", type=float, help="Euler pitch (radians)")
    p.add_argument("yaw", type=float, help="Euler yaw (radians)")

    # tf euler-from-quaternion-deg <x> <y> <z> <w>
    p = tfsub.add_parser("euler-from-quaternion-deg", help="Convert quaternion to Euler (degrees)")
    p.add_argument("x", type=float, help="Quaternion x")
    p.add_argument("y", type=float, help="Quaternion y")
    p.add_argument("z", type=float, help="Quaternion z")
    p.add_argument("w", type=float, help="Quaternion w")

    # tf quaternion-from-euler-deg <roll> <pitch> <yaw>
    p = tfsub.add_parser("quaternion-from-euler-deg", help="Convert Euler to quaternion (degrees)")
    p.add_argument("roll", type=float, help="Euler roll (degrees)")
    p.add_argument("pitch", type=float, help="Euler pitch (degrees)")
    p.add_argument("yaw", type=float, help="Euler yaw (degrees)")

    # tf transform-point <target> <source> <x> <y> <z>
    p = tfsub.add_parser("transform-point", help="Transform a point between frames")
    p.add_argument("target", help="Target frame")
    p.add_argument("source", help="Source frame")
    p.add_argument("x", type=float, help="Point x")
    p.add_argument("y", type=float, help="Point y")
    p.add_argument("z", type=float, help="Point z")
    p.add_argument("--timeout", "-t", type=float, default=5.0, help="Timeout")

    # tf transform-vector <target> <source> <x> <y> <z>
    p = tfsub.add_parser("transform-vector", help="Transform a vector between frames")
    p.add_argument("target", help="Target frame")
    p.add_argument("source", help="Source frame")
    p.add_argument("x", type=float, help="Vector x")
    p.add_argument("y", type=float, help="Vector y")
    p.add_argument("z", type=float, help="Vector z")
    p.add_argument("--timeout", "-t", type=float, default=5.0, help="Timeout")

    # tf tree
    p = tfsub.add_parser("tree", help="Display TF frame tree as ASCII diagram")
    p.add_argument("--duration", "-d", type=float, default=2.0,
                   help="Seconds to collect TF data (default: 2.0)")

    # tf validate
    p = tfsub.add_parser("validate", help="Validate TF tree for cycles and multiple parents")
    p.add_argument("--duration", "-d", type=float, default=2.0,
                   help="Seconds to collect TF data (default: 2.0)")

    # ------------------------------------------------------------------
    # launch
    # ------------------------------------------------------------------
    launch = sub.add_parser("launch", help="Launch ROS 2 nodes and launch files")

    lsub = launch.add_subparsers(dest="subcommand")

    # launch new <package> <launch_file> [args...]
    p = lsub.add_parser("new", help="Run a ROS 2 launch file")
    p.add_argument("package", help="Package name containing the launch file")
    p.add_argument("launch_file", help="Launch file name (without path)")
    p.add_argument("args", nargs="*", help="Additional launch arguments (name:=value)")
    p.add_argument("--env-file",
                   help="Shell file to source in the session, e.g. API keys; its contents are not copied or printed")
    p.add_argument("--param", dest="params",
                   help="Inline parameters as comma-separated key:=value pairs "
                        "(e.g. --param use_sim_time:=true,robot_name:=my_robot)")
    p.add_argument("--config-path",
                   help="Path to a YAML config file or directory of YAML files; "
                        "files are forwarded to launched nodes via --ros-args --params-file. "
                        "When a directory is given, all .yaml/.yml files are loaded in "
                        "alphabetical order (last file wins on duplicate keys).")
    p.add_argument("--preset",
                   help="Parameter preset name to apply (saved via 'params preset-save'); "
                        "preset values have lower priority than explicit args and --param")
    p.add_argument("--timeout", type=float, default=30.0, help="Timeout for launch to start (default: 30)")
    p.add_argument("--purpose", choices=["operate", "test"], default="operate",
                   help="Why the stack is started: `operate` (the robot is to be used: leave it running) or `test` (a test or "
                        "measurement: `launch cleanup` kills it when done). Default: operate")

    p = lsub.add_parser("test", help="Start a launch file, wait until ready, stop it, and report errors, crashes and leftovers")
    p.add_argument("package", help="Package name containing the launch file")
    p.add_argument("launch_file", help="Launch file name")
    p.add_argument("args", nargs="*", help="Launch arguments (name:=value)")
    p.add_argument("--require-node", action="append", metavar="NODE", help="Node that must be up to count as ready (repeatable)")
    p.add_argument("--ready-timeout", type=float, default=90.0, help="Seconds to become ready (default: 90)")
    p.add_argument("--settle", type=float, default=10.0, help="Ready once the node list is unchanged this long (default: 10)")
    p.add_argument("--hold", type=float, default=0.0, help="Seconds to keep it running after ready (default: 0)")
    p.add_argument("--shutdown-timeout", type=float, default=20.0, help="Seconds after SIGINT before SIGTERM (default: 20)")
    p.add_argument("--bad", action="append", metavar="'ARGS'", help="Argument list that must start nothing (repeatable)")
    p.add_argument("--bad-timeout", type=float, default=20.0, help="Seconds for a --bad launch to give up (default: 20)")
    p.add_argument("--bad-only", action="store_true", help="Run only the --bad cases")

    p = lsub.add_parser("list", help="List running launch sessions, or search for launch files by keyword")
    p.add_argument("keyword", nargs="?", default=None,
                   help="Optional keyword to search installed packages for matching launch files "
                        "(use 'all' to list every launch file)")
    p = lsub.add_parser("ls", help="Alias for list")
    p.add_argument("keyword", nargs="?", default=None,
                   help="Optional keyword to search for launch files")

    p = lsub.add_parser("kill", help="Kill a running launch session")
    p.add_argument("session", help="Session name to kill")

    p = lsub.add_parser("cleanup", help="Kill the launch sessions that were started with --purpose test (never one started to operate the robot, "
                        "and never one this skill did not start)")

    p = lsub.add_parser("restart", help="Restart a launch session (kill and re-launch)")
    p.add_argument("session", help="Session name to restart")

    # launch foxglove
    p = lsub.add_parser("foxglove", help="Launch foxglove_bridge")
    p.add_argument("port", nargs="?", type=int, default=8765, help="Foxglove bridge port (default: 8765)")

    # ------------------------------------------------------------------
    # foxglove (top-level command)
    # ------------------------------------------------------------------
    foxglove = sub.add_parser("foxglove", help="Foxglove bridge lifecycle")
    fsub = foxglove.add_subparsers(dest="subcommand")

    p = fsub.add_parser("start", help="Start a Foxglove bridge session")
    p.add_argument("port", nargs="?", type=int, default=8765,
                   help="Foxglove bridge port (default: 8765)")

    p = fsub.add_parser("stop", help="Stop a Foxglove bridge session")
    p.add_argument("--port", dest="port", type=int, default=None,
                   help="Optional port filter; stops only the bridge on this port")

    p = fsub.add_parser("status", help="Check Foxglove bridge state")
    p.add_argument("--port", dest="port", type=int, default=None,
                   help="Optional port filter; report only the matching bridge")

    # ------------------------------------------------------------------
    # run
    # ------------------------------------------------------------------
    run = sub.add_parser("run", help="Run ROS 2 executables in tmux sessions")

    rsub = run.add_subparsers(dest="subcommand")

    # run new <package> <executable> [args...]
    p = rsub.add_parser("new", help="Run a ROS 2 executable")
    p.add_argument("package", help="Package name containing the executable")
    p.add_argument("executable", help="Executable name")
    p.add_argument("args", nargs="*", help="Additional arguments (put -- before --ros-args)")
    p.add_argument("--env-file",
                   help="Shell file to source in the session, e.g. API keys; its contents are not copied or printed")
    p.add_argument("--presets", help="Preset parameters to load before running (comma-separated)")
    p.add_argument("--params", help="Parameters to set (comma-separated key:=value or key:value pairs)")
    p.add_argument("--config-path", help="Path to config directory (auto-discovered if not provided)")

    rsub.add_parser("list", help="List running run sessions")
    rsub.add_parser("ls", help="Alias for list")

    p = rsub.add_parser("kill", help="Kill a running run session")
    p.add_argument("session", help="Session name to kill")

    p = rsub.add_parser("restart", help="Restart a run session")
    p.add_argument("session", help="Session name to restart")

    # ------------------------------------------------------------------
    # interface
    # ------------------------------------------------------------------
    iface = sub.add_parser("interface", help="Interface type discovery (ros2 interface)")
    ifsub = iface.add_subparsers(dest="subcommand")

    ifsub.add_parser("list", help="List all installed interface types (msgs, srvs, actions)")
    ifsub.add_parser("ls",   help="Alias for list")

    p = ifsub.add_parser("show", help="Show field structure of a message, service, or action")
    p.add_argument("type_str", metavar="type",
                   help="Interface type, e.g. std_msgs/msg/String, std_srvs/srv/SetBool, "
                        "nav2_msgs/action/NavigateToPose, or shorthand std_msgs/String")
    p.add_argument("--depth", type=int, default=0,
                   help="Recursively expand composite field types N levels deep (default: 0 = flat)")

    p = ifsub.add_parser("proto", help="Show default-value prototype of a message, service, or action")
    p.add_argument("type_str", metavar="type",
                   help="Interface type, e.g. std_msgs/msg/String, geometry_msgs/msg/Twist")

    ifsub.add_parser("packages", help="List packages that contain at least one interface")

    p = ifsub.add_parser("package", help="List all interface types for a single package")
    p.add_argument("package", help="Package name (e.g. std_msgs, geometry_msgs)")

    # ------------------------------------------------------------------
    # bag
    # ------------------------------------------------------------------
    bag = sub.add_parser("bag", help="ROS 2 bag file utilities")
    bagsub = bag.add_subparsers(dest="subcommand")

    p = bagsub.add_parser("info", help="Show metadata for a ROS 2 bag (no graph required)")
    p.add_argument("bag_path", metavar="bag_path",
                   help="Path to a bag directory, metadata.yaml, or storage file")

    # ------------------------------------------------------------------
    # component
    # ------------------------------------------------------------------
    comp = sub.add_parser("component", help="ROS 2 composable node utilities")
    compsub = comp.add_subparsers(dest="subcommand")

    compsub.add_parser("types", help="List all registered rclcpp composable node types (no graph required)")
    p = compsub.add_parser("list", help="List all running component containers and their loaded components")
    p.add_argument("--timeout", type=float, default=5.0, dest="timeout",
                   help="Seconds to wait per container service (default: 5.0)")
    p = compsub.add_parser("ls", help="Alias for list")
    p.add_argument("--timeout", type=float, default=5.0, dest="timeout",
                   help="Seconds to wait per container service (default: 5.0)")
    p = compsub.add_parser("load", help="Load a composable node into a component container")
    p.add_argument("container",    help="Container node name (e.g. /my_container)")
    p.add_argument("package_name", help="Package containing the plugin (e.g. demo_nodes_cpp)")
    p.add_argument("plugin_name",  help="Fully-qualified plugin class name (e.g. demo_nodes_cpp::Talker)")
    p.add_argument("--node-name",      dest="node_name",      default="", help="Override the loaded node's name")
    p.add_argument("--node-namespace", dest="node_namespace", default="", help="Override the loaded node's namespace")
    p.add_argument("--remap", dest="remap_rules", nargs="*", default=[], help="Remap rules (e.g. /from:=/to)")
    p.add_argument("--log-level",      dest="log_level",      type=int, default=0, help="Log level for the loaded node (uint8: 0=unset, 10=DEBUG, 20=INFO, 30=WARN, 40=ERROR, 50=FATAL)")
    p.add_argument("--timeout", type=float, default=5.0, dest="timeout",  help="Service call timeout in seconds (default: 5.0)")
    p = compsub.add_parser("unload", help="Unload a composable node from a component container")
    p.add_argument("container",  help="Container node name (e.g. /my_container)")
    p.add_argument("unique_id",  type=int, help="Unique ID of the component to unload (from component load or component list)")
    p.add_argument("--timeout",  type=float, default=5.0, dest="timeout", help="Service call timeout in seconds (default: 5.0)")
    p = compsub.add_parser("kill", help="Kill a standalone component container session (comp_* sessions)")
    p.add_argument("session", help="Session name to kill (e.g. comp_demo_nodes_cpp_standalone_talker)")
    p = compsub.add_parser(
        "standalone",
        help="Run a composable node in its own standalone container (tmux session)",
    )
    p.add_argument("package_name", help="Package containing the component plugin")
    p.add_argument("plugin_name",  help="Fully-qualified plugin class name (e.g. demo_nodes_cpp::Talker)")
    p.add_argument("--container-type", dest="container_type",
                   choices=["component_container", "component_container_mt", "component_container_isolated"],
                   default="component_container",
                   help="Container executable to use (default: component_container)")
    p.add_argument("--node-name",      dest="node_name",      default="",
                   help="Override the loaded node's name")
    p.add_argument("--node-namespace", dest="node_namespace", default="",
                   help="Override the loaded node's namespace")
    p.add_argument("--remap",          dest="remap_rules",    nargs="*", default=[],
                   help="Remap rules (e.g. /from:=/to)")
    p.add_argument("--log-level",      dest="log_level",      type=int, default=0,
                   help="Log level for the loaded node (uint8: 0=unset, 10=DEBUG, 20=INFO, 30=WARN, 40=ERROR, 50=FATAL)")
    p.add_argument("--timeout",        dest="timeout", type=float, default=10.0,
                   help="Total timeout for container start + component load (default: 10.0s)")

    # ------------------------------------------------------------------
    # daemon
    # ------------------------------------------------------------------
    daemon = sub.add_parser("daemon", help="ROS 2 daemon lifecycle management")
    daemonsub = daemon.add_subparsers(dest="subcommand")
    daemonsub.add_parser("status", help="Check whether the ROS 2 daemon is running")
    daemonsub.add_parser("start",  help="Start the ROS 2 daemon")
    daemonsub.add_parser("stop",   help="Stop the ROS 2 daemon")

    # ------------------------------------------------------------------
    # daemon-fast — the skill's own persistent rclpy node (distinct from
    # the built-in ROS 2 daemon above). Pure latency optimization: hot-path
    # commands (control list-controllers, topics subscribe, preflight
    # motion/joint-command) use it automatically when running and fall back
    # to the normal per-process path unchanged when it isn't.
    # ------------------------------------------------------------------
    daemonfast = sub.add_parser("daemon-fast",
        help="Manage the skill's persistent rclpy node (accelerates hot-path "
             "commands by avoiding rclpy.init()/shutdown() per call; optional, "
             "always falls back safely if not running)")
    daemonfastsub = daemonfast.add_subparsers(dest="subcommand")
    dfs = daemonfastsub.add_parser("start",  help="Start the fast daemon in a tmux session (it also starts itself on the first command that benefits)")
    dfs.add_argument("--idle-minutes", dest="idle_minutes", type=float, default=0.0,
                     help="Exit after this long without a request (default 0: run until `daemon-fast stop`; auto-started daemons use 120)")
    daemonfastsub.add_parser("stop",   help="Stop the fast daemon")
    daemonfastsub.add_parser("status", help="Check whether the fast daemon is running and reachable")

    # ------------------------------------------------------------------
    # mcp — the optional MCP server for clients on other computers (Claude / Codex on the
    # robot itself call this CLI directly and do not need it)
    # ------------------------------------------------------------------
    mcpg = sub.add_parser("mcp",
        help="MCP server for external clients: lets Claude or Codex on another computer run this CLI "
             "on the robot over a LAN or VPN (optional; needs the mcp package)")
    mcpsub = mcpg.add_subparsers(dest="subcommand")
    p = mcpsub.add_parser("install", help="Install the mcp package")
    p.add_argument("--method", choices=["system", "user", "venv"], default="system",
                   help="system: pip --break-system-packages (default); user: pip --user; "
                        "venv: a private venv in .mcp/venv (keeps system Python clean)")
    for name, text in (("serve", "Run the MCP server in the foreground"),
                       ("start", "Run the MCP server in a tmux session"),
                       ("enable", "Start the MCP server at boot (systemd user unit)")):
        p = mcpsub.add_parser(name, help=text)
        p.add_argument("--host", default="0.0.0.0",
                       help="Address to listen on (default 0.0.0.0: every interface; 127.0.0.1: this machine only; "
                            "'lan': the address of the default route). Without a token (see 'mcp token') anyone who "
                            "can reach the port can use the robot")
        p.add_argument("--port", type=int, default=8000, help="Port to listen on (default 8000)")
        p.add_argument("--python", default=None,
                       help="Python that runs the server (default: .mcp/venv if present, else this Python)")
        p.add_argument("--cli-path", dest="cli_path", default=None,
                       help="ros2_cli.py the server runs (default: this checkout's). Point it at the checkout your "
                            "agent uses, so both share one motion lock, profile and safety state")
        if name == "serve":
            p.add_argument("--stdio", action="store_true",
                           help="Speak MCP on stdin/stdout instead of HTTP: for a client that starts the command itself, "
                                "e.g. `ssh robot python3 ros2_cli.py mcp serve --stdio` (no port, no token; ssh is the login)")
    p = mcpsub.add_parser("setup", help="One command: install the mcp package, start the server "
                                        "and print the command for the client")
    p.add_argument("--host", default="0.0.0.0",
                   help="0.0.0.0 (default: every interface), 127.0.0.1 (this machine only, use an SSH tunnel), "
                        "'lan' (this machine's network address) or an IP")
    p.add_argument("--port", type=int, default=8000, help="Port (default 8000)")
    p.add_argument("--method", choices=["system", "user", "venv"], default="system", help="As for 'mcp install'")
    p.add_argument("--boot", action="store_true", help="Also start it at boot (systemd user unit)")
    p.add_argument("--cli-path", dest="cli_path", default=None, help="As for 'mcp start'")
    mcpsub.add_parser("disable", help="Do not start the MCP server at boot")
    mcpsub.add_parser("stop", help="Stop the MCP server")
    p = mcpsub.add_parser("status", help="Show whether the MCP server runs, its URL and the client command")
    p.add_argument("--show-token", dest="show_token", action="store_true", help="Include the token in the output")
    p = mcpsub.add_parser("token", help="Create the access token if missing (the output never shows it unless --show)")
    p.add_argument("--rotate", action="store_true", help="Replace the token (clients must be updated)")
    p.add_argument("--show", action="store_true", help="Include the token in the output")

    # ------------------------------------------------------------------
    # pkg
    # ------------------------------------------------------------------
    pkg = sub.add_parser("pkg", help="ROS 2 package utilities (no graph required)")
    pkgsub = pkg.add_subparsers(dest="subcommand")

    pkgsub.add_parser("list", help="List all installed packages")
    pkgsub.add_parser("ls",   help="Alias for list")

    p = pkgsub.add_parser("prefix", help="Output the prefix path of a package")
    p.add_argument("package", help="Package name (e.g. nav2_bringup)")

    p = pkgsub.add_parser("executables", help="List executables provided by a package")
    p.add_argument("package", help="Package name (e.g. turtlesim)")

    p = pkgsub.add_parser("xml", help="Output the package.xml of a package")
    p.add_argument("package", help="Package name (e.g. std_msgs)")

    p = pkgsub.add_parser("create", help="Create a new ROS 2 package scaffold")
    p.add_argument("package_name", help="Name of the new package")
    p.add_argument("--build-type",
                   choices=["ament_cmake", "ament_python", "cmake"],
                   default=None,
                   help="Build system type (default: ament_cmake)")
    p.add_argument("--dependencies", nargs="*", metavar="DEP",
                   help="Package dependencies to declare (space-separated)")
    p.add_argument("--destination-directory", metavar="DIR",
                   help="Directory to create the package in (default: current directory)")
    p.add_argument("--license", metavar="SPDX",
                   help="SPDX license identifier (e.g. Apache-2.0, MIT)")
    p.add_argument("--maintainer-name", metavar="NAME",
                   help="Maintainer name for package.xml")
    p.add_argument("--maintainer-email", metavar="EMAIL",
                   help="Maintainer email for package.xml")
    p.add_argument("--description", metavar="TEXT",
                   help="One-line package description for package.xml")
    p.add_argument("--node-name", metavar="NODE", dest="node_name", default=None,
                   help="Node name to use in generated source stubs (ament_cmake / ament_python)")
    p.add_argument("--library-name", metavar="LIB", dest="library_name", default=None,
                   help="Library name to use in generated CMakeLists.txt stubs (ament_cmake only)")

    # -------------------------------------------------------------------------
    # logs
    # -------------------------------------------------------------------------
    logs = sub.add_parser(
        "logs",
        help="ROS 2 log file introspection — no graph required",
    )
    logssub = logs.add_subparsers(dest="subcommand")

    # list-runs
    p = logssub.add_parser(
        "list-runs",
        help="List available log runs newest-first",
    )
    p.add_argument(
        "--limit", type=int, default=20, metavar="N",
        help="Max runs to return (default: 20, 0 = no limit)",
    )
    p.add_argument(
        "--log-dir", dest="log_dir", default=None, metavar="DIR",
        help="Override log directory (default: ~/.ros/log or $ROS_LOG_DIR)",
    )

    # query
    p = logssub.add_parser(
        "query",
        help="Filter log entries by severity, node, time, text",
    )
    p.add_argument(
        "--run", default=None, metavar="RUN_ID",
        help="Run ID to query (default: latest)",
    )
    p.add_argument(
        "--severity", default="DEBUG",
        choices=["DEBUG", "INFO", "WARN", "ERROR", "FATAL"],
        help="Minimum severity level (default: DEBUG = all)",
    )
    p.add_argument(
        "--node", default=None, metavar="NAME",
        help="Filter by node name (substring match)",
    )
    p.add_argument(
        "--after", default=None, metavar="TIME",
        help="Lower time bound: -30s | -5m | -1h | epoch-float | ISO datetime",
    )
    p.add_argument(
        "--before", default=None, metavar="TIME",
        help="Upper time bound: same formats as --after",
    )
    p.add_argument(
        "--text", default=None, metavar="SUBSTR",
        help="Plain-text substring to match in message",
    )
    p.add_argument(
        "--regex", default=None, metavar="PATTERN",
        help="Python regex to match in message (case-insensitive)",
    )
    p.add_argument(
        "--max", type=int, default=200, metavar="N",
        help="Max entries to return (default: 200)",
    )
    p.add_argument(
        "--log-dir", dest="log_dir", default=None, metavar="DIR",
        help="Override log directory",
    )

    # tail
    p = logssub.add_parser(
        "tail",
        help="Incremental tail — new entries since last call",
    )
    p.add_argument(
        "--run", default=None, metavar="RUN_ID",
        help="Run ID to tail (default: latest)",
    )
    p.add_argument(
        "--initial-lines", dest="initial_lines", type=int, default=50,
        metavar="N",
        help="Lines from end to return on first call (default: 50)",
    )
    p.add_argument(
        "--reset", action="store_true",
        help="Discard saved offsets and re-seed from the tail of the file",
    )
    p.add_argument(
        "--log-dir", dest="log_dir", default=None, metavar="DIR",
        help="Override log directory",
    )

    # node-summary
    p = logssub.add_parser(
        "node-summary",
        help="Per-node statistics: totals, severity breakdown, top messages",
    )
    p.add_argument(
        "--run", default=None, metavar="RUN_ID",
        help="Run ID to analyse (default: latest)",
    )
    p.add_argument(
        "--top", type=int, default=5, metavar="N",
        help="Number of top recurring message patterns to return per node "
             "(default: 5)",
    )
    p.add_argument(
        "--log-dir", dest="log_dir", default=None, metavar="DIR",
        help="Override log directory",
    )

    # ------------------------------------------------------------------
    # profile
    # ------------------------------------------------------------------
    profile = sub.add_parser("profile", help="Robot profile: scan, show, rescan")
    psub = profile.add_subparsers(dest="subcommand")

    # scan
    p = psub.add_parser("scan",
                        help="Scan workspace and write a robot profile JSON")
    p.add_argument("--workspace", default=None, metavar="PATH",
                   help="Path to ROS 2 workspace (auto-detected if omitted)")
    p.add_argument("--name", default=None, metavar="NAME",
                   help="Robot name (default: first --packages pattern, or workspace folder name)")
    p.add_argument("--packages", default=None, metavar="PATTERNS",
                   help="Comma-separated fuzzy patterns to scope the scan to one robot's "
                        "packages (e.g. 'lekiwi' or 'lekiwi,soarm'). Packages whose name "
                        "or path contains any pattern are included; all others are skipped. "
                        "Omit to scan the entire workspace.")
    p.add_argument("--allow-live", dest="allow_live", action="store_true",
                   help="Fall back to the live ROS 2 graph when static analysis "
                        "has gaps (requires a running ROS 2 system)")
    p.add_argument("--robot-type", dest="robot_type", default=None, metavar="TYPE",
                   help="Override auto-detected robot type. "
                        "Valid values: humanoid, legged, aerial, underwater, "
                        "surface_vessel, mobile_manipulator, arm, mobile_base, unknown")
    p.add_argument("--namespace", default=None, metavar="NAMESPACE",
                   help="Persist the robot namespace on the profile (e.g. /robot1)")
    p.add_argument("--transport", default=None, metavar="TRANSPORT",
                   help="Persist the active transport profile (e.g. dds, zenoh, rosbridge)")

    pc = psub.add_parser("context",
                         help="The whole robot stack in one compact answer; creates or updates the profile if needed")
    pc.add_argument("--wait", action="store_true", default=False,
                    help="Wait for a scan that is needed (minutes on a big workspace) instead of answering at once "
                         "from the existing profile while it runs in the background")
    p = psub.add_parser("set-obstacle", help="Store what the obstacle stop needs and the scan cannot know")
    p.add_argument("--radius", type=float, default=None, help="Metres from the base centre to the robot's furthest part")
    p.add_argument("--max-height", dest="max_height", type=float, default=None,
                   help="3D points above this height (m) are overhead, not obstacles (default 0.5)")
    p.add_argument("--ignore-source", dest="ignore_source", action="append", default=None, metavar="TOPIC",
                   help="Range topic the obstacle stop must not use (repeatable)")
    p.add_argument("--add-source", dest="add_source", action="append", default=None, metavar="TYPE:TOPIC",
                   help="Range topic the scan missed: scan:TOPIC, pointcloud:TOPIC or depth:TOPIC (repeatable)")
    p.add_argument("--no-sensors", dest="no_sensors", action="store_true",
                   help="Declare that the robot has no range sensor, so it moves without an obstacle stop")
    p.add_argument("--clear", action="store_true", help="Drop the stored obstacle settings first")
    p.add_argument("--name", default=None, help="Robot profile name")
    # show
    p = psub.add_parser("show",
                        help="Show the current robot profile (or a specific section)")
    p.add_argument("--name", default="robot", metavar="NAME",
                   help="Robot name (default: auto-detected from .profiles/)")
    p.add_argument("--section", default=None, metavar="SECTION",
                   help="Section to return: summary | detail | <launch-filename>")

    # rescan
    p = psub.add_parser("rescan",
                        help="Re-scan and update the robot profile")
    p.add_argument("--workspace", default=None, metavar="PATH",
                   help="Path to ROS 2 workspace (re-uses saved path if omitted)")
    p.add_argument("--name", default="robot", metavar="NAME",
                   help="Robot name (default: auto-detected from .profiles/)")
    p.add_argument("--packages", default=None, metavar="PATTERNS",
                   help="Comma-separated fuzzy patterns to scope the rescan. "
                        "If omitted, the filter stored in the existing profile is reused. "
                        "Pass an empty string ('') to remove the filter and scan the full workspace.")
    p.add_argument("--launch-file", dest="launch_file", default=None, metavar="FILENAME",
                   help="Partial rescan: refresh launch args for this launch file only "
                        "(use the filename as shown in 'profile show', e.g. bringup.launch.py)")
    p.add_argument("--allow-live", dest="allow_live", action="store_true",
                   help="Allow live graph fallback during rescan")
    p.add_argument("--robot-type", dest="robot_type", default=None, metavar="TYPE",
                   help="Override auto-detected robot type on a full rescan "
                        "(ignored for --launch-file partial rescans). "
                        "Valid values: humanoid, legged, aerial, underwater, "
                        "surface_vessel, mobile_manipulator, arm, mobile_base, unknown")
    p.add_argument("--namespace", default=None, metavar="NAMESPACE",
                   help="Persist or override the robot namespace on rescan")
    p.add_argument("--transport", default=None, metavar="TRANSPORT",
                   help="Persist or override the active transport profile on rescan")

    # list
    psub.add_parser("list", help="List all robot profiles in .profiles/")
    psub.add_parser("ls",   help="Alias for list")

    # annotate
    p = psub.add_parser("annotate",
                        help="Append a free-text note to the robot profile")
    p.add_argument("text", help="Annotation text (natural language; stored verbatim)")
    p.add_argument("--name", default="robot", metavar="NAME",
                   help="Robot name (default: auto-detected from .profiles/)")

    # set-camera-rotation
    p = psub.add_parser("set-camera-rotation",
        help="Store a structured image-rotation correction for a camera "
             "(used by 'topics capture-image'; overrides the URDF-derived "
             "heuristic, which is often wrong or absent for cameras whose "
             "mount joint only encodes the REP-103 optical-frame rotation)")
    p.add_argument("match",
                   help="Case-insensitive substring matched against the capture "
                        "topic, e.g. 'oak' matches '/oak/rgb/image_raw'")
    p.add_argument("degrees", type=int, choices=[0, 90, 180, -90],
                   help="Rotation to apply: 0, 90, 180, or -90")
    p.add_argument("--note", default=None,
                   help="Optional human-readable reason, stored alongside the override")
    p.add_argument("--name", default="robot", metavar="NAME",
                   help="Robot name (default: auto-detected from .profiles/)")

    # set-safety-overlay
    p = psub.add_parser(
        "set-safety-overlay",
        help="Store a structured per-robot safety overlay in the profile",
    )
    p.add_argument("--json", dest="json", default=None,
                   help="JSON object containing the overlay to merge into the profile")
    p.add_argument("--file", default=None,
                   help="Path to a JSON file containing the overlay object")
    p.add_argument("--clear", action="store_true",
                   help="Clear the stored overlay before applying new values")
    p.add_argument("--replace", action="store_true",
                   help="Replace the stored overlay instead of merging")
    p.add_argument("--name", default="robot", metavar="NAME",
                   help="Robot name (default: auto-detected from .profiles/)")

    # set-context
    p = psub.add_parser(
        "set-context",
        help="Persist profile namespace and transport metadata",
    )
    p.add_argument("--name", default="robot", metavar="NAME",
                   help="Robot name (default: auto-detected from .profiles/)")
    p.add_argument("--namespace", default=None, metavar="NAMESPACE",
                   help="Robot namespace to persist on the profile")
    p.add_argument("--transport", default=None, metavar="TRANSPORT",
                   help="Transport label to persist on the profile")

    # ------------------------------------------------------------------
    # safety
    # ------------------------------------------------------------------
    safety = sub.add_parser("safety", help="Safety policy controls and validators")
    safesub = safety.add_subparsers(dest="subcommand")

    safesub.add_parser("show", help="Show the active safety configuration")
    safesub.add_parser("enable", help="Enable all safety checks")
    safesub.add_parser("disable", help="Disable all safety checks")

    p = safesub.add_parser("set-velocity", help="Set velocity safety limits")
    p.add_argument("--linear", type=float, default=None,
                   help="Linear velocity norm limit in m/s")
    p.add_argument("--angular", type=float, default=None,
                   help="Angular velocity norm limit in rad/s")
    p.add_argument("--axis", default=None,
                   choices=[
                       "linear_x_max", "linear_y_max", "linear_z_max",
                       "angular_x_max", "angular_y_max", "angular_z_max",
                   ],
                   help="Optional per-axis limit key")
    p.add_argument("--value", type=float, default=None,
                   help="Per-axis limit value for --axis")
    p.add_argument("--topic", default=None,
                   help="Scope safety checks to this command topic (repeat with multiple calls)")

    p = safesub.add_parser("set-geofence", help="Set geofence limits and enable geofence")
    p.add_argument("--mode", choices=["circle", "rectangle"], required=True,
                   help="Geofence shape")
    p.add_argument("--frame", default="map",
                   help="Reference frame for geofence coordinates (default: map)")
    p.add_argument("--cx", type=float, default=0.0,
                   help="Circle center x")
    p.add_argument("--cy", type=float, default=0.0,
                   help="Circle center y")
    p.add_argument("--radius", type=float, default=10.0,
                   help="Circle radius in meters")
    p.add_argument("--xmin", type=float, default=-5.0,
                   help="Rectangle min x")
    p.add_argument("--xmax", type=float, default=5.0,
                   help="Rectangle max x")
    p.add_argument("--ymin", type=float, default=-5.0,
                   help="Rectangle min y")
    p.add_argument("--ymax", type=float, default=5.0,
                   help="Rectangle max y")

    p = safesub.add_parser("block", help="Add a command rule to blocklist")
    p.add_argument("command_name", help="Top-level command name, e.g. topics")
    p.add_argument("command_subname", nargs="?",
                   help="Optional subcommand name, e.g. publish")

    p = safesub.add_parser("unblock", help="Remove a command rule from blocklist")
    p.add_argument("command_name", help="Top-level command name, e.g. topics")
    p.add_argument("command_subname", nargs="?",
                   help="Optional subcommand name, e.g. publish")

    p = safesub.add_parser("validate", help="Dry-run safety validation of a publish payload")
    p.add_argument("--topic", required=True,
                   help="Publish topic to validate")
    p.add_argument("--msg", required=True,
                   help="JSON payload to validate")
    p.add_argument("--msg-type", dest="msg_type", default="geometry_msgs/msg/Twist",
                   help="Message type for payload validation")

    p = safesub.add_parser("reset", help="Reset safety configuration to defaults")
    p.add_argument("--yes", action="store_true",
                   help="Required confirmation flag")

    geofence = safesub.add_parser("geofence", help="Enable or disable geofence checks")
    geofencesub = geofence.add_subparsers(dest="geofence_subcommand")
    geofencesub.add_parser("enable", help="Enable geofence checks")
    geofencesub.add_parser("disable", help="Disable geofence checks")

    heartbeat = safesub.add_parser("heartbeat", help="Manage safety heartbeat watchdog")
    hsub = heartbeat.add_subparsers(dest="heartbeat_subcommand")
    p = hsub.add_parser("start", help="Start the heartbeat watchdog")
    p.add_argument("--timeout", type=int, default=None,
                   help="Staleness timeout in seconds")
    p.add_argument("--poll", type=int, default=None,
                   help="Polling interval in seconds")
    p.add_argument("--on-timeout", dest="on_timeout", choices=["stop", "estop"], default=None,
                   help="What the watchdog does when the heartbeat goes stale: zero velocity (default) or engage the e-stop")
    hsub.add_parser("stop", help="Stop the heartbeat watchdog")
    hsub.add_parser("ping", help="Touch the heartbeat sentinel")
    hsub.add_parser("status", help="Show heartbeat watchdog status")

    # -------------------------------------------------------------------------
    # nav2 — Nav2 navigation stack commands
    # -------------------------------------------------------------------------
    nav2 = sub.add_parser("nav2", help="Nav2 navigation stack commands")
    nav2sub = nav2.add_subparsers(dest="subcommand")

    _NAV2_ACTION_DEFAULT = "/navigate_to_pose"
    _NAV2_TIMEOUT_DEFAULT = 120.0

    # go
    p = nav2sub.add_parser("go",
                           help="Send a NavigateToPose goal and wait for completion")
    p.add_argument("x", type=float, help="Goal X position in the navigation frame (metres)")
    p.add_argument("y", type=float, help="Goal Y position in the navigation frame (metres)")
    p.add_argument("--yaw", type=float, default=None, metavar="DEG",
                   help="Desired heading at the goal in degrees (omit for no rotation constraint)")
    p.add_argument("--frame", default="map",
                   help="Coordinate frame for the goal pose (default: map)")
    p.add_argument("--timeout", type=float, default=_NAV2_TIMEOUT_DEFAULT,
                   help=f"Seconds to wait for navigation to complete (default: {_NAV2_TIMEOUT_DEFAULT})")
    p.add_argument("--feedback", action="store_true",
                   help="Collect and return Nav2 feedback messages in the output")
    p.add_argument("--tolerance", type=float, default=None, metavar="M",
                   help="The goal must end within this many metres of the requested position (default: the profile's Nav2 xy_goal_tolerance, else 0.15); the result's `odometry` check reports it")
    p.add_argument("--bt", default=None, metavar="FILE",
                   help="Run this behavior tree (BehaviorTree.CPP v4 XML) instead of bt_navigator's default for this goal; checked first (`nav2 bt validate`), "
                        "refused if it uses unknown nodes or unbounded loops/retries. Example: references/bt/retry_go.xml")
    p.add_argument("--action", default=_NAV2_ACTION_DEFAULT,
                   help="NavigateToPose action server (default: /navigate_to_pose)")

    # cancel
    p = nav2sub.add_parser("cancel",
                           help="Cancel active goals on all Nav2 action servers (navigate, waypoints, spin, backup, ...) and send a zero-velocity burst")
    p.add_argument("--action", default=_NAV2_ACTION_DEFAULT,
                   help="Cancel only this action server (default: all Nav2 action servers)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Seconds to wait for the cancel service (default: 10)")

    # status
    p = nav2sub.add_parser("status",
                           help="Report current navigation status: active goal feedback + collision monitor")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Seconds to wait for feedback/status topics (default: 5)")

    # go-waypoints
    p = nav2sub.add_parser("go-waypoints",
                           help="Drive through waypoints (or patrol them) as one behavior tree goal")
    p.add_argument("waypoints", nargs="+", metavar="x,y",
                   help="One or more waypoints in 'x,y' format (e.g. 1.0,2.0 3.5,-1.0) or saved place names")
    p.add_argument("--loop", action="store_true", default=False, help="Patrol: round after round until `stop`")
    p.add_argument("--loops", type=int, default=None, help="Patrol this many rounds")
    p.add_argument("--duration", type=float, default=None, help="Patrol for this many seconds, then cancel")
    p.add_argument("--yaw", type=float, default=None, metavar="DEG",
                   help="Desired heading at each waypoint in degrees (omit for no constraint)")
    p.add_argument("--frame", default="map",
                   help="Coordinate frame for all waypoints (default: map)")
    p.add_argument("--timeout", type=float, default=120.0,
                   help="Seconds allowed per waypoint (default: 120)")
    p.add_argument("--stop-on-failure", dest="stop_on_failure",
                   action="store_true", default=True,
                   help="Stop waypoint sequence on first failure (default: True)")
    p.add_argument("--no-stop-on-failure", dest="stop_on_failure",
                   action="store_false",
                   help="Continue waypoint sequence even after a failed waypoint")
    p.add_argument("--action", default="/navigate_to_pose",
                   help="Action server name (default: /navigate_to_pose)")

    # rotate
    p = nav2sub.add_parser("rotate",
                           help="Rotate in place via Nav2 Spin action (obstacle-aware)")
    p.add_argument("degrees", type=float,
                   help="Angle to rotate in degrees (positive = counter-clockwise)")
    p.add_argument("--timeout", type=float, default=30.0,
                   help="Seconds to wait for the spin to complete (default: 30)")
    p.add_argument("--tolerance", type=float, default=None, metavar="DEG",
                   help="The turn must end within this many degrees of the requested angle by odometry (default: the profile's Nav2 yaw_goal_tolerance, else 5); the result's `odometry` check reports it")

    # move-timed
    p = nav2sub.add_parser("move-timed",
                           help="Publish velocity commands for a fixed duration then stop")
    p.add_argument("--duration", type=float, required=True, metavar="SEC",
                   help="How long to move in seconds")
    p.add_argument("--speed", type=float, required=True, metavar="SPEED",
                   help="Speed magnitude: m/s for fwd/back, rad/s for left/right")
    p.add_argument("--direction", default="fwd",
                   choices=["fwd", "back", "left", "right"],
                   help="Movement direction (default: fwd)")
    p.add_argument("--topic", default=None,
                   help="cmd_vel topic override (default: auto-discover)")
    _add_obstacle_flags(p)

    # costmap-clear
    p = nav2sub.add_parser("costmap-clear",
                           help="Clear Nav2 costmap layers to recover from false obstacle detections")
    p.add_argument("--layer", default="both",
                   choices=["local", "global", "both"],
                   help="Which costmap layer to clear (default: both)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Service call timeout in seconds (default: 10)")

    # ------------------------------------------------------------------
    # system — system-level health and lifecycle
    # ------------------------------------------------------------------
    system = sub.add_parser("system", help="System health and power lifecycle commands")
    syssub = system.add_subparsers(dest="subcommand")

    # system battery
    p = syssub.add_parser(
        "battery",
        help="Single-shot battery health snapshot with configurable critical/warning thresholds",
    )
    p.add_argument(
        "--topic",
        default=None,
        metavar="TOPIC",
        help="Read from a specific topic (default: auto-discover all BatteryState topics)",
    )
    p.add_argument(
        "--threshold",
        type=float,
        default=20.0,
        metavar="PCT",
        help="Critical threshold in percent (default: 20). Below this → health=critical.",
    )
    p.add_argument(
        "--warn",
        type=float,
        default=30.0,
        metavar="PCT",
        help="Warning threshold in percent (default: 30). Below this (but above --threshold) → health=warning.",
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        metavar="SEC",
        help="Seconds to wait for a BatteryState message (default: 5)",
    )

    # system shutdown
    p = syssub.add_parser(
        "shutdown",
        help="Gracefully shut down the robot host (requires --confirm)",
    )
    p.add_argument(
        "--confirm",
        action="store_true",
        help="Safety interlock — must be set to actually shut down",
    )

    # system reboot
    p = syssub.add_parser(
        "reboot",
        help="Reboot the robot host (requires --confirm)",
    )
    p.add_argument(
        "--confirm",
        action="store_true",
        help="Safety interlock — must be set to actually reboot",
    )

    # ------------------------------------------------------------------
    # nav2 map sub-group
    # ------------------------------------------------------------------
    nav2map = nav2sub.add_parser("map", help="Map lifecycle: list / save / load / delete")
    nav2mapsub = nav2map.add_subparsers(dest="map_subcommand")

    # nav2 map list
    p = nav2mapsub.add_parser("list", help="List available maps (from profile + filesystem)")
    p.add_argument("--maps-dir", default=None, metavar="DIR",
                   help="Directory to scan for map YAML files (default: the robot's maps directory)")

    # nav2 map save
    p = nav2mapsub.add_parser("save", help="Save the current slam_toolbox map")
    p.add_argument("--name", default="map", metavar="NAME",
                   help="Map name (default: map), saved in the robot's maps directory; a name with / is a path")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Service call timeout in seconds (default: 10)")

    # nav2 map show
    p = nav2mapsub.add_parser("show", help="Render a saved map as a PNG to look at (default: the newest)")
    p.add_argument("name", nargs="?", default=None, help="Map name or path (default: the newest saved map)")
    p.add_argument("--maps-dir", default=None, metavar="DIR", help="Directory where maps are stored (default: the robot's maps directory)")
    p.add_argument("--scale", type=int, default=None, help="Pixels per map cell (default: about 900 px wide)")

    # nav2 map load
    p = nav2mapsub.add_parser("load", help="Load a map via map_server/load_map")
    p.add_argument("name", metavar="NAME",
                   help="Map name or path (appends .yaml if no extension)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Service call timeout in seconds (default: 10)")

    # nav2 map delete
    p = nav2mapsub.add_parser("delete", help="Delete a map's files from disk (requires --confirm)")
    p.add_argument("name", metavar="NAME",
                   help="Map name (stem or full path to .yaml file)")
    p.add_argument("--maps-dir", default=None, metavar="DIR",
                   help="Directory where maps are stored (default: the robot's maps directory)")
    p.add_argument("--confirm", action="store_true",
                   help="Safety interlock — must be set to actually delete")

    # ------------------------------------------------------------------
    # nav2 mode sub-group
    # ------------------------------------------------------------------
    nav2mode = nav2sub.add_parser("mode", help="Navigation mode: get / set")
    nav2modesub = nav2mode.add_subparsers(dest="mode_subcommand")

    # nav2 mode get
    p = nav2modesub.add_parser("get", help="Infer current nav mode from slam_toolbox/amcl lifecycle states")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout for lifecycle queries (default: 5)")

    # nav2 mode set
    p = nav2modesub.add_parser("set", help="Switch navigation mode (mapfree | mapping | navigation)")
    p.add_argument("mode", choices=["mapfree", "mapping", "navigation"],
                   help="Target navigation mode")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Timeout for lifecycle transitions (default: 10)")

    # nav2 mission
    nav2mission = nav2sub.add_parser("mission", help="Mission control: run / pause / resume / cancel / status")
    nav2missionsub = nav2mission.add_subparsers(dest="mission_subcommand")

    p = nav2missionsub.add_parser("run", help="Run a detached file-backed mission")
    p.add_argument("--name", default="mission", help="Mission display name")
    p.add_argument("--mission-id", default=None, help="Explicit mission id (default: generated)")
    p.add_argument("--steps", default=None, help="Mission steps as a JSON string")
    p.add_argument("--file", dest="file", default=None, help="Path to a JSON file containing mission steps")

    for _name in ("pause", "resume", "cancel", "status"):
        p = nav2missionsub.add_parser(_name, help=f"{_name.title()} a mission")
        p.add_argument("mission_id", help="Mission id")

    # nav2 bt
    p = nav2sub.add_parser("bt", help="Build, run or check a behavior tree")
    btsub = p.add_subparsers(dest="bt_subcommand")
    p = btsub.add_parser("validate", help="Static check: XML structure, nodes bt_navigator loads, bounded retries/loops/waits and motion distances")
    p.add_argument("file", help="Behavior tree XML file")
    for bt_name, bt_help in (("build", "Write a tree from steps and check it (no motion)"),
                             ("run", "Build a tree from steps and drive it as one Nav2 goal")):
        p = btsub.add_parser(bt_name, help=bt_help)
        p.add_argument("steps", nargs="+", metavar="STEP",
                       help="x,y[,yaw] or a place name (go:-1,2 if x is negative), spin:DEG, backup:M, wait:S, clear")
        p.add_argument("--repeat", type=int, default=1, help="Rounds (default 1)")
        p.add_argument("--forever", action="store_true", help="Repeat until `stop`")
        p.add_argument("--duration", type=float, default=None, help="Repeat for this many seconds, then cancel")
        p.add_argument("--retries", type=int, default=2, choices=range(0, 11), metavar="N", help="Retries for each goal")
        p.add_argument("--keep-going", action="store_true", help="Continue after a step that fails")
        p.add_argument("--frame", default="map", help="Frame of the goals (default: map)")
        p.add_argument("--timeout", type=float, default=120.0, help="Seconds allowed per step (default: 120)")
        p.add_argument("--name", default="run", help="File name under .artifacts/bt/")

    # nav2 place
    nav2place = nav2sub.add_parser("place", help="Place memory: save / list / go / delete")
    nav2placesub = nav2place.add_subparsers(dest="place_subcommand")

    p = nav2placesub.add_parser("save", help="Save the current pose as a named place")
    p.add_argument("name", help="Place name")
    p.add_argument("--topic", default=None, help="Pose topic to sample (default: /amcl_pose; without AMCL the SLAM map pose from TF, then /odometry/filtered)")
    p.add_argument("--frame", default="map", help="Reference frame for the place (default: map)")
    p.add_argument("--x", type=float, default=None, help="Explicit x position")
    p.add_argument("--y", type=float, default=None, help="Explicit y position")
    p.add_argument("--yaw", type=float, default=None, help="Explicit yaw in degrees")
    p.add_argument("--timeout", type=float, default=2.0, help="Pose capture timeout in seconds")
    p.add_argument("--snapshot", action="store_true", default=False, help="Also store a camera frame with the place (`nav2 place list` shows its path)")

    nav2placesub.add_parser("list", help="List stored places")

    p = nav2placesub.add_parser("go", help="Navigate to a stored place")
    p.add_argument("name", help="Place name")
    p.add_argument("--action", default="/navigate_to_pose", help="NavigateToPose action name")
    p.add_argument("--timeout", type=float, default=120.0, help="Action timeout in seconds")
    p.add_argument("--feedback", action="store_true", default=False, help="Return feedback messages")
    p.add_argument("--tolerance", type=float, default=None, metavar="M",
                   help="The place must be reached within this many metres by odometry (default: the profile's Nav2 xy_goal_tolerance, else 0.15; map-frame places)")

    p = nav2placesub.add_parser("delete", help="Delete a stored place")
    p.add_argument("name", help="Place name")

    # relocalize
    p = nav2sub.add_parser("relocalize", help="Find the robot on a saved map from the LiDAR scan; nothing moves")
    p.add_argument("--map", default=None, help="Map name or path (default: the newest saved map)")
    p.add_argument("--apply", action="store_true", default=False, help="Send a unique match to AMCL as the initial pose")
    p.add_argument("--timeout", type=float, default=8.0, help="Seconds to wait for a scan")

    # ------------------------------------------------------------------
    # initial-pose (nav2 continuation)
    # ------------------------------------------------------------------
    # initial-pose
    p = nav2sub.add_parser("initial-pose",
                           help="Publish an initial pose estimate to /initialpose for AMCL localisation")
    p.add_argument("x", type=float, help="X position of the initial pose estimate (metres)")
    p.add_argument("y", type=float, help="Y position of the initial pose estimate (metres)")
    p.add_argument("--yaw", type=float, default=0.0, metavar="DEG",
                   help="Heading of the initial pose estimate in degrees (default: 0)")
    p.add_argument("--frame", default="map",
                   help="Coordinate frame for the initial pose (default: map)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout in seconds (currently unused; reserved for future use)")

    # nav2 localize
    p = nav2sub.add_parser("localize",
                           help="Trigger AMCL global re-localisation (spreads particles across full map)")
    p.add_argument("--service", default=None, metavar="SERVICE",
                   help="Override service name (default: /reinitialize_global_localization)")
    p.add_argument("--timeout", type=float, default=10.0,
                   help="Service call timeout in seconds (default: 10)")

    # nav2 diagnose
    p = nav2sub.add_parser("diagnose",
                           help="Aggregate Nav2 health: action server, localization, costmaps, goal queue")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Timeout for graph queries (default: 5)")

    return parser


# ---------------------------------------------------------------------------
# Dispatch table
# ---------------------------------------------------------------------------

# Values are either a local callable (cmd_version / cmd_context / cmd_nav2_map
# / cmd_nav2_mode, all defined above) or a ("module_name", "function_name")
# string pair resolved lazily by main() via importlib — see the comment above
# the (now-removed) domain-module import block for why this matters.
DISPATCH = {
    ("version", None): cmd_version,
    ("context", None): cmd_context,
    ("stop", None): ("ros2skill.ros.topic", "cmd_stop"),
    ("snapshot", None): ("ros2skill.core.snapshot", "cmd_snapshot"),
    ("notes", "remember"): ("ros2skill.core.memory", "cmd_notes"),
    ("notes", "recall"): ("ros2skill.core.memory", "cmd_notes"),
    ("notes", "forget"): ("ros2skill.core.memory", "cmd_notes"),
    ("notes", "prune"): ("ros2skill.core.memory", "cmd_notes"),
    ("record", None):            ("ros2skill.motion.record", "cmd_record"),
    ("explore", None):           ("ros2skill.nav.explore", "cmd_explore"),
    ("stop-check", None):        ("ros2skill.motion.stop_check", "cmd_stop_check"),
    ("braking", "measure"): ("ros2skill.motion.core", "cmd_braking"),
    ("braking", "show"): ("ros2skill.motion.core", "cmd_braking"),
    ("braking", "clear"): ("ros2skill.motion.core", "cmd_braking"),
    ("look", None): ("ros2skill.core.snapshot", "cmd_look"),
    ("follow", None): ("ros2skill.vision.follow", "cmd_follow"),
    ("track", None): ("ros2skill.vision.follow", "cmd_track"),
    ("plan", None): ("ros2skill.motion.plan", "cmd_plan"),
    ("estop", None): ("ros2skill.ros.topic", "cmd_estop"),
    # topics — canonical
    ("topics", "list"): ("ros2skill.ros.topic", "cmd_topics_list"),
    ("topics", "type"): ("ros2skill.ros.topic", "cmd_topics_type"),
    ("topics", "details"): ("ros2skill.ros.topic", "cmd_topics_details"),
    ("topics", "message"): ("ros2skill.ros.topic", "cmd_topics_message"),
    ("topics", "message-structure"): ("ros2skill.ros.topic", "cmd_topics_message"),
    ("topics", "message-struct"): ("ros2skill.ros.topic", "cmd_topics_message"),
    ("topics", "subscribe"): ("ros2skill.ros.topic", "cmd_topics_subscribe"),
    ("topics", "echo-once"): ("ros2skill.ros.topic", "cmd_topics_echo_once"),
    ("topics", "depth-point"): ("ros2skill.ros.topic", "cmd_topics_depth_point"),
    ("topics", "publish"): ("ros2skill.ros.topic", "cmd_topics_publish"),
    ("topics", "publish-sequence"): ("ros2skill.ros.topic", "cmd_topics_publish_sequence"),
    ("topics", "publish-stream"): ("ros2skill.ros.topic", "cmd_topics_publish_stream"),
    ("topics", "publish-until"): ("ros2skill.ros.topic", "cmd_topics_publish_until"),
    ("topics", "hz"): ("ros2skill.ros.topic", "cmd_topics_hz"),
    ("topics", "find"): ("ros2skill.ros.topic", "cmd_topics_find"),
    ("topics", "capture-image"): ("ros2skill.ros.topic", "cmd_topics_capture_image"),
    ("topics", "diag-list"): ("ros2skill.ros.topic", "cmd_topics_diag_list"),
    ("topics", "diag"): ("ros2skill.ros.topic", "cmd_topics_diag"),
    ("topics", "battery-list"): ("ros2skill.ros.topic", "cmd_topics_battery_list"),
    ("topics", "battery"): ("ros2skill.ros.topic", "cmd_topics_battery"),
    # topics — aliases
    ("topics", "echo"): ("ros2skill.ros.topic", "cmd_topics_subscribe"),
    ("topics", "pub"): ("ros2skill.ros.topic", "cmd_topics_publish"),
    ("topics", "ls"): ("ros2skill.ros.topic", "cmd_topics_list"),
    ("topics", "info"): ("ros2skill.ros.topic", "cmd_topics_details"),
    # topics — Phase 2
    ("topics", "bw"): ("ros2skill.ros.topic", "cmd_topics_bw"),
    ("topics", "delay"): ("ros2skill.ros.topic", "cmd_topics_delay"),
    ("topics", "qos-check"): ("ros2skill.ros.topic", "cmd_topics_qos_check"),
    ("topics", "classify"): ("ros2skill.ros.topic", "cmd_topics_classify"),
    # services — canonical
    ("services", "list"): ("ros2skill.ros.service", "cmd_services_list"),
    ("services", "type"): ("ros2skill.ros.service", "cmd_services_type"),
    ("services", "details"): ("ros2skill.ros.service", "cmd_services_details"),
    ("services", "call"): ("ros2skill.ros.service", "cmd_services_call"),
    ("services", "find"): ("ros2skill.ros.service", "cmd_services_find"),
    # services — aliases
    ("services", "ls"): ("ros2skill.ros.service", "cmd_services_list"),
    ("services", "info"): ("ros2skill.ros.service", "cmd_services_info"),
    ("services", "echo"): ("ros2skill.ros.service", "cmd_services_echo"),
    ("services", "state"): ("ros2skill.core.state", "cmd_services_state"),
    # nodes — canonical
    ("nodes", "list"): ("ros2skill.ros.node", "cmd_nodes_list"),
    ("nodes", "details"): ("ros2skill.ros.node", "cmd_nodes_details"),
    ("nodes", "kill"): ("ros2skill.ros.node", "cmd_nodes_kill"),
    # nodes — aliases
    ("nodes", "info"): ("ros2skill.ros.node", "cmd_nodes_details"),
    ("nodes", "ls"): ("ros2skill.ros.node", "cmd_nodes_list"),
    # lifecycle — canonical
    ("lifecycle", "nodes"): ("ros2skill.ros.lifecycle", "cmd_lifecycle_nodes"),
    ("lifecycle", "list"): ("ros2skill.ros.lifecycle", "cmd_lifecycle_list"),
    ("lifecycle", "get"): ("ros2skill.ros.lifecycle", "cmd_lifecycle_get"),
    ("lifecycle", "set"): ("ros2skill.ros.lifecycle", "cmd_lifecycle_set"),
    # lifecycle — alias
    ("lifecycle", "ls"): ("ros2skill.ros.lifecycle", "cmd_lifecycle_list"),
    # control — canonical
    ("control", "list-controller-types"):        ("ros2skill.ros.control", "cmd_control_list_controller_types"),
    ("control", "list-controllers"):             ("ros2skill.ros.control", "cmd_control_list_controllers"),
    ("control", "list-hardware-components"):     ("ros2skill.ros.control", "cmd_control_list_hardware_components"),
    ("control", "list-hardware-interfaces"):     ("ros2skill.ros.control", "cmd_control_list_hardware_interfaces"),
    ("control", "load-controller"):              ("ros2skill.ros.control", "cmd_control_load_controller"),
    ("control", "unload-controller"):            ("ros2skill.ros.control", "cmd_control_unload_controller"),
    ("control", "configure-controller"):         ("ros2skill.ros.control", "cmd_control_configure_controller"),
    ("control", "reload-controller-libraries"):  ("ros2skill.ros.control", "cmd_control_reload_controller_libraries"),
    ("control", "set-controller-state"):         ("ros2skill.ros.control", "cmd_control_set_controller_state"),
    ("control", "set-hardware-component-state"): ("ros2skill.ros.control", "cmd_control_set_hardware_component_state"),
    ("control", "switch-controllers"):           ("ros2skill.ros.control", "cmd_control_switch_controllers"),
    ("control", "view-controller-chains"):       ("ros2skill.ros.control", "cmd_control_view_controller_chains"),
    # control — aliases
    ("control", "load"):  ("ros2skill.ros.control", "cmd_control_load_controller"),
    ("control", "unload"): ("ros2skill.ros.control", "cmd_control_unload_controller"),

    ("preflight", "motion"): ("ros2skill.core.preflight", "cmd_preflight_motion"),
    ("preflight", "joint-command"): ("ros2skill.core.preflight", "cmd_preflight_joint_command"),
    # params — canonical
    ("params", "list"): ("ros2skill.ros.param", "cmd_params_list"),
    ("params", "get"): ("ros2skill.ros.param", "cmd_params_get"),
    ("params", "set"): ("ros2skill.ros.param", "cmd_params_set"),
    ("params", "describe"): ("ros2skill.ros.param", "cmd_params_describe"),
    ("params", "dump"): ("ros2skill.ros.param", "cmd_params_dump"),
    ("params", "load"): ("ros2skill.ros.param", "cmd_params_load"),
    ("params", "delete"): ("ros2skill.ros.param", "cmd_params_delete"),
    ("params", "preset-save"):   ("ros2skill.ros.param", "cmd_params_preset_save"),
    ("params", "preset-load"):   ("ros2skill.ros.param", "cmd_params_preset_load"),
    ("params", "preset-list"):   ("ros2skill.ros.param", "cmd_params_preset_list"),
    ("params", "preset-delete"): ("ros2skill.ros.param", "cmd_params_preset_delete"),
    ("params", "find"): ("ros2skill.ros.param", "cmd_params_find"),
    ("params", "exists"): ("ros2skill.ros.param", "cmd_params_exists"),
    ("params", "get-all-nodes"): ("ros2skill.ros.param", "cmd_params_get_all_nodes"),
    # params — alias
    ("params", "ls"): ("ros2skill.ros.param", "cmd_params_list"),
    # actions — canonical
    ("actions", "list"): ("ros2skill.ros.action", "cmd_actions_list"),
    ("actions", "details"): ("ros2skill.ros.action", "cmd_actions_details"),
    ("actions", "send"): ("ros2skill.ros.action", "cmd_actions_send"),
    ("actions", "type"): ("ros2skill.ros.action", "cmd_actions_type"),
    ("actions", "cancel"): ("ros2skill.ros.action", "cmd_actions_cancel"),
    ("actions", "echo"): ("ros2skill.ros.action", "cmd_actions_echo"),
    ("actions", "find"): ("ros2skill.ros.action", "cmd_actions_find"),
    ("actions", "status"): ("ros2skill.ros.action", "cmd_actions_status"),
    # actions — aliases
    ("actions", "info"): ("ros2skill.ros.action", "cmd_actions_details"),
    ("actions", "ls"): ("ros2skill.ros.action", "cmd_actions_list"),
    # doctor — canonical
    ("doctor", None):            ("ros2skill.core.doctor", "cmd_doctor_check"),
    ("doctor", "hello"):         ("ros2skill.core.doctor", "cmd_doctor_hello"),
    ("doctor", "diagnostics"):   ("ros2skill.core.doctor", "cmd_doctor_diagnostics"),
    ("doctor", "stack"):         ("ros2skill.core.stack", "cmd_doctor_stack"),
    # wtf — alias for doctor
    ("wtf",    None):            ("ros2skill.core.doctor", "cmd_doctor_check"),
    ("wtf",    "hello"):         ("ros2skill.core.doctor", "cmd_doctor_hello"),
    ("wtf",    "diagnostics"):   ("ros2skill.core.doctor", "cmd_doctor_diagnostics"),
    ("wtf",    "stack"):         ("ros2skill.core.stack", "cmd_doctor_stack"),
    # multicast
    ("multicast", "send"):    ("ros2skill.process.multicast", "cmd_multicast_send"),
    ("multicast", "receive"): ("ros2skill.process.multicast", "cmd_multicast_receive"),
    # tf
    ("tf", "list"): ("ros2skill.nav.tf", "cmd_tf_list"),
    ("tf", "ls"): ("ros2skill.nav.tf", "cmd_tf_list"),
    ("tf", "lookup"): ("ros2skill.nav.tf", "cmd_tf_lookup"),
    ("tf", "get"): ("ros2skill.nav.tf", "cmd_tf_lookup"),
    ("tf", "echo"): ("ros2skill.nav.tf", "cmd_tf_echo"),
    ("tf", "monitor"): ("ros2skill.nav.tf", "cmd_tf_monitor"),
    ("tf", "static"): ("ros2skill.nav.tf", "cmd_tf_static"),
    ("tf", "euler-from-quaternion"): ("ros2skill.nav.tf", "cmd_tf_euler_from_quaternion"),
    ("tf", "quaternion-from-euler"): ("ros2skill.nav.tf", "cmd_tf_quaternion_from_euler"),
    ("tf", "euler-from-quaternion-deg"): ("ros2skill.nav.tf", "cmd_tf_euler_from_quaternion_degrees"),
    ("tf", "quaternion-from-euler-deg"): ("ros2skill.nav.tf", "cmd_tf_quaternion_from_euler_degrees"),
    ("tf", "transform-point"): ("ros2skill.nav.tf", "cmd_tf_transform_point"),
    ("tf", "transform-vector"): ("ros2skill.nav.tf", "cmd_tf_transform_vector"),
    ("tf", "tree"): ("ros2skill.nav.tf", "cmd_tf_tree"),
    ("tf", "validate"): ("ros2skill.nav.tf", "cmd_tf_validate"),
    # launch
    ("launch", "new"):   ("ros2skill.process.launch", "cmd_launch_run"),
    ("launch", "test"):  ("ros2skill.process.launch_test", "cmd_launch_test"),
    ("launch", "list"):   ("ros2skill.process.launch", "cmd_launch_list"),
    ("launch", "ls"):    ("ros2skill.process.launch", "cmd_launch_list"),
    ("launch", "kill"):  ("ros2skill.process.launch", "cmd_launch_kill"),
    ("launch", "cleanup"): ("ros2skill.process.launch", "cmd_launch_cleanup"),
    ("launch", "restart"): ("ros2skill.process.launch", "cmd_launch_restart"),
    ("launch", "foxglove"): ("ros2skill.process.launch", "cmd_launch_foxglove"),
    # run
    ("run", "new"):    ("ros2skill.process.run", "cmd_run"),
    ("run", "list"):   ("ros2skill.process.run", "cmd_run_list"),
    ("run", "ls"):    ("ros2skill.process.run", "cmd_run_list"),
    ("run", "kill"):  ("ros2skill.process.run", "cmd_run_kill"),
    ("run", "restart"): ("ros2skill.process.run", "cmd_run_restart"),
    # interface
    ("interface", "list"):     ("ros2skill.ros.interface", "cmd_interface_list"),
    ("interface", "ls"):       ("ros2skill.ros.interface", "cmd_interface_list"),
    ("interface", "show"):     ("ros2skill.ros.interface", "cmd_interface_show"),
    ("interface", "proto"):    ("ros2skill.ros.interface", "cmd_interface_proto"),
    ("interface", "packages"): ("ros2skill.ros.interface", "cmd_interface_packages"),
    ("interface", "package"):  ("ros2skill.ros.interface", "cmd_interface_package"),
    # bag
    ("bag", "info"): ("ros2skill.ros.bag", "cmd_bag_info"),
    # component
    ("component", "types"): ("ros2skill.ros.component", "cmd_component_types"),
    ("component", "list"):  ("ros2skill.ros.component", "cmd_component_list"),
    ("component", "ls"):    ("ros2skill.ros.component", "cmd_component_list"),
    ("component", "load"):   ("ros2skill.ros.component", "cmd_component_load"),
    ("component", "unload"): ("ros2skill.ros.component", "cmd_component_unload"),
    ("component", "kill"):      ("ros2skill.ros.component", "cmd_component_kill"),
    ("component", "standalone"): ("ros2skill.ros.component", "cmd_component_standalone"),
    # pkg
    ("pkg", "list"):        ("ros2skill.ros.pkg", "cmd_pkg_list"),
    ("pkg", "ls"):          ("ros2skill.ros.pkg", "cmd_pkg_list"),
    ("pkg", "prefix"):      ("ros2skill.ros.pkg", "cmd_pkg_prefix"),
    ("pkg", "executables"): ("ros2skill.ros.pkg", "cmd_pkg_executables"),
    ("pkg", "xml"):         ("ros2skill.ros.pkg", "cmd_pkg_xml"),
    ("pkg", "create"):      ("ros2skill.ros.pkg", "cmd_pkg_create"),
    # daemon
    ("daemon", "status"): ("ros2skill.process.daemon", "cmd_daemon_status"),
    ("daemon", "start"):  ("ros2skill.process.daemon", "cmd_daemon_start"),
    ("daemon", "stop"):   ("ros2skill.process.daemon", "cmd_daemon_stop"),

    ("daemon-fast", "start"):  ("ros2skill.process.daemon", "cmd_daemon_fast_start"),
    ("daemon-fast", "stop"):   ("ros2skill.process.daemon", "cmd_daemon_fast_stop"),
    ("daemon-fast", "status"): ("ros2skill.process.daemon", "cmd_daemon_fast_status"),
    # mcp
    ("mcp", "install"): ("ros2skill.process.mcp_cmd", "cmd_mcp_install"),
    ("mcp", "serve"):   ("ros2skill.process.mcp_cmd", "cmd_mcp_serve"),
    ("mcp", "start"):   ("ros2skill.process.mcp_cmd", "cmd_mcp_start"),
    ("mcp", "setup"):   ("ros2skill.process.mcp_cmd", "cmd_mcp_setup"),
    ("mcp", "enable"):  ("ros2skill.process.mcp_cmd", "cmd_mcp_enable"),
    ("mcp", "disable"): ("ros2skill.process.mcp_cmd", "cmd_mcp_disable"),
    ("mcp", "stop"):    ("ros2skill.process.mcp_cmd", "cmd_mcp_stop"),
    ("mcp", "status"):  ("ros2skill.process.mcp_cmd", "cmd_mcp_status"),
    ("mcp", "token"):   ("ros2skill.process.mcp_cmd", "cmd_mcp_token"),
    # logs
    ("logs", "list-runs"):    ("ros2skill.ros.logs", "cmd_logs_list_runs"),
    ("logs", "query"):        ("ros2skill.ros.logs", "cmd_logs_query"),
    ("logs", "tail"):         ("ros2skill.ros.logs", "cmd_logs_tail"),
    ("logs", "node-summary"): ("ros2skill.ros.logs", "cmd_logs_node_summary"),
    # profile
    ("profile", "context"):  ("ros2skill.profile.context", "cmd_profile_context"),
    ("profile", "set-obstacle"): ("ros2skill.profile.context", "cmd_profile_set_obstacle"),
    ("profile", "scan"):     ("ros2skill.profile.profile", "cmd_profile_scan"),
    ("profile", "show"):     ("ros2skill.profile.profile", "cmd_profile_show"),
    ("profile", "rescan"):   ("ros2skill.profile.profile", "cmd_profile_rescan"),
    ("profile", "list"):     ("ros2skill.profile.profile", "cmd_profile_list"),
    ("profile", "ls"):       ("ros2skill.profile.profile", "cmd_profile_list"),
    ("profile", "annotate"): ("ros2skill.profile.profile", "cmd_profile_annotate"),
    ("profile", "set-camera-rotation"): ("ros2skill.profile.profile", "cmd_profile_set_camera_rotation"),
    ("profile", "set-safety-overlay"): ("ros2skill.profile.profile", "cmd_profile_set_safety_overlay"),
    ("profile", "set-context"): ("ros2skill.profile.profile", "cmd_profile_set_context"),
    # safety
    ("safety", "show"):         ("ros2skill.core.safety", "cmd_safety_show"),
    ("safety", "enable"):       ("ros2skill.core.safety", "cmd_safety_enable"),
    ("safety", "disable"):      ("ros2skill.core.safety", "cmd_safety_disable"),
    ("safety", "set-velocity"): ("ros2skill.core.safety", "cmd_safety_set_velocity"),
    ("safety", "set-geofence"): ("ros2skill.core.safety", "cmd_safety_set_geofence"),
    ("safety", "block"):        ("ros2skill.core.safety", "cmd_safety_block"),
    ("safety", "unblock"):      ("ros2skill.core.safety", "cmd_safety_unblock"),
    ("safety", "validate"):     ("ros2skill.core.safety", "cmd_safety_validate"),
    ("safety", "reset"):        ("ros2skill.core.safety", "cmd_safety_reset"),
    ("safety", "geofence"):      cmd_safety_geofence,
    ("safety", "heartbeat"):     cmd_safety_heartbeat,
    # foxglove
    ("foxglove", "start"):  ("ros2skill.process.foxglove", "cmd_foxglove_start"),
    ("foxglove", "stop"):   ("ros2skill.process.foxglove", "cmd_foxglove_stop"),
    ("foxglove", "status"): ("ros2skill.process.foxglove", "cmd_foxglove_status"),
    # system
    ("system", "battery"):  ("ros2skill.core.system", "cmd_system_battery"),
    ("system", "shutdown"): ("ros2skill.core.system", "cmd_system_shutdown"),
    ("system", "reboot"):   ("ros2skill.core.system", "cmd_system_reboot"),
    # nav2
    ("nav2", "go"):            ("ros2skill.nav.nav2", "cmd_nav2_go"),
    ("nav2", "rotate"):        ("ros2skill.nav.nav2", "cmd_nav2_rotate"),
    ("nav2", "cancel"):        ("ros2skill.nav.nav2", "cmd_nav2_cancel"),
    ("nav2", "status"):        ("ros2skill.nav.nav2", "cmd_nav2_status"),
    ("nav2", "bt"):            ("ros2skill.nav.nav2", "cmd_nav2_bt"),
    ("nav2", "go-waypoints"):  ("ros2skill.nav.nav2", "cmd_nav2_go_waypoints"),
    ("nav2", "initial-pose"):  ("ros2skill.nav.nav2", "cmd_nav2_initial_pose"),
    ("nav2", "relocalize"):    ("ros2skill.nav.nav2", "cmd_nav2_relocalize"),
    ("nav2", "map"):           cmd_nav2_map,
    ("nav2", "mode"):          cmd_nav2_mode,
    ("nav2", "mission"):       cmd_nav2_mission,
    ("nav2", "place"):         cmd_nav2_place,
    ("nav2", "localize"):      ("ros2skill.nav.nav2", "cmd_nav2_localize"),
    ("nav2", "diagnose"):      ("ros2skill.nav.nav2", "cmd_nav2_diagnose"),
    ("nav2", "move-timed"):    ("ros2skill.nav.nav2", "cmd_nav2_move_timed"),
    ("nav2", "costmap-clear"): ("ros2skill.nav.nav2", "cmd_nav2_costmap_clear"),
}


# ---------------------------------------------------------------------------
# Global override helpers
# ---------------------------------------------------------------------------

def _apply_global_overrides(args):
    """Apply top-level ``--timeout`` / ``--retries`` to the args namespace.

    ``--timeout`` (stored as ``args.global_timeout``) overrides whatever
    per-command ``--timeout`` default the subparser set.  This lets callers
    write ``ros2_cli.py --timeout 30 services call …`` to raise the budget
    for a single invocation without editing every subcommand.

    ``--retries``: some subparsers (services call, actions send/cancel) also
    define ``--retries`` with ``default=None`` so the flag is accepted when
    placed *after* the subcommand.  When the subparser value is None it means
    the user did not pass the flag there, so we fall back to the global value
    from the main parser (which defaults to 1).
    """
    if getattr(args, "global_timeout", None) is not None and hasattr(args, "timeout"):
        args.timeout = args.global_timeout
    # Resolve retries: subparsers that accept --retries use default=None so the
    # flag works when placed *after* the subcommand.  When it is None (not given
    # after the subcommand), fall back to the global value from the main parser
    # (global_retries, default 1).  A subparser value of non-None takes priority.
    global_retries = getattr(args, "global_retries", 1)
    if getattr(args, "retries", None) is None:
        args.retries = global_retries


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

_PARSER = None


def _isolate_native_stdout():
    """Keep the JSON stream clean: native middleware code (e.g. rmw_zenoh WARN lines) writes straight
    to fd 1, which would corrupt the JSON. Point fd 1 at stderr and give Python the real stdout."""
    try:
        real = os.fdopen(os.dup(1), "w", buffering=1, encoding="utf-8")
        os.dup2(2, 1)
        sys.stdout = real
    except (OSError, ValueError):
        pass


def _join_relative_times(argv):
    """`--after -30s` -> `--after=-30s` (argparse would read `-30s` as an option)."""
    out = []
    for i, tok in enumerate(argv):
        if i and argv[i - 1] in ("--after", "--before") and re.fullmatch(r"-\d+(?:\.\d+)?[smhd]?", tok):
            out[-1] = f"{argv[i - 1]}={tok}"
        else:
            out.append(tok)
    return out


def main():
    global _PARSER
    _isolate_native_stdout()
    from ros2skill.core.utils import _route_sigterm_to_interrupt
    _route_sigterm_to_interrupt()  # Ctrl-C, kill and estop's SIGINT unwind the command (its `finally` halts the robot)
    parser = _PARSER = build_parser()
    args = parser.parse_args(_join_relative_times(sys.argv[1:]))
    _apply_global_overrides(args)

    if not args.command:
        parser.print_help()
        sys.exit(1)

    command = args.command
    subcommand = getattr(args, "subcommand", None)

    # Command-level safety filter (fast path; config-only, no ROS graph calls).
    try:
        from ros2skill.core.safety import check_command
        allowed, reason, detail = check_command(command, subcommand)
        if not allowed:
            output({
                "error": "Command blocked by safety configuration",
                "blocked": True,
                "command": f"{command} {subcommand or ''}".strip(),
                "reason": reason,
                "detail": detail,
                "hint": "Run 'safety show' to inspect policy, or 'safety unblock <command> [subcommand]' to remove a block.",
            })
            sys.exit(1)
    except Exception:
        # Never break command execution if safety policy code fails to load.
        pass

    key = (command, subcommand)
    handler = DISPATCH.get(key)
    try:
        from ros2skill.fastd.motion import maybe_autostart
        maybe_autostart(command, subcommand, args)  # background; this command does not wait for it
    except Exception:
        pass
    if handler:
        try:
            from ros2skill.motion.core import MotionBusy, is_motion, motion_lock
            from ros2skill.fastd.motion import try_serve

            def run():
                served = try_serve(command, subcommand, args)  # the fast daemon answers before rclpy is even imported
                if served is not None:
                    return output(served)
                fn = handler
                if isinstance(fn, tuple):
                    fn = getattr(importlib.import_module(fn[0]), fn[1])
                fn(args)

            if is_motion(command, subcommand, args) and not getattr(args, "dry_run", False):
                with motion_lock(" ".join(sys.argv[1:4])):
                    run()
            else:
                run()
        except MotionBusy as busy:
            output({"error": str(busy), "blocked": True, "owner": busy.owner,
                    "hint": "Only one motion command may run at a time (Rule 23). Wait for it, or run `estop` to interrupt it."})
        except KeyboardInterrupt:  # Ctrl-C, SIGTERM or estop: the command's `finally` has already halted the robot
            output({"error": "interrupted", "cancelled": True})
            sys.exit(130)
        except Exception as e:
            output({"error": str(e), "type": type(e).__name__})
    else:
        parser.print_help()
        sys.exit(1)


if __name__ == "__main__":
    main()

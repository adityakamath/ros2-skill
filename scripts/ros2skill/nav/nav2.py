#!/usr/bin/env python3
"""ROS 2 Nav2 navigation commands.

Supports NavigateToPose, waypoint navigation, map lifecycle management
(``nav map list/save/load/delete``) and navigation mode detection /
switching (``nav mode get/set``).

Action status codes (action_msgs/GoalStatus):
  0 = UNKNOWN, 1 = ACCEPTED, 2 = EXECUTING, 3 = CANCELING,
  4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED

Nav2 lifecycle transition IDs (lifecycle_msgs/msg/Transition):
  1 = CONFIGURE, 2 = CLEANUP, 3 = ACTIVATE, 4 = DEACTIVATE
  5 = UNCONFIGURED_SHUTDOWN, 6 = INACTIVE_SHUTDOWN, 7 = ACTIVE_SHUTDOWN

Nav2 lifecycle state IDs (lifecycle_msgs/msg/State):
  0 = UNKNOWN, 1 = UNCONFIGURED, 2 = INACTIVE, 3 = ACTIVE, 4 = FINALIZED
"""

import contextlib
import glob
import json
import math
import os
import pathlib
import re
import signal
import struct
import subprocess
import sys
import threading
import time
import uuid
import zlib
from typing import Optional

import rclpy

from ros2skill.motion import obstacle
from ros2skill.motion.core import prepare_guard
from ros2skill.core.utils import (
    ROS2CLI, call_ros_service, get_action_type, get_msg_type, get_srv_type, msg_to_dict, dict_to_msg,
    output, ros2_context, spin_until, uninterruptible,
)
from ros2skill.core.safety import active_geofence, geofence_excess, geofence_goal_blocker
from ros2skill.paths import ARTIFACTS_DIR, module_command, module_env

# Default action server name for NavigateToPose.
_NAV2_ACTION = "/navigate_to_pose"

# Default timeout for navigation goals (navigation can take minutes).
_NAV_TIMEOUT = 120.0

_MISSION_DIR = ARTIFACTS_DIR / "missions"
from ros2skill.core.memory import PLACE_DIR as _PLACE_DIR  # noqa: E402  (shared with `plan`, which must not import rclpy)
_BT_DIR = ARTIFACTS_DIR / "bt"


# ---------------------------------------------------------------------------
# Pure Python helpers — no ROS required
# ---------------------------------------------------------------------------

def _yaw_to_quaternion(yaw_deg: float) -> dict:
    """Convert a yaw angle (degrees, planar rotation about Z) to a quaternion dict.

    For 2D navigation yaw is the only rotation component, so:
      x = 0, y = 0, z = sin(yaw/2), w = cos(yaw/2)

    Returns dict with keys x, y, z, w (all float).
    """
    half = math.radians(yaw_deg) / 2.0
    return {"x": 0.0, "y": 0.0, "z": math.sin(half), "w": math.cos(half)}


def _parse_waypoints(waypoints: list) -> list:
    """Parse a list of 'x,y' strings into a list of (float, float) tuples.

    Raises ValueError on any malformed entry (missing component, extra
    components, non-numeric values, empty string).
    """
    result = []
    for entry in waypoints:
        if not entry:
            raise ValueError(f"Empty waypoint string")
        parts = entry.split(",")
        if len(parts) != 2:
            raise ValueError(
                f"Waypoint '{entry}' must be 'x,y' (exactly two comma-separated values)"
            )
        try:
            x, y = float(parts[0]), float(parts[1])
        except ValueError:
            raise ValueError(f"Waypoint '{entry}' contains non-numeric value")
        result.append((x, y))
    return result


def _build_nav2_goal(x: float, y: float, yaw_deg=None, frame: str = "map") -> dict:
    """Build a NavigateToPose.Goal dict from x, y, optional yaw (degrees), and frame.

    Returns a nested dict matching the NavigateToPose.Goal message structure:
      {pose: {header: {frame_id}, pose: {position: {x,y,z}, orientation: {x,y,z,w}}}}
    """
    q = _yaw_to_quaternion(yaw_deg) if yaw_deg is not None else {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
    return {
        "pose": {
            "header": {"frame_id": frame},
            "pose": {
                "position": {"x": x, "y": y, "z": 0.0},
                "orientation": q,
            },
        }
    }


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _action_client(node, action_class, name):
    """The node's client for *name*, created once: a kept node (the fast daemon's) keeps it matched to the server."""
    from rclpy.action import ActionClient  # noqa: PLC0415

    clients = node.__dict__.setdefault("_skill_action_clients", {})
    if (name, action_class) not in clients:
        clients[(name, action_class)] = ActionClient(node, action_class, name)
    return clients[(name, action_class)]


def _fence_watch(frame):
    """``(feedback callback, breaches)`` that notes the robot leaving the geofence; ``(None, [])`` without one."""
    gf = active_geofence()
    if gf is None or gf.get("on_violation", "reject") != "reject" or frame != gf.get("frame_id", "map"):
        return None, []
    closest, breach = [], []

    def watch(feedback):
        p = feedback.current_pose.pose.position
        excess = geofence_excess(p.x, p.y, gf)
        if closest and excess > closest[0]:   # further out than before: coming back in is allowed
            breach.append((round(p.x, 2), round(p.y, 2)))
        closest[:] = [min(excess, closest[0]) if closest else excess]

    return watch, breach


def _send_navigate_to_pose(node, action_class, action_name, goal_dict,
                            timeout, collect_feedback=False, cancelled=None, on_feedback=None):
    """Send one NavigateToPose goal and block until result or timeout.

    Returns (success: bool, status: int, result_dict: dict, feedback_msgs: list).
    Raises on action-client / spin errors.
    """
    client = _action_client(node, action_class, action_name)
    if not client.wait_for_server(timeout_sec=timeout):
        raise RuntimeError(
            f"navigate_to_pose action server not available "
            f"(waited {timeout}s) — is the Nav2 stack running?"
        )

    goal_msg = dict_to_msg(action_class.Goal, goal_dict)

    feedback_msgs = []
    feedback_lock = threading.Lock()
    watch, breach = _fence_watch(goal_dict.get("pose", {}).get("header", {}).get("frame_id", "map"))
    if watch:
        caller_feedback, caller_cancelled = on_feedback, cancelled

        def on_feedback(feedback):
            watch(feedback)
            if caller_feedback:
                caller_feedback(feedback)

        def cancelled():
            return bool(breach) or bool(caller_cancelled and caller_cancelled())

    def _fb_cb(fb_msg):
        if on_feedback:
            on_feedback(fb_msg.feedback)
        if collect_feedback:
            with feedback_lock:
                feedback_msgs.append(msg_to_dict(fb_msg.feedback))

    future = client.send_goal_async(
        goal_msg,
        feedback_callback=_fb_cb if collect_feedback or on_feedback else None,
    )

    def _late_goal():  # interrupted while the goal was being accepted: cancel it if it was
        if future.done() and future.result() is not None and future.result().accepted:
            _cancel_goal_and_halt(node, future.result())
        else:
            _publish_zero_burst(node)

    spin_until(node, future, time.time() + timeout, on_cancel=_late_goal, cancelled=cancelled)

    if not future.done():
        future.cancel()
        raise RuntimeError(f"Timeout waiting for goal acceptance ({timeout}s)")

    goal_handle = future.result()
    if not goal_handle.accepted:
        return False, 6, {}, []  # ABORTED

    result_future = goal_handle.get_result_async()

    try:
        spin_until(node, result_future, time.time() + timeout, on_cancel=lambda: _cancel_goal_and_halt(node, goal_handle),
                   cancelled=cancelled)
    except KeyboardInterrupt:
        if breach:
            raise RuntimeError(f"stopped at the geofence, at {breach[0]}: the goal was cancelled and velocity zeroed") from None
        raise

    if not result_future.done():
        result_future.cancel()
        with uninterruptible():  # a timeout is a cancel path too: never leave the goal running
            _cancel_goal_and_halt(node, goal_handle)
        raise RuntimeError(
            f"Navigation timeout after {timeout}s — the goal was cancelled and velocity zeroed."
        )

    wrapped = result_future.result()
    status = int(wrapped.status)
    success = (status == 4)  # GoalStatus.SUCCEEDED
    result_dict = msg_to_dict(wrapped.result) if wrapped.result else {}

    with feedback_lock:
        fb = list(feedback_msgs)

    return success, status, result_dict, fb


def _cancel_goal_and_halt(node, goal_handle):
    """Interrupt path for a running Nav2 goal: cancel it (so it cannot resume later) and zero the base."""
    if goal_handle is not None:
        future = goal_handle.cancel_goal_async()
        end = time.time() + 1.5
        while time.time() < end and not future.done():
            rclpy.spin_once(node, timeout_sec=0.05)
    _publish_zero_burst(node)


def _status_name(status_int: int) -> str:
    _MAP = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
            4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
    return _MAP.get(status_int, f"STATUS_{status_int}")


def _publish_zero_burst(node):
    """Publish 3 zero-velocity messages to every velocity topic, using each topic's own type.

    Best-effort — errors are silently ignored so cancel still reports success.
    """
    try:
        from ros2skill.ros.topic import VELOCITY_TYPES, _zero_msg  # noqa: PLC0415
        from ros2skill.core.utils import get_msg_type  # noqa: PLC0415
        pubs = []
        for name, types in node.get_topic_names_and_types():
            vtype = next((t for t in types if t in VELOCITY_TYPES), None)
            msg_class = get_msg_type(vtype) if vtype else None
            if msg_class:
                pubs.append((node.create_publisher(msg_class, name, 10), _zero_msg(msg_class)))
        for _ in range(3):
            for pub, msg in pubs:
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.02)
        for pub, _msg in pubs:   # a kept node (the fast daemon's) must not collect a publisher per cancel
            node.destroy_publisher(pub)
    except Exception:
        pass


def _mission_path(mission_id: str) -> pathlib.Path:
    _MISSION_DIR.mkdir(parents=True, exist_ok=True)
    safe_id = "".join(ch for ch in mission_id if ch.isalnum() or ch in ("-", "_")) or "mission"
    return _MISSION_DIR / f"{safe_id}.json"


def _load_mission_state(mission_id: str) -> Optional[dict]:
    path = _mission_path(mission_id)
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _save_mission_state(state: dict) -> pathlib.Path:
    state = dict(state)
    state["updated_at"] = time.time()
    path = _mission_path(state["mission_id"])
    path.write_text(json.dumps(state, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return path


def _mission_summary(state: dict) -> dict:
    history = state.get("history", []) if isinstance(state.get("history"), list) else []
    return {
        "mission_id": state.get("mission_id"),
        "name": state.get("name"),
        "status": state.get("status"),
        "current_step": state.get("current_step", -1),
        "step_count": len(state.get("steps", [])) if isinstance(state.get("steps"), list) else 0,
        "history_count": len(history),
        "runner_pid": state.get("runner_pid"),
        "failure_reason": state.get("failure_reason"),
    }


def _place_path(place_name: str) -> pathlib.Path:
    _PLACE_DIR.mkdir(parents=True, exist_ok=True)
    safe_name = "".join(ch for ch in place_name if ch.isalnum() or ch in ("-", "_")) or "place"
    return _PLACE_DIR / f"{safe_name}.json"


def _load_place(place_name: str) -> Optional[dict]:
    path = _place_path(place_name)
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _save_place(place: dict) -> pathlib.Path:
    path = _place_path(place["name"])
    payload = dict(place)
    payload["updated_at"] = time.time()
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return path


def _list_places() -> list[dict]:
    from ros2skill.core.memory import list_places
    return list_places(_PLACE_DIR)


def _current_pose_from_topic(topic_name: str, timeout: float) -> Optional[dict]:
    msg_type = None
    if topic_name.endswith("/amcl_pose"):
        msg_type = "geometry_msgs/msg/PoseWithCovarianceStamped"
    elif topic_name.endswith(("/odom", "/filtered")):   # the EKF's output is /odometry/filtered
        msg_type = "nav_msgs/msg/Odometry"
    else:
        msg_type = None

    msg_class = get_msg_type(msg_type) if msg_type else None
    if not msg_class:
        return None

    try:
        with ros2_context():
            node = ROS2CLI()
            received = []
            done = threading.Event()

            def _cb(msg):
                received.append(msg_to_dict(msg))
                done.set()

            node.create_subscription(msg_class, topic_name, _cb, 10)
            end = time.time() + timeout
            while time.time() < end and not done.is_set():
                rclpy.spin_once(node, timeout_sec=0.1)

        if not received:
            return None

        msg = received[0]
        if "pose" in msg and isinstance(msg["pose"], dict):
            pose = msg["pose"]
            if "pose" in pose and isinstance(pose["pose"], dict):
                pose = pose["pose"]
        elif "pose" in msg and isinstance(msg["pose"], dict):
            pose = msg["pose"]
        else:
            return None

        position = pose.get("position", {}) if isinstance(pose, dict) else {}
        orientation = pose.get("orientation", {}) if isinstance(pose, dict) else {}
        return {
            "x": float(position.get("x", 0.0)),
            "y": float(position.get("y", 0.0)),
            "yaw_deg": _yaw_from_quaternion(orientation),
            "frame": "map" if topic_name.endswith("/amcl_pose") else "odom",
            "source_topic": topic_name,
        }
    except Exception:
        return None


def _yaw_from_quaternion(quat: dict) -> float:
    x = float(quat.get("x", 0.0))
    y = float(quat.get("y", 0.0))
    z = float(quat.get("z", 0.0))
    w = float(quat.get("w", 1.0))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


# ---------------------------------------------------------------------------
# Command implementations
# ---------------------------------------------------------------------------

ROTATE_TOLERANCE_DEG = 5.0   # rotate check fallback when the profile has no Nav2 yaw_goal_tolerance
GO_TOLERANCE_M = 0.15        # goal check fallback when the profile has no Nav2 xy_goal_tolerance
_SETTLE_S = 0.6              # let the base stop before the end reading


def _check_tolerance(explicit, key, fallback, convert=float):
    """``(tolerance, source)``: ``--tolerance``, else the profile's Nav2 goal checker *key*, else *fallback*."""
    if explicit:
        return explicit, "--tolerance"
    try:
        from ros2skill.profile.profile import load_profile_summary
        value = (load_profile_summary(readonly=True).get("nav2_config") or {}).get(key)
        if value and float(value) > 0:
            return round(convert(float(value)), 3), f"profile nav2_config.{key}"
    except Exception:
        pass
    return fallback, "default"


def _odom_pose(node, timeout=1.5):
    """``(x, y, yaw_deg)`` from the profile's odometry topic, or None when there is no profile topic or no message."""
    try:
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data

        from ros2skill.motion.core import odom_topic_of
        from ros2skill.profile.profile import load_profile_summary
        topic = odom_topic_of(load_profile_summary(readonly=True))
        try:   # the profile's first fused source is the raw wheel odometry, whose frame drifts away from the EKF's: use the EKF's output
            if node.count_publishers("/odometry/filtered"):
                topic = "/odometry/filtered"
        except Exception:
            pass
        if not topic:
            return None
        got = []
        sub = node.create_subscription(Odometry, topic, got.append, qos_profile_sensor_data)
        try:
            end = time.time() + timeout
            while not got and time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            node.destroy_subscription(sub)
        if not got:
            return None
        p, q = got[-1].pose.pose.position, got[-1].pose.pose.orientation
        return p.x, p.y, math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    except Exception:
        return None


def _settled_odom(node):
    end = time.time() + _SETTLE_S
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return _odom_pose(node)


def _tf_pose(node, frame, timeout=2.0):
    """``(x, y, yaw_deg)`` of the robot base in *frame* from TF, or None."""
    listener = None
    try:
        import tf2_ros

        from ros2skill.profile.profile import load_profile_summary
        frames = (load_profile_summary(readonly=True) or {}).get("tf_frames") or {}
        base = frames.get("base_frame") or "base_footprint"
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer, node, spin_thread=False)
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if buffer.can_transform(frame, base, rclpy.time.Time()):
                found = buffer.lookup_transform(frame, base, rclpy.time.Time()).transform
                at, q = found.translation, found.rotation
                yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
                return float(at.x), float(at.y), yaw
        return None
    except Exception:
        return None
    finally:
        if listener is not None:
            with contextlib.suppress(Exception):
                listener.unregister()


def _odom_in_goal_frame(start_odom, end_odom, start_pose):
    """The settled odometry end position in the goal frame: the two frames differ by a shift and a turn."""
    p, q = start_pose["position"], start_pose.get("orientation") or {}
    yaw = math.atan2(2 * (q.get("w", 1.0) * q.get("z", 0.0)), 1 - 2 * q.get("z", 0.0) ** 2)
    turn = yaw - math.radians(start_odom[2])
    dx, dy = end_odom[0] - start_odom[0], end_odom[1] - start_odom[1]
    return (p["x"] + dx * math.cos(turn) - dy * math.sin(turn), p["y"] + dx * math.sin(turn) + dy * math.cos(turn))


def _wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def verify_rotation(start, end, target_deg, tolerance_deg):
    """The odometry check for a fixed rotation: how far it turned against the target. None when odometry was unavailable."""
    if not start or not end:
        return None
    turned = _wrap_deg(end[2] - start[2])   # wrapped: odometry cannot tell a turn past half a circle from its remainder
    error = _wrap_deg(turned - target_deg)
    return {"start_yaw_deg": round(start[2], 1), "end_yaw_deg": round(end[2], 1), "turned_deg": round(turned, 1),
            "target_deg": target_deg, "error_deg": round(error, 1), "tolerance_deg": tolerance_deg,
            "within_tolerance": abs(error) <= tolerance_deg}


def verify_position(start, end, goal_xy, tolerance_m):
    """The check for a goal: the end position against the requested one (both in the same frame)."""
    if not end:
        return None
    error = math.hypot(end[0] - goal_xy[0], end[1] - goal_xy[1])
    out = {"end_xy": [round(end[0], 3), round(end[1], 3)], "goal_xy": list(goal_xy), "error_m": round(error, 3),
           "tolerance_m": tolerance_m, "within_tolerance": error <= tolerance_m}
    if start:
        out["start_xy"] = [round(start[0], 3), round(start[1], 3)]
    return out


def _input_blocker(node):
    """An error dict when the twist switch is on teleop (Nav2's velocity would be ignored), else None."""
    try:
        from ros2skill.core.preflight import robot_state_blockers
        from ros2skill.core.state import read_setbool_states
        from ros2skill.profile.profile import load_profile_summary
        service = ((load_profile_summary(readonly=True) or {}).get("velocity_chain") or {}).get("mode_service")
        if not service:
            return None
        mode_nav2 = read_setbool_states(node, [service], 1.0).get(service)
        problems = robot_state_blockers(False, mode_nav2, "nav2", service)
    except Exception:
        return None   # the check is a convenience: never stop a goal because it could not run
    return {"error": problems[0], "blocked": True} if problems else None


def _motion_blocker(node=None):
    """Why a direct Nav2 motion must not start: the twist switch is on teleop, the battery is below the built-in gate, or
    Nav2 cannot be held to the speed limit."""
    from ros2skill.core.preflight import motion_battery_blocker
    blocked = (_input_blocker(node) if node is not None else None) or motion_battery_blocker(node)
    if blocked or node is None:
        return blocked
    from ros2skill.nav.speed_limit import sync_nav2_speed
    speed = sync_nav2_speed(node)
    if speed and not speed["applied"]:
        return {"error": f"speed limit not applied to Nav2 ({speed['reason']}). Ask the user, or remove it: safety reset --yes",
                "blocked": True}
    return None


def _settle_heading(node, frame, goal_deg, timeout, cancelled=None):
    """Turn to the goal heading when Nav2 arrived facing elsewhere (some planners ignore it). Returns the heading report."""
    tolerance, source = _check_tolerance(None, "yaw_goal_tolerance", ROTATE_TOLERANCE_DEG,
                                         lambda rad: round(math.degrees(rad), 1))
    pose = _tf_pose(node, frame)
    if not pose or len(pose) < 3:
        return {"verified": False, "reason": "no pose from TF"}
    error = _wrap_deg(goal_deg - pose[2])
    turns, problem = 0, None
    for _ in range(math.ceil(abs(error) / tolerance)):   # each turn must improve on the last, so this many is plenty
        if abs(error) <= tolerance:
            break
        turn = rotate_run(node, {"degrees": round(error, 1), "timeout": timeout, "tolerance": None}, cancelled)
        if not turn.get("success"):
            problem = turn.get("error")
            break
        turns += 1
        pose = _tf_pose(node, frame) or pose
        before, error = error, _wrap_deg(goal_deg - pose[2])
        if abs(error) >= abs(before):
            break
    return {"goal_deg": goal_deg, "end_deg": round(pose[2], 1), "error_deg": round(error, 1), "tolerance_deg": tolerance,
            "tolerance_source": source, "within_tolerance": abs(error) <= tolerance, "correction_turns": turns,
            **({"correction_failed": problem} if problem else {})}


def _check_heading(out, node, frame, goal_deg, timeout, cancelled=None):
    out["heading"] = _settle_heading(node, frame, goal_deg, timeout, cancelled)
    if out["heading"].get("within_tolerance") is False:
        out["success"] = False
        out["error"] = out["warning"] = (f"at the goal, but facing {abs(out['heading']['error_deg'])} deg off the "
                                         f"requested heading")


def navigate_run(node, params, cancelled=None):
    """One ``nav2 go`` on *node* (a command's own, or the fast daemon's kept one). Returns the command's JSON dict."""
    blocked = _motion_blocker(node)
    if blocked:
        return blocked
    blocked = geofence_goal_blocker([(params["x"], params["y"])], params["frame"])
    if blocked:
        return blocked
    action_name = params.get("action") or _NAV2_ACTION
    action_class = get_action_type("nav2_msgs/action/NavigateToPose")
    if not action_class:
        return {"error": f"Cannot load nav2_msgs/action/NavigateToPose (needed for {action_name}) — "
                         "is nav2_msgs installed and sourced?"}
    goal_dict = _build_nav2_goal(params["x"], params["y"], params.get("yaw"), params["frame"])
    if params.get("bt"):
        from ros2skill.nav.bt import literal_goals, tree_file, validate_tree
        check = validate_tree(params["bt"])
        if not check["valid"]:
            return {"error": "behavior tree refused, nothing sent", "behavior_tree": check}
        xml = pathlib.Path(check["path"]).read_text(encoding="utf-8")
        blocked = geofence_goal_blocker(literal_goals(xml), params["frame"])
        if blocked:
            return blocked
        goal_dict["behavior_tree"] = str(tree_file(_BT_DIR, pathlib.Path(check["path"]).stem, xml))
    collect_feedback = bool(params.get("feedback"))
    start_odom = _odom_pose(node)
    success, status, result_dict, feedback_msgs = _send_navigate_to_pose(
        node, action_class, action_name, goal_dict, params["timeout"], True, cancelled=cancelled)
    out = {"action": action_name, "success": success, "status": status, "status_name": _status_name(status),
           "goal": {"x": params["x"], "y": params["y"], "frame": params["frame"]}}
    if params.get("yaw") is not None:
        out["goal"]["yaw_deg"] = params["yaw"]
    if goal_dict.get("behavior_tree"):
        out["behavior_tree"] = goal_dict["behavior_tree"]
    if not success:
        out["error"] = f"Navigation {_status_name(status).lower()} (status {status})"
    if result_dict:
        out["result"] = result_dict
    if success and params["frame"] == "map":   # the pose in the goal frame; odometry is in another frame
        poses = [m["current_pose"]["pose"] for m in feedback_msgs if m.get("current_pose")]
        end_odom = _settled_odom(node)
        # TF holds where the settled base is in the map. Without it: the settled odometry moved into the map frame,
        # else the last feedback, which is from before the base settled.
        end_xy, pose_source = _tf_pose(node, params["frame"]), "tf"
        if end_xy is None and poses and start_odom and end_odom:
            end_xy, pose_source = _odom_in_goal_frame(start_odom, end_odom, poses[0]), "odometry"
        if end_xy is None and poses:
            end_xy, pose_source = (poses[-1]["position"]["x"], poses[-1]["position"]["y"]), "feedback"
        tolerance, source = _check_tolerance(params.get("tolerance"), "xy_goal_tolerance", GO_TOLERANCE_M)
        check = verify_position(None, end_xy, (params["x"], params["y"]), tolerance)
        if check is None:
            out["odometry"] = {"verified": False, "reason": "no pose feedback from Nav2"}
        else:
            check["tolerance_source"] = source
            check["pose_source"] = pose_source
            if start_odom and end_odom:
                check["odom_moved_m"] = round(math.hypot(end_odom[0] - start_odom[0], end_odom[1] - start_odom[1]), 3)
            out["odometry"] = check
            if not check["within_tolerance"]:
                out["success"] = False
                out["error"] = out["warning"] = (
                    f"ended {check['error_m']} m from the goal, outside the {check['tolerance_m']} m tolerance")
        if params.get("yaw") is not None and out["success"]:
            _check_heading(out, node, params["frame"], params["yaw"], params["timeout"], cancelled)
    if collect_feedback:
        out["feedback_msgs"] = feedback_msgs
    return out


def go_params(args):
    return {"action": getattr(args, "action", _NAV2_ACTION), "x": args.x, "y": args.y, "yaw": args.yaw, "frame": args.frame,
            "timeout": args.timeout, "feedback": getattr(args, "feedback", False), "tolerance": getattr(args, "tolerance", None),
            "bt": os.path.abspath(args.bt) if getattr(args, "bt", None) else None}


def cmd_nav2_go(args):
    """Send a NavigateToPose goal and wait for completion."""
    try:
        with ros2_context():
            output(navigate_run(ROS2CLI(), go_params(args)))
    except Exception as e:
        output({"error": str(e)})


def rotate_run(node, params, cancelled=None):
    """One ``nav2 rotate`` on *node*. Returns the command's JSON dict."""
    blocked = _motion_blocker(node)
    if blocked:
        return blocked
    timeout, degrees = params["timeout"], params["degrees"]
    start_odom = _odom_pose(node)   # read first: the end reading is judged against this one
    action_class = get_action_type("nav2_msgs/action/Spin")
    if not action_class:
        return {"error": "Cannot load nav2_msgs/action/Spin — is nav2_msgs installed and sourced?"}
    target_yaw = math.radians(degrees)
    client = _action_client(node, action_class, "/spin")
    if not client.wait_for_server(timeout_sec=timeout):
        return {"error": f"Spin action server not available (waited {timeout}s) — is Nav2 running?"}

    future = client.send_goal_async(dict_to_msg(action_class.Goal, {"target_yaw": target_yaw}))
    spin_until(node, future, time.time() + timeout, on_cancel=lambda: _publish_zero_burst(node), cancelled=cancelled)
    if not future.done():
        future.cancel()
        return {"error": f"Timeout waiting for goal acceptance ({timeout}s)"}

    goal_handle = future.result()
    if not goal_handle.accepted:
        return {"success": False, "status": "ABORTED", "error": "Spin goal rejected by Nav2"}

    result_future = goal_handle.get_result_async()
    spin_until(node, result_future, time.time() + timeout, on_cancel=lambda: _cancel_goal_and_halt(node, goal_handle),
               cancelled=cancelled)
    if not result_future.done():
        result_future.cancel()
        with uninterruptible():  # a timeout is a cancel path too: never leave the spin running
            _cancel_goal_and_halt(node, goal_handle)
        return {"error": f"Spin timeout after {timeout}s — the goal was cancelled and velocity zeroed.",
                "hint": "A spin completes on the EKF yaw: wheels off the ground or a stuck IMU never reach the target."}

    status = int(result_future.result().status)
    success = (status == 4)  # GoalStatus.SUCCEEDED
    out = {"success": success, "status": _status_name(status), "degrees": degrees, "target_yaw_rad": round(target_yaw, 6)}
    if success:
        tolerance, source = _check_tolerance(params.get("tolerance"), "yaw_goal_tolerance", ROTATE_TOLERANCE_DEG,
                                             lambda rad: round(math.degrees(rad), 1))
        check = verify_rotation(start_odom, _settled_odom(node), degrees, tolerance)
        if check is None:
            out["odometry"] = {"verified": False, "reason": "no odometry reading before or after the turn"}
        else:
            check["tolerance_source"] = source
            out["odometry"] = check
            if not check["within_tolerance"]:
                out["warning"] = (f"turned {check['turned_deg']}° for a {degrees}° request: {abs(check['error_deg'])}° off, "
                                  f"outside the ±{check['tolerance_deg']}° tolerance")
    if not success:
        out["error"] = f"Spin {_status_name(status).lower()} (status {status})"
    return out


def cmd_nav2_rotate(args):
    """Rotate in place by sending a nav2_msgs/Spin goal to Nav2.

    Unlike publish-until with angular velocity, Nav2 handles the spin as a
    full action: it monitors for obstacles and aborts if the path is blocked.
    """
    params = {"degrees": args.degrees, "timeout": args.timeout, "tolerance": getattr(args, "tolerance", None)}
    try:
        with ros2_context():
            output(rotate_run(ROS2CLI(), params))
    except Exception as e:
        output({"error": str(e)})


_NAV2_CANCEL_ACTIONS = ("/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints",
                        "/spin", "/backup", "/drive_on_heading", "/wait")


_ARRIVE_M = 0.35   # feedback pose this close to a goal counts it as reached


def _track_arrivals(goals, tally):
    """Feedback callback: count goals in route order; a goal passed over (keep-going) counts as missed."""
    def on_feedback(feedback):
        p = feedback.current_pose.pose.position
        for ahead in range(max(1, len(goals) - 1)):   # not the goal just reached
            x, y = goals[(tally["next"] + ahead) % len(goals)]
            if math.hypot(p.x - x, p.y - y) <= _ARRIVE_M:
                tally["reached"] += 1
                tally["missed"] += ahead
                tally["next"] += ahead + 1
                return
    return on_feedback


def run_tree(entries, repeat=1, retries=2, keep_going=False, frame="map", step_timeout=_NAV_TIMEOUT, duration=None,
             action_name=_NAV2_ACTION, name="run", dry_run=False):
    """Build a tree from *entries*, check it, and run it as one NavigateToPose goal. Returns the command's JSON dict."""
    from ros2skill.nav.bt import build_tree, parse_steps, tree_file, validate_tree
    try:
        steps = parse_steps(entries, _list_places())
    except ValueError as e:
        return {"error": f"Invalid step: {e}"}
    goals = [(s[1], s[2]) for s in steps if s[0] == "go"]
    if repeat != 1 and len(goals) == 1:
        return {"error": "A loop needs at least two waypoints"}
    blocked = None if dry_run else geofence_goal_blocker(goals, frame)
    if blocked:
        return blocked
    path = tree_file(_BT_DIR, name, build_tree(steps, repeat, retries, keep_going, frame))
    check = validate_tree(str(path), generated=True)
    if not check["valid"] or dry_run:
        return check

    action_class = get_action_type("nav2_msgs/action/NavigateToPose")
    if not action_class:
        return {"error": "Cannot load nav2_msgs/action/NavigateToPose — is nav2_msgs installed and sourced?"}
    goal = _build_nav2_goal(*(goals[-1] if goals else (0.0, 0.0)), None, frame)   # the tree holds the real goals
    goal["behavior_tree"] = check["path"]
    timeout = duration or (86400.0 if repeat < 0 else step_timeout * len(steps) * repeat)
    tally = {"reached": 0, "missed": 0, "next": 0}
    out = {"action": action_name, "behavior_tree": check["path"], "repeat": repeat}
    try:
        with ros2_context():
            node = ROS2CLI()
            blocked = _motion_blocker(node)
            if blocked:
                return blocked
            success, status, result, _ = _send_navigate_to_pose(
                node, action_class, action_name, goal, timeout, on_feedback=_track_arrivals(goals, tally) if goals else None)
            out.update({"success": success, "status": status, "status_name": _status_name(status)})
            if not success:
                out["error"] = f"Navigation {_status_name(status).lower()} (status {status})"
                out.update({k: result[k] for k in ("error_code", "error_msg") if result.get(k)})
            elif steps and steps[-1][0] == "go" and frame == "map":
                _settled_odom(node)
                check_xy = verify_position(None, _tf_pose(node, frame), goals[-1], *(_check_tolerance(None, "xy_goal_tolerance", GO_TOLERANCE_M)[:1]))
                if check_xy:
                    out["odometry"] = check_xy
                    if not check_xy["within_tolerance"]:
                        out["success"] = False
                        out["error"] = out["warning"] = f"ended {check_xy['error_m']} m from the last goal"
                if steps[-1][3] is not None and repeat == 1 and out["success"]:
                    _check_heading(out, node, frame, float(steps[-1][3]), step_timeout)
    except KeyboardInterrupt:   # `stop`, Ctrl-C or SIGTERM: the goal is already cancelled and the base zeroed
        if repeat == 1:
            raise
        out["stopped_by"] = "stop"
    except RuntimeError as e:
        if duration and str(e).startswith("Navigation timeout"):
            out["stopped_by"] = "duration"
        else:
            out["error"] = str(e)
    except Exception as e:
        out["error"] = str(e)
    if goals:
        if out.get("success") and repeat == 1 and not keep_going:   # the tree only succeeds when every goal did
            tally.update(reached=len(goals), missed=0)
        out["waypoints"] = {"per_round": len(goals), "reached": tally["reached"], "missed": tally["missed"],
                            "rounds": (tally["reached"] + tally["missed"]) // len(goals)}
    return out


def cmd_nav2_bt(args):
    """``nav2 bt validate FILE`` checks a tree; ``nav2 bt build|run STEP...`` makes one from steps (``run`` drives it)."""
    sub = getattr(args, "bt_subcommand", None)
    if sub == "validate":
        from ros2skill.nav.bt import validate_tree
        return output(validate_tree(args.file))
    if sub not in ("build", "run"):
        return output({"error": "Usage: nav2 bt validate FILE | build STEP... | run STEP..."})
    repeat = -1 if args.forever or args.duration else args.repeat
    if repeat == 0 or repeat < -1:
        return output({"error": "--repeat must be 1 or more"})
    output(run_tree(args.steps, repeat, args.retries, args.keep_going, args.frame, args.timeout, args.duration,
                    name=args.name, dry_run=sub == "build"))


def cmd_nav2_cancel(args):
    """Cancel active goals on every Nav2 action server (or just --action) and send a zero-velocity burst."""
    explicit = getattr(args, "action", None)
    actions = [explicit] if explicit and explicit != _NAV2_ACTION else list(_NAV2_CANCEL_ACTIONS)
    timeout = args.timeout

    try:
        from action_msgs.srv import CancelGoal  # noqa: PLC0415

        with ros2_context():
            node = ROS2CLI()
            cancelled, unavailable = {}, []
            for action_name in actions:
                client = node.create_client(CancelGoal, action_name + "/_action/cancel_goal")
                if not client.wait_for_service(timeout_sec=timeout if len(actions) == 1 else 0.5):
                    unavailable.append(action_name)
                    node.destroy_client(client)
                    continue
                future = client.call_async(CancelGoal.Request())  # empty goal_id = cancel ALL goals
                end = time.time() + timeout
                while time.time() < end and not future.done():
                    rclpy.spin_once(node, timeout_sec=0.1)
                resp = future.result() if future.done() else None
                cancelled[action_name] = len(resp.goals_canceling) if resp and resp.goals_canceling else 0
                node.destroy_client(client)

            if not cancelled:
                return output({"error": f"No Nav2 action server answered ({', '.join(unavailable)}) — is Nav2 running?"})
            _publish_zero_burst(node)

        output({
            "cancelled": True,
            "goals_cancelled": sum(cancelled.values()),
            "per_action": cancelled,
            "unavailable": unavailable,
            "zero_velocity_sent": True,
            "note": "Call 'estop' as well if the robot does not decelerate.",
        })

    except Exception as e:
        output({"error": str(e)})


def _goal_in_progress(node, timeout, spin):
    """True when the navigate_to_pose status topic (latched) lists a goal that is accepted, executing or cancelling."""
    from action_msgs.msg import GoalStatusArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    seen = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(GoalStatusArray, _NAV2_ACTION + "/_action/status", seen.append, qos)
    end = time.time() + min(timeout, 0.5)
    while time.time() < end and not seen:
        spin(0.05)
    node.destroy_subscription(sub)
    return any(s.status in (1, 2, 3) for msg in seen for s in msg.status_list)


def nav2_status_data(node, timeout, spin, probe=None):
    """Navigation status from *node*; *spin(seconds)* waits (``rclpy.spin_once`` here, a plain sleep in the daemon).

    The short-lived subscriptions go on *probe* when given: the daemon's own node is spun by a background executor that
    must not see subscriptions created and destroyed under it.
    """
    topic_types = node.get_topic_names_and_types()
    probe = probe or node
    nav2_active = any(name == _NAV2_ACTION + "/_action/feedback" for name, _ in topic_types)
    result = {"nav2_available": nav2_active, "action_server": _NAV2_ACTION, "active_goal": None, "collision_monitor": None}

    if nav2_active and _goal_in_progress(probe, timeout, spin):
        # A goal is running: grab one feedback message (short timeout).
        action_class = get_action_type("nav2_msgs/action/NavigateToPose")
        fb_class = action_class.Impl.FeedbackMessage if action_class else None   # get_msg_type cannot resolve action feedback types
        if fb_class:
            received = []
            sub = probe.create_subscription(fb_class, _NAV2_ACTION + "/_action/feedback", received.append, 10)
            end = time.time() + min(timeout, 2.0)
            while time.time() < end and not received:
                spin(0.1)
            probe.destroy_subscription(sub)
            if received:
                result["active_goal"] = msg_to_dict(received[0].feedback)

    # Collision monitor state: it only publishes on a state *change* (e.g. NORMAL -> APPROACH), so "no message in this
    # short window" is the common case and looks the same as "not running" unless the graph says a publisher exists.
    cm_class = get_msg_type("nav2_msgs/msg/CollisionMonitorState")
    if cm_class:
        cm_topic = "/collision_monitor_state"
        result["collision_monitor_publisher_present"] = any(name == cm_topic for name, _ in topic_types)
        cm_received = []
        cm_sub = probe.create_subscription(cm_class, cm_topic, cm_received.append, 10)
        end = time.time() + min(timeout, 0.3)   # state changes only: a longer wait finds nothing
        while time.time() < end and not cm_received:
            spin(0.1)
        probe.destroy_subscription(cm_sub)
        if cm_received:
            result["collision_monitor"] = msg_to_dict(cm_received[0])
        elif result["collision_monitor_publisher_present"]:
            result["collision_monitor_note"] = (
                "collision_monitor is running but published no state-change message "
                "in this window — normal if nothing nearby has changed recently, not "
                "an error. Use 'lifecycle get /collision_monitor' to confirm it's active."
            )
    return result


def cmd_nav2_status(args):
    """Report current navigation status: active goal feedback + collision monitor."""
    try:
        with ros2_context():
            node = ROS2CLI()
            result = nav2_status_data(node, args.timeout, lambda seconds: rclpy.spin_once(node, timeout_sec=seconds))
        output(result)
    except Exception as e:
        output({"error": str(e)})


def cmd_nav2_go_waypoints(args):
    """Drive through waypoints as one behavior tree goal (NavigateThroughPoses is not configured on lekiwi_ros2)."""
    waypoints = getattr(args, "waypoints", [])
    if not waypoints:
        return output({"error": "At least one waypoint is required (format: 'x,y')"})
    loops = getattr(args, "loops", None) or 0
    duration = getattr(args, "duration", None) or None
    loop = bool(getattr(args, "loop", False) or loops or duration)
    if loop and len(waypoints) < 2:
        return output({"error": "A loop needs at least two waypoints"})
    yaw = getattr(args, "yaw", None)
    entries = [w if yaw is None else _with_yaw(w, yaw) for w in waypoints]
    out = run_tree(entries, repeat=(loops or -1) if loop else 1, keep_going=not getattr(args, "stop_on_failure", True),
                   frame=getattr(args, "frame", "map"), step_timeout=args.timeout, duration=duration,
                   action_name=getattr(args, "action", _NAV2_ACTION), name="patrol" if loop else "waypoints")
    output(out)


def _with_yaw(entry, yaw):
    """``--yaw`` for an ``x,y`` waypoint or a saved place."""
    place = next((p for p in _list_places() if p["name"].lower() == entry.lower()), None)
    return f"{place['x']},{place['y']},{yaw}" if place else f"{entry},{yaw}"


def _publish_initial_pose(node, x, y, yaw_deg, frame):
    """AMCL's initial pose, sent three times."""
    from geometry_msgs.msg import PoseWithCovarianceStamped

    q = _yaw_to_quaternion(yaw_deg)
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = frame
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.position.z = 0.0
    msg.pose.pose.orientation.x = q["x"]
    msg.pose.pose.orientation.y = q["y"]
    msg.pose.pose.orientation.z = q["z"]
    msg.pose.pose.orientation.w = q["w"]

    # Publish 3 times; brief spin between sends.
    for _ in range(3):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)


def cmd_nav2_initial_pose(args):
    """Publish an initial pose estimate to /initialpose for AMCL localisation.

    Publishes the pose 3 times to ensure AMCL receives it even under high load.
    Only meaningful when the Nav2 stack is running in 'amcl' mode.
    """
    try:
        from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: PLC0415

        q = _yaw_to_quaternion(args.yaw)

        with ros2_context():
            node = ROS2CLI()
            _publish_initial_pose(node, args.x, args.y, args.yaw, args.frame)

        output({
            "published": True,
            "topic": "/initialpose",
            "x": args.x,
            "y": args.y,
            "yaw_deg": args.yaw,
            "frame": args.frame,
            "quaternion": q,
            "note": "Pose published 3× to /initialpose. "
                    "AMCL will use this to re-localise. "
                    "Only valid in amcl slam_mode.",
        })

    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Shared service-call helper
# ---------------------------------------------------------------------------

def _call_service(node, svc_name, srv_class, request, timeout: float = 5.0):
    """Call *svc_name* with *request* and return ``(response, error_str)``.

    Returns ``(None, error_message)`` on failure; ``(response, None)`` on
    success. Thin string-error adapter around ros2_utils.call_ros_service
    (which returns a dict-shaped error) — kept so this module's 8 existing
    call sites, which expect a plain string here, don't need to change.
    """
    result, err = call_ros_service(node, srv_class, svc_name, request, timeout)
    if err:
        return None, err["error"]
    return result, None


# ---------------------------------------------------------------------------
# Map lifecycle — nav map list / save / load / delete
# ---------------------------------------------------------------------------

# Lifecycle state IDs
_LC_ACTIVE = 3
_LC_STATE_NAMES = {0: "unknown", 1: "unconfigured", 2: "inactive", 3: "active", 4: "finalized"}

# Lifecycle transition IDs
_LC_CONFIGURE   = 1
_LC_ACTIVATE    = 3
_LC_DEACTIVATE  = 4


def _get_managed_node_state(node, node_name: str, timeout: float = 3.0) -> Optional[dict]:
    """Return ``{"state_id": N, "state": label}`` for a lifecycle node, or None."""
    from lifecycle_msgs.srv import GetState  # noqa: PLC0415
    svc = f"{node_name}/get_state"
    resp, err = _call_service(node, svc, GetState, GetState.Request(), timeout)
    if err or resp is None:
        return None
    sid = int(resp.current_state.id)
    return {"state_id": sid, "state": _LC_STATE_NAMES.get(sid, str(sid))}


def _lifecycle_transition(node, node_name: str, transition_id: int,
                           timeout: float = 10.0) -> tuple[bool, str]:
    """Trigger a lifecycle transition; return (success, message)."""
    from lifecycle_msgs.srv import ChangeState  # noqa: PLC0415
    from lifecycle_msgs.msg import Transition   # noqa: PLC0415

    req = ChangeState.Request()
    req.transition = Transition()
    req.transition.id = transition_id

    svc = f"{node_name}/change_state"
    resp, err = _call_service(node, svc, ChangeState, req, timeout)
    if err:
        return False, err
    if not resp.success:
        return False, f"Transition {transition_id} rejected by '{node_name}'"
    return True, "ok"


def default_maps_dir(summary=None):
    """``(directory, nested)`` for maps, independent of the current directory.

    The ``maps`` directory the profile's occupancy maps already live in, else ``<workspace>/maps``, else the skill's own.
    *nested* means a map is ``<directory>/<name>/map.yaml``, as those existing maps are."""
    override = os.environ.get("ROS2_SKILL_MAPS_DIR")
    if override:
        return os.path.abspath(os.path.expanduser(override)), False
    if summary is None:
        try:
            from ros2skill.profile.profile import load_profile_summary
            summary = load_profile_summary(readonly=True) or {}
        except Exception:
            summary = {}
    found = {}
    for entry in summary.get("maps") or []:
        parts = str(entry.get("path") or "").split(os.sep)
        if entry.get("type") != "occupancy" or "maps" not in parts or "install" in parts:
            continue
        directory = os.sep.join(parts[:len(parts) - parts[::-1].index("maps")])
        if os.path.isdir(directory):
            found.setdefault(directory, []).append(parts[-1] == "map.yaml")
    if found:
        directory = max(sorted(found), key=lambda d: len(found[d]))
        return directory, sum(found[directory]) * 2 > len(found[directory])
    try:
        from ros2skill.profile.profile import load_profile_record
        workspace = (load_profile_record(readonly=True) or {}).get("workspace")
    except Exception:
        workspace = None
    if workspace and os.path.isdir(workspace):
        return os.path.join(workspace, "maps"), False
    return str(ARTIFACTS_DIR / "maps"), False


def _map_stem(name):
    """The path, without extension, a map called *name* is saved to. A name with a ``/`` is a path of the user's own."""
    stem = os.path.expanduser(name)
    if stem.endswith((".yaml", ".pgm")):
        stem = os.path.splitext(stem)[0]
    if os.sep in stem:
        return os.path.abspath(stem)
    directory, nested = default_maps_dir()
    return os.path.join(directory, stem, "map") if nested else os.path.join(directory, stem)


def _find_map_yaml(name, maps_dir=None):
    directory = maps_dir or default_maps_dir()[0]
    name = os.path.expanduser(name)
    for candidate in (name, name + ".yaml", os.path.join(directory, name + ".yaml"),
                      os.path.join(directory, name, "map.yaml"), os.path.join(directory, name)):
        if candidate.endswith(".yaml") and os.path.isfile(candidate):
            return os.path.abspath(candidate)
    return None


def _map_label(yaml_path):
    stem = os.path.splitext(os.path.basename(yaml_path))[0]
    return os.path.basename(os.path.dirname(yaml_path)) if stem == "map" else stem


def cmd_nav2_map_list(args):
    """List available maps.

    Reads from the robot profile's ``summary.maps`` field (populated by
    ``profile scan``) and from ``--maps-dir`` (default ``./maps/``) on the
    filesystem.  Deduplicates by stem name so the same map only appears once
    even if listed in both sources.
    """
    import glob
    import json as _json
    import os

    maps_dir = getattr(args, "maps_dir", None) or default_maps_dir()[0]
    maps: dict[str, dict] = {}

    # ---- Profile source (non-ROS, instant) ---------------------------------
    try:
        from ros2skill.profile.profile import load_profile_summary
        for m in (load_profile_summary(readonly=True) or {}).get("maps", []):
            path = m.get("path") or ""
            if m.get("type") == "occupancy" and os.path.isfile(path):
                maps[_map_label(path)] = {"name": _map_label(path), "type": "occupancy", "source": "profile", "yaml": path}
    except Exception:
        pass

    # ---- Filesystem scan ---------------------------------------------------
    for yaml_path in glob.glob(os.path.join(maps_dir, "*.yaml")) + glob.glob(os.path.join(maps_dir, "*", "map.yaml")):
        maps.setdefault(_map_label(yaml_path), {"name": _map_label(yaml_path), "type": "occupancy",
                                                "source": "filesystem", "yaml": yaml_path})

    result = sorted(maps.values(), key=lambda m: m["name"])
    return output({
        "maps": result,
        "count": len(result),
        "maps_dir": maps_dir,
        **({"hint": (
            "Use 'nav map load <name>' to activate a saved map. "
            "Use 'nav map save [--name N]' to save the current slam_toolbox map."
        )} if not result else {}),
    })


def cmd_nav2_map_save(args):
    """Save the current slam_toolbox map (or map_saver fallback).

    Tries ``/slam_toolbox/save_map`` first (SLAM Toolbox), then
    ``/map_saver/save_map`` (Nav2 map_saver_server).  The saved files are
    ``<name>.yaml`` and ``<name>.pgm`` (or ``<name>.png``).

    ``--name`` is the map's name (default: ``map``); it is saved in the robot's maps directory
    (``default_maps_dir``). A name with a ``/`` is used as a path.
    """
    map_name = _map_stem(getattr(args, "name", None) or "map")
    timeout  = getattr(args, "timeout", 10.0)

    try:
        os.makedirs(os.path.dirname(map_name), exist_ok=True)
    except OSError as e:
        return output({"error": f"Cannot create the map directory: {e}"})

    try:
        with ros2_context():
            node = ROS2CLI()

            # ---- slam_toolbox/save_map (preferred) -------------------------
            try:
                from slam_toolbox.srv import SaveMap  # noqa: PLC0415
                req = SaveMap.Request()
                req.name.data = map_name
                resp, err = _call_service(node, "/slam_toolbox/save_map", SaveMap, req, timeout)
                if not err and resp is not None:
                    # slam_toolbox SaveMap: result 0 == RESULT_SUCCESS
                    result = resp.result if hasattr(resp, 'result') else 0
                    return output({
                        "success": result == 0,
                        "method": "slam_toolbox",
                        "service": "/slam_toolbox/save_map",
                        "name": map_name,
                        "files": [f"{map_name}.yaml", f"{map_name}.pgm"],
                    })
            except ImportError:
                pass

            # ---- nav2_msgs/srv/SaveMap (map_saver_server fallback) ---------
            try:
                from nav2_msgs.srv import SaveMap  # noqa: PLC0415
                req = SaveMap.Request()
                req.map_topic = "/map"
                req.map_url   = map_name
                req.image_format = "pgm"
                req.map_mode  = "trinary"
                req.free_thresh = 0.25
                req.occupied_thresh = 0.65
                resp, err = _call_service(node, "/map_saver/save_map", SaveMap, req, timeout)
                if not err and resp is not None:
                    return output({
                        "success": resp.result,
                        "method": "map_saver",
                        "service": "/map_saver/save_map",
                        "name": map_name,
                        "files": [f"{map_name}.yaml", f"{map_name}.pgm"],
                    })
                if err:
                    return output({
                        "error": err,
                        "hint": (
                            "Ensure slam_toolbox or nav2_map_saver_server is running. "
                            "Check with 'nodes list'."
                        ),
                    })
            except ImportError:
                pass

            return output({
                "error": "No map-save service available (tried slam_toolbox and map_saver)",
                "hint": (
                    "Start slam_toolbox or nav2_map_saver_server, then retry. "
                    "Or save manually: ros2 run nav2_map_server map_saver_cli -f <name>"
                ),
            })

    except Exception as e:
        return output({"error": str(e)})


def cmd_nav2_map_load(args):
    """Load a saved map via the map_server/load_map service.

    The map server must be running and in the ``active`` lifecycle state.
    ``<name>`` is a path to a map YAML file (absolute or relative to the
    current directory).  Appends ``.yaml`` if the path has no extension.
    """
    import os

    map_name = args.name
    timeout  = getattr(args, "timeout", 10.0)

    # Resolve path
    map_name = _find_map_yaml(map_name) or os.path.abspath(map_name if map_name.endswith(".yaml") else map_name + ".yaml")

    if not os.path.exists(map_name):
        return output({
            "error": f"Map file not found: {map_name}",
            "hint": "Use 'nav map list' to see available maps.",
        })

    try:
        from nav2_msgs.srv import LoadMap  # noqa: PLC0415
    except ImportError:
        return output({
            "error": "nav2_msgs not available — cannot load LoadMap service type",
            "hint": "Install nav2_msgs: sudo apt install ros-$ROS_DISTRO-nav2-msgs",
        })

    try:
        with ros2_context():
            node = ROS2CLI()
            req = LoadMap.Request()
            req.map_url = map_name
            resp, err = _call_service(node, "/map_server/load_map", LoadMap, req, timeout)

        if err:
            return output({
                "error": err,
                "hint": (
                    "Ensure map_server is running and active. "
                    "Check: lifecycle get /map_server"
                ),
            })
        result_code = int(resp.result)
        success = (result_code == 0)
        _LOAD_RESULTS = {
            0: "SUCCESS", 1: "MAP_DOES_NOT_EXIST", 2: "INVALID_MAP_DATA",
            3: "INVALID_MAP_METADATA", 255: "UNDEFINED_FAILURE",
        }
        return output({
            "success": success,
            "map": map_name,
            "result_code": result_code,
            "result_name": _LOAD_RESULTS.get(result_code, str(result_code)),
            "service": "/map_server/load_map",
            **({"hint": "Activate map_server if inactive: 'lifecycle set /map_server activate'"}
               if not success else {}),
        })

    except Exception as e:
        return output({"error": str(e)})


def _read_map(yaml_path):
    """``(pixels, resolution, (x, y, yaw) of the lower left corner)`` of a saved map; pixels[0] is the top row."""
    import numpy as np
    text = pathlib.Path(yaml_path).read_text(encoding="utf-8")
    meta = dict(re.findall(r"^(\w+):\s*(.+?)\s*$", text, re.M))
    image = os.path.join(os.path.dirname(yaml_path), meta["image"])
    raw = pathlib.Path(image).read_bytes()
    header = re.match(rb"P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s", raw)
    if not header:
        raise ValueError(f"{image} is not a binary PGM")
    width, height = int(header[1]), int(header[2])
    pixels = np.frombuffer(raw[header.end():header.end() + width * height], np.uint8).reshape(height, width)
    origin = tuple(float(v) for v in meta["origin"].strip("[]").split(",")[:3])
    return pixels, float(meta["resolution"]), origin


def _png(pixels):
    """A grey PNG of a 2D uint8 array, standard library only."""
    height, width = pixels.shape
    rows = b"".join(b"\x00" + pixels[y].tobytes() for y in range(height))

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def _newest_map(maps_dir=None):
    directory = maps_dir or default_maps_dir()[0]
    found = glob.glob(os.path.join(directory, "*.yaml")) + glob.glob(os.path.join(directory, "*", "map.yaml"))
    return max(found, key=os.path.getmtime) if found else None


def cmd_nav2_map_show(args):
    """Turn a saved map (default: the newest) into a PNG an agent can read and show."""
    import numpy as np
    name = getattr(args, "name", None)
    maps_dir = getattr(args, "maps_dir", None)
    path = _find_map_yaml(name, maps_dir) if name else _newest_map(maps_dir)
    if not path:
        return output({"error": f"No map found for '{name}'" if name else "No saved map found",
                       "hint": "Use 'nav2 map list' to see available maps."})
    try:
        pixels, resolution, origin = _read_map(path)
        scale = getattr(args, "scale", None) or max(1, 900 // max(pixels.shape))
        picture = np.kron(pixels, np.ones((scale, scale), np.uint8))
        out = ARTIFACTS_DIR / f"map_{_map_label(path)}.png"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(_png(picture))
    except (OSError, ValueError, KeyError) as e:
        return output({"error": f"Cannot render {path}: {e}"})
    height, width = pixels.shape
    output({"success": True, "map": path, "image": str(out), "size_m": [round(width * resolution, 2), round(height * resolution, 2)],
            "resolution": resolution, "origin": list(origin), "free_area_m2": round(float((pixels >= 250).sum()) * resolution ** 2, 1),
            "hint": "Read `image` to see it: white is free, black is a wall, grey is unknown."})


def match_scan(occupied, free, resolution, origin, points):
    """Where in a map a scan was taken. *occupied*/*free* are bool grids with row 0 at *origin*'s y; *points* are the
    scan's ``(x, y)`` in the base frame. Returns ``(best, runner_up)`` as ``(score, x, y, yaw)``; the score is the share
    of points that land on a wall, and the runner-up is the best pose clearly apart from the best."""
    import numpy as np
    near = occupied.copy()
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            near |= np.roll(occupied, (dy, dx), (0, 1))
    points = np.asarray(points, float)
    height, width = near.shape

    def score(xy, yaw, pts):
        c, s = math.cos(yaw), math.sin(yaw)
        turned = pts @ np.array([[c, s], [-s, c]])
        world = xy[:, None, :] + turned[None, :, :]
        col = np.floor((world[..., 0] - origin[0]) / resolution).astype(int)
        row = np.floor((world[..., 1] - origin[1]) / resolution).astype(int)
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        hit = np.zeros(inside.shape, bool)
        hit[inside] = near[row[inside], col[inside]]
        return hit.mean(axis=1)

    step = max(1, int(round(0.2 / resolution)))
    rows, cols = np.nonzero(free[::step, ::step])
    if not len(rows):
        return None, None
    grid = np.column_stack(((cols * step + 0.5) * resolution + origin[0], (rows * step + 0.5) * resolution + origin[1]))
    coarse = points[::max(1, len(points) // 90)]
    found = []
    for degrees in range(-180, 180, 5):
        scores = score(grid, math.radians(degrees), coarse)
        for i in np.argsort(scores)[-5:]:
            found.append((float(scores[i]), float(grid[i, 0]), float(grid[i, 1]), math.radians(degrees)))
    found.sort(reverse=True)
    fine = points[::max(1, len(points) // 180)]
    offsets = np.arange(-0.12, 0.13, 0.04)
    refined = []
    for _score, x, y, yaw in found[:40]:
        xy = np.array([(x + dx, y + dy) for dx in offsets for dy in offsets])
        for turn in np.radians(np.arange(-4, 4.5, 1.0)):
            scores = score(xy, yaw + turn, fine)
            i = int(np.argmax(scores))
            refined.append((float(scores[i]), float(xy[i, 0]), float(xy[i, 1]), math.remainder(yaw + turn, math.tau)))
    refined.sort(reverse=True)
    best = refined[0]
    apart = [p for p in refined if math.hypot(p[1] - best[1], p[2] - best[2]) > 0.5
             or abs(math.remainder(p[3] - best[3], math.tau)) > math.radians(20)]
    return best, apart[0] if apart else None


def _scan_in_base(node, timeout):
    """``([(x, y), ...] of the next scan in the base frame, base frame)``."""
    import tf2_ros
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    from ros2skill.profile.profile import load_profile_summary
    summary = load_profile_summary(readonly=True) or {}
    base = (summary.get("tf_frames") or {}).get("base_frame") or "base_footprint"
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node, spin_thread=False)
    got = []
    sub = node.create_subscription(LaserScan, summary.get("lidar_scan_topic") or "/scan", got.append, qos_profile_sensor_data)
    try:
        end = time.time() + timeout
        while time.time() < end and not (got and buffer.can_transform(base, got[-1].header.frame_id, rclpy.time.Time())):
            rclpy.spin_once(node, timeout_sec=0.05)
        if not got:
            raise RuntimeError("no LaserScan received")
        scan = got[-1]
        t = buffer.lookup_transform(base, scan.header.frame_id, rclpy.time.Time()).transform
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        points = [(t.translation.x + r * math.cos(yaw + scan.angle_min + i * scan.angle_increment),
                   t.translation.y + r * math.sin(yaw + scan.angle_min + i * scan.angle_increment))
                  for i, r in enumerate(scan.ranges) if math.isfinite(r) and scan.range_min < r < scan.range_max]
        return points, base
    finally:
        node.destroy_subscription(sub)
        with contextlib.suppress(Exception):
            listener.unregister()


def _active_map(node, timeout):
    """The map file the running map_server serves, or None."""
    if "map_server" not in node.get_node_names():
        return None
    srv = get_srv_type("rcl_interfaces/srv/GetParameters")
    request = srv.Request()
    request.names = ["yaml_filename"]
    response, error = _call_service(node, "/map_server/get_parameters", srv, request, timeout=timeout)
    if error or not response.values:
        return None
    return response.values[0].string_value or None


def cmd_nav2_relocalize(args):
    """Find the robot on a saved map from one LiDAR scan; ``--apply`` sends it to AMCL. Nothing moves."""
    import numpy as np
    name = getattr(args, "map", None)
    try:
        with ros2_context():
            node = ROS2CLI()
            active, mapping = _active_map(node, args.timeout), _infer_nav_mode(node, args.timeout)["mode"] == "mapping"
            path = _find_map_yaml(name) if name else (active if active and os.path.isfile(active) else _newest_map())
            if not path:
                return output({"error": "No saved map found", "hint": "Use 'nav2 map list' to see available maps."})
            pixels, resolution, origin = _read_map(path)
            if abs(origin[2]) > 1e-3:
                return output({"error": "maps with a rotated origin are not supported"})
            grid = np.flipud(pixels)
            # Is the searched map the one the running stack uses? Only then does a pose on it mean something here.
            in_use = bool(active) and os.path.realpath(active) == os.path.realpath(path)
            points, _base = _scan_in_base(node, args.timeout)
            if len(points) < 30:
                return output({"error": f"only {len(points)} usable scan points"})
            best, other = match_scan(grid < 90, grid >= 250, resolution, origin, points)
            if best is None:
                return output({"error": "the map has no free cells"})
            margin = best[0] - (other[0] if other else 0.0)
            result = {"map": path, "pose": {"x": round(best[1], 2), "y": round(best[2], 2), "yaw_deg": round(math.degrees(best[3]), 1)},
                      "score": round(best[0], 2), "margin": round(margin, 2), "confident": best[0] >= 0.6 and margin >= 0.05}
            if other:
                result["next_best"] = {"x": round(other[1], 2), "y": round(other[2], 2),
                                       "yaw_deg": round(math.degrees(other[3]), 1), "score": round(other[0], 2)}
            if mapping:
                result.update(confident=False, warning="SLAM is mapping: the live map has its own frame, so a pose on a saved "
                                                       "map does not apply to it")
            elif not in_use:
                result.update(confident=False, warning=f"the stack uses {active}, not this map" if active else
                              "no map_server is running: this may not be the map of the place the robot is in")
            current = _tf_pose(node, "map") if in_use and not mapping else None
            if current:
                result["map_estimate_error_m"] = round(math.hypot(current[0] - best[1], current[1] - best[2]), 2)
            if getattr(args, "apply", False):
                if not result["confident"]:
                    result.update(applied=False, reason=result.get("warning") or "the match is not unique enough: turn the robot and try again")
                elif not any("amcl" in n for n in node.get_node_names()):
                    result.update(applied=False, reason="AMCL is not running: restart the stack in AMCL mode with this map")
                else:
                    _publish_initial_pose(node, best[1], best[2], math.degrees(best[3]), "map")
                    result["applied"] = True
    except (OSError, ValueError, KeyError, RuntimeError) as e:
        return output({"error": str(e)})
    output(result)


def cmd_nav2_map_delete(args):
    """Delete a map's files from the filesystem.

    Removes ``<name>.yaml`` and the associated image file (``.pgm`` / ``.png`` /
    ``.bmp``).  **Requires ``--confirm``** to prevent accidental deletion.
    """
    import os

    if not getattr(args, "confirm", False):
        return output({
            "error": "Safety interlock: --confirm flag required",
            "hint": "Re-run with --confirm to permanently delete the map files.",
        })

    map_name = args.name
    yaml_path = _find_map_yaml(map_name, getattr(args, "maps_dir", None))

    if yaml_path is None:
        return output({
            "error": f"Map YAML file not found for '{map_name}'",
            "hint": "Use 'nav map list' to see available maps.",
        })

    stem = os.path.splitext(yaml_path)[0]
    deleted = []

    # Delete YAML
    try:
        os.remove(yaml_path)
        deleted.append(yaml_path)
    except OSError as e:
        return output({"error": f"Cannot delete {yaml_path}: {e}"})

    # Delete associated image (pgm, png, bmp)
    for ext in (".pgm", ".png", ".bmp"):
        img = stem + ext
        if os.path.exists(img):
            try:
                os.remove(img)
                deleted.append(img)
            except OSError:
                pass

    return output({"success": True, "deleted": deleted})


# ---------------------------------------------------------------------------
# Navigation mode — nav mode get / set
# ---------------------------------------------------------------------------

def _infer_nav_mode(node, timeout: float = 3.0) -> dict:
    """Query lifecycle states of slam_toolbox and amcl to infer navigation mode.

    Returns::

        {
          "mode": "mapfree" | "mapping" | "navigation" | "unknown",
          "slam_node": "/slam_toolbox" | None,
          "slam_state": "active" | "inactive" | None,
          "amcl_node": "/amcl" | None,
          "amcl_state": "active" | "inactive" | None,
        }
    """
    slam_node, slam_state_id = None, None
    amcl_node, amcl_state_id = None, None

    # Discover managed nodes via their /get_state service
    service_info = node.get_service_names_and_types()
    managed = [
        svc[:-len('/get_state')]
        for svc, types in service_info
        if 'lifecycle_msgs/srv/GetState' in types and svc.endswith('/get_state')
    ]

    for n in managed:
        lc_name = n.lower()
        if any(c in lc_name for c in ("slam_toolbox", "slam_tool")):
            slam_node = n
        elif "amcl" in lc_name:
            amcl_node = n

    if slam_node:
        st = _get_managed_node_state(node, slam_node, timeout)
        slam_state_id = st["state_id"] if st else None

    if amcl_node:
        st = _get_managed_node_state(node, amcl_node, timeout)
        amcl_state_id = st["state_id"] if st else None

    slam_active = (slam_state_id == _LC_ACTIVE)
    amcl_active = (amcl_state_id == _LC_ACTIVE)

    if slam_active and amcl_active:
        mode = "unknown"
    elif slam_active:
        mode = "mapping"
    elif amcl_active:
        mode = "navigation"
    else:
        mode = "mapfree"

    return {
        "mode": mode,
        "slam_node":  slam_node,
        "slam_state": _LC_STATE_NAMES.get(slam_state_id) if slam_state_id is not None else None,
        "amcl_node":  amcl_node,
        "amcl_state": _LC_STATE_NAMES.get(amcl_state_id) if amcl_state_id is not None else None,
    }


def cmd_nav2_mode_get(args):
    """Report the current navigation mode by inspecting lifecycle states.

    Checks which of slam_toolbox and amcl are in the ``active`` lifecycle
    state and infers the navigation mode:

    * ``mapfree``    — neither slam_toolbox nor amcl active
    * ``mapping``    — slam_toolbox active (building a new map)
    * ``navigation`` — amcl active (localising against a saved map)
    * ``unknown``    — both active simultaneously (misconfiguration)
    """
    timeout = getattr(args, "timeout", 5.0)

    try:
        with ros2_context():
            node = ROS2CLI()
            info = _infer_nav_mode(node, timeout)

        result: dict = {"mode": info["mode"]}
        if info["slam_node"]:
            result["slam"] = {"node": info["slam_node"], "state": info["slam_state"]}
        if info["amcl_node"]:
            result["amcl"] = {"node": info["amcl_node"], "state": info["amcl_state"]}

        if not info["slam_node"] and not info["amcl_node"]:
            result["note"] = (
                "No slam_toolbox or amcl lifecycle nodes detected. "
                "Nav2 may be running without lifecycle management, or not started. "
                "Mode assumed mapfree."
            )
        elif info["mode"] == "unknown":
            result["warning"] = (
                "Both slam_toolbox and amcl are active simultaneously — "
                "this is usually a misconfiguration. Deactivate one before proceeding."
            )

        return output(result)

    except Exception as e:
        return output({"error": str(e)})


def cmd_nav2_mode_set(args):
    """Switch the navigation mode by orchestrating lifecycle transitions.

    Valid modes:

    * ``mapfree``    — deactivate slam_toolbox and amcl (if running)
    * ``mapping``    — activate slam_toolbox; deactivate amcl
    * ``navigation`` — deactivate slam_toolbox; activate amcl (requires a
      saved map to have been loaded first with ``nav map load``)

    Activation follows the full lifecycle sequence: configure (if
    unconfigured) → activate.  Deactivation: deactivate (if active).
    Nodes that are not detected are skipped with a note.
    """
    new_mode = args.mode.lower()
    if new_mode not in ("mapfree", "mapping", "navigation"):
        return output({
            "error": f"Unknown mode '{new_mode}'",
            "hint": "Valid modes: mapfree | mapping | navigation",
        })

    timeout = getattr(args, "timeout", 10.0)

    want_slam_active = (new_mode == "mapping")
    want_amcl_active = (new_mode == "navigation")

    try:
        with ros2_context():
            node = ROS2CLI()
            info = _infer_nav_mode(node, timeout=3.0)

            actions: list[dict] = []
            errors:  list[str]  = []

            def _ensure_state(lc_node: Optional[str], currently_active: bool,
                               want_active: bool, label: str) -> None:
                if lc_node is None:
                    actions.append({"node": label, "skipped": "not detected as a lifecycle node"})
                    return

                if want_active and not currently_active:
                    st = _get_managed_node_state(node, lc_node, timeout)
                    current_id = st["state_id"] if st else 0
                    if current_id == 1:   # unconfigured → configure first
                        ok, msg = _lifecycle_transition(node, lc_node, _LC_CONFIGURE, timeout)
                        actions.append({"node": lc_node, "transition": "configure",
                                        "ok": ok, "detail": msg})
                        if not ok:
                            errors.append(msg)
                            return
                    ok, msg = _lifecycle_transition(node, lc_node, _LC_ACTIVATE, timeout)
                    actions.append({"node": lc_node, "transition": "activate",
                                    "ok": ok, "detail": msg})
                    if not ok:
                        errors.append(msg)

                elif not want_active and currently_active:
                    ok, msg = _lifecycle_transition(node, lc_node, _LC_DEACTIVATE, timeout)
                    actions.append({"node": lc_node, "transition": "deactivate",
                                    "ok": ok, "detail": msg})
                    if not ok:
                        errors.append(msg)
                else:
                    actions.append({
                        "node": lc_node,
                        "skipped": f"already {'active' if currently_active else 'inactive'}",
                    })

            _ensure_state(info["slam_node"], info["slam_state"] == "active",
                          want_slam_active, "slam_toolbox")
            _ensure_state(info["amcl_node"], info["amcl_state"] == "active",
                          want_amcl_active, "amcl")

            final_info = _infer_nav_mode(node, timeout=3.0)

        result: dict = {
            "success": not errors,
            "requested_mode": new_mode,
            "actual_mode": final_info["mode"],
            "actions": actions,
        }
        if errors:
            result["errors"] = errors
        if new_mode == "navigation" and not info["amcl_node"]:
            result["note"] = (
                "amcl node not detected — ensure Nav2 is started with amcl configured "
                "and a map is loaded via 'nav map load'."
            )
        return output(result)

    except Exception as e:
        return output({"error": str(e)})


# ---------------------------------------------------------------------------
# nav localize
# ---------------------------------------------------------------------------

def cmd_nav2_localize(args):
    """Trigger global re-localisation via AMCL.

    Calls the ``/reinitialize_global_localization`` service (standard Nav2
    empty service) which tells AMCL to spread particles uniformly across the
    map and re-estimate the robot's pose.  Use this after loading a new map
    or when the robot's pose estimate has drifted badly.

    After calling this command, drive the robot around slowly to let AMCL
    converge, or provide an explicit initial pose via ``nav2 initial-pose``.

    Returns::

        {
          "localized": true,
          "service": "/reinitialize_global_localization",
          "note": "AMCL will reinitialize particle filter..."
        }

    **Profile usage:** if the profile lists a non-standard localization
    service, pass it via ``--service``.
    """
    service_name = getattr(args, "service", None) or "/reinitialize_global_localization"
    timeout      = getattr(args, "timeout", 10.0)

    try:
        # Try to load std_srvs/srv/Empty
        srv_class = get_srv_type("std_srvs/srv/Empty") or get_srv_type("std_srvs/Empty")
        if srv_class is None:
            return output({
                "error": "Cannot load std_srvs/srv/Empty",
                "hint": "Install: sudo apt install ros-$ROS_DISTRO-std-srvs",
            })

        with ros2_context():
            node = ROS2CLI()

            # Check service exists
            service_types: list[str] = []
            for svc, types in node.get_service_names_and_types():
                if svc == service_name:
                    service_types = list(types)
                    break

            if not service_types:
                return output({
                    "error": f"Service '{service_name}' not found on the graph",
                    "hint": (
                        "Ensure AMCL is running in navigation mode. "
                        "Switch mode with: nav mode set navigation"
                    ),
                    "available_localization_services": [
                        s for s, _ in node.get_service_names_and_types()
                        if "localiz" in s.lower() or "amcl" in s.lower()
                    ][:10],
                })

            req = srv_class.Request()
            resp, err = _call_service(node, service_name, srv_class, req, timeout=timeout)
            if err:
                return output({"error": err, "service": service_name})

        return output({
            "localized": True,
            "service": service_name,
            "note": (
                "AMCL will reinitialize the particle filter across the full map. "
                "Drive the robot slowly to let it converge on the correct pose, "
                "or use 'nav2 initial-pose' to provide an estimate."
            ),
        })

    except Exception as e:
        return output({"error": str(e)})


def cmd_nav2_move_timed(args):
    """Publish velocity commands for a fixed duration then stop.

        Auto-discovers a ``cmd_vel``-style topic on the graph, preferring topics
        that have active subscribers.
    Directions map to Twist fields:
      fwd/back → linear.x (±speed m/s)
      left/right → angular.z (±speed rad/s)
    """
    blocked = _motion_blocker()
    if blocked:
        return output(blocked)
    direction = args.direction.lower()
    if direction not in ("fwd", "back", "left", "right"):
        return output({
            "error": f"Unknown direction '{direction}'",
            "hint": "Valid: fwd | back | left | right",
        })

    duration = args.duration
    speed = args.speed

    try:
        from geometry_msgs.msg import Twist, TwistStamped  # noqa: PLC0415

        with ros2_context():
            node = ROS2CLI()

            topics = node.get_topic_names_and_types()
            requested_topic = getattr(args, "topic", None)

            # Keep preference deterministic when multiple cmd_vel-like topics exist.
            # Favour the normal ingress path first, but never pick a topic with
            # zero subscribers when a subscribed option exists.
            preference_order = [
                "/cmd_vel_raw",
                "/cmd_vel",
                "/cmd_vel_smoothed",
                "/cmd_vel_presafety",
                "/cmd_vel_teleop",
                "/base_controller/cmd_vel",
            ]
            preference_rank = {name: i for i, name in enumerate(preference_order)}

            candidates = []
            for name, types in topics:
                if "cmd_vel" not in name.lower():
                    continue
                for t in types:
                    if t in ("geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"):
                        sub_count = int(node.count_subscribers(name))
                        candidates.append({
                            "topic": name,
                            "type": t,
                            "subscribers": sub_count,
                            "rank": preference_rank.get(name, len(preference_order)),
                        })

            chosen = None
            if requested_topic:
                for c in candidates:
                    if c["topic"] == requested_topic:
                        chosen = c
                        break
                if not chosen:
                    return output({
                        "error": f"Requested topic '{requested_topic}' is not a cmd_vel Twist/TwistStamped topic",
                        "available_cmd_vel_topics": [c["topic"] for c in sorted(candidates, key=lambda x: x["topic"])],
                    })
            else:
                # Prefer subscribed topics first, then preference rank.
                candidates.sort(key=lambda c: (c["subscribers"] <= 0, c["rank"], c["topic"]))
                if candidates:
                    chosen = candidates[0]

            if not chosen:
                return output({
                    "error": "No cmd_vel Twist topic found on the graph",
                    "hint": "Ensure the robot's velocity controller is running",
                })

            vel_topic = chosen["topic"]
            vel_type = chosen["type"]

            if vel_type == "geometry_msgs/msg/TwistStamped":
                pub = node.create_publisher(TwistStamped, vel_topic, 10)
                msg = TwistStamped()
                twist = msg.twist
            else:
                pub = node.create_publisher(Twist, vel_topic, 10)
                msg = Twist()
                twist = msg

            if direction == "fwd":
                twist.linear.x = speed
            elif direction == "back":
                twist.linear.x = -speed
            elif direction == "left":
                twist.angular.z = speed
            else:  # right
                twist.angular.z = -speed

            command = {"linear": {"x": float(twist.linear.x)}, "angular": {"z": float(twist.angular.z)}}
            err, guard_cfg = prepare_guard(args, command, vel_topic, vel_type)
            if err:
                return output(err)
            guard, halt, published = obstacle.CommandGuard(guard_cfg), threading.Event(), 0
            result = {"topic": vel_topic, "msg_type": vel_type, "topic_subscribers": chosen["subscribers"],
                      "direction": direction, "speed": speed, "duration_s": duration}
            try:
                try:
                    guard.arm(command, halt)
                    end = time.time() + duration
                    while time.time() < end and not halt.is_set() and not guard.poll():
                        pub.publish(msg)
                        published += 1
                        rclpy.spin_once(node, timeout_sec=0.05)
                finally:  # also on Ctrl-C / SIGTERM / estop
                    with uninterruptible():
                        _publish_zero_burst(node)
                if guard.active:
                    result["published_count"] = published
                guard.annotate(result, met=guard.tripped is None)
            finally:
                guard.close()

        return output({"moved": published > 0, **result})

    except Exception as e:
        return output({"error": str(e)})


def cmd_nav2_costmap_clear(args):
    """Clear Nav2 costmap obstacle layers to recover from false detections.

    Calls the standard Nav2 clearing services:
      local  → /local_costmap/clear_entirely_local_costmap
      global → /global_costmap/clear_entirely_global_costmap
    """
    layer = getattr(args, "layer", "both").lower()
    timeout = getattr(args, "timeout", 10.0)

    services_to_call = []
    if layer in ("local", "both"):
        services_to_call.append("/local_costmap/clear_entirely_local_costmap")
    if layer in ("global", "both"):
        services_to_call.append("/global_costmap/clear_entirely_global_costmap")

    if not services_to_call:
        return output({
            "error": f"Unknown layer '{layer}'",
            "hint": "Valid: local | global | both",
        })

    # Pre-existing bug fixed here: these services are nav2_msgs/srv/
    # ClearEntireCostmap, not std_srvs/srv/Empty — confirmed via
    # `ros2 service type /global_costmap/clear_entirely_global_costmap`.
    # A client created with the wrong type never sees the real server as
    # available (request/response type is part of the underlying DDS
    # topic name), so this always failed with "service not available"
    # despite the service genuinely running.
    srv_class = get_srv_type("nav2_msgs/srv/ClearEntireCostmap")
    if srv_class is None:
        return output({
            "error": "Cannot load nav2_msgs/srv/ClearEntireCostmap",
            "hint": "Install: sudo apt install ros-$ROS_DISTRO-nav2-msgs",
        })

    cleared = []
    errors = []

    try:
        with ros2_context():
            node = ROS2CLI()
            for svc_name in services_to_call:
                _, err = _call_service(node, svc_name, srv_class, srv_class.Request(), timeout)
                if err:
                    errors.append({"service": svc_name, "error": err})
                else:
                    cleared.append(svc_name)

        result = {
            "cleared": len(cleared) > 0,
            "layer": layer,
            "layers_cleared": cleared,
        }
        if errors:
            result["errors"] = errors
        return output(result)

    except Exception as e:
        return output({"error": str(e)})


def cmd_nav2_diagnose(args):
    """Aggregate Nav2 health: action server, localization, costmaps, goal queue."""
    timeout = getattr(args, "timeout", 5.0)  # noqa: F841 — reserved for future subscription use

    try:
        with ros2_context():
            node = ROS2CLI()
            topic_types = node.get_topic_names_and_types()
            node_names = node.get_node_names_and_namespaces()

        topic_set = {name for name, _ in topic_types}
        node_name_set = {name for name, _ in node_names}

        # 1. Nav2 action server alive — feedback topic published when BT navigator running
        nav2_ready = (_NAV2_ACTION + "/_action/feedback") in topic_set

        # 2. Localization — amcl node or amcl-related topic present
        localized = (
            any("amcl" in n for n in node_name_set)
            or any("amcl" in t for t in topic_set)
        )

        # 3. Costmaps — both local and global costmap nodes must be running
        has_local = any("local_costmap" in n for n in node_name_set)
        has_global = any("global_costmap" in n for n in node_name_set)
        costmaps_ok = has_local and has_global

        # 4. Active goals — 0 when status topic absent; None (unknown) when present
        #    (subscribing requires a live spin loop; deferred for now)
        status_topic = _NAV2_ACTION + "/_action/status"
        active_goals = None if status_topic in topic_set else 0

        output({
            "nav2_ready": nav2_ready,
            "localized": localized,
            "costmaps_ok": costmaps_ok,
            "active_goals": active_goals,
        })

    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Mission control — pause / resume / cancel / status
# ---------------------------------------------------------------------------

def _normalize_mission_steps(raw_steps):
    if isinstance(raw_steps, str):
        raw_steps = json.loads(raw_steps)
    if not isinstance(raw_steps, list) or not raw_steps:
        raise ValueError("mission steps must be a non-empty JSON list")
    steps = []
    for step in raw_steps:
        if not isinstance(step, dict):
            raise ValueError("each mission step must be a JSON object")
        step_type = str(step.get("type", "")).strip().lower()
        if not step_type:
            raise ValueError("each mission step needs a 'type'")
        steps.append(dict(step))
    return steps


def _mission_runner_command():
    return module_command("ros2skill.nav.mission")


def cmd_nav2_mission_run(args):
    """Start a detached file-backed mission runner."""
    blocked = _motion_blocker()
    if blocked:
        return output(blocked)
    mission_name = getattr(args, "name", None) or "mission"
    mission_id = getattr(args, "mission_id", None) or f"{mission_name}-{int(time.time())}"

    raw_steps = getattr(args, "steps", None)
    steps_file = getattr(args, "file", None)
    if raw_steps is None and steps_file is None:
        return output({"error": "Provide --steps or --file"})

    try:
        if steps_file:
            raw_steps = pathlib.Path(steps_file).read_text(encoding="utf-8", errors="replace")
        steps = _normalize_mission_steps(raw_steps)
    except Exception as exc:
        return output({"error": f"Invalid mission steps: {exc}"})

    state = {
        "mission_id": mission_id,
        "name": mission_name,
        "status": "queued",
        "steps": steps,
        "current_step": -1,
        "history": [],
        "created_at": time.time(),
    }
    state_path = _save_mission_state(state)
    log_path = state_path.with_suffix(".log")


    with open(log_path, "a", encoding="utf-8") as log_file:
        proc = subprocess.Popen(
            [*_mission_runner_command(), "--mission-id", mission_id],
            env=module_env(),
            stdout=log_file,
            stderr=log_file,
            start_new_session=True,
        )

    state["runner_pid"] = proc.pid
    _save_mission_state(state)

    return output({
        "started": True,
        "mission_id": mission_id,
        "mission_name": mission_name,
        "state_file": str(state_path),
        "log_file": str(log_path),
        "steps": len(steps),
        "runner_pid": proc.pid,
        "hint": "Use 'nav2 mission pause|resume|cancel|status' with the mission_id.",
    })


def _update_mission_status(mission_id: str, status: str):
    state = _load_mission_state(mission_id)
    if state is None:
        return None
    state["status"] = status
    _save_mission_state(state)
    return state


def _signal_runner(pid, signum) -> bool:
    """Send *signum* to *pid* when it really is a mission runner."""
    try:
        if pid and b"ros2skill.nav.mission" in pathlib.Path(f"/proc/{int(pid)}/cmdline").read_bytes():
            os.kill(int(pid), signum)
            return True
    except OSError:
        pass
    return False


def cmd_nav2_mission_pause(args):
    mission_id = getattr(args, "mission_id", None)
    before = _load_mission_state(mission_id) if mission_id else None
    if before is None:
        return output({"error": f"Mission '{mission_id}' not found"})
    if before.get("status") not in ("queued", "running", "paused"):
        return output({"error": f"Mission '{mission_id}' is {before.get('status')}: nothing to pause"})
    state = _update_mission_status(mission_id, "paused")
    # A step in progress is interrupted so the robot stops now; `resume` runs what is left of it.
    interrupted = before.get("status") == "running" and before.get("current_step", -1) >= 0 \
        and _signal_runner(before.get("runner_pid"), signal.SIGUSR1)
    return output({"paused": True, "step_interrupted": bool(interrupted), **_mission_summary(state)})


def cmd_nav2_mission_resume(args):
    mission_id = getattr(args, "mission_id", None)
    state = _update_mission_status(mission_id, "running") if mission_id else None
    if state is None:
        return output({"error": f"Mission '{mission_id}' not found"})
    return output({"resumed": True, **_mission_summary(state)})


def cmd_nav2_mission_cancel(args):
    mission_id = getattr(args, "mission_id", None)
    state = _load_mission_state(mission_id) if mission_id else None
    if state is None:
        return output({"error": f"Mission '{mission_id}' not found"})

    state["status"] = "canceling"
    _save_mission_state(state)

    # A live runner is signalled so the step in progress is interrupted now (its cleanup cancels the Nav2 goal and
    # zeroes the base); without this the cancel would only take effect between steps.
    pid = state.get("runner_pid")
    signalled = _signal_runner(pid, signal.SIGTERM)
    if pid and not signalled:
        try:
            os.kill(int(pid), 0)
        except OSError:
            try:
                with ros2_context():
                    node = ROS2CLI()
                    _publish_zero_burst(node)
            except Exception:
                pass

    return output({"cancel_requested": True, "runner_signalled": signalled, **_mission_summary(state)})


def cmd_nav2_mission_status(args):
    mission_id = getattr(args, "mission_id", None)
    state = _load_mission_state(mission_id) if mission_id else None
    if state is None:
        return output({"error": f"Mission '{mission_id}' not found"})
    return output({"mission": state, "summary": _mission_summary(state)})


def _pose_from_tf(parent: str, child: str, timeout: float) -> Optional[dict]:
    """The pose of *child* in *parent* from TF (``{x, y, yaw_deg, frame, source_topic}``), or None when it is not available."""
    try:
        import math as _math

        import tf2_ros
        with ros2_context():
            node = ROS2CLI()
            buffer = tf2_ros.Buffer()
            _listener = tf2_ros.TransformListener(buffer, node)
            end = time.time() + timeout
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                try:
                    t = buffer.lookup_transform(parent, child, rclpy.time.Time())
                except Exception:
                    continue
                q = t.transform.rotation
                yaw = _math.degrees(_math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
                return {"x": t.transform.translation.x, "y": t.transform.translation.y, "yaw_deg": yaw,
                        "frame": parent, "source_topic": f"tf:{parent}->{child}"}
    except Exception:
        return None
    return None


def _base_frame() -> str:
    try:
        from ros2skill.profile.profile import load_profile_summary
        return ((load_profile_summary(readonly=True) or {}).get("tf_frames") or {}).get("base_frame") or "base_footprint"
    except Exception:
        return "base_footprint"


def _profile_odom_topic() -> Optional[str]:
    """Odometry topic from the loaded profile (first fused source), or None."""
    try:
        from ros2skill.profile.profile import load_profile_summary
        from ros2skill.motion.core import live_odom_topic
        return live_odom_topic(load_profile_summary(readonly=True))
    except Exception:
        return None


def cmd_nav2_place_save(args):
    """Save the current robot pose as a named place."""
    place_name = getattr(args, "name", None)
    if not place_name:
        return output({"error": "Place name is required"})

    timeout = float(getattr(args, "timeout", 2.0) or 2.0)
    frame = getattr(args, "frame", None) or "map"
    topic_name = getattr(args, "topic", None) or ("/amcl_pose" if frame == "map" else "/odom")

    x = getattr(args, "x", None)
    y = getattr(args, "y", None)
    yaw_deg = getattr(args, "yaw", None)
    if x is None or y is None:
        pose = _current_pose_from_topic(topic_name, timeout)
        if pose is None and not getattr(args, "topic", None):
            # No AMCL: the map pose from the SLAM map's TF, else the fused (EKF) odometry in Nav2's own odom frame. The raw
            # wheel odometry is not that frame: it drifts away from it, and a place saved from it points somewhere else.
            if frame == "map":
                pose = _pose_from_tf("map", _base_frame(), timeout)
            if pose is None:
                pose = _current_pose_from_topic("/odometry/filtered", timeout)
            if pose is None:
                odom = _profile_odom_topic()
                pose = _current_pose_from_topic(odom, timeout) if odom else None
        if pose is None:
            return output({
                "error": "Could not capture current pose",
                "hint": "Provide --x/--y/--yaw explicitly or use a running /amcl_pose or odometry topic.",
            })
        x = pose["x"]
        y = pose["y"]
        yaw_deg = pose["yaw_deg"]
        frame = pose.get("frame", frame)
        topic_name = pose.get("source_topic", topic_name)

    place = {
        "name": place_name,
        "x": float(x),
        "y": float(y),
        "yaw_deg": float(yaw_deg or 0.0),
        "frame": frame,
        "source_topic": topic_name,
        "created_at": time.time(),
    }
    if getattr(args, "snapshot", False):  # a frame to look at before deciding to go there
        from ros2skill.core.snapshot import capture_frame
        shot = capture_frame(str(_place_path(place_name).with_suffix(".jpg")), timeout=timeout + 3.0)
        place["image"] = shot.get("path") if "error" not in shot else None
        if "error" in shot:
            place["image_error"] = shot["error"]
    saved_path = _save_place(place)
    return output({"saved": True, "place": place, "file": str(saved_path)})


def cmd_nav2_place_list(args):
    """List stored named places."""
    places = _list_places()
    return output({"places": places, "count": len(places), "places_dir": str(_PLACE_DIR)})


def cmd_nav2_place_go(args):
    """Navigate to a stored place."""
    blocked = _motion_blocker()
    if blocked:
        return output(blocked)
    place_name = getattr(args, "name", None)
    if not place_name:
        return output({"error": "Place name is required"})
    place = _load_place(place_name)
    if place is None:
        return output({"error": f"Place '{place_name}' not found"})

    action_name = getattr(args, "action", _NAV2_ACTION)
    timeout = float(getattr(args, "timeout", _NAV_TIMEOUT) or _NAV_TIMEOUT)
    action_class = get_action_type("nav2_msgs/action/NavigateToPose")
    if not action_class:
        return output({"error": "Cannot load nav2_msgs/action/NavigateToPose — is nav2_msgs installed and sourced?"})

    params = {"action": action_name, "x": place["x"], "y": place["y"], "yaw": place.get("yaw_deg"), "frame": place.get("frame", "map"),
              "timeout": timeout, "feedback": bool(getattr(args, "feedback", False)), "tolerance": getattr(args, "tolerance", None)}
    try:
        with ros2_context():
            out = navigate_run(ROS2CLI(), params)   # the same run as `nav2 go`: odometry check, input and battery guards
        out["place"] = place
        output(out)
    except Exception as exc:
        output({"error": str(exc)})


def cmd_nav2_place_delete(args):
    """Delete a stored place."""
    place_name = getattr(args, "name", None)
    if not place_name:
        return output({"error": "Place name is required"})
    path = _place_path(place_name)
    if not path.exists():
        return output({"error": f"Place '{place_name}' not found"})
    path.unlink()
    path.with_suffix(".jpg").unlink(missing_ok=True)
    return output({"deleted": True, "name": place_name, "file": str(path)})

#!/usr/bin/env python3
"""Closed-loop motion, shared by the CLI and the fast daemon, free of rclpy so a call served by the daemon never
imports it. Sections:

  * velocity clamping, decel-zone maths, the slow-move check, ``publish-until`` validation, the obstacle-stop setup;
  * stop conditions for a move (``ConditionTracker``);
  * one motion command at a time (``motion_lock``, ``interrupt_owner``);
  * measured braking (``braking measure|show|clear`` and the stored deceleration).
"""

import copy
import fcntl
import json
import math
import os
import re
import signal
import threading
import time
from contextlib import contextmanager
from pathlib import Path

from ros2skill.core.utils import resolve_field
from ros2skill.paths import ARTIFACTS_DIR, PRESETS_DIR

_DECEL_DEFAULTS = {
    'a_max_linear':  0.5,    # m/s²   — conservative linear accel fallback
    'a_max_angular': 1.0,    # rad/s² — conservative angular accel fallback
    'v_min_x':       0.125,  # m/s    — fine-control floor, linear x
    'v_min_y':       0.100,  # m/s    — fine-control floor, linear y
    'omega_min':     0.375,  # rad/s  — fine-control floor, angular z
}

# Param keyword groups (searched case-insensitively, first numeric match wins).
_ACCEL_KEYWORDS     = ['max_accel', 'accel_limit', 'decel_limit']
_ANG_ACCEL_KEYWORDS = ['max_ang_accel', 'ang_accel_limit', 'angular_accel_limit']
_MIN_VEL_KEYWORDS   = ['min_vel_x', 'min_vel', 'min_speed', 'speed_limit_min']
_MIN_ANG_VEL_KEYWORDS = ['min_ang_vel', 'min_angular_speed', 'min_angular_vel']


def _fetch_first_param(node, nodes_to_search, keywords, deadline):
    """Scan *nodes_to_search* for any param whose name contains a keyword.

    Returns (float_value, "node_name:param_name") or (None, "defaults").
    Stops as soon as one numeric value is found, or when *deadline* (epoch s) passes.
    """
    import rclpy
    from rcl_interfaces.srv import ListParameters, GetParameters

    for node_name in nodes_to_search:
        if time.time() >= deadline:
            break
        try:
            list_client = node.create_client(ListParameters, f"{node_name}/list_parameters")
            svc_timeout = max(0.1, min(1.0, deadline - time.time()))
            if not list_client.wait_for_service(timeout_sec=svc_timeout):
                continue

            future = list_client.call_async(ListParameters.Request())
            while time.time() < deadline and not future.done():
                rclpy.spin_once(node, timeout_sec=0.05)
            if not future.done():
                future.cancel()
                continue

            result = future.result()
            names = result.result.names if result and result.result else []
            kws_lower = [k.lower() for k in keywords]
            matched = [n for n in names if any(kw in n.lower() for kw in kws_lower)]
            if not matched:
                continue

            get_client = node.create_client(GetParameters, f"{node_name}/get_parameters")
            svc_timeout = max(0.1, min(1.0, deadline - time.time()))
            if not get_client.wait_for_service(timeout_sec=svc_timeout):
                continue

            req = GetParameters.Request()
            req.names = matched[:1]
            future2 = get_client.call_async(req)
            while time.time() < deadline and not future2.done():
                rclpy.spin_once(node, timeout_sec=0.05)
            if not future2.done():
                future2.cancel()
                continue

            values = future2.result().values if future2.result() else []
            if not values:
                continue

            pval = values[0]
            for attr in ('double_value', 'integer_value'):
                raw = getattr(pval, attr, None)
                if raw is not None and float(raw) > 0:
                    return float(raw), f"{node_name}:{matched[0]}"
        except Exception:
            continue

    return None, "defaults"


def compute_decel_params(msg_data, distance, is_rotation, is_degrees, node):
    """Auto-compute the decel zone (slow_zone) and slow_factor for publish-until.

    Uses kinematics:
      linear:   slow_zone = v_cmd² / (2 × a_max);  slow_factor = v_min / v_cmd
      rotation: slow_zone = ω_cmd² / (2 × α_max);  slow_factor = ω_min / ω_cmd

    Accel and min-vel values are fetched from live node params (2 s hard timeout).
    Falls back to _DECEL_DEFAULTS on any failure.

    Args:
        msg_data:    Parsed Twist or TwistStamped dict from the publish-until message.
        distance:    Total move in condition units (metres for linear, radians for rotation).
        is_rotation: True when using --rotate.
        is_degrees:  True when --degrees is set (affects display value in meta only).
        node:        A live ROS2CLI node to use for param service calls.

    Returns:
        (slow_zone, slow_factor, meta_dict)
        slow_zone is in condition units (metres or radians).
        meta_dict: {"auto_computed": True/False, "slow_last": X, "slow_factor": Y,
                    "params_source": "node:param" | "defaults"}
    """
    deadline = time.time() + 2.0  # hard 2-second cap for all param fetches

    # Unwrap TwistStamped → Twist
    twist = msg_data.get('twist', msg_data)
    linear  = twist.get('linear',  {})
    angular = twist.get('angular', {})

    # ------------------------------------------------------------------ rotation
    if is_rotation:
        omega_cmd = abs(angular.get('z', 0.0))
        if omega_cmd < 1e-6:
            return None, 0.25, {"auto_computed": False, "reason": "zero angular velocity"}

        try:
            node_info = node.get_node_names_and_namespaces()
            nodes_list = [f"{ns.rstrip('/')}/{n}" for n, ns in node_info]
        except Exception:
            nodes_list = []

        alpha_val, alpha_src = _fetch_first_param(node, nodes_list, _ANG_ACCEL_KEYWORDS, deadline)
        alpha_max = alpha_val if alpha_val else _DECEL_DEFAULTS['a_max_angular']

        omega_val, omega_src = _fetch_first_param(node, nodes_list, _MIN_ANG_VEL_KEYWORDS, deadline)
        omega_min = omega_val if omega_val else _DECEL_DEFAULTS['omega_min']

        # Kinematic braking distance (radians)
        raw_zone   = omega_cmd ** 2 / (2.0 * alpha_max)
        slow_zone  = max(math.radians(3.0), min(raw_zone, abs(distance) * 0.4))
        slow_factor = max(0.10, min(0.50, omega_min / omega_cmd))

        display_val  = math.degrees(slow_zone) if is_degrees else round(slow_zone, 4)
        params_source = alpha_src if alpha_src != "defaults" else omega_src

        meta = {
            "auto_computed": True,
            "slow_last":   round(display_val, 4),
            "slow_factor": round(slow_factor, 4),
            "params_source": params_source,
        }
        return slow_zone, slow_factor, meta

    # ------------------------------------------------------------------ linear
    vx = abs(linear.get('x', 0.0))
    vy = abs(linear.get('y', 0.0))

    if vx >= vy and vx > 1e-6:
        v_cmd, v_min_default, axis_kws = vx, _DECEL_DEFAULTS['v_min_x'], ['min_vel_x'] + _MIN_VEL_KEYWORDS
    elif vy > 1e-6:
        v_cmd, v_min_default, axis_kws = vy, _DECEL_DEFAULTS['v_min_y'], ['min_vel_y'] + _MIN_VEL_KEYWORDS
    else:
        return None, 0.25, {"auto_computed": False, "reason": "zero linear velocity"}

    try:
        node_info = node.get_node_names_and_namespaces()
        nodes_list = [f"{ns.rstrip('/')}/{n}" for n, ns in node_info]
    except Exception:
        nodes_list = []

    try:
        measured = load_braking()
    except Exception:
        measured = None
    if measured:  # a measured coast beats a parameter guess
        accel_val, accel_src = measured["linear_mps2"], "measured braking"
    else:
        accel_val, accel_src = _fetch_first_param(node, nodes_list, _ACCEL_KEYWORDS, deadline)
    a_max = accel_val if accel_val else _DECEL_DEFAULTS['a_max_linear']

    vmin_val, vmin_src = _fetch_first_param(node, nodes_list, axis_kws, deadline)
    v_min = vmin_val if vmin_val else v_min_default

    raw_zone  = v_cmd ** 2 / (2.0 * a_max)
    slow_zone = max(0.05, min(raw_zone, abs(distance) * 0.4))
    slow_factor = max(0.10, min(0.50, v_min / v_cmd))

    params_source = accel_src if accel_src != "defaults" else vmin_src

    meta = {
        "auto_computed": True,
        "slow_last":   round(slow_zone, 4),
        "slow_factor": round(slow_factor, 4),
        "params_source": params_source,
    }
    return slow_zone, slow_factor, meta


def scale_twist_velocity(data, scale):
    """Return a copy of a Twist or TwistStamped dict with all velocity fields multiplied by scale."""
    d = copy.deepcopy(data)
    if 'twist' in d and isinstance(d.get('twist'), dict):
        # TwistStamped: velocity nested under 'twist' key
        for top in ('linear', 'angular'):
            if top in d['twist'] and isinstance(d['twist'][top], dict):
                for ax in ('x', 'y', 'z'):
                    if ax in d['twist'][top] and isinstance(d['twist'][top][ax], (int, float)):
                        d['twist'][top][ax] = d['twist'][top][ax] * scale
    else:
        # Twist: velocity at top level
        for top in ('linear', 'angular'):
            if top in d and isinstance(d[top], dict):
                for ax in ('x', 'y', 'z'):
                    if ax in d[top] and isinstance(d[top][ax], (int, float)):
                        d[top][ax] = d[top][ax] * scale
    return d


def _has_velocity_fields(data):
    """Return True if *data* looks like a Twist or TwistStamped message dict.

    Used to gate the auto-hold zero-velocity burst so it only fires for motion
    payloads and is silently skipped for other message types.
    """
    if not isinstance(data, dict):
        return False
    if 'linear' in data or 'angular' in data:
        return True
    nested = data.get('twist')
    return isinstance(nested, dict) and ('linear' in nested or 'angular' in nested)


def _clamp_velocity(data, max_linear=None, max_ang=None):
    """Return (clamped_data, notices).

    Clips linear x/y/z to ±max_linear and angular z to ±max_ang in a Twist
    or TwistStamped dict.  Non-velocity payloads pass through unchanged.
    Both limits are optional; passing None means "no clamp on that axis".
    """
    if max_linear is None and max_ang is None:
        return data, []
    if not _has_velocity_fields(data):
        return data, []

    d = copy.deepcopy(data)
    notices = []

    def _clamp_axis(container, key, axis, limit, label):
        if container and isinstance(container.get(key), dict):
            val = container[key].get(axis)
            if isinstance(val, (int, float)) and limit is not None:
                clamped = max(-limit, min(limit, val))
                if clamped != val:
                    container[key][axis] = clamped
                    notices.append(
                        f"{label}.{axis}: {val} → {clamped} (clamped to ±{limit})"
                    )

    if 'twist' in d and isinstance(d.get('twist'), dict):
        # TwistStamped — velocity nested under 'twist'
        t = d['twist']
        for ax in ('x', 'y', 'z'):
            _clamp_axis(t, 'linear', ax, max_linear, 'twist.linear')
        _clamp_axis(t, 'angular', 'z', max_ang, 'twist.angular')
    else:
        # Twist — velocity at top level
        for ax in ('x', 'y', 'z'):
            _clamp_axis(d, 'linear', ax, max_linear, 'linear')
        _clamp_axis(d, 'angular', 'z', max_ang, 'angular')

    return d, notices


def _twist_speed(msg_dict):
    """Linear speed norm of a Twist or TwistStamped message dict."""
    body = msg_dict.get("twist") if isinstance(msg_dict.get("twist"), dict) else msg_dict
    lin = body.get("linear", {})
    return math.sqrt(sum(float(lin.get(k, 0.0)) ** 2 for k in ("x", "y", "z")))


def slow_move(distance_m, commanded_mps, duration_s, ramp_s=3.0):
    """Report a move that finished but took over twice the cruise time plus *ramp_s*: a limiter was likely slowing it."""
    if not distance_m or commanded_mps <= 0:
        return None
    expected = distance_m / commanded_mps
    if duration_s <= 2 * expected + ramp_s:
        return None
    return {"commanded_mps": round(commanded_mps, 3), "average_mps": round(distance_m / duration_s, 3),
            "expected_s": round(expected, 1), "duration_s": round(duration_s, 1),
            "hint": "finished but slowly: a limiter (collision monitor) probably cut the speed; `snapshot --only scan` shows what is close"}


FILTERED_ODOM = "/odometry/filtered"


def filtered_odom_of(summary):
    """The filtered (EKF) odometry topic the profile configures, or None."""
    summary = summary or {}
    topic = "/" + str((summary.get("odom_frame_ids") or {}).get("odom_topic") or "").lstrip("/")
    if topic.endswith("/filtered"):
        return topic
    local = summary.get("localization_config") or {}
    return FILTERED_ODOM if local.get("frequency_hz") and local.get("fused_sources") else None


def _publishes(topic, wait=1.0):
    """True when *topic* has a publisher now (daemon's warm graph first, else a short-lived node)."""
    from ros2skill.core.utils import ROS2CLI, ros2_context, try_fastd
    seen = try_fastd("topic_details", {"topic_name": topic}, timeout=2.0)
    if seen is not None and "error" not in seen:
        return bool(seen.get("publishers"))
    try:
        import rclpy
        with ros2_context():
            node = ROS2CLI("skill_odom_probe")
            end = time.time() + wait
            while time.time() < end:
                if node.count_publishers(topic):
                    return True
                rclpy.spin_once(node, timeout_sec=0.05)
    except Exception:
        pass
    return False


def live_odom_topic(summary):
    """Odometry to use now: filtered when it is being published, else the profile's raw topic."""
    if not summary:
        return None
    filtered = filtered_odom_of(summary) or FILTERED_ODOM
    return filtered if _publishes(filtered) else odom_topic_of(summary)


def odom_topic_of(summary):
    """The odometry topic a profile names: a fusion input called ``odom<N>`` (robot_localization's naming), else
    ``odom_frame_ids.odom_topic``. Never an ``imu0`` / ``pose0`` / ``twist0`` input, whatever its topic is called."""
    summary = summary or {}
    fused = (summary.get("localization_config") or {}).get("fused_sources") or {}
    named = sorted((k, v) for k, v in fused.items() if re.fullmatch(r"odom\d*", str(k)) and v)
    if named:
        return named[0][1]
    topic = (summary.get("odom_frame_ids") or {}).get("odom_topic")
    return "/" + str(topic).lstrip("/") if topic else None


def _number(args, name):
    value = getattr(args, name, None)
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def prepare_guard(args, msg_data, topic, msg_type=""):
    """Obstacle-stop setup for one velocity command, from the profile. Returns ``(error_dict, None)`` or ``(None, guard)``.

    *guard* is None when there is nothing to guard (no linear velocity), else ``obstacle.resolve``'s answer.
    A cached profile read: no ROS, no scan (unless the profile has no obstacle-sensing section yet).
    """
    from ros2skill.motion import obstacle
    until = getattr(args, "until_obstacle", False) is True
    disabled = getattr(args, "no_obstacle_stop", False) is True
    clearance = _number(args, "obstacle_stop")
    demanded = until or clearance is not None
    if disabled and demanded:
        return {"error": "--no-obstacle-stop contradicts --obstacle-stop / --until-obstacle: choose one", "blocked": True,
                "obstacle_stop_blocked": True}, None
    velocity = obstacle.twist_of(msg_data)
    moving = velocity is not None and math.hypot(velocity[0], velocity[1]) >= obstacle.MIN_LINEAR_MPS
    if not moving and not demanded:
        return None, None
    try:
        summary, overrides = {}, {}
        from ros2skill.core.safety import active_geofence
        if not disabled or active_geofence():
            from ros2skill.profile.context import guard_inputs
            summary, overrides = guard_inputs()
        guard = obstacle.resolve(
            summary, msg_data, topic, msg_type or "", overrides, clearance=clearance, radius=_number(args, "robot_radius"),
            until=until, disabled=disabled)
    except Exception as exc:  # never drive on as if there were nothing to look at
        if disabled and not until:
            return None, {"active": False, "reason": "disabled with --no-obstacle-stop"}
        guard = {"error": f"obstacle stop could not be set up: {type(exc).__name__}: {exc}", "blocked": True,
                 "obstacle_stop_blocked": True}
    if "error" in guard:
        if getattr(args, "dry_run", False) is True:   # a dry run drives nothing: say what a real run would meet
            return None, {"active": False, "would_block": True, "reason": guard["error"],
                          **({"hint": guard["hint"]} if guard.get("hint") else {})}
        return guard, None
    return None, guard


def obstacle_defaults():
    from ros2skill.motion import obstacle
    return obstacle.WAIT_CLEAR_S, obstacle.CLEAR_FOR_S


def _wait_value(args, name, default):
    value = _number(args, name)
    return default if value is None else max(0.0, min(120.0, value))


def prepare_publish_until(args):
    """Validate a ``publish-until`` request and apply the safety clamps. Returns ``(error_dict, None)`` or ``(None, plan)``.

    Pure: no ROS. Shared by the CLI and the fast daemon client so both enforce the same limits.
    """
    import json

    from ros2skill.core.safety import heartbeat_touch, validate_publish

    if not args.topic:
        return {"error": "topic argument is required"}, None
    if args.msg is None:
        return {"error": "msg argument is required"}, None
    if not args.monitor:
        return {"error": "--monitor argument is required"}, None

    rotate_angle = getattr(args, "rotate", None)
    use_degrees = getattr(args, "degrees", False)
    if rotate_angle is not None:
        if args.field:
            return {"error": "--rotate cannot be used with --field"}, None
        if args.euclidean:
            return {"error": "--rotate cannot be used with --euclidean"}, None
        if args.delta or args.above or args.below or args.equals:
            return {"error": "--rotate cannot be used with --delta, --above, --below, or --equals"}, None
        try:
            rotate_angle = float(rotate_angle)
        except (TypeError, ValueError):
            return {"error": "--rotate must be a numeric value"}, None
        if use_degrees:
            rotate_angle = math.radians(rotate_angle)
        if rotate_angle == 0:
            return {"error": "--rotate angle must be non-zero"}, None
        field_paths = ["pose.pose.orientation"]
    else:
        if not args.field:
            return {"error": "--field argument is required (or use --rotate for rotation)"}, None
        field_paths = args.field
    euclidean = getattr(args, "euclidean", False)

    if rotate_angle is None and len(field_paths) > 1 and not euclidean:
        return {"error": "Multiple --field paths require the --euclidean flag"}, None

    active = {k: v for k, v in {"delta": args.delta, "above": args.above, "below": args.below, "equals": args.equals}.items()
              if v is not None}
    if rotate_angle is None and len(active) != 1:
        return {"error": "Specify exactly one of --delta, --above, --below, --equals (or --rotate for rotation)"}, None
    if euclidean and rotate_angle is None and next(iter(active)) != "delta":
        return {"error": "--euclidean requires --delta (threshold is the Euclidean distance from start)"}, None
    operator, threshold = next(iter(active.items())) if active else (None, None)
    if euclidean and operator == "delta" and threshold <= 0:
        return {"error": "--delta must be > 0 when --euclidean is used"}, None

    if operator in ("above", "below", "equals") and not getattr(args, "allow_single_beam", False):
        beam = next((f for f in field_paths if re.search(r"(^|\.)ranges(\.|\[)\s*[+-]?\d+\s*\]?$", f)), None)
        if beam:
            return {
                "error": f"--field {beam} watches one LiDAR beam: an obstacle seen by any other beam does not stop the robot",
                "blocked": True,
                "hint": "Drive a fixed distance (--euclidean --delta N) or use a Nav2 goal. "
                        "If a single beam is really what you want, add --allow-single-beam.",
            }, None

    try:
        msg_data = json.loads(args.msg)
    except (json.JSONDecodeError, TypeError, ValueError) as e:
        return {"error": f"Invalid JSON message: {e}"}, None

    msg_data, clamp_notices = _clamp_velocity(msg_data, getattr(args, "max_vel", None), getattr(args, "max_ang", None))
    ok, safety_action, modified_msg, safety_detail = validate_publish(args.topic, msg_data, args.msg_type or "")
    if not ok:
        violations = safety_detail.get("violations", [])
        return {
            "error": "Publish-until blocked by safety validator",
            "blocked": True,
            "reason": "; ".join(violations) if isinstance(violations, list) else violations,
            "limits": safety_detail.get("limits"),
            "actual": safety_detail.get("actual"),
        }, None
    if safety_action == "cap" and isinstance(modified_msg, dict):
        msg_data = modified_msg
    violations = safety_detail.get("violations", [])
    safety_warning = ("; ".join(violations) if isinstance(violations, list) else violations) if safety_action == "warn" else None

    err, guard = prepare_guard(args, msg_data, args.topic, args.msg_type or "")
    if err:
        return err, None

    try:
        heartbeat_touch()
    except Exception:
        pass

    return None, {
        "msg_data": msg_data, "field_paths": field_paths, "euclidean": euclidean, "rotate_angle": rotate_angle,
        "use_degrees": use_degrees, "operator": operator, "threshold": threshold, "clamp_notices": clamp_notices,
        "safety_action": safety_action, "safety_warning": safety_warning, "dry_run": getattr(args, "dry_run", False),
        "guard": guard,
        "wait_clear": _wait_value(args, "wait_clear", obstacle_defaults()[0]),
        "clear_for": _wait_value(args, "clear_for", obstacle_defaults()[1]),
    }


def probe_throttle(node, publish, wait, upstream, samples=15):
    """While still commanding, compare the velocity entering the limiter node with what it passes on.

    *upstream* is the velocity-chain output topic (e.g. /cmd_vel_presafety). The node subscribed to it
    (collision monitor, smoother) is the limiter; its Twist publication is the executed command.
    *node* is the publisher's own node (a fresh node would not know the graph yet), *publish()* sends the command once
    and *wait(seconds)* lets messages arrive (an executor spin in the CLI, a sleep in the daemon). Best effort.
    Returns a dict when the limiter cut the command by more than half, else None.
    """
    from ros2skill.core.utils import get_msg_type, msg_to_dict

    subs = []
    try:
        limiter = next(iter(node.get_subscriptions_info_by_topic(upstream)), None)
        if limiter is None:
            return None
        twist_types = {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}
        downstream = [(t, ty[0]) for t, ty in node.get_publisher_names_and_types_by_node(
            limiter.node_name, limiter.node_namespace) if ty and ty[0] in twist_types and t != upstream]
        up_type = dict(node.get_topic_names_and_types()).get(upstream, [None])[0]
        if not downstream or up_type not in twist_types:
            return None
        down_topic, down_type = downstream[0]
        seen = {}
        for top, ty in ((upstream, up_type), (down_topic, down_type)):
            subs.append(node.create_subscription(get_msg_type(ty), top,
                                                 (lambda m, k=top: seen.__setitem__(k, _twist_speed(msg_to_dict(m)))), 10))
        for _ in range(samples):  # keep commanding until both subscriptions have matched and reported
            publish()
            wait(0.1)
            if len(seen) == 2:
                break
        commanded, executed = seen.get(upstream), seen.get(down_topic)
        if commanded and executed is not None and executed < 0.5 * commanded:
            return {"commanded_mps": round(commanded, 3), "executed_mps": round(executed, 3),
                    "limiter_node": limiter.node_name, "output_topic": down_topic,
                    "hint": "a node between the command and the wheels is cutting the speed "
                            "(collision monitor: obstacle close in the direction of motion)"}
    except Exception as exc:
        from ros2skill.core.utils import trace
        trace(f"throttle probe failed: {exc}")
        return None
    finally:
        for sub in subs:
            node.destroy_subscription(sub)
    return None


# ---------------------------------------------------------------------------
# Stop conditions for a move (shared by publish-until and the daemon)
# ---------------------------------------------------------------------------

def quaternion_to_yaw(q):
    """Yaw (rad) from a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class ConditionTracker:
    """Evaluates a stop condition on each odometry (or any monitored) message dict: ``update(msg_dict)``."""

    def __init__(self, field, operator, threshold, stop_event, euclidean=False, rotate=None):
        self.euclidean = euclidean
        self.rotate = rotate
        if isinstance(field, list):
            self.fields = field
            self.field = field[0]
        else:
            self.fields = [field]
            self.field = field
        self.operator = operator
        self.threshold = threshold
        self.stop_event = stop_event

        self.start_value = None
        self.current_value = None
        self.start_values = None
        self.current_values = None
        self.euclidean_distance = None

        # Rotation-specific
        self.start_yaw = None
        self.last_yaw = None
        self.accumulated_rotation = 0.0
        self.rotation_delta = None

        self.start_msg = None
        self.end_msg = None
        self.field_error = None
        self.lock = threading.Lock()

    def update(self, msg_dict):
        with self.lock:
            if self.stop_event.is_set():
                return


            if self.euclidean:
                values = []
                for fp in self.fields:
                    try:
                        v = resolve_field(msg_dict, fp)
                    except (KeyError, IndexError, TypeError) as e:
                        self.field_error = f"Field '{fp}' not found in monitor message: {e}"
                        self.stop_event.set()
                        return

                    if isinstance(v, dict):
                        numeric_children = [
                            (k, float(v[k]))
                            for k in sorted(v.keys())
                            if isinstance(v[k], (int, float))
                        ]
                        if not numeric_children:
                            self.field_error = (
                                f"Field '{fp}' resolves to a dict with no direct numeric "
                                f"sub-fields (keys: {sorted(v.keys())}). "
                                f"Specify a leaf field such as {fp}.x"
                            )
                            self.stop_event.set()
                            return
                        values.extend(val for _, val in numeric_children)
                    else:
                        try:
                            values.append(float(v))
                        except (TypeError, ValueError) as e:
                            self.field_error = f"Field '{fp}' not numeric in monitor message: {e}"
                            self.stop_event.set()
                            return

                if self.start_values is None:
                    self.start_values = values[:]
                    self.start_msg = msg_dict

                self.current_values = values
                dist = math.sqrt(
                    sum((c - s) ** 2 for c, s in zip(values, self.start_values))
                )
                self.euclidean_distance = dist

                if dist >= float(self.threshold):
                    self.end_msg = msg_dict
                    self.stop_event.set()

            elif self.rotate is not None:
                try:
                    quat = None
                    for path in ['pose.pose.orientation', 'orientation']:
                        try:
                            quat = resolve_field(msg_dict, path)
                            if quat and isinstance(quat, dict):
                                break
                        except (KeyError, IndexError, TypeError):
                            continue

                    if not quat or not isinstance(quat, dict):
                        self.field_error = "Could not find quaternion (pose.pose.orientation) in odometry message for rotation monitoring"
                        self.stop_event.set()
                        return

                    try:
                        qx = float(quat.get('x', 0))
                        qy = float(quat.get('y', 0))
                        qz = float(quat.get('z', 0))
                        qw = float(quat.get('w', 1))
                    except (TypeError, ValueError) as e:
                        self.field_error = f"Quaternion values must be numeric: {e}"
                        self.stop_event.set()
                        return

                    current_yaw = quaternion_to_yaw((qx, qy, qz, qw))

                    if self.start_yaw is None:
                        self.start_yaw = current_yaw
                        self.last_yaw = current_yaw
                        self.start_msg = msg_dict
                        return

                    step = normalize_angle(current_yaw - self.last_yaw)
                    self.accumulated_rotation += step
                    self.last_yaw = current_yaw
                    self.rotation_delta = self.accumulated_rotation

                    target = self.rotate
                    if target > 0 and self.accumulated_rotation >= target:
                        self.end_msg = msg_dict
                        self.stop_event.set()
                    elif target < 0 and self.accumulated_rotation <= target:
                        self.end_msg = msg_dict
                        self.stop_event.set()

                except Exception as e:
                    self.field_error = f"Rotation monitoring error: {e}"
                    self.stop_event.set()
                    return

            else:
                try:
                    value = resolve_field(msg_dict, self.field)
                except (KeyError, IndexError, TypeError, ValueError) as e:
                    self.field_error = f"Field '{self.field}' not found in monitor message: {e}"
                    self.stop_event.set()
                    return

                try:
                    numeric_value = float(value)
                except (TypeError, ValueError):
                    numeric_value = None

                if self.start_value is None:
                    self.start_value = value
                    self.start_msg = msg_dict

                self.current_value = value

                condition_met = False
                if self.operator == 'delta':
                    if numeric_value is not None and self.start_value is not None:
                        try:
                            delta = numeric_value - float(self.start_value)
                            thr = float(self.threshold)
                            condition_met = delta >= thr if thr >= 0 else delta <= thr
                        except (TypeError, ValueError):
                            pass
                elif self.operator == 'above':
                    if numeric_value is not None:
                        condition_met = numeric_value > float(self.threshold)
                elif self.operator == 'below':
                    if numeric_value is not None:
                        condition_met = numeric_value < float(self.threshold)
                elif self.operator == 'equals':
                    if numeric_value is not None:
                        try:
                            condition_met = abs(numeric_value - float(self.threshold)) < 1e-9
                        except (TypeError, ValueError):
                            condition_met = str(value) == str(self.threshold)
                    else:
                        condition_met = str(value) == str(self.threshold)

                if condition_met:
                    self.end_msg = msg_dict
                    self.stop_event.set()


# ---------------------------------------------------------------------------
# One motion command at a time (RULES-MOTION Rule 23, enforced in code)
# ---------------------------------------------------------------------------

# One motion command at a time (RULES-MOTION Rule 23, enforced in code).
# 
# Motion commands take a lock file holding the owner's pid. A second motion command refuses to start
# while the owner is alive; ``estop`` interrupts the owner (SIGINT, so its ``finally`` zero-velocity
# burst runs) and clears the lock. A dead owner's lock is ignored.

LOCK_PATH = ARTIFACTS_DIR / "motion.lock"

# (command, subcommand) pairs that drive the robot and must not overlap.
MOTION_COMMANDS = frozenset({
    ("topics", "publish-until"), ("topics", "publish-sequence"), ("topics", "publish-stream"), ("follow", None), ("track", None),
    ("nav2", "go"), ("nav2", "go-waypoints"), ("nav2", "rotate"), ("nav2", "move-timed"),
})


def is_motion(command, subcommand, args=None):
    """True for commands that drive the robot (``nav2 place go`` included; other place subcommands don't)."""
    if (command, subcommand) in MOTION_COMMANDS:
        return True
    return (command, subcommand) == ("nav2", "place") and getattr(args, "place_subcommand", None) == "go"


class MotionBusy(Exception):
    def __init__(self, owner):
        self.owner = owner
        super().__init__(f"another motion command is running: {owner.get('command')} (pid {owner.get('pid')})")


def _alive(pid):
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    try:  # guard against pid reuse: the owner must still be a ros2 skill process
        cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
        if cmdline:
            return b"ros2_cli" in cmdline
        # empty: a process that has only just started (its arguments are not visible yet), or a zombie
        return Path(f"/proc/{pid}/stat").read_text().rpartition(")")[2].split()[0] != "Z"
    except (OSError, IndexError):
        return True


def current_owner():
    """Return the live owner's lock info, or None."""
    try:
        info = json.loads(LOCK_PATH.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    pid = info.get("pid")
    return info if isinstance(pid, int) and pid != os.getpid() and _alive(pid) else None


_HELD = {"fd": None, "depth": 0}   # the lock this process holds (a wrapped command can call motion_lock again)


def _read_lock_info():
    try:
        info = json.loads(LOCK_PATH.read_text(encoding="utf-8"))
        return info if isinstance(info, dict) else None
    except (OSError, ValueError):
        return None


def _acquire(command):
    """Take the lock atomically: an exclusive ``flock`` the kernel drops when the holder dies, so two commands can
    never both pass. The owner file (pid, command) is what ``current_owner`` and ``stop`` read."""
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    for _ in range(5):
        fd = os.open(LOCK_PATH, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:   # held by a live process
            os.close(fd)
            raise MotionBusy(_read_lock_info() or {"command": "another motion command", "pid": None})
        try:
            same_file = os.fstat(fd).st_ino == os.stat(LOCK_PATH).st_ino
        except OSError:
            same_file = False
        if not same_file:   # the previous holder removed the file between our open and our lock: lock the new one
            os.close(fd)
            continue
        owner = current_owner()   # a lock recorded without flock (an older version) still counts while its pid is alive
        if owner:
            fcntl.flock(fd, fcntl.LOCK_UN)
            os.close(fd)
            raise MotionBusy(owner)
        os.ftruncate(fd, 0)
        os.write(fd, json.dumps({"pid": os.getpid(), "command": command, "started": time.time()}).encode("utf-8"))
        return fd
    raise MotionBusy({"command": "another motion command", "pid": None})


def _release(fd):
    try:
        info = _read_lock_info()
        if info and info.get("pid") == os.getpid():
            LOCK_PATH.unlink()   # while still holding the flock: a new file then gets a new inode
    except OSError:
        pass
    finally:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            os.close(fd)


@contextmanager
def motion_lock(command):
    if _HELD["depth"]:   # this process already holds it: a command that wraps another one
        _HELD["depth"] += 1
        try:
            yield
        finally:
            _HELD["depth"] -= 1
        return
    fd = _acquire(command)
    _HELD.update(fd=fd, depth=1)
    try:
        yield
    finally:
        _HELD.update(fd=None, depth=0)
        _release(fd)


def interrupt_owner(wait=0.0):
    """Used by stop and estop: SIGINT the running motion command (its finally block zeroes velocity), clear the lock.

    With *wait* the call returns once the command has exited (or after *wait* seconds), so that its last command cannot
    land after the caller's own zero velocity. Returns the interrupted owner's info, or None.
    """
    owner = current_owner()
    if owner:
        try:
            os.kill(owner["pid"], signal.SIGINT)
        except OSError:
            pass
        end = time.time() + wait
        while time.time() < end and _alive(owner["pid"]):
            time.sleep(0.02)
    try:
        LOCK_PATH.unlink()
    except OSError:
        pass
    return owner


# ---------------------------------------------------------------------------
# Measured braking
# ---------------------------------------------------------------------------

# ``braking``: measure how far the base coasts after the command is removed, and feed it to the slow-down zone.
# 
# ``measure`` drives short closed-loop moves with the decel zone off, then reads the coast distance past the
# stop condition. The deceleration ``v² / (2 × coast)`` is stored in ``.presets/braking.json`` and
# ``publish-until`` uses it in place of the 0.5 m/s² default. Linear motion only.

BRAKING_STORE = PRESETS_DIR / "braking.json"
_MIN_COAST_M = 0.003   # below this the coast is inside odometry noise


def load_braking():
    """The stored measurement, or None."""
    try:
        data = json.loads(BRAKING_STORE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data.get("linear_mps2"), (int, float)) and data["linear_mps2"] > 0 else None


def decel_from_coast(speed_mps, coast_m):
    """Constant deceleration that stops *speed_mps* in *coast_m*, or None when the coast is below odometry resolution."""
    if speed_mps <= 0 or coast_m < _MIN_COAST_M:
        return None
    return speed_mps ** 2 / (2.0 * coast_m)


def _measure_once(direction, distance, speed, summary, odom):
    from ros2skill.motion.plan import compile_plan, run_cli, run_plan
    plan = compile_plan(f"move {direction} {distance} m at {speed} m/s", summary, [], str(BRAKING_STORE.parent.parent / ".artifacts"))
    if plan["warnings"] or not plan["steps"]:
        return {"direction": direction, "ok": False, "error": "; ".join(plan["warnings"]) or "nothing compiled"}
    for st in plan["steps"]:  # decel zone off: the coast must be the robot's own
        st["commands"] = [c + " --slow-last 0" if c.startswith("topics publish-until") else c for c in st["commands"]]
    report = run_plan(plan, run_cli, odom)
    move = next((s for s in report["steps"] if s.get("text", "").startswith("move")), {})
    reached = (move.get("result") or {}).get("euclidean_distance")
    total = report.get("moved_m")
    if not report["ok"] or reached is None or total is None:
        why = report.get("cause") or (move.get("result") or {}).get("error")   # e.g. the obstacle stop's reason
        return {"direction": direction, "ok": False, "error": why or "the move did not finish; see `plan --run`"}
    coast = round(total - reached, 4)
    return {"direction": direction, "ok": True, "reached_m": round(reached, 4), "coast_m": coast,
            "decel_mps2": None if decel_from_coast(speed, coast) is None else round(decel_from_coast(speed, coast), 3)}


def cmd_braking(args):
    from ros2skill.core.utils import output
    sub = args.subcommand
    if sub == "show":
        return output({"braking": load_braking(), "note": "none stored: publish-until uses the 0.5 m/s² default"} if not load_braking()
                      else {"braking": load_braking()})
    if sub == "clear":
        BRAKING_STORE.unlink(missing_ok=True)
        return output({"cleared": True})
    from ros2skill.profile.profile import load_profile_summary
    from ros2skill.core.utils import ros2_context
    summary = load_profile_summary(readonly=True)
    odom = live_odom_topic(summary)
    if not summary or not odom:
        return output({"error": "braking measure needs a profile with a base velocity topic and fused odometry"})
    if not 0.1 <= args.distance <= 1.0 or not 0.05 <= args.speed <= 0.5:
        return output({"error": "use --distance 0.1-1.0 m and --speed 0.05-0.5 m/s"})
    runs = []
    with ros2_context(), motion_lock("braking measure"):
        for i in range(args.runs):  # alternate directions so the robot ends where it began
            runs.append(_measure_once("forward" if i % 2 == 0 else "back", args.distance, args.speed, summary, odom))
            if not runs[-1]["ok"]:
                break
    values = [r["decel_mps2"] for r in runs if r.get("decel_mps2")]
    result = {"runs": runs, "speed_mps": args.speed, "distance_m": args.distance}
    if not values:
        return output(dict(result, success=False, error="no run gave a usable coast distance; nothing stored"))
    stored = {"linear_mps2": round(sum(values) / len(values), 3), "speed_mps": args.speed, "samples": len(values),
              "measured_at": time.strftime("%Y-%m-%dT%H:%M:%S"), "robot": (summary.get("robot_type") or "")}
    BRAKING_STORE.parent.mkdir(parents=True, exist_ok=True)
    BRAKING_STORE.write_text(json.dumps(stored, indent=2) + "\n", encoding="utf-8")
    output(dict(result, success=True, stored=stored, zone_example_m=round(0.2 ** 2 / (2 * stored["linear_mps2"]), 3)))

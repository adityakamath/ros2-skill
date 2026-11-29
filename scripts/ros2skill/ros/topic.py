#!/usr/bin/env python3
"""ROS 2 topic commands and emergency stop."""

import copy
import json
import math
import os
import re
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_system_default, qos_profile_sensor_data, ReliabilityPolicy

from ros2skill.core.utils import (
    call_ros_service,
    ROS2CLI, get_msg_type, get_msg_error, get_msg_fields,
    msg_to_dict, dict_to_msg, output, resolve_field, _get_service_event_qos,
    resolve_output_path, ros2_context, resolve_topic_type, try_fastd, uninterruptible,
)
from ros2skill.core.safety import heartbeat_touch, validate_publish
from ros2skill.motion import obstacle
# ---------------------------------------------------------------------------
# Velocity message types used to identify velocity command topics.
VELOCITY_TYPES = {
    f"geometry_msgs{q}{t}"
    for q in ("/msg/", "/")
    for t in ("Twist", "TwistStamped")
}

# Diagnostic message types (with and without /msg/ qualifier).
DIAG_TYPES = {f"diagnostic_msgs{q}DiagnosticArray" for q in ("/msg/", "/")}

# Numeric level → human-readable name (mirrors DiagnosticStatus constants).
_DIAG_LEVEL_NAMES = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}

# Battery message types (with and without /msg/ qualifier).
BATTERY_TYPES = {f"sensor_msgs{q}BatteryState" for q in ("/msg/", "/")}

# Numeric code → human-readable name (mirrors BatteryState constants).
_BATTERY_POWER_SUPPLY_STATUS = {
    0: "UNKNOWN", 1: "CHARGING", 2: "DISCHARGING", 3: "NOT_CHARGING", 4: "FULL",
}
_BATTERY_POWER_SUPPLY_HEALTH = {
    0: "UNKNOWN", 1: "GOOD", 2: "OVERHEAT", 3: "DEAD", 4: "OVERVOLTAGE",
    5: "UNSPEC_FAILURE", 6: "COLD", 7: "WATCHDOG_TIMER_EXPIRE", 8: "SAFETY_TIMER_EXPIRE",
}
_BATTERY_POWER_SUPPLY_TECHNOLOGY = {
    0: "UNKNOWN", 1: "NIMH", 2: "LION", 3: "LIPO", 4: "LIFE", 5: "NICD", 6: "LIMN",
}


# ---------------------------------------------------------------------------
# estop
# ---------------------------------------------------------------------------

def _drop_covariance(obj):
    """Strip covariance matrices (36 zeros each) from a message dict: they dominate the output and carry no signal here."""
    if isinstance(obj, dict):
        return {k: _drop_covariance(v) for k, v in obj.items() if k != "covariance"}
    if isinstance(obj, list):
        return [_drop_covariance(v) for v in obj]
    return obj


_ESTOP_BASENAMES = ("emergency_stop", "estop", "e_stop")


def _find_estop_services(service_names_and_types, profile_service=None):
    """Return idempotent SetBool e-stop services (never Trigger toggles, which would release on a second call)."""
    found = []
    for name, types in service_names_and_types:
        base = name.rstrip("/").rsplit("/", 1)[-1]
        if "std_srvs/srv/SetBool" in types and (base in _ESTOP_BASENAMES or name == profile_service):
            found.append(name)
    return found


def _zero_msg(msg_class):
    msg = msg_class()
    target = msg.twist if hasattr(msg, "twist") else msg
    for field in (target.linear, target.angular):
        field.x = field.y = field.z = 0.0
    return msg


def _odom_speeds(msg):
    """(linear speed, |angular.z|) from an Odometry message dict."""
    twist = msg.get("twist", {}).get("twist", {})
    lin = twist.get("linear", {}) or {}
    ang = twist.get("angular", {}) or {}
    return (math.sqrt(lin.get("x", 0.0) ** 2 + lin.get("y", 0.0) ** 2 + lin.get("z", 0.0) ** 2),
            abs(ang.get("z", 0.0)))


def cmd_stop(args):
    """Routine stop: zero every velocity topic and verify. Unlike `estop` it never latches the e-stop service."""
    args.no_service = True
    if not args.topic:  # the fast daemon keeps the publishers warm; any failure falls through to the local path
        from ros2skill.fastd.motion import stop_robot
        served = stop_robot(getattr(args, "verify_odom_topic", None), getattr(args, "verify_timeout", 5.0),
                            getattr(args, "velocity_threshold", 0.01))
        if served is not None:
            return output(served)
    return cmd_estop(args)


def _estop_release(args):
    """Release an engaged e-stop once the emergency is over: nothing is moving and the robot reads stationary.

    Zero velocity goes out and is verified first (``stop``); a robot that still moves, or a motion command that is still
    running, means the emergency is not over and the service is left engaged.
    """
    import subprocess

    from ros2skill.motion.core import current_owner, odom_topic_of
    from ros2skill.paths import CLI_PATH
    from ros2skill.profile.profile import load_profile_summary

    summary = load_profile_summary(readonly=True) or {}
    service = getattr(args, "service", None) or (summary.get("estop_config") or {}).get("service_name")
    if not service:
        return output({"error": "no e-stop service known: pass --service or build the profile", "released": False})
    owner = current_owner()
    if owner:
        return output({"error": f"a motion command is still running ({owner.get('command')}, pid {owner.get('pid')}): "
                                "the emergency is not over", "released": False})
    odom = getattr(args, "verify_odom_topic", None) or odom_topic_of(summary)
    stopped = {}
    if odom:
        run = subprocess.run([sys.executable, str(CLI_PATH), "stop", "--verify-odom-topic", odom], capture_output=True, text=True)
        try:
            stopped = json.loads(run.stdout)
        except ValueError:
            stopped = {"error": run.stdout[:200] or run.stderr[:200]}
        if not stopped.get("verified_stationary"):
            return output({"error": "the robot is not confirmed stationary: the emergency is not over", "released": False,
                           "stop": {k: stopped.get(k) for k in ("verified_stationary", "verify_error", "error") if k in stopped}})
    run = subprocess.run([sys.executable, str(CLI_PATH), "services", "call", service, '{"data": false}'], capture_output=True, text=True)
    try:
        reply = json.loads(run.stdout)
    except ValueError:
        return output({"error": f"release failed: {(run.stdout or run.stderr)[:200]}", "released": False})
    released = bool(reply.get("success") and (reply.get("result") or {}).get("success", True))
    return output({"success": released, "released": released, "service": service,
                   "verified_stationary": bool(stopped.get("verified_stationary")) if odom else None,
                   "note": None if odom else "no odometry topic known: the release was not preceded by a stationary check",
                   "message": (reply.get("result") or {}).get("message")})


def cmd_estop(args):
    """Emergency stop: engage the robot's SetBool e-stop service (if any), then zero every velocity topic.

    Zeros go to *every* velocity topic, not just one: with a twist switch or mux, zeroing a single
    input does nothing while another source (e.g. Nav2) is selected.
    """
    if getattr(args, "release", False):
        return _estop_release(args)
    try:
        with ros2_context():
            node = ROS2CLI("estop")
            result = {"success": False}

            # 0. Interrupt a running motion command so it cannot keep publishing velocity.
            try:
                from ros2skill.fastd.motion import cancel_motion
                if cancel_motion():  # a move hosted by the fast daemon halts at once
                    result["interrupted"] = "fast daemon move"
            except Exception:
                pass
            try:
                from ros2skill.motion.core import interrupt_owner
                owner = interrupt_owner()
                if owner:
                    result["interrupted"] = owner.get("command")
            except Exception:
                pass

            # 1. Engage the e-stop service (SetBool data=true; idempotent).
            if not getattr(args, "no_service", False):
                try:
                    from ros2skill.profile.profile import load_profile_summary
                    profile_service = ((load_profile_summary(readonly=True) or {}).get("estop_config") or {}).get("service_name")
                except Exception:
                    profile_service = None
                services = _find_estop_services(node.get_service_names(), profile_service)
                if services:
                    from std_srvs.srv import SetBool
                    req = SetBool.Request()
                    req.data = True
                    resp, err = call_ros_service(node, SetBool, services[0], req, timeout=2.0)
                    result["estop_service"] = {
                        "service": services[0],
                        "engaged": bool(resp and resp.success),
                        **({"error": err["error"]} if err else {}),
                    }
                else:
                    result["estop_service"] = {"engaged": False, "note": "no SetBool e-stop service found; velocity zeroing only"}

            # 2. Zero every velocity topic (or just --topic).
            if args.topic:
                targets = [(n, t[0]) for n, t in node.get_topic_names() if n == args.topic and t]
                if not targets:
                    return output({
                        "error": f"Could not detect message type for topic '{args.topic}'",
                        "hint": "Ensure the topic is active and visible in the ROS graph. Use 'topics type <topic>' to inspect it."
                    })
            else:
                targets = [(n, next(t for t in types if t in VELOCITY_TYPES))
                           for n, types in node.get_topic_names() if any(t in VELOCITY_TYPES for t in types)]

            pubs = []
            for name, msg_type in targets:
                msg_class = get_msg_type(msg_type)
                if msg_class:
                    pubs.append((name, node.create_publisher(msg_class, name, 10), _zero_msg(msg_class)))
            if not pubs and not result.get("estop_service", {}).get("engaged"):
                return output({
                    "error": "Could not find a velocity command topic or an e-stop service",
                    "hint": "This command is for mobile robots only (not arms). Ensure the robot has a /cmd_vel topic."
                })

            # Subscribe to odometry first so the verify read overlaps the zero burst (matching takes a few hundred ms).
            odom_topic = getattr(args, "verify_odom_topic", None)
            subscriber = executor = None
            if odom_topic:
                odom_type = resolve_topic_type(node, odom_topic, None)
                if not odom_type:
                    result["verify_error"] = f"Could not detect message type for topic: {odom_topic}"
                else:
                    subscriber = TopicSubscriber(odom_topic, odom_type)
                    if subscriber.sub is None:
                        result["verify_error"] = f"Could not load message type: {odom_type}"
                        subscriber = None
                    else:
                        executor = rclpy.executors.SingleThreadedExecutor()
                        executor.add_node(subscriber)

            # Burst for delivery regardless of QoS/late discovery: 20 Hz, 0.25 s for a routine stop, 0.5 s for an e-stop
            for _ in range(5 if getattr(args, "no_service", False) else 10):
                for _name, pub, msg in pubs:
                    if hasattr(msg, "header"):
                        msg.header.stamp = node.get_clock().now().to_msg()
                    pub.publish(msg)
                if executor:
                    executor.spin_once(timeout_sec=0.05)
                else:
                    time.sleep(0.05)

            result.update({
                "success": True,
                "topics": [name for name, _p, _m in pubs],
                "message": "Emergency stop activated"
                           + (" (e-stop service engaged)" if result.get("estop_service", {}).get("engaged") else " (velocity zeroed only)"),
                "next": "Cancel Nav2 goals with `nav2 cancel` if navigating. Release it with `estop --release` once the emergency is over.",
            })

            # Confirm velocity reads back as zero on the same node (no second rclpy init/shutdown).
            if subscriber is not None:
                verify_timeout = getattr(args, "verify_timeout", 5.0)
                velocity_threshold = getattr(args, "velocity_threshold", 0.01)
                end_time = time.time() + verify_timeout
                odom_msg, seen = None, 0
                while time.time() < end_time:
                    with subscriber.lock:
                        msgs = subscriber.messages
                        if len(msgs) > seen:
                            odom_msg, seen = msgs[-1], len(msgs)
                    if odom_msg is not None and _odom_speeds(odom_msg)[0] <= velocity_threshold \
                            and _odom_speeds(odom_msg)[1] <= velocity_threshold:
                        break  # stationary: stop waiting (coasting wheels need a moment)
                    executor.spin_once(timeout_sec=0.1)
                subscriber.destroy_node()

                if odom_msg is None:
                    result["verify_error"] = f"Timeout after {verify_timeout}s waiting for a message on {odom_topic}"
                else:
                    linear_speed, angular_speed_z = _odom_speeds(odom_msg)
                    result["verified_stationary"] = (
                        linear_speed <= velocity_threshold and angular_speed_z <= velocity_threshold
                    )
                    result["linear_speed"] = linear_speed
                    result["angular_speed_z"] = angular_speed_z
                    pos = (odom_msg.get("pose", {}).get("pose", {}) or {}).get("position")
                    if pos:
                        result["final_position"] = {"x": round(pos.get("x", 0.0), 4), "y": round(pos.get("y", 0.0), 4)}

        output(result)
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# topics list / type / details / message
# ---------------------------------------------------------------------------

def cmd_topics_list(args):
    daemon_resp = try_fastd("list_topics", {})
    if daemon_resp is not None and "error" not in daemon_resp:
        return output(daemon_resp)
    try:
        with ros2_context():
            node = ROS2CLI()
            topics = node.get_topic_names()
            topic_list = []
            type_list = []
            for name, types in topics:
                topic_list.append(name)
                type_list.append(types[0] if types else "")
        limit = getattr(args, "limit", 0) or 0
        total = len(topic_list)
        if limit > 0 and total > limit:
            topic_list = topic_list[:limit]
            type_list = type_list[:limit]
            result = {"topics": topic_list, "types": type_list, "count": limit,
                      "total": total, "truncated": True}
        else:
            result = {"topics": topic_list, "types": type_list, "count": total}
        output(result)
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_type(args):
    daemon_resp = try_fastd("topic_type", {"topic_name": args.topic})
    if daemon_resp is not None and "error" not in daemon_resp:
        return output(daemon_resp)
    try:
        with ros2_context():
            node = ROS2CLI()
            topics = node.get_topic_names()
            result = {"topic": args.topic, "type": ""}
            for name, types in topics:
                if name == args.topic:
                    result["type"] = types[0] if types else ""
                    break
        output(result)
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_details(args):
    daemon_resp = try_fastd("topic_details", {"topic_name": args.topic})
    if daemon_resp is not None and "error" not in daemon_resp:
        return output(daemon_resp)
    try:
        with ros2_context():
            node = ROS2CLI()
            topic_types = node.get_topic_names_and_types()
            result = {"topic": args.topic, "type": "", "publishers": [], "subscribers": []}

            for name, types in topic_types:
                if name == args.topic:
                    result["type"] = types[0] if types else ""
                    break

            try:
                pub_info = node.get_publishers_info_by_topic(args.topic)
                result["publishers"] = [
                    f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in pub_info
                ]
            except Exception:
                pass

            try:
                sub_info = node.get_subscriptions_info_by_topic(args.topic)
                result["subscribers"] = [
                    f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in sub_info
                ]
            except Exception:
                pass

        output(result)
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_message(args):
    try:
        fields = get_msg_fields(args.message_type)
        output({"message_type": args.message_type, "structure": fields})
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _node_name(prefix, topic):
    """Build a unique-per-topic ROS 2 node name: skill_<prefix>_<topic_slug>."""
    slug = re.sub(r'[^a-zA-Z0-9]', '_', topic.lstrip('/')).strip('_') or 'topic'
    return f"skill_{prefix}_{slug}"


# ---------------------------------------------------------------------------
# Subscriber node
# ---------------------------------------------------------------------------

def _count_msg_bytes(d):
    """Return the byte size of a message dict as serialised JSON."""
    import json
    return len(json.dumps(d))


def _publisher_matched_qos(node, topic):
    """BEST_EFFORT sensor QoS if any publisher uses it, else system default (avoids silent drops)."""
    try:
        if any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
               for p in node.get_publishers_info_by_topic(topic)):
            return qos_profile_sensor_data
    except Exception:
        pass
    return qos_profile_system_default


class TopicSubscriber(Node):
    def __init__(self, topic, msg_type, msg_class=None, qos=None,
                 throttle_rate_ms=None, max_bytes=None):
        super().__init__(_node_name('sub', topic))
        self.msg_type = msg_type
        self.messages = []
        self.lock = threading.Lock()
        self.sub = None
        self._throttle_rate_ms = throttle_rate_ms
        self._last_received_ms = None   # wall-clock ms of last kept message
        self._max_bytes = max_bytes
        self._bytes_seen = 0

        resolved_class = msg_class if msg_class is not None else get_msg_type(msg_type)
        resolved_qos = qos if qos is not None else _publisher_matched_qos(self, topic)
        if resolved_class:
            self.sub = self.create_subscription(
                resolved_class, topic, self.callback, resolved_qos
            )

    def callback(self, msg):
        now_ms = time.time() * 1000.0
        with self.lock:
            if self._throttle_rate_ms is not None and self._last_received_ms is not None:
                elapsed = now_ms - self._last_received_ms
                if elapsed < self._throttle_rate_ms:
                    return          # drop — within throttle window
            self._last_received_ms = now_ms
            self.messages.append(msg_to_dict(msg))
            self._bytes_seen += _count_msg_bytes(self.messages[-1])


def cmd_topics_subscribe(args):
    if not args.topic:
        return output({"error": "topic argument is required"})

    throttle_rate_ms = getattr(args, "throttle_rate_ms", None)
    max_bytes = getattr(args, "max_bytes", None)

    # Fast path: persistent daemon, no rclpy.init() for this call at all.
    # Only the plain single-message case (no --duration streaming, no
    # throttle/byte-cap options) is supported by the daemon's handler —
    # anything else falls through to the normal path unchanged.
    if not args.duration and throttle_rate_ms is None and max_bytes is None:
        daemon_resp = try_fastd(
            "subscribe_once",
            {"topic": args.topic, "timeout": args.timeout, "msg_type": args.msg_type},
            timeout=args.timeout + 2.0,
        )
        if daemon_resp is not None:
            if "error" in daemon_resp:
                return output(daemon_resp)
            return output({"msg": daemon_resp["msg"]})

    try:
        with ros2_context():
            temp = ROS2CLI("temp")
            msg_type = resolve_topic_type(temp, args.topic, args.msg_type)
            temp.destroy_node()

            if not msg_type:
                return output({"error": f"Could not detect message type for topic: {args.topic}"})

            subscriber = TopicSubscriber(args.topic, msg_type,
                                         throttle_rate_ms=throttle_rate_ms,
                                         max_bytes=max_bytes)

            if subscriber.sub is None:
                return output({"error": f"Could not load message type: {msg_type}"})

            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(subscriber)

            if args.duration:
                cap = args.max_messages or 100
                end_time = time.time() + args.duration
                while (time.time() < end_time
                       and len(subscriber.messages) < cap
                       and (max_bytes is None or subscriber._bytes_seen < max_bytes)):
                    executor.spin_once(timeout_sec=0.1)

                with subscriber.lock:
                    all_received = len(subscriber.messages)
                    messages = subscriber.messages[:cap]
                    bytes_collected = subscriber._bytes_seen

                capped = all_received >= cap
                capped_bytes = max_bytes is not None and bytes_collected >= max_bytes
                messages_dropped = max(0, all_received - len(messages))
                out = {
                    "topic": args.topic,
                    "collected_count": len(messages),
                    "capped": capped,
                    "messages_dropped": messages_dropped,
                    "bytes_collected": bytes_collected,
                    "capped_bytes": capped_bytes,
                    "messages": messages,
                }
                if throttle_rate_ms is not None:
                    out["throttle_rate_ms"] = throttle_rate_ms
                output(out)
            else:
                timeout_sec = args.timeout
                end_time = time.time() + timeout_sec

                while time.time() < end_time:
                    executor.spin_once(timeout_sec=0.1)
                    with subscriber.lock:
                        if subscriber.messages:
                            output({"msg": subscriber.messages[0]})
                            return

                output({"error": "Timeout waiting for message"})
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_echo_once(args):
    """Subscribe to a topic and return the first message received, then exit.

    Unlike `subscribe`, this command exits immediately after the first message
    instead of continuing to collect. Useful for quick one-shot introspection
    without having to specify --max-messages or short durations.
    """
    if not args.topic:
        return output({"error": "topic argument is required"})

    try:
        with ros2_context():
            temp = ROS2CLI("temp")
            msg_type = resolve_topic_type(temp, args.topic, getattr(args, 'msg_type', None))
            temp.destroy_node()

            if not msg_type:
                return output({"error": f"Could not detect message type for topic: {args.topic}"})

            subscriber = TopicSubscriber(args.topic, msg_type)
            if subscriber.sub is None:
                return output({"error": f"Could not load message type: {msg_type}"})

            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(subscriber)

            timeout_sec = getattr(args, 'timeout', 5.0)
            end_time = time.time() + timeout_sec

            while time.time() < end_time:
                executor.spin_once(timeout_sec=0.1)
                with subscriber.lock:
                    if subscriber.messages:
                        output({"topic": args.topic, "type": msg_type, "msg": subscriber.messages[0]})
                        return

            output({"error": f"Timeout after {timeout_sec}s — no message received on {args.topic}"})
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Publisher node
# ---------------------------------------------------------------------------

class _StampingPublisher:
    """Publisher proxy that fills a zero header stamp with the current time.

    A payload like {"header": {"stamp": {"sec": 0}}} is the natural way to write a TwistStamped, but
    controllers warn about (or drop) zero-stamped commands.
    """

    def __init__(self, pub, node):
        self._pub, self._node = pub, node

    def publish(self, msg):
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if stamp is not None and stamp.sec == 0 and stamp.nanosec == 0:
            msg.header.stamp = self._node.get_clock().now().to_msg()
        self._pub.publish(msg)

    def __getattr__(self, name):
        return getattr(self._pub, name)


class TopicPublisher(Node):
    def __init__(self, topic, msg_type):
        super().__init__(_node_name('pub', topic))
        self.topic = topic
        self.msg_type = msg_type
        self.pub = None

        msg_class = get_msg_type(msg_type)
        if msg_class:
            self.pub = _StampingPublisher(self.create_publisher(msg_class, topic, qos_profile_system_default), self)


# ---------------------------------------------------------------------------
# Condition monitor node (for publish-until)
# ---------------------------------------------------------------------------



# ---------------------------------------------------------------------------
# Dynamic decel-zone computation
# ---------------------------------------------------------------------------

# Per-axis fallback minimums (fine-control floor) and accel defaults.
from ros2skill.motion.core import (  # noqa: E402,F401  (re-exported)
    ConditionTracker, normalize_angle, quaternion_to_yaw,
    prepare_guard, prepare_publish_until, probe_throttle,
    _ACCEL_KEYWORDS, _ANG_ACCEL_KEYWORDS, _DECEL_DEFAULTS, _MIN_ANG_VEL_KEYWORDS, _MIN_VEL_KEYWORDS, _clamp_velocity,
    _fetch_first_param, _has_velocity_fields, _twist_speed, compute_decel_params, scale_twist_velocity, slow_move,
)


class ConditionMonitor(Node):
    """Subscriber node that feeds every incoming message to the shared ConditionTracker logic."""

    update = ConditionTracker.update  # borrowed, not inherited: Node may be a stand-in without a usable metaclass

    def __init__(self, topic, msg_type, field, operator, threshold, stop_event,
                 euclidean=False, rotate=None):
        Node.__init__(self, _node_name('mon', topic))
        ConditionTracker.__init__(self, field, operator, threshold, stop_event, euclidean=euclidean, rotate=rotate)
        self.sub = None

        msg_class = get_msg_type(msg_type)
        if msg_class:
            qos = _publisher_matched_qos(self, topic)
            self.sub = self.create_subscription(msg_class, topic, self.callback, qos)

    def callback(self, msg):
        self.update(msg_to_dict(msg))


# ---------------------------------------------------------------------------
# Hz monitor node
# ---------------------------------------------------------------------------

class HzMonitor(Node):
    """Subscriber that measures the publish rate of a topic."""

    def __init__(self, topic, msg_type, window, done_event):
        super().__init__('hz_monitor')
        self.window = window
        self.done_event = done_event
        self.timestamps = []
        self.lock = threading.Lock()
        self.sub = None

        msg_class = get_msg_type(msg_type)
        if msg_class:
            self.sub = self.create_subscription(
                msg_class, topic, self._callback, _publisher_matched_qos(self, topic)
            )

    def _callback(self, msg):
        with self.lock:
            if self.done_event.is_set():
                return
            self.timestamps.append(time.time())
            if len(self.timestamps) >= self.window + 1:
                self.done_event.set()


# ---------------------------------------------------------------------------
# topics publish
# ---------------------------------------------------------------------------

def _zero_burst(publisher, msg_class, msg_data, count=4):
    """Command zero velocity a few times. Committed: a second Ctrl-C must not cut the stop short."""
    try:
        zero_msg = dict_to_msg(msg_class, scale_twist_velocity(msg_data, 0.0))
        with uninterruptible():
            for _ in range(count):
                publisher.pub.publish(zero_msg)
                time.sleep(0.05)
    except Exception:
        pass

def cmd_topics_publish(args):
    if not args.topic:
        return output({"error": "topic argument is required"})
    if args.msg is None:
        return output({"error": "msg argument is required"})

    try:
        msg_data = json.loads(args.msg)
    except (json.JSONDecodeError, TypeError, ValueError) as e:
        return output({"error": f"Invalid JSON message: {e}"})

    max_vel = getattr(args, 'max_vel', None)
    max_ang = getattr(args, 'max_ang', None)
    msg_data, clamp_notices = _clamp_velocity(msg_data, max_vel, max_ang)

    ok, safety_action, modified_msg, safety_detail = validate_publish(
        args.topic, msg_data, args.msg_type or ""
    )
    if not ok:
        return output({
            "error": "Publish blocked by safety validator",
            "blocked": True,
            "reason": "; ".join(safety_detail.get("violations", [])) if isinstance(safety_detail.get("violations"), list) else safety_detail.get("violations"),
            "limits": safety_detail.get("limits"),
            "actual": safety_detail.get("actual"),
        })
    if safety_action == "cap" and isinstance(modified_msg, dict):
        msg_data = modified_msg
    safety_warning = "; ".join(safety_detail.get("violations", [])) if safety_action == "warn" else None
    err, guard_cfg = prepare_guard(args, msg_data, args.topic, args.msg_type or "")
    if err:
        return output(err)

    try:
        heartbeat_touch()
    except Exception:
        pass

    dry_run = getattr(args, 'dry_run', False)
    guard = obstacle.CommandGuard(guard_cfg)

    try:
        with ros2_context(), guard:   # the guard closes while ROS is still up
            topic = args.topic
            temp_node = ROS2CLI("temp")
            msg_type = resolve_topic_type(temp_node, topic, args.msg_type)
            temp_node.destroy_node()

            if not msg_type:
                return output({"error": f"Could not detect message type for topic: {topic}. Use --msg-type to specify."})

            msg_class = get_msg_type(msg_type)
            if not msg_class:
                return output(get_msg_error(msg_type))

            if dry_run:
                result = {"dry_run": True, "topic": topic, "msg_type": msg_type, "payload": msg_data}
                if clamp_notices:
                    result["velocity_clamped"] = clamp_notices
                if safety_action == "cap":
                    result["safety_capped"] = True
                if safety_warning:
                    result["safety_warning"] = safety_warning
                if guard_cfg:
                    result["obstacle_stop"] = guard_cfg
                return output(result)

            publisher = TopicPublisher(topic, msg_type)

            if publisher.pub is None:
                return output({"error": f"Failed to create publisher for {msg_type}"})

            msg = dict_to_msg(msg_class, msg_data)

            rate = getattr(args, "rate", None) or 10.0
            duration = getattr(args, "duration", None) or getattr(args, "timeout", None)
            interval = 1.0 / rate

            if duration and duration > 0:
                published = 0
                interval = min(interval, guard.interval_cap)
                halt = threading.Event()   # set by the obstacle guard the moment it sees a reason to stop
                stopped_by = "timeout"
                start_time = time.time()
                try:
                    guard.arm(msg_data, halt)
                    start_time = time.time()
                    end_time = start_time + duration
                    while time.time() < end_time and not halt.is_set() and not guard.poll():
                        publisher.pub.publish(msg)
                        published += 1
                        remaining = end_time - time.time()
                        if remaining > 0:
                            halt.wait(min(interval, remaining))
                except KeyboardInterrupt:
                    stopped_by = "keyboard_interrupt"
                finally:
                    if guard.active:   # a guarded velocity command ends with the base commanded to stop
                        _zero_burst(publisher, msg_class, msg_data)
                elapsed = round(time.time() - start_time, 3)
                result = {"success": True, "topic": topic, "msg_type": msg_type,
                          "duration": elapsed, "rate": rate, "published_count": published,
                          "stopped_by": stopped_by}
                if clamp_notices:
                    result["velocity_clamped"] = clamp_notices
                if safety_action == "cap":
                    result["safety_capped"] = True
                if safety_warning:
                    result["safety_warning"] = safety_warning
                output(guard.annotate(result, met=guard.tripped is None))
            else:
                halt = threading.Event()
                if guard.arm(msg_data, halt):
                    _zero_burst(publisher, msg_class, msg_data)
                    return output(guard.annotate({"success": False, "topic": topic, "msg_type": msg_type,
                                                  "published_count": 0}))
                if guard.active:   # one velocity message is watched briefly and then withdrawn, never left latched
                    try:
                        publisher.pub.publish(msg)
                        end_time = time.time() + obstacle.ONE_SHOT_S
                        while time.time() < end_time and not halt.is_set() and not guard.poll():
                            halt.wait(0.05)
                    finally:
                        _zero_burst(publisher, msg_class, msg_data)
                else:
                    publisher.pub.publish(msg)
                    time.sleep(0.1)
                result = {"success": True, "topic": topic, "msg_type": msg_type}
                if guard.active:
                    result["note"] = (f"single velocity message: zeroed after {obstacle.ONE_SHOT_S} s; "
                                      "use --duration to drive longer")
                if clamp_notices:
                    result["velocity_clamped"] = clamp_notices
                if safety_action == "cap":
                    result["safety_capped"] = True
                if safety_warning:
                    result["safety_warning"] = safety_warning
                output(guard.annotate(result, met=guard.tripped is None))
    except Exception as e:
        output({"error": str(e)})
    finally:
        guard.close()


def cmd_topics_publish_sequence(args):
    if not args.topic:
        return output({"error": "topic argument is required"})
    if args.messages is None:
        return output({"error": "messages argument is required"})
    if args.durations is None:
        return output({"error": "durations argument is required"})

    try:
        messages = json.loads(args.messages)
        durations = json.loads(args.durations)
    except (json.JSONDecodeError, TypeError, ValueError) as e:
        return output({"error": f"Invalid JSON: {e}"})
    if len(messages) != len(durations):
        return output({"error": "messages and durations must have same length"})

    dry_run = getattr(args, 'dry_run', False)

    try:
        heartbeat_touch()
    except Exception:
        pass

    guard = obstacle.CommandGuard(None)

    try:
        with ros2_context(), guard:   # the guard closes while ROS is still up
            topic = args.topic
            temp_node = ROS2CLI("temp")
            msg_type = resolve_topic_type(temp_node, topic, args.msg_type)
            temp_node.destroy_node()

            if not msg_type:
                return output({"error": f"Could not detect message type for topic: {topic}. Use --msg-type to specify."})

            msg_class = get_msg_type(msg_type)
            if not msg_class:
                return output(get_msg_error(msg_type))

            if dry_run:
                max_vel = getattr(args, 'max_vel', None)
                max_ang = getattr(args, 'max_ang', None)
                clamped = [_clamp_velocity(m, max_vel, max_ang)[0] for m in messages]
                checked = []
                for idx, payload in enumerate(clamped):
                    ok, action, modified_msg, detail = validate_publish(topic, payload, msg_type)
                    if not ok:
                        return output({
                            "error": f"Publish sequence blocked at message index {idx}",
                            "blocked": True,
                            "index": idx,
                            "reason": "; ".join(detail.get("violations", [])) if isinstance(detail.get("violations"), list) else detail.get("violations"),
                            "limits": detail.get("limits"),
                            "actual": detail.get("actual"),
                        })
                    checked.append(modified_msg if action == "cap" and isinstance(modified_msg, dict) else payload)
                return output({"dry_run": True, "topic": topic, "msg_type": msg_type,
                               "steps": [{"payload": m, "duration": d} for m, d in zip(checked, durations)]})

            publisher = TopicPublisher(topic, msg_type)

            if publisher.pub is None:
                return output({"error": f"Failed to create publisher for {msg_type}"})

            rate = getattr(args, "rate", None) or 10.0
            interval = 1.0 / rate

            max_vel = getattr(args, 'max_vel', None)
            max_ang = getattr(args, 'max_ang', None)
            all_clamp_notices = []
            any_safety_capped = False
            safety_warnings = []

            staged_messages = []
            for idx, raw_msg in enumerate(messages):
                candidate, clamp_notices = _clamp_velocity(raw_msg, max_vel, max_ang)
                all_clamp_notices.extend(clamp_notices)
                ok, action, modified_msg, detail = validate_publish(topic, candidate, msg_type)
                if not ok:
                    return output({
                        "error": f"Publish sequence blocked at message index {idx}",
                        "blocked": True,
                        "index": idx,
                        "reason": "; ".join(detail.get("violations", [])) if isinstance(detail.get("violations"), list) else detail.get("violations"),
                        "limits": detail.get("limits"),
                        "actual": detail.get("actual"),
                    })
                if action == "cap" and isinstance(modified_msg, dict):
                    candidate = modified_msg
                    any_safety_capped = True
                elif action == "warn":
                    warn = "; ".join(detail.get("violations", [])) if isinstance(detail.get("violations"), list) else detail.get("violations")
                    if warn:
                        safety_warnings.append(str(warn))
                staged_messages.append(candidate)

            step_guards = []   # resolved before anything moves, so a refusal never leaves the sequence half run
            for idx, candidate in enumerate(staged_messages):
                err, step_cfg = prepare_guard(args, candidate, topic, msg_type)
                if err:
                    return output(dict(err, index=idx))
                step_guards.append(step_cfg)
            inactive = next((c for c in step_guards if c and not c.get("active")), None)

            stopped_at = None
            total_published = 0
            last_velocity = None   # the last velocity command that went out: what a stop has to withdraw
            try:
                for idx, (msg_data, dur) in enumerate(zip(staged_messages, durations)):
                    msg = dict_to_msg(msg_class, msg_data)
                    previous = staged_messages[idx - 1] if idx else None

                    def hold(previous=previous):   # the next step needs a look first: do not coast on the last one
                        if previous is not None and _has_velocity_fields(previous):
                            _zero_burst(publisher, msg_class, previous, count=1)

                    if guard.tripped:   # seen after the previous step's last look
                        stopped_at = idx
                        break
                    halt = threading.Event()
                    if guard.arm(msg_data, halt, cfg=step_guards[idx], on_wait=hold):
                        stopped_at = idx
                        break
                    step_interval = interval
                    if step_guards[idx] and step_guards[idx].get("active"):
                        step_interval = min(interval, obstacle.MAX_PUBLISH_INTERVAL_S)
                    if _has_velocity_fields(msg_data):
                        last_velocity = msg_data
                    if dur > 0:
                        end_time = time.time() + dur
                        while time.time() < end_time:
                            if halt.is_set() or guard.poll():
                                stopped_at = idx
                                break
                            publisher.pub.publish(msg)
                            total_published += 1
                            remaining = end_time - time.time()
                            if remaining > 0:
                                halt.wait(min(step_interval, remaining))
                        if stopped_at is not None:
                            break
                    else:
                        publisher.pub.publish(msg)
                        total_published += 1
            finally:
                # Auto-hold: zero-velocity burst on any exit path (normal completion,
                # exception, or KeyboardInterrupt). Applies only to Twist / TwistStamped
                # payloads; silently skipped for other message types so non-motion
                # sequences are unaffected.
                if last_velocity is not None:
                    _zero_burst(publisher, msg_class, last_velocity, count=3)

            result = {"success": True, "published_count": total_published, "topic": topic,
                      "rate": rate}
            if all_clamp_notices:
                # Deduplicate while preserving order
                seen = set()
                unique_notices = [n for n in all_clamp_notices if not (n in seen or seen.add(n))]
                result["velocity_clamped"] = unique_notices
            if any_safety_capped:
                result["safety_capped"] = True
            if safety_warnings:
                seen = set()
                result["safety_warning"] = "; ".join([w for w in safety_warnings if not (w in seen or seen.add(w))])
            if stopped_at is not None:
                result["stopped_at_index"] = stopped_at
            if guard.host is not None:
                guard.annotate(result, met=stopped_at is None)
            elif inactive:
                obstacle.annotate(result, inactive)
            output(result)
    except Exception as e:
        output({"error": str(e)})
    finally:
        guard.close()


def cmd_topics_publish_stream(args):
    """Publish velocity commands as they arrive on stdin, at a steady rate: smooth, closed-loop control from outside.

    One JSON object per line: ``{"vx": m/s, "vy": m/s, "wz": rad/s}``. The latest command is repeated every tick. It
    carries everything a one-shot publish has: clamping to ``--max-vel`` / ``--max-ang``, the safety validator, the
    obstacle stop (linear motion is cut, turning continues, and it resumes when the way clears), one motion command at a
    time, and `estop`. A command older than ``--idle-timeout`` counts as zero, so a controller that dies stops the
    robot; so does end of input, ``--duration``, or an error. Events (blocked / clear) go to stderr as JSON lines.
    """
    import select

    if not args.topic:
        return output({"error": "topic argument is required"})
    if args.max_vel is None or args.max_ang is None:
        return output({"error": "--max-vel and --max-ang are required for a stream (take them from the profile's limits)"})
    rate = float(args.rate or 20.0)
    period = 1.0 / rate
    err, guard_cfg = prepare_guard(args, {"linear": {"x": float(args.max_vel), "y": 0.0, "z": 0.0}, "angular": {"z": 0.0}},
                                   args.topic, args.msg_type or "")
    if err:
        return output(err)
    try:
        heartbeat_touch()
    except Exception:
        pass
    guard = obstacle.CommandGuard(guard_cfg)
    try:
        with ros2_context(), guard:
            temp_node = ROS2CLI("temp")
            msg_type = resolve_topic_type(temp_node, args.topic, args.msg_type)
            temp_node.destroy_node()
            if not msg_type or not obstacle.is_twist_type(msg_type):
                return output({"error": f"publish-stream needs a Twist or TwistStamped topic, got {msg_type}"})
            msg_class = get_msg_type(msg_type)
            publisher = TopicPublisher(args.topic, msg_type)
            if publisher.pub is None:
                return output({"error": f"Failed to create publisher for {msg_type}"})
            stamped = msg_type.endswith("TwistStamped")

            def payload(vx, vy, wz):
                twist = {"linear": {"x": vx, "y": vy, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": wz}}
                return {"header": {"stamp": {"sec": 0}, "frame_id": ""}, "twist": twist} if stamped else twist

            def event(**fields):
                print(json.dumps(fields), file=sys.stderr, flush=True)

            command, armed, blocked, buffer, last_arm = (0.0, 0.0, 0.0), None, None, "", 0.0
            last_command_at, ticks, blocked_ticks, ended = time.time(), 0, 0, "duration"
            deadline = time.time() + float(args.duration or 60.0)
            last_sent = payload(0.0, 0.0, 0.0)
            try:
                while time.time() < deadline:
                    tick = time.time()
                    if select.select([sys.stdin], [], [], 0)[0]:
                        chunk = os.read(sys.stdin.fileno(), 65536)
                        if not chunk:
                            ended = "end of input"
                            break
                        buffer += chunk.decode("utf-8", "replace")
                        *lines, buffer = buffer.split("\n")
                        for line in lines:
                            try:
                                got = json.loads(line)
                                command = (float(got.get("vx", 0.0)), float(got.get("vy", 0.0)), float(got.get("wz", 0.0)))
                                last_command_at = tick
                            except (ValueError, TypeError, AttributeError):
                                event(event="ignored", line=line[:80])
                    if tick - last_command_at > float(args.idle_timeout):
                        command = (0.0, 0.0, 0.0)
                    data, _notes = _clamp_velocity(payload(*command), args.max_vel, args.max_ang)
                    ok, action, modified, _detail = validate_publish(args.topic, data, msg_type)
                    if not ok:
                        data = payload(0.0, 0.0, 0.0)
                    elif action == "cap" and isinstance(modified, dict):
                        data = modified
                    body = data.get("twist", data)
                    vx, vy, wz = body["linear"]["x"], body["linear"]["y"], body["angular"]["z"]
                    if guard.active and math.hypot(vx, vy) >= 1e-3:
                        moved = armed is None or max(abs(vx - armed[0]), abs(vy - armed[1])) > 0.03 or abs(wz - armed[2]) > 0.15
                        rearm = moved or (blocked and tick - last_arm > 0.5)   # arm() may wait for sensors: not on every blocked tick
                        if rearm:
                            last_arm = tick
                            if armed is not None and vx * armed[0] + vy * armed[1] < 0:   # reversing: withdraw the old command while arm() waits
                                publisher.pub.publish(dict_to_msg(msg_class, payload(0.0, 0.0, 0.0)))
                        trip = guard.arm(data, threading.Event()) if rearm else guard.poll()
                        if trip:
                            if not blocked:
                                event(event="blocked", stopped_by=trip["stopped_by"], obstacle=trip["obstacle"])
                            blocked, armed = trip, None
                            body["linear"]["x"] = body["linear"]["y"] = 0.0   # turning goes on, driving does not
                        else:
                            if blocked:
                                event(event="clear")
                            blocked = None
                            if rearm:
                                armed = (vx, vy, wz)   # what the guard evaluated: a slow ramp must not drag it along
                    elif guard.active and armed is not None:
                        guard.pause()
                        armed = blocked = None
                    blocked_ticks += 1 if blocked else 0
                    last_sent = data
                    publisher.pub.publish(dict_to_msg(msg_class, data))
                    ticks += 1
                    time.sleep(max(0.0, period - (time.time() - tick)))
            finally:
                _zero_burst(publisher, msg_class, last_sent)
            result = {"success": True, "ended_by": ended, "published_count": ticks, "blocked_ticks": blocked_ticks,
                      "rate_hz": rate}
            output(guard.annotate(result, met=True) if guard.host is not None else result)
    except KeyboardInterrupt:
        output({"success": False, "cancelled": True, "error": "interrupted: velocity zeroed"})
    except Exception as e:
        output({"error": str(e)})
    finally:
        guard.close()


def cmd_topics_publish_until(args):
    """Publish to a topic until a condition on a monitor topic is met."""
    err, plan = prepare_publish_until(args)
    if err:
        return output(err)
    msg_data, field_paths, euclidean = plan["msg_data"], plan["field_paths"], plan["euclidean"]
    rotate_angle, use_degrees = plan["rotate_angle"], plan["use_degrees"]
    operator, threshold = plan["operator"], plan["threshold"]
    clamp_notices, safety_action, safety_warning = plan["clamp_notices"], plan["safety_action"], plan["safety_warning"]
    dry_run = plan["dry_run"]

    from ros2skill.fastd.motion import try_publish_until
    served = try_publish_until(args, plan)
    if served is not None:
        return output(served)

    guard = obstacle.CommandGuard(plan.get("guard"))
    try:
        from ros2skill.core.utils import trace
        trace('publish-until: validated')
        with ros2_context(), guard:   # the guard closes while ROS is still up
            pub_msg_type, mon_msg_type = args.msg_type, args.monitor_msg_type
            if not (pub_msg_type and mon_msg_type):  # both types given (plan passes them): no discovery node
                temp_node = ROS2CLI("temp")
                pub_msg_type = resolve_topic_type(temp_node, args.topic, pub_msg_type)
                mon_msg_type = resolve_topic_type(temp_node, args.monitor, mon_msg_type)
                temp_node.destroy_node()

            if not pub_msg_type:
                return output({"error": f"Could not detect message type for topic: {args.topic}. Use --msg-type."})
            if not mon_msg_type:
                return output({"error": f"Could not detect message type for monitor topic: {args.monitor}. Use --monitor-msg-type."})

            if dry_run:
                result = {"dry_run": True, "topic": args.topic, "msg_type": pub_msg_type,
                          "payload": msg_data, "monitor": args.monitor, "monitor_msg_type": mon_msg_type}
                if clamp_notices:
                    result["velocity_clamped"] = clamp_notices
                if safety_action == "cap":
                    result["safety_capped"] = True
                if safety_warning:
                    result["safety_warning"] = safety_warning
                if plan.get("guard"):
                    result["obstacle_stop"] = plan["guard"]
                return output(result)

            pub_msg_class = get_msg_type(pub_msg_type)
            if not pub_msg_class:
                return output(get_msg_error(pub_msg_type))

            stop_event = threading.Event()
            publisher = TopicPublisher(args.topic, pub_msg_type)
            monitor = ConditionMonitor(
                args.monitor, mon_msg_type,
                field_paths if euclidean else field_paths[0],
                operator, threshold, stop_event,
                euclidean=euclidean,
                rotate=rotate_angle,
            )

            if publisher.pub is None:
                return output({"error": f"Failed to create publisher for {pub_msg_type}"})
            if monitor.sub is None:
                return output({"error": f"Could not load monitor message type: {mon_msg_type}"})

            trace('publish-until: pub/monitor created')
            msg = dict_to_msg(pub_msg_class, msg_data)

            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(publisher)
            executor.add_node(monitor)

            rate = args.rate or 10.0
            timeout = args.timeout
            interval = 1.0 / rate
            start_time = time.time()
            published_count = 0

            # Deceleration zone: auto-compute from kinematics, or use manual --slow-last override.
            slow_last_arg = getattr(args, 'slow_last', None)
            slow_factor   = max(0.0, min(1.0, getattr(args, 'slow_factor', 0.25)))
            slow_zone     = None
            decel_meta    = {"auto_computed": False}

            if slow_last_arg is not None:
                # Manual override: resolve to condition units (radians for --rotate --degrees).
                slow_zone = (
                    math.radians(slow_last_arg)
                    if (rotate_angle is not None and use_degrees)
                    else float(slow_last_arg)
                )
            else:
                # Auto-compute: derive slow_zone and slow_factor from commanded velocity + params.
                condition_distance = (
                    abs(rotate_angle) if rotate_angle is not None
                    else float(threshold) if threshold is not None else 0.0
                )
                # Path A (profile loaded): no live parameter sweep (it costs ~2 s and finds nothing on most robots).
                try:
                    from ros2skill.profile.profile import load_profile_summary
                    path_a = bool(load_profile_summary(readonly=True))
                except Exception:
                    path_a = False
                param_node = None if path_a else ROS2CLI("decel_probe")
                try:
                    auto_zone, auto_factor, decel_meta = compute_decel_params(
                        msg_data,
                        distance=condition_distance,
                        is_rotation=(rotate_angle is not None),
                        is_degrees=use_degrees,
                        node=param_node,
                    )
                finally:
                    if param_node is not None:
                        param_node.destroy_node()

                if auto_zone is not None:
                    slow_zone   = auto_zone
                    slow_factor = auto_factor

            from ros2skill.core.utils import trace
            trace('publish-until: first publish')
            throttle = None
            interval = min(interval, guard.interval_cap)
            try:
                guard.arm(msg_data, stop_event)   # nothing is published until a sensor has looked along the path
                start_time = time.time()
                while not stop_event.is_set():
                    if timeout and (time.time() - start_time) >= timeout:
                        break
                    if guard.poll():
                        break

                    publish_msg = msg
                    if slow_zone is not None and slow_zone > 0:
                        with monitor.lock:
                            if rotate_angle is not None:
                                remaining = max(0.0, abs(rotate_angle) - abs(monitor.accumulated_rotation or 0.0))
                            elif euclidean:
                                remaining = max(0.0, float(threshold) - (monitor.euclidean_distance or 0.0))
                            elif operator == 'delta' and monitor.start_value is not None and monitor.current_value is not None:
                                try:
                                    remaining = max(0.0, abs(float(threshold)) - abs(float(monitor.current_value) - float(monitor.start_value)))
                                except (TypeError, ValueError):
                                    remaining = None
                            else:
                                remaining = None

                        if remaining is not None and remaining < slow_zone:
                            scale = max(slow_factor, remaining / slow_zone)
                            if scale < 0.999:
                                publish_msg = dict_to_msg(pub_msg_class, scale_twist_velocity(msg_data, scale))

                    publisher.pub.publish(publish_msg)
                    published_count += 1
                    executor.spin_once(timeout_sec=interval)
                if monitor.end_msg is None and not guard.tripped:
                    # timed out: say whether a downstream limiter (collision monitor) was cutting the speed
                    try:
                        from ros2skill.profile.profile import load_profile_summary
                        upstream = ((load_profile_summary(readonly=True) or {}).get("velocity_chain") or {}).get("output")
                    except Exception:
                        upstream = None
                    if upstream and upstream != args.topic:
                        def probe():
                            if guard.poll():
                                publisher.pub.publish(dict_to_msg(pub_msg_class, scale_twist_velocity(msg_data, 0.0)))
                            else:
                                publisher.pub.publish(msg)
                        throttle = probe_throttle(publisher, probe, lambda t: executor.spin_once(timeout_sec=t), upstream)
            finally:
                stop_event.set()
                # Always send a zero-velocity burst after the loop to stop the robot,
                # regardless of whether the condition was met or the command timed out.
                zero_msg = dict_to_msg(pub_msg_class, scale_twist_velocity(msg_data, 0.0))
                with uninterruptible():  # committed: a second Ctrl-C must not cut the stop short
                    for _ in range(4):  # the publisher is already matched; `stop` follows with its own burst
                        publisher.pub.publish(zero_msg)
                        time.sleep(0.05)

            elapsed = round(time.time() - start_time, 3)

            with monitor.lock:
                if monitor.field_error:
                    publisher.destroy_node()
                    monitor.destroy_node()
                    return output({"error": monitor.field_error})

                condition_met = monitor.end_msg is not None

                if euclidean:
                    base = {
                        "topic": args.topic,
                        "monitor_topic": args.monitor,
                        "fields": field_paths,
                        "operator": "euclidean_delta",
                        "threshold": threshold,
                        "start_values": monitor.start_values,
                        "end_values": monitor.current_values,
                        "euclidean_distance": monitor.euclidean_distance,
                        "duration": elapsed,
                        "published_count": published_count,
                    }
                elif getattr(args, 'rotate', None) is not None:
                    base = {
                        "topic": args.topic,
                        "monitor_topic": args.monitor,
                        "operator": "rotate",
                        "target_rotation": rotate_angle,
                        "target_rotation_degrees": math.degrees(rotate_angle),
                        "actual_rotation": monitor.rotation_delta,
                        "actual_rotation_degrees": math.degrees(monitor.rotation_delta) if monitor.rotation_delta is not None else None,
                        "duration": elapsed,
                        "published_count": published_count,
                    }
                else:
                    base = {
                        "topic": args.topic,
                        "monitor_topic": args.monitor,
                        "field": field_paths[0],
                        "operator": operator,
                        "threshold": threshold,
                        "start_value": monitor.start_value,
                        "end_value": monitor.current_value,
                        "duration": elapsed,
                        "published_count": published_count,
                    }

                clamp_extra = {"velocity_clamped": clamp_notices} if clamp_notices else {}
                safety_extra = {}
                if safety_action == "cap":
                    safety_extra["safety_capped"] = True
                if safety_warning:
                    safety_extra["safety_warning"] = safety_warning
                slow = None
                if condition_met and euclidean and base.get("euclidean_distance"):
                    slow = slow_move(base["euclidean_distance"], _twist_speed(msg_data), elapsed)
                if condition_met:
                    result = {**base,
                              **({"slow": slow} if slow else {}),
                              "success": True,
                              "condition_met": True,
                              "decel_zone": decel_meta,
                              "start_msg": _drop_covariance(monitor.start_msg),
                              "end_msg": _drop_covariance(monitor.end_msg),
                              **clamp_extra,
                              **safety_extra}
                else:
                    result = {**base,
                              "success": False,
                              "condition_met": False,
                              "decel_zone": decel_meta,
                              "error": f"Timeout after {timeout}s: condition not met",
                              **({"limited_downstream": throttle} if throttle else {}),
                              **clamp_extra,
                              **safety_extra}
                output(guard.annotate(result, met=condition_met))
            guard.close()
            publisher.destroy_node()  # a later publish-until in this process (plan --run) must not share the node names
            monitor.destroy_node()

    except KeyboardInterrupt:  # the loop's `finally` has zeroed velocity
        output({"success": False, "cancelled": True, "error": "interrupted: velocity zeroed"})
    except Exception as e:
        output({"error": str(e)})
    finally:
        guard.close()


# ---------------------------------------------------------------------------
# topics hz / find / bw / delay
# ---------------------------------------------------------------------------

def _run_monitor(topic, window, timeout, monitor_cls):
    """Probe topic type, construct monitor node, and spin until done.

    Must be called inside ros2_context().  Returns (monitor, error_dict).
    Caller should extract data from monitor.lock before the context exits.
    """
    probe = ROS2CLI()
    topic_types = dict(probe.get_topic_names_and_types())
    probe.destroy_node()

    if topic not in topic_types:
        return None, {"error": f"Topic '{topic}' not found in the ROS graph"}
    msg_type = topic_types[topic][0]

    done_event = threading.Event()
    monitor = monitor_cls(topic, msg_type, window, done_event)

    if monitor.sub is None:
        return None, {"error": f"Could not subscribe to '{topic}' with type '{msg_type}'"}

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(monitor)

    def _spin():
        while not done_event.is_set():
            executor.spin_once(timeout_sec=0.1)

    t = threading.Thread(target=_spin, daemon=True)
    t.start()
    done_event.wait(timeout=timeout)
    done_event.set()  # stop the spin thread before the context shuts down (else it raises on exit)
    t.join(timeout=1.0)
    return monitor, None


def cmd_topics_hz(args):
    """Measure the publish rate of a topic."""
    if not args.topic:
        return output({"error": "topic argument is required"})

    topic, window, timeout = args.topic, args.window, args.timeout
    if getattr(args, "duration", None):  # sample for a fixed time instead of a fixed message count
        window, timeout = 10 ** 6, float(args.duration)
    try:
        with ros2_context():
            monitor, err = _run_monitor(topic, window, timeout, HzMonitor)
            if err:
                return output(err)
            with monitor.lock:
                timestamps = list(monitor.timestamps)

        if len(timestamps) < 2:
            return output({"error": f"Fewer than 2 messages received within {timeout}s on '{topic}'"})

        deltas = [timestamps[i + 1] - timestamps[i] for i in range(len(timestamps) - 1)]
        mean_delta = sum(deltas) / len(deltas)
        variance = sum((d - mean_delta) ** 2 for d in deltas) / len(deltas)
        output({
            "topic": topic,
            "rate": round(1.0 / mean_delta if mean_delta > 0 else 0.0, 4),
            "min_delta": round(min(deltas), 6),
            "max_delta": round(max(deltas), 6),
            "std_dev": round(variance ** 0.5, 6),
            "samples": len(deltas),
        })
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_find(args):
    """Find topics publishing a specific message type."""
    if not args.msg_type:
        return output({"error": "msg_type argument is required"})

    # Path A guard: refuse live discovery when the profile has this field.
    if not getattr(args, "ignore_profile", False):
        try:
            from ros2skill.profile.profile import (
                load_profile_summary, check_topics_find_path_a,
            )
            summary = load_profile_summary()
            if summary:
                violation = check_topics_find_path_a(args.msg_type, summary)
                if violation:
                    return output(violation)
        except Exception:
            # Never fail-closed on the guard itself: if anything goes wrong
            # importing or reading the profile, fall through to the live call.
            pass

    target_raw = args.msg_type

    def _norm_msg(t):
        return re.sub(r'/msg/', '/', t)

    target_norm = _norm_msg(target_raw)

    try:
        with ros2_context():
            node = ROS2CLI()
            all_topics = node.get_topic_names_and_types()

        matched = [
            name for name, types in all_topics
            if any(_norm_msg(t) == target_norm for t in types)
        ]
        output({
            "message_type": target_raw,
            "topics": matched,
            "count": len(matched),
        })
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Bw / delay monitor nodes
# ---------------------------------------------------------------------------

class BwMonitor(Node):
    """Subscriber that measures bandwidth by serializing each received message."""

    def __init__(self, topic, msg_type, window, done_event):
        super().__init__('bw_monitor')
        self.window = window
        self.done_event = done_event
        self.samples = []
        self.lock = threading.Lock()
        self.sub = None

        msg_class = get_msg_type(msg_type)
        if msg_class:
            self.sub = self.create_subscription(
                msg_class, topic, self._callback, _publisher_matched_qos(self, topic)
            )

    def _callback(self, msg):
        with self.lock:
            if self.done_event.is_set():
                return
            try:
                import rclpy.serialization
                size = len(rclpy.serialization.serialize_message(msg))
            except Exception:
                size = 0
            self.samples.append((time.time(), size))
            if len(self.samples) >= self.window:
                self.done_event.set()


def _run_bw_multi(topic_types_dict, target_topics, window, timeout):
    """Run BwMonitor concurrently on multiple topics within the current ros2_context.

    Must be called inside ros2_context().  Returns ``(results, no_data)`` where
    ``results`` maps topic → stats dict for topics that got enough samples, and
    ``no_data`` is the list of topics that received fewer than 2 messages.
    """
    monitors = {}
    done_events = {}

    executor = rclpy.executors.MultiThreadedExecutor()

    for topic in target_topics:
        msg_type_str = topic_types_dict.get(topic, [None])[0]
        if not msg_type_str:
            continue
        done = threading.Event()
        mon = BwMonitor(topic, msg_type_str, window, done)
        if mon.sub is None:
            continue
        executor.add_node(mon)
        monitors[topic] = mon
        done_events[topic] = done

    if not monitors:
        return {}, []

    stop = threading.Event()

    def _spin():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.1)

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    deadline = time.time() + timeout
    for done in done_events.values():
        remaining = max(deadline - time.time(), 0.05)
        done.wait(timeout=remaining)

    stop.set()
    spin_thread.join(timeout=1.0)

    results = {}
    no_data = []
    for topic, mon in monitors.items():
        with mon.lock:
            samples = list(mon.samples)
        if len(samples) >= 2:
            duration = samples[-1][0] - samples[0][0]
            total_bytes = sum(s for _, s in samples)
            results[topic] = {
                "bw": round(total_bytes / duration if duration > 0 else 0.0, 4),
                "bytes_per_msg": round(total_bytes / len(samples), 2),
                "rate": round(len(samples) / duration if duration > 0 else 0.0, 4),
                "samples": len(samples),
            }
        else:
            no_data.append(topic)

    return results, no_data


def cmd_topics_bw(args):
    """Measure the bandwidth of one or more topics.

    Lyrical Luth: accepts multiple topic names or ``--all`` for every topic
    in the ROS graph.

    Single topic (backward-compatible output)::

        {"topic": "/odom", "bw": 12345.6, ...}

    Multiple topics or ``--all``::

        {"topics": {"/odom": {"bw": ...}, "/cmd_vel": {"bw": ...}}, "count": 2}
    """
    topics_arg = list(getattr(args, 'topics', None) or [])
    all_flag = getattr(args, 'all', False)
    window, timeout = args.window, args.timeout

    if not topics_arg and not all_flag:
        return output({"error": "Specify at least one topic or use --all"})

    try:
        with ros2_context():
            probe = ROS2CLI()
            topic_types = dict(probe.get_topic_names_and_types())
            probe.destroy_node()

            if all_flag:
                target_topics = list(topic_types.keys())
                per_timeout = min(timeout, 5.0)   # cap per-topic window for --all
            else:
                target_topics = topics_arg
                per_timeout = timeout

            if not target_topics:
                return output({"error": "No topics found in the ROS graph"})

            missing = [t for t in target_topics if t not in topic_types]
            valid = [t for t in target_topics if t in topic_types]

            if not valid:
                return output({"error": "None of the requested topics exist", "missing": missing})

            # Single topic — preserve original output format for backward compat
            if len(valid) == 1 and not all_flag:
                topic = valid[0]
                monitor, err = _run_monitor(topic, window, per_timeout, BwMonitor)
                if err:
                    return output(err)
                with monitor.lock:
                    samples = list(monitor.samples)
                if len(samples) < 2:
                    return output({
                        "error": f"Fewer than 2 messages received within {per_timeout}s on '{topic}'"
                    })
                duration = samples[-1][0] - samples[0][0]
                total_bytes = sum(s for _, s in samples)
                return output({
                    "topic": topic,
                    "bw": round(total_bytes / duration if duration > 0 else 0.0, 4),
                    "bytes_per_msg": round(total_bytes / len(samples), 2),
                    "rate": round(len(samples) / duration if duration > 0 else 0.0, 4),
                    "samples": len(samples),
                })

            # Multi-topic — concurrent monitoring
            results, no_data = _run_bw_multi(topic_types, valid, window, per_timeout)

        out = {"topics": results, "count": len(results)}
        if missing:
            out["not_found"] = missing
        if no_data:
            out["no_data"] = no_data
        output(out)
    except Exception as e:
        output({"error": str(e)})


class DelayMonitor(Node):
    """Subscriber that measures header.stamp to wall-clock latency."""

    def __init__(self, topic, msg_type, window, done_event):
        super().__init__('delay_monitor')
        self.window = window
        self.done_event = done_event
        self.delays = []
        self.lock = threading.Lock()
        self.header_missing = False
        self.sub = None

        msg_class = get_msg_type(msg_type)
        if msg_class:
            self.sub = self.create_subscription(
                msg_class, topic, self._callback, _publisher_matched_qos(self, topic)
            )

    def _callback(self, msg):
        with self.lock:
            if self.done_event.is_set():
                return
            wall = time.time()
            if not (hasattr(msg, 'header') and hasattr(msg.header, 'stamp')):
                self.header_missing = True
                self.done_event.set()
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.delays.append(wall - stamp)
            if len(self.delays) >= self.window:
                self.done_event.set()


def cmd_topics_delay(args):
    """Measure header.stamp to wall-clock latency for a topic."""
    if not args.topic:
        return output({"error": "topic argument is required"})

    topic, window, timeout = args.topic, args.window, args.timeout
    try:
        with ros2_context():
            monitor, err = _run_monitor(topic, window, timeout, DelayMonitor)
            if err:
                return output(err)
            with monitor.lock:
                delays = list(monitor.delays)
                header_missing = monitor.header_missing

        if header_missing:
            return output({"error": f"Topic '{topic}' messages have no header.stamp field"})
        if not delays:
            return output({"error": f"No messages received within {timeout}s on '{topic}'"})

        mean_delay = sum(delays) / len(delays)
        variance = sum((d - mean_delay) ** 2 for d in delays) / len(delays)
        output({
            "topic": topic,
            "mean_delay": round(mean_delay, 6),
            "min_delay": round(min(delays), 6),
            "max_delay": round(max(delays), 6),
            "std_dev": round(variance ** 0.5, 6),
            "samples": len(delays),
        })
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# topics capture-image
# ---------------------------------------------------------------------------

def stream_hint(topic):
    """Why a topic may be silent: toggle/enable services under the same namespace, else the generic causes."""
    base = "/".join(topic.split("/")[:-2]) if topic.count("/") > 2 else ""
    try:
        with ros2_context():
            node = ROS2CLI("stream_hint")
            toggles = sorted(n for n, _t in node.get_service_names_and_types()
                             if base and n.startswith(base + "/") and any(k in n for k in ("toggle", "enable")))
            node.destroy_node()
    except Exception:
        toggles = []
    hint = f"{topic} sent nothing: the stream may be switched off or the driver stalled"
    return hint + (f"; services that may control it: {', '.join(toggles)}" if toggles else "")


def camera_rotation(topic, skip_profile=False):
    """Profile-driven image rotation for *topic*: (degrees, applied, source, note).

    A structured override (`profile set-camera-rotation`) wins over the URDF-derived heuristic.
    Best effort: a missing or unreadable profile means no rotation.
    """
    profile_rotation_deg = 0
    profile_applied = False
    profile_note = None
    profile_source = None
    if not skip_profile:
        try:
            from ros2skill.profile.profile import load_camera_rotation_overrides
            topic_lc = topic.lower()
            overrides = load_camera_rotation_overrides()
            matches = [o for o in overrides if o.get("match") and o["match"] in topic_lc]
            if matches:
                chosen = max(matches, key=lambda o: len(o["match"]))
                profile_rotation_deg = chosen["degrees"]
                profile_applied = True
                profile_source = "override"
                if chosen.get("note"):
                    profile_note = chosen["note"]
                if len(matches) > 1:
                    profile_note = (
                        f"Multiple camera_rotation_overrides matched topic "
                        f"'{topic}' ({[m['match'] for m in matches]}); applied "
                        f"the most specific match: '{chosen['match']}'."
                        + (f" {profile_note}" if profile_note else "")
                    )
        except Exception:
            pass  # profile load is best-effort; never block image capture

        if not profile_applied:
            try:
                from ros2skill.profile.profile import load_profile_summary
                summary = load_profile_summary()
                if summary:
                    # Filter sensor_mounts to visual sensors only.
                    visual_types = {"camera", "depth_camera"}
                    all_mounts = summary.get("sensor_mounts", [])
                    visual = [m for m in all_mounts
                              if m.get("sensor_type") in visual_types]
                    non_zero = [m for m in visual
                                if m.get("image_rotation_deg", 0) != 0]
                    if non_zero:
                        profile_rotation_deg = non_zero[0]["image_rotation_deg"]
                        profile_applied = True
                        profile_source = "urdf_heuristic"
                        if len(non_zero) > 1:
                            profile_note = (
                                f"Multiple non-upright visual sensor mounts detected "
                                f"({[m['link'] for m in non_zero]}); applied "
                                f"rotation from first match: {non_zero[0]['link']}"
                            )
            except Exception:
                pass  # profile load is best-effort; never block image capture

    return profile_rotation_deg, profile_applied, profile_source, profile_note


def image_to_bgr(msg, rotation_deg=0):
    """Image or CompressedImage message -> BGR array (cv2 writes BGR; ROS images are often rgb8), rotated."""
    from sensor_msgs.msg import CompressedImage
    import cv2
    import numpy as np

    if isinstance(msg, CompressedImage):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    else:
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, -1))
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif msg.encoding == "rgba8":
            img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
        elif msg.encoding == "bgra8":
            img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if rotation_deg == 180:
        img = cv2.rotate(img, cv2.ROTATE_180)
    elif rotation_deg == 90:
        img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    elif rotation_deg == -90:
        img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    return img


def cmd_topics_capture_image(args):
    """Capture an image from a ROS 2 image topic and save to .artifacts/ folder.

    Profile-aware: if a robot profile is available and the URDF indicates that
    the camera is mounted at a non-upright angle (e.g. upside-down = 180°
    roll), the captured image is automatically rotated before being saved so
    that every downstream consumer (Discord send, display, analysis) receives a
    correctly-oriented frame.  Pass ``--no-profile`` to skip this correction.
    """
    try:
        from sensor_msgs.msg import CompressedImage, Image
        import cv2
        import numpy as np
    except ImportError as e:
        return output({"error": f"Missing dependency for image capture: {e}"})

    topic = args.topic
    output_filename = args.output
    timeout = args.timeout
    img_type = args.type
    skip_profile = getattr(args, "no_profile", False)

    out_path = resolve_output_path(output_filename)

    profile_rotation_deg, profile_applied, profile_source, profile_note = camera_rotation(topic, skip_profile)

    try:
        received = {}

        def cb(msg):
            received['msg'] = msg

        with ros2_context():
            node = rclpy.create_node('image_capture')

            if img_type == 'compressed' or (img_type == 'auto' and topic.endswith('/compressed')):
                node.create_subscription(CompressedImage, topic, cb, 10)
            else:
                node.create_subscription(Image, topic, cb, 10)

            start = time.time()
            while time.time() - start < timeout:
                rclpy.spin_once(node, timeout_sec=0.1)
                if 'msg' in received:
                    break

            node.destroy_node()

        if 'msg' not in received:
            return output({"error": f"No image received from {topic} within {timeout} seconds", "hint": stream_hint(topic)})

        msg = received['msg']

        if not isinstance(msg, (CompressedImage, Image)):
            return output({"error": "Unknown image message type"})
        img = image_to_bgr(msg, profile_rotation_deg)

        cv2.imwrite(out_path, img)

        result = {"success": True, "path": out_path,
                  "profile_applied": profile_applied}
        if profile_applied:
            result["image_rotated_deg"] = profile_rotation_deg
            result["rotation_source"] = profile_source
        if profile_note:
            result["profile_note"] = profile_note

        if getattr(args, "inline", False):
            import base64
            _, buf = cv2.imencode(
                ".jpg" if out_path.lower().endswith((".jpg", ".jpeg")) else
                ".png" if out_path.lower().endswith(".png") else ".jpg",
                img
            )
            result["image_base64"] = base64.b64encode(buf.tobytes()).decode("ascii")
            result["image_encoding"] = "jpeg" if out_path.lower().endswith((".jpg", ".jpeg")) else "png"

        output(result)
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_depth_point(args):
    """Extract depth at pixel (u, v) from a depth image topic.

    Supports two common depth encodings without requiring numpy or cv2:
      16UC1 — 16-bit unsigned int, raw value is millimetres → converted to metres
      32FC1 — 32-bit float, value is already in metres; NaN means no reading

    Returns:
      topic, u, v, encoding, width, height, depth_m (None when invalid), invalid (bool)
    """
    import struct
    import math as _math

    try:
        from sensor_msgs.msg import Image
    except ImportError as e:
        return output({"error": f"sensor_msgs not available: {e}"})

    topic = args.topic
    u = args.u
    v = args.v
    timeout = getattr(args, 'timeout', 5.0)

    try:
        received = {}

        def _cb(msg):
            if 'msg' not in received:
                received['msg'] = msg

        with ros2_context():
            node = rclpy.create_node('depth_point')
            node.create_subscription(Image, topic, _cb, qos_profile_sensor_data)

            start = time.time()
            while time.time() - start < timeout:
                rclpy.spin_once(node, timeout_sec=0.1)
                if 'msg' in received:
                    break

            node.destroy_node()

        if 'msg' not in received:
            return output({"error": f"No depth image received from {topic} within {timeout}s", "hint": stream_hint(topic)})

        msg = received['msg']
        encoding = msg.encoding
        width = msg.width
        height = msg.height

        if u < 0 or u >= width or v < 0 or v >= height:
            return output({
                "error": f"Pixel ({u}, {v}) out of bounds for {width}×{height} image",
                "width": width,
                "height": height,
            })

        raw = bytes(msg.data)

        if encoding == "16UC1":
            offset = v * msg.step + u * 2
            depth_mm = struct.unpack_from('<H', raw, offset)[0]
            invalid = (depth_mm == 0)
            depth_m = None if invalid else round(depth_mm / 1000.0, 4)
        elif encoding == "32FC1":
            offset = v * msg.step + u * 4
            depth_m_raw = struct.unpack_from('<f', raw, offset)[0]
            invalid = _math.isnan(depth_m_raw) or _math.isinf(depth_m_raw)
            depth_m = None if invalid else round(depth_m_raw, 4)
        else:
            return output({
                "error": f"Unsupported depth encoding '{encoding}'. Expected 16UC1 or 32FC1.",
                "encoding": encoding,
                "hint": "Use 'topics type <topic>' to confirm this is a depth image topic.",
            })

        output({
            "topic": topic,
            "u": u,
            "v": v,
            "encoding": encoding,
            "width": width,
            "height": height,
            "depth_m": depth_m,
            "invalid": invalid,
        })
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Diagnostics
# ---------------------------------------------------------------------------

def _discover_diag_topics(node):
    """Return [{topic, type}] for every DiagnosticArray topic in the graph."""
    results = []
    for name, types in node.get_topic_names_and_types():
        for t in types:
            if t in DIAG_TYPES:
                results.append({"topic": name, "type": t})
                break
    return sorted(results, key=lambda x: x["topic"])


def _parse_diag_array(msg_dict):
    """Convert a msg_to_dict() DiagnosticArray into a clean status list."""
    status_list = []
    for s in msg_dict.get("status", []):
        level = s.get("level", 0)
        if isinstance(level, (list, tuple, bytes)):  # a `byte` field arrives as a 1-element sequence
            level = level[0] if len(level) else 0
        status_list.append({
            "level": level,
            "level_name": _DIAG_LEVEL_NAMES.get(level, str(level)),
            "name": s.get("name", ""),
            "message": s.get("message", ""),
            "hardware_id": s.get("hardware_id", ""),
            "values": [
                {"key": kv.get("key", ""), "value": kv.get("value", "")}
                for kv in s.get("values", [])
            ],
        })
    return status_list


def cmd_topics_diag_list(args):
    """List all topics that publish DiagnosticArray messages (discovered by type)."""
    try:
        with ros2_context():
            node = ROS2CLI()
            topics = _discover_diag_topics(node)
        output({"topics": topics, "count": len(topics)})
    except Exception as e:
        output({"error": str(e)})


def _collect_and_output_typed_topics(topic_data, msg_class, args, parse_fn, result_key):
    """Subscribe to topic_data topics, spin until messages arrive, output parsed results.

    Handles both duration mode (collect for N seconds) and timeout mode (first message
    per topic).  Must be called within ros2_context().
    """
    executor = rclpy.executors.SingleThreadedExecutor()
    subscribers = {}
    for t in topic_data:
        sub = TopicSubscriber(t["topic"], t["type"], msg_class=msg_class)
        subscribers[t["topic"]] = sub
        executor.add_node(sub)

    max_msgs = args.max_messages or 1
    timeout_sec = args.timeout

    if args.duration:
        end_time = time.time() + args.duration
        while time.time() < end_time:
            executor.spin_once(timeout_sec=0.1)
        results = []
        for topic_name, sub in subscribers.items():
            with sub.lock:
                msgs = sub.messages[:max_msgs]
            for msg_dict in msgs:
                results.append({
                    "topic": topic_name,
                    "stamp": msg_dict.get("header", {}).get("stamp", {}),
                    result_key: parse_fn(msg_dict),
                })
    else:
        end_time = time.time() + timeout_sec
        while time.time() < end_time:
            executor.spin_once(timeout_sec=0.1)
            if all(len(subscribers[t["topic"]].messages) > 0 for t in topic_data):
                break
        results = []
        for t in topic_data:
            topic_name = t["topic"]
            sub = subscribers[topic_name]
            with sub.lock:
                msgs = sub.messages[:]
            if msgs:
                results.append({
                    "topic": topic_name,
                    "stamp": msgs[0].get("header", {}).get("stamp", {}),
                    result_key: parse_fn(msgs[0]),
                })
            else:
                results.append({"topic": topic_name, "error": "Timeout — no message received"})
    output({"results": results, "topic_count": len(topic_data)})


def cmd_topics_diag(args):
    """Subscribe to diagnostic topics, auto-discovered by type.

    If --topic is given, use that specific topic.  Otherwise, find every topic
    whose type is DiagnosticArray and subscribe to all of them simultaneously.
    DiagnosticArray messages are decoded into a human-readable status list with
    level_name (OK / WARN / ERROR / STALE), name, message, hardware_id and
    key-value pairs.
    """
    try:
        with ros2_context():
            node = ROS2CLI("diag_temp")

            if args.topic:
                resolved_type = None
                for name, types in node.get_topic_names_and_types():
                    if name == args.topic:
                        resolved_type = types[0] if types else None
                        break
                if resolved_type is None:
                    return output({
                        "error": f"Could not detect type for topic '{args.topic}'",
                        "hint": "Ensure the topic is active. Use 'topics type <topic>' to inspect it.",
                    })
                diag_topics = [{"topic": args.topic, "type": resolved_type}]
            else:
                diag_topics = _discover_diag_topics(node)
                if not diag_topics:
                    return output({
                        "error": "No diagnostic topics found",
                        "hint": (
                            "Ensure diagnostics-publishing nodes are running. "
                            "Diagnostic topics may be named /diagnostics, "
                            "<node>/diagnostics, or any other name — they are "
                            "identified by their DiagnosticArray message type."
                        ),
                    })

            diag_class = None
            for t in ("diagnostic_msgs/msg/DiagnosticArray", "diagnostic_msgs/DiagnosticArray"):
                diag_class = get_msg_type(t)
                if diag_class:
                    break
            if diag_class is None:
                return output({
                    "error": "Could not load diagnostic_msgs/DiagnosticArray",
                    "hint": "Install the diagnostics package: sudo apt install ros-$ROS_DISTRO-diagnostics",
                })

            _collect_and_output_typed_topics(diag_topics, diag_class, args, _parse_diag_array, "status")
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# Battery monitoring
# ---------------------------------------------------------------------------

def _discover_battery_topics(node):
    """Return [{topic, type}] for every BatteryState topic in the graph."""
    results = []
    for name, types in node.get_topic_names_and_types():
        for t in types:
            if t in BATTERY_TYPES:
                results.append({"topic": name, "type": t})
                break
    return sorted(results, key=lambda x: x["topic"])


def _nan_to_none(v):
    """Return None for float NaN (which is invalid JSON); pass other values through."""
    if isinstance(v, float) and v != v:
        return None
    return v


def _parse_battery_state(msg_dict):
    """Convert a msg_to_dict() BatteryState into a clean summary dict.

    All float fields use NaN to signal 'unmeasured' per the sensor_msgs spec;
    those are converted to null so the output is valid JSON.  percentage is
    scaled from the 0.0–1.0 ROS convention to 0–100 for readability.
    """
    pct = msg_dict.get("percentage", float("nan"))
    status_code = msg_dict.get("power_supply_status", 0)
    health_code = msg_dict.get("power_supply_health", 0)
    tech_code = msg_dict.get("power_supply_technology", 0)

    raw_cell_v = msg_dict.get("cell_voltage", []) or []
    raw_cell_t = msg_dict.get("cell_temperature", []) or []

    return {
        "percentage": (pct * 100) if pct == pct else None,
        "voltage": _nan_to_none(msg_dict.get("voltage")),
        "current": _nan_to_none(msg_dict.get("current")),
        "charge": _nan_to_none(msg_dict.get("charge")),
        "capacity": _nan_to_none(msg_dict.get("capacity")),
        "design_capacity": _nan_to_none(msg_dict.get("design_capacity")),
        "temperature": _nan_to_none(msg_dict.get("temperature")),
        "present": msg_dict.get("present"),
        "power_supply_status": status_code,
        "status_name": _BATTERY_POWER_SUPPLY_STATUS.get(status_code, str(status_code)),
        "power_supply_health": health_code,
        "health_name": _BATTERY_POWER_SUPPLY_HEALTH.get(health_code, str(health_code)),
        "power_supply_technology": tech_code,
        "technology_name": _BATTERY_POWER_SUPPLY_TECHNOLOGY.get(tech_code, str(tech_code)),
        "cell_voltage": [_nan_to_none(v) for v in raw_cell_v],
        "cell_temperature": [_nan_to_none(v) for v in raw_cell_t],
        "location": msg_dict.get("location", ""),
        "serial_number": msg_dict.get("serial_number", ""),
    }


def cmd_topics_battery_list(args):
    """List all topics that publish BatteryState messages (discovered by type)."""
    try:
        with ros2_context():
            node = ROS2CLI()
            topics = _discover_battery_topics(node)
        output({"topics": topics, "count": len(topics)})
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_battery(args):
    """Subscribe to battery topics, auto-discovered by type.

    If --topic is given, use that specific topic.  Otherwise, find every topic
    whose type is BatteryState and subscribe to all of them simultaneously.
    BatteryState messages are decoded into a human-readable summary with
    percentage (0–100), voltage, current, charge, capacity, temperature,
    status_name, health_name, technology_name, location, and serial_number.
    """
    try:
        with ros2_context():
            node = ROS2CLI("battery_temp")

            if args.topic:
                resolved_type = None
                for name, types in node.get_topic_names_and_types():
                    if name == args.topic:
                        resolved_type = types[0] if types else None
                        break
                if resolved_type is None:
                    return output({
                        "error": f"Could not detect type for topic '{args.topic}'",
                        "hint": "Ensure the topic is active. Use 'topics type <topic>' to inspect it.",
                    })
                battery_topics = [{"topic": args.topic, "type": resolved_type}]
            else:
                battery_topics = _discover_battery_topics(node)
                if not battery_topics:
                    return output({
                        "error": "No battery topics found",
                        "hint": (
                            "Ensure battery-publishing nodes are running. "
                            "Battery topics may be named /battery_state, "
                            "<robot>/battery_state, or any other name — they are "
                            "identified by their BatteryState message type."
                        ),
                    })

            battery_class = None
            for t in ("sensor_msgs/msg/BatteryState", "sensor_msgs/BatteryState"):
                battery_class = get_msg_type(t)
                if battery_class:
                    break
            if battery_class is None:
                return output({
                    "error": "Could not load sensor_msgs/BatteryState",
                    "hint": "Install the sensor_msgs package: sudo apt install ros-$ROS_DISTRO-sensor-msgs",
                })

            _collect_and_output_typed_topics(battery_topics, battery_class, args, _parse_battery_state, "battery")
    except Exception as e:
        output({"error": str(e)})


def cmd_topics_qos_check(args):
    """Compare QoS profiles of all publishers and subscribers on a topic."""
    topic = args.topic
    timeout = getattr(args, 'timeout', 5.0)

    try:
        with ros2_context():
            node = ROS2CLI()

            pub_info = node.get_publishers_info_by_topic(topic)
            sub_info = node.get_subscriptions_info_by_topic(topic)

        def _qos_entry(info_item):
            q = info_item.qos_profile
            # ReliabilityPolicy and DurabilityPolicy are IntEnum-like in rclpy
            reliability = getattr(q.reliability, 'name', str(q.reliability))
            durability = getattr(q.durability, 'name', str(q.durability))
            node_ns = info_item.node_namespace.rstrip('/')
            return {
                "node": f"{node_ns}/{info_item.node_name}",
                "reliability": reliability,
                "durability": durability,
            }

        publishers = [_qos_entry(p) for p in pub_info]
        subscribers = [_qos_entry(s) for s in sub_info]

        if not publishers:
            return output({
                "topic": topic,
                "publisher_count": 0,
                "subscriber_count": len(subscribers),
                "publishers": publishers,
                "subscribers": subscribers,
                "compatible": False,
                "issues": ["no publisher on topic"],
                "suggestion": "Start a publisher on this topic first",
            })

        # Check compatibility: publisher reliability must be >= subscriber reliability.
        # In practice: if any subscriber is RELIABLE and any publisher is BEST_EFFORT,
        # they are incompatible (BEST_EFFORT pub cannot satisfy RELIABLE sub).
        issues = []
        for pub in publishers:
            for sub in subscribers:
                if (pub["reliability"] != sub["reliability"] and
                        sub["reliability"] == "RELIABLE" and
                        pub["reliability"] == "BEST_EFFORT"):
                    issues.append(
                        f"reliability mismatch: publisher {pub['reliability']} "
                        f"vs subscriber {sub['reliability']}"
                    )
                if pub["durability"] != sub["durability"]:
                    issues.append(
                        f"durability mismatch: publisher {pub['durability']} "
                        f"vs subscriber {sub['durability']}"
                    )

        # De-duplicate
        seen = set()
        unique_issues = []
        for issue in issues:
            if issue not in seen:
                seen.add(issue)
                unique_issues.append(issue)

        compatible = len(unique_issues) == 0

        if compatible:
            suggestion = "QoS is compatible — no flags needed"
        else:
            # Suggest matching pub reliability if that's the primary issue
            pub_rel = publishers[0]["reliability"] if publishers else "BEST_EFFORT"
            suggestion = (
                f"Publisher reliability is {pub_rel}; use a subscriber with a matching "
                "reliability (topics subscribe/publish-until auto-match it)"
            )

        output({
            "topic": topic,
            "publisher_count": len(publishers),
            "subscriber_count": len(subscribers),
            "publishers": publishers,
            "subscribers": subscribers,
            "compatible": compatible,
            "issues": unique_issues,
            "suggestion": suggestion,
        })
    except Exception as e:
        output({"error": str(e)})


# ---------------------------------------------------------------------------
# topics classify
# ---------------------------------------------------------------------------

# Message types that map to semantic roles.  Both the short form
# (geometry_msgs/Twist) and the qualified form (geometry_msgs/msg/Twist) are
# accepted because live ROS 2 graphs return the qualified form while some
# test stubs use the short form.

_MOTION_TYPES = {
    f"geometry_msgs{q}{t}"
    for q in ("/msg/", "/")
    for t in ("Twist", "TwistStamped")
} | {f"nav_msgs{q}Odometry" for q in ("/msg/", "/")}

_SENSOR_TYPES = {
    f"sensor_msgs{q}{t}"
    for q in ("/msg/", "/")
    for t in ("LaserScan", "Imu", "Range", "MagneticField",
              "NavSatFix", "BatteryState", "JointState")
}

_CAMERA_TYPES = {
    f"sensor_msgs{q}{t}"
    for q in ("/msg/", "/")
    for t in ("CompressedImage", "CameraInfo")
}
# Image is shared between camera and depth — name is the tiebreaker.
_IMAGE_TYPE = {f"sensor_msgs{q}Image" for q in ("/msg/", "/")}

_DEPTH_TYPES = {f"sensor_msgs{q}PointCloud2" for q in ("/msg/", "/")}

_DIAG_TYPES_CLASSIFY = {
    f"diagnostic_msgs{q}{t}"
    for q in ("/msg/", "/")
    for t in ("DiagnosticArray", "DiagnosticStatus")
}

_TF_TYPES = {f"tf2_msgs{q}TFMessage" for q in ("/msg/", "/")}

_BATTERY_TYPES_CLASSIFY = {f"sensor_msgs{q}BatteryState" for q in ("/msg/", "/")}
_JOINT_TYPES = {f"sensor_msgs{q}JointState" for q in ("/msg/", "/")}
_ODOM_TYPES = {f"nav_msgs{q}Odometry" for q in ("/msg/", "/")}
_LASER_TYPES = {f"sensor_msgs{q}LaserScan" for q in ("/msg/", "/")}
_PC2_TYPES = {f"sensor_msgs{q}PointCloud2" for q in ("/msg/", "/")}
_CAM_IMAGE_TYPES = {f"sensor_msgs{q}Image" for q in ("/msg/", "/")} | _CAMERA_TYPES


def _classify_topics(topics_and_types):
    """Classify a list of (topic_name, [type_str]) into semantic roles.

    Returns a dict with:
      - ``topics``: list of {topic, type, role}
      - ``by_role``: {role: [topic_name, ...]} for all seven roles
      - ``capabilities``: bool flags for common robot capability signals
    """
    roles = {r: [] for r in
             ("motion", "sensors", "camera", "depth", "diagnostics", "tf", "other")}
    entries = []

    caps = {k: False for k in
            ("can_move", "has_lidar", "has_camera", "has_depth",
             "has_odom", "has_battery", "has_arm", "has_nav2")}

    for name, types in topics_and_types:
        t = types[0] if types else ""

        # TF — match by name first (most reliable)
        if name in ("/tf", "/tf_static") or t in _TF_TYPES:
            role = "tf"

        # Diagnostics
        elif t in _DIAG_TYPES_CLASSIFY:
            role = "diagnostics"

        # Depth: PointCloud2 always; Image only when 'depth' appears in name
        elif t in _DEPTH_TYPES or (t in _IMAGE_TYPE and "depth" in name.lower()):
            role = "depth"

        # Camera: CameraInfo, CompressedImage, or Image with 'camera'/'rgb'/'color' in name
        elif t in _CAMERA_TYPES or (
            t in _IMAGE_TYPE and any(kw in name.lower()
                                     for kw in ("camera", "rgb", "color", "image"))
        ):
            role = "camera"

        # Motion: Twist, TwistStamped, Odometry
        elif t in _MOTION_TYPES:
            role = "motion"

        # Sensors: LaserScan, Imu, Range, MagneticField, NavSatFix,
        #          BatteryState, JointState (and anything leftover in sensor_msgs)
        elif t in _SENSOR_TYPES:
            role = "sensors"

        else:
            role = "other"

        entries.append({"topic": name, "type": t, "role": role})
        roles[role].append(name)

        # Capability signals
        if t in _MOTION_TYPES and any(kw in name.lower()
                                       for kw in ("cmd_vel", "velocity", "twist")):
            caps["can_move"] = True
        if t in _LASER_TYPES:
            caps["has_lidar"] = True
        if role == "camera":
            caps["has_camera"] = True
        if role == "depth":
            caps["has_depth"] = True
        if t in _ODOM_TYPES:
            caps["has_odom"] = True
        if t in _BATTERY_TYPES_CLASSIFY:
            caps["has_battery"] = True
        if t in _JOINT_TYPES or "arm" in name.lower():
            caps["has_arm"] = True
        if "navigate" in name.lower() or "nav2" in name.lower():
            caps["has_nav2"] = True

    return {"topics": entries, "by_role": roles, "capabilities": caps}


def cmd_topics_classify(args):
    """Classify all active topics into semantic roles and return capability summary."""
    try:
        with ros2_context():
            node = ROS2CLI()
            topics_and_types = node.get_topic_names_and_types()
        result = _classify_topics(topics_and_types)
        output(result)
    except Exception as e:
        output({"error": str(e)})

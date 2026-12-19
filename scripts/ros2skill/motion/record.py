#!/usr/bin/env python3
"""`record`: capture command, odometry, IMU and joint signals while another command moves the robot."""

import json
import math
import signal
import subprocess
import sys
import time

from ros2skill.core.utils import ROS2CLI, get_msg_type, msg_to_dict, output, resolve_field, ros2_context
from ros2skill.motion.stop_check import _MOVING, stop_time
from ros2skill.paths import ARTIFACTS_DIR, CLI_PATH


def signals_of(type_name, msg, field=None):
    """``{signal: value}`` of one message (as a dict)."""
    if field:
        return {field: float(resolve_field(msg, field))}
    if type_name.endswith("/JointState"):
        return {n: float(v) for n, v in zip(msg["name"], msg["velocity"])}
    if type_name.endswith("/Imu"):
        a = msg["linear_acceleration"]
        return {"wz": msg["angular_velocity"]["z"], "ax": a["x"], "ay": a["y"], "az": a["z"]}
    twist = msg.get("twist", msg)
    twist = twist.get("twist", twist)
    out = {"vx": twist["linear"]["x"], "vy": twist["linear"]["y"], "wz": twist["angular"]["z"]}
    if type_name.endswith("/Odometry"):
        pose = msg["pose"]["pose"]
        out.update(x=pose["position"]["x"], y=pose["position"]["y"],
                   yaw_deg=math.degrees(2 * math.atan2(pose["orientation"]["z"], pose["orientation"]["w"])))
    return out


def summarise(series):
    """Peak (largest magnitude, signed), end value and, for pose signals, the change over the recording."""
    out = {}
    for name, samples in series.items():
        values = [v for _t, v in samples]
        entry = {"samples": len(values), "end": round(values[-1], 4)}
        if name in ("x", "y", "yaw_deg"):
            change = values[-1] - values[0]
            if name == "yaw_deg":   # unwrapped, so a turn through 180 degrees is not read as the other way
                change = sum((b - a + 180) % 360 - 180 for a, b in zip(values, values[1:]))
            entry["change"] = round(change, 4)
        else:
            entry["peak"] = round(max(values, key=abs), 4)
        out[name] = entry
    return out


def stop_seconds(command, odom):
    """Seconds from the last non-zero command until the odometry speed stays down; None without both."""
    moving = [t for name in ("vx", "vy", "wz") for t, v in command.get(name, []) if abs(v) > 1e-3]
    speeds = [(t, max(abs(v), abs(vy), abs(wz))) for (t, v), (_, vy), (_, wz)
              in zip(odom.get("vx", []), odom.get("vy", []), odom.get("wz", []))]
    return stop_time(speeds, max(moving)) if moving and speeds else None


def _default_topics():
    from ros2skill.motion.core import filtered_odom_of, odom_topic_of
    from ros2skill.profile.profile import load_profile_summary
    s = load_profile_summary(readonly=True) or {}
    monitor = ((s.get("obstacle_sensing") or {}).get("collision_monitor") or {})
    command = monitor.get("cmd_vel_out") or s.get("cmd_vel_topic")
    imus = [e["topic"] for e in s.get("imu_topics") or []
            if e.get("controller") not in (s.get("conditional_controllers") or {}) or e["controller"].startswith("imu_")]
    roles = {"command": command, "wheel_odom": odom_topic_of(s), "filtered_odom": filtered_odom_of(s),
             "imu": imus[0] if imus else None, "joints": "/joint_states"}
    return {k: v for k, v in roles.items() if v}


def cmd_record(args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    command = list(args.inner or [])
    command = command[1:] if command[:1] == ["--"] else command
    if not command and not args.duration:
        return output({"error": "give a command to record (record -- plan \"...\" --run) or --duration SECONDS"})
    topics = _default_topics()
    for spec in args.topics or []:
        topic, _, field = spec.partition(":")
        topics[spec] = "/" + topic.lstrip("/")
    child = None
    try:
        with ros2_context():
            node = ROS2CLI("skill_record")
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            types, data, missing = dict(node.get_topic_names_and_types()), {k: {} for k in topics}, []
            begin = time.monotonic()
            for role, topic in topics.items():
                cls = get_msg_type(types[topic][0]) if topic in types else None
                if not cls:
                    missing.append(topic)
                    continue
                field = role.partition(":")[2] or None

                def on_message(msg, role=role, kind=types[topic][0], field=field):
                    now = round(time.monotonic() - begin, 3)
                    for name, value in signals_of(kind, msg_to_dict(msg), field).items():
                        data[role].setdefault(name, []).append((now, value))

                node.create_subscription(cls, topic, on_message, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))

            def spin(until):
                while not until():
                    rclpy.spin_once(node, timeout_sec=0.02)

            start = time.monotonic()
            spin(lambda: time.monotonic() - start > 0.5)
            result = None
            if command:
                child = subprocess.Popen([sys.executable, str(CLI_PATH), *command], stdout=subprocess.PIPE, text=True)
                spin(lambda: child.poll() is not None)
                text = child.stdout.read()
                try:
                    result = json.loads(text[text.index("{"):])
                except ValueError:
                    result = {"error": text[-300:]}
            after = time.monotonic()
            spin(lambda: time.monotonic() - after > (args.settle if command else args.duration))
    except KeyboardInterrupt:
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)   # the motion command zeroes the velocity as it unwinds
            child.wait(timeout=15)
        return output({"ok": False, "cancelled": True})
    except Exception as e:
        return output({"ok": False, "error": str(e)})
    ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
    path = ARTIFACTS_DIR / f"record_{int(time.time())}.json"
    path.write_text(json.dumps({"topics": topics, "series": data}))
    stopped = stop_seconds(data.get("command", {}), data.get("wheel_odom", {}))
    empty = [topics[r] for r, s in data.items() if not s and topics[r] not in missing]
    report = {"ok": not (result or {}).get("error") and (result or {}).get("ok", True) is not False,
              "signals": {r: summarise(s) for r, s in data.items() if s}, "topics": topics,
              "stopped_after_s": stopped, "silent_topics": missing + empty, "samples_file": str(path)}
    if command:
        report["command"] = {"args": command, "ok": result.get("ok", result.get("success")), "error": result.get("error"),
                             "blocked": result.get("blocked"), "result": result}
    output(report)

#!/usr/bin/env python3
"""One-process, read-only robot state (`snapshot`), camera capture (`look`) and visual target following (`follow`).

`snapshot` subscribes to every sensor in parallel inside one rclpy context and answers the usual "what is the
robot doing / seeing / measuring" questions in a single call. `look` captures a camera frame (or two, to
detect change). Neither publishes or moves anything; `follow` drives only through `topics publish-stream`.
"""

import collections
import contextlib
import io
import json
import math
import os
import struct
import subprocess
import sys
import time
from collections import namedtuple

_SECTORS = {"front": (-30, 30), "left": (60, 120), "back": (150, 210), "right": (-120, -60)}  # degrees, laser frame
_BATTERY_STATUS = {0: "UNKNOWN", 1: "CHARGING", 2: "DISCHARGING", 3: "NOT_CHARGING", 4: "FULL"}
_STALE_S = 3.0  # a reading older than this is reported as silent, not as current
_NAV2_NODES = ("bt_navigator", "planner_server", "controller_server", "behavior_server", "collision_monitor",
               "velocity_smoother")
_SLOTS = ("scan", "imu", "odom", "battery", "tof", "depth", "joints", "diagnostics")


def _round(x, n=3):
    return round(x, n) if isinstance(x, (int, float)) and math.isfinite(x) else None


def _scan_sections(msg):
    """Nearest valid return overall and per sector (degrees in the laser frame, 0 = ahead)."""
    best = {name: None for name in _SECTORS}
    nearest = None
    for i, r in enumerate(msg.ranges):
        if not (math.isfinite(r) and msg.range_min < r <= msg.range_max):
            continue
        deg = (math.degrees(msg.angle_min + i * msg.angle_increment) + 180.0) % 360.0 - 180.0
        if nearest is None or r < nearest[0]:
            nearest = (r, deg)
        for name, (lo, hi) in _SECTORS.items():
            inside = lo <= deg <= hi or (name == "back" and (deg >= 150 or deg <= -150))
            if inside and (best[name] is None or r < best[name]):
                best[name] = r
    return {"frame": msg.header.frame_id,
            "nearest_m": _round(nearest[0]) if nearest else None,
            "nearest_bearing_deg": round(nearest[1]) if nearest else None,
            "sectors_m": {k: _round(v) for k, v in best.items()}}


def _tilt(q):
    roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
    return {"roll_deg": _round(roll, 1), "pitch_deg": _round(pitch, 1)}


def _pointcloud_ranges(msg):
    """Distances of valid xyz points of a small point cloud (ToF imager)."""
    offsets = {f.name: f.offset for f in msg.fields if f.name in ("x", "y", "z")}
    if len(offsets) < 3 or msg.point_step <= 0:
        return None
    data, dists = bytes(msg.data), []
    for i in range(len(data) // msg.point_step):
        base = i * msg.point_step
        p = [struct.unpack_from("<f", data, base + offsets[k])[0] for k in ("x", "y", "z")]
        if all(math.isfinite(c) for c in p):
            dists.append(math.sqrt(sum(c * c for c in p)))
    return {"frame": msg.header.frame_id, "points": len(dists), "of": msg.width * msg.height,
            "min_m": _round(min(dists)) if dists else None, "max_m": _round(max(dists)) if dists else None}


def _depth_centre(msg):
    u, v = msg.width // 2, msg.height // 2
    data = bytes(msg.data)
    if msg.encoding == "16UC1":
        raw = struct.unpack_from("<H", data, v * msg.step + u * 2)[0]
        metres = raw / 1000.0 if raw else None
    elif msg.encoding == "32FC1":
        raw = struct.unpack_from("<f", data, v * msg.step + u * 4)[0]
        metres = raw if math.isfinite(raw) and raw > 0 else None
    else:
        return {"error": f"unsupported depth encoding {msg.encoding}"}
    return {"centre_m": _round(metres), "pixel": [u, v], "size": [msg.width, msg.height]}


def _pick_topics(node, only, summary):
    """Choose one topic per slot: the profile's preference when it is in the graph, else the first match by type."""
    types = dict(node.get_topic_names_and_types())
    by_type = collections.defaultdict(list)
    for name, tys in types.items():
        for ty in tys:
            by_type[ty].append(name)
    lidar = summary.get("lidar_scan_topic")
    fused = (summary.get("localization_config") or {}).get("fused_sources") or {}
    imus = [e["topic"] for e in summary.get("imu_topics") or [] if e.get("topic")]
    images = by_type.get("sensor_msgs/msg/Image", [])
    clouds = by_type.get("sensor_msgs/msg/PointCloud2", [])
    scans = [t for t in by_type.get("sensor_msgs/msg/LaserScan", []) if "visualization" not in t]
    picks = {
        "scan": ([lidar] if lidar in types else []) + scans,
        "imu": imus + by_type.get("sensor_msgs/msg/Imu", []),
        "odom": list(fused.values()) + by_type.get("nav_msgs/msg/Odometry", []),
        "battery": by_type.get("sensor_msgs/msg/BatteryState", []),
        "tof": [t for t in clouds if "tof" in t.lower()],
        "depth": [t for t in images if "depth" in t.lower()],
        "joints": [t for t in by_type.get("sensor_msgs/msg/JointState", []) if t.endswith("joint_states")],
        "diagnostics": [t for t in by_type.get("diagnostic_msgs/msg/DiagnosticArray", []) if t.endswith("diagnostics")],
    }
    chosen = {}
    for slot in _SLOTS:
        if only and slot not in only:
            continue
        for topic in picks[slot]:
            if topic in types:
                chosen[slot] = (topic, types[topic][0])
                break
    return chosen


def _pose(o):
    p, t = o.pose.pose, o.twist.twist
    return {"frame": o.header.frame_id, "x": _round(p.position.x), "y": _round(p.position.y),
            "yaw_deg": _round(math.degrees(2 * math.atan2(p.orientation.z, p.orientation.w)), 1),
            "linear_mps": [_round(t.linear.x, 4), _round(t.linear.y, 4)], "angular_rps": _round(t.angular.z, 4),
            "stationary": max(abs(t.linear.x), abs(t.linear.y), abs(t.angular.z)) < 0.015}


def _battery(b):
    pct = b.percentage * 100.0 if 0.0 <= b.percentage <= 1.0 else b.percentage
    return {"percent": _round(pct, 1), "voltage_v": _round(b.voltage, 2), "current_a": _round(b.current, 2),
            "status": _BATTERY_STATUS.get(b.power_supply_status, str(b.power_supply_status)),
            "charging": b.power_supply_status == 1}


def _wheels(j):
    return {n: _round(v, 3) for n, v in zip(j.name, j.velocity)}


def _diag(arr):
    return [{"name": s.name, "level": _level(s.level), "message": s.message} for s in arr.status]


# slot -> (output key, reducer applied to the latest message)
REDUCERS = {
    "scan": ("lidar", _scan_sections), "odom": ("pose", _pose), "imu": ("tilt", lambda m: _tilt(m.orientation)),
    "battery": ("battery", _battery), "tof": ("tof", _pointcloud_ranges), "depth": ("depth", _depth_centre),
    "joints": ("wheels_rps", _wheels), "diagnostics": ("diagnostics", _diag),
}


def _subscribe(node, chosen, on_msg):
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    from ros2_utils import get_msg_type
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    def guarded(slot):
        def callback(msg):
            try:
                on_msg(slot, msg)
            except Exception as exc:  # an exception escaping a callback would end the executor's spin loop
                print(f"[snapshot] {slot} reducer failed: {exc}", file=sys.stderr)
        return callback

    return [node.create_subscription(get_msg_type(ty), topic, guarded(slot), qos) for slot, (topic, ty) in chosen.items()]


def _service_names(summary, only):
    if only and "state" not in only:
        return []
    return sorted({s for s in [(summary.get("estop_config") or {}).get("service_name"),
                               (summary.get("velocity_chain") or {}).get("mode_service"),
                               *(summary.get("toggles") or {}).values()] if s})


def _assemble(node, chosen, sections, only, extra, controllers=None):
    """Final result: reduced sensor sections plus graph facts, shared by the local and daemon paths."""
    out = {"topics": {s: chosen[s][0] for s in chosen}}
    for slot, value in sections.items():
        out[REDUCERS[slot][0]] = value
    out.update(extra)
    if not only or "controllers" in only:
        out["controllers"] = (controllers or (lambda: _controllers(node)))()
    names = {n for n, _ns in node.get_node_names_and_namespaces()}
    out["nodes"] = {"count": len(names), "nav2": [n for n in _NAV2_NODES if n in names]}
    silent = [s for s in chosen if s not in sections]
    if silent:
        ages = extra.get("age_s", {})
        out["silent_topics"] = {s: chosen[s][0] + (f" (last message {ages[s]} s ago)" if s in ages else "") for s in silent}
    absent = [s for s in _SLOTS if (not only or s in only) and s not in chosen]
    if absent:
        out["no_topic_for"] = absent
    return out


def cmd_snapshot(args):
    from ros2_utils import ROS2CLI, output, ros2_context, try_fastd

    only = sorted({s.strip() for s in args.only.split(",")}) if args.only else []
    if not args.rates:  # the fast daemon keeps sensors subscribed: no rclpy start-up, answers from warm data
        resp = try_fastd("snapshot", {"only": only}, timeout=10.0)
        if resp is not None and "error" not in resp:
            return output(resp)
    try:
        import rclpy
        from ros2_profile import load_profile_summary
        from ros2_robot_state import StateReader

        summary = load_profile_summary(readonly=True) or {}
        with ros2_context():
            node = ROS2CLI("snapshot")
            chosen = _pick_topics(node, set(only), summary)
            services = _service_names(summary, only)
            states = StateReader(node, services) if services else None
            latest, stamps = {}, collections.defaultdict(list)

            def on_msg(slot, msg):
                latest[slot] = msg
                stamps[slot].append(time.monotonic())

            _subscribe(node, chosen, on_msg)
            begin = time.monotonic()
            while time.monotonic() - begin < args.window:
                rclpy.spin_once(node, timeout_sec=0.05)
                if not args.rates and len(latest) == len(chosen) and time.monotonic() - begin > 0.2:
                    break
            window = time.monotonic() - begin
            extra = {"window_s": round(window, 2)}
            if args.rates:
                extra["rates_hz"] = {chosen[s][0]: _round((len(v) - 1) / (v[-1] - v[0]), 1)
                                     for s, v in stamps.items() if len(v) > 1 and v[-1] > v[0]}
            if states is not None:
                extra["service_state"] = states.finish(timeout=0.5)
            out = _assemble(node, chosen, {s: REDUCERS[s][1](m) for s, m in latest.items()}, set(only), extra)
        output(out)
    except Exception as exc:  # pragma: no cover - needs a live graph
        output({"error": str(exc)})


def _start_hub(name, build):
    """A dedicated node whose subscriptions all exist before its own executor thread starts.

    Subscriptions added to the daemon's already-spinning executor stop being serviced while the daemon is idle,
    and re-creating a subscription on the same node receives nothing; a fresh node per hub avoids both.
    """
    import threading

    import rclpy
    from rclpy.node import Node

    node = Node(name)
    extras = build(node)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    return {"node": node, "executor": executor, **(extras or {})}


def _stop_hub(hub):
    try:
        hub["executor"].shutdown()
        hub["node"].destroy_node()
    except Exception:
        pass


def daemon_snapshot(node, params, state, wait=1.5):
    """Serve `snapshot` from the fast daemon (called with its lock held). Every sensor stays subscribed."""
    from ros2_profile import load_profile_summary

    only = set(params.get("only") or [])
    summary = load_profile_summary(readonly=True) or {}
    services = params.get("services") or _service_names(summary, set())
    hub = state.get("hub")
    if hub is None or hub["services"] != services:  # first call, a different service set, or silent topics last time
        if hub is not None:
            _stop_hub(hub)
        chosen, data = _pick_topics(node, set(), summary), {}

        def build(hub_node):
            from ros2_robot_state import StateReader
            _subscribe(hub_node, chosen, lambda slot, m: data.__setitem__(slot, (REDUCERS[slot][1](m), time.monotonic())))
            return {"reader": StateReader(hub_node, services) if services else None}

        hub = state["hub"] = _start_hub("skill_fastd_hub", build)
        hub.update(chosen=chosen, data=data, services=services)
    chosen, data = hub["chosen"], hub["data"]
    deadline = time.monotonic() + wait
    while len(data) < len(chosen) and time.monotonic() < deadline:
        time.sleep(0.02)
    if hub["reader"] is not None and not all(len(v) >= 2 for v in hub["reader"].events.values()):
        time.sleep(0.25)  # replay of the last e-stop/mode calls is still arriving
    now = time.monotonic()
    wanted = {s: c for s, c in chosen.items() if not only or s in only}
    fresh = {s: v for s, (v, t) in dict(data).items() if s in wanted and now - t < _STALE_S}
    extra = {"source": "fast daemon", "age_s": {s: round(now - t, 2) for s, (_v, t) in dict(data).items() if s in wanted}}
    if hub["reader"] is not None and (not only or "state" in only):
        from ros2_robot_state import last_setbool_state
        extra["service_state"] = {s: last_setbool_state(evs[-20:]) for s, evs in hub["reader"].events.items()}
    out = _assemble(node, wanted, fresh, only, extra, controllers=lambda: _daemon_controllers(node))
    if any(s not in data for s in wanted):
        _stop_hub(hub)
        state["hub"] = None  # a topic never reported: rebuild on the next call
    return out


def _daemon_controllers(node):
    from ros2_fastd import _handle_list_controllers
    resp = _handle_list_controllers(node, {"controller_manager": "/controller_manager", "timeout": 3.0})
    if "error" in resp:
        return {"error": resp["error"]}
    return {c["name"]: c["state"] for c in resp.get("controllers", [])}


def _level(raw):
    return int.from_bytes(raw, "little") if isinstance(raw, (bytes, bytearray)) else int(raw)


def _controllers(node):
    try:
        from controller_manager_msgs.srv import ListControllers
        from ros2_control import _call_cm_service
        result, err = _call_cm_service(node, ListControllers, "/controller_manager", "list_controllers",
                                       ListControllers.Request(), 3.0)
        if err:
            return {"error": err.get("error", "controller manager not reachable")}
        return {c.name: c.state for c in result.controller}
    except Exception as exc:
        return {"error": str(exc)}


# ---------------------------------------------------------------------------
# look
# ---------------------------------------------------------------------------

def _pick_camera(node):
    images = [t for t, tys in node.get_topic_names_and_types()
              if "sensor_msgs/msg/Image" in tys or "sensor_msgs/msg/CompressedImage" in tys]
    colour = [t for t in images if any(k in t.lower() for k in ("color", "rgb", "image_raw")) and "depth" not in t.lower()
              and not t.endswith("compressed")]
    return (colour or [t for t in images if "depth" not in t.lower()] or [None])[0]


def _capture(topic, name, timeout, no_profile):
    """Run the shared capture-image handler in-process; returns its JSON result."""
    import argparse

    from ros2_topic import cmd_topics_capture_image
    buf = io.StringIO()
    ns = argparse.Namespace(topic=topic, output=name, timeout=timeout, type="auto", no_profile=no_profile, inline=False)
    with contextlib.redirect_stdout(buf):
        try:
            cmd_topics_capture_image(ns)
        except SystemExit:
            pass
    try:
        return json.loads(buf.getvalue())
    except ValueError:
        return {"error": "capture failed", "raw": buf.getvalue()[:200]}


def _frame_difference(path_a, path_b):
    import cv2
    import numpy as np
    a, b = cv2.imread(path_a, cv2.IMREAD_GRAYSCALE), cv2.imread(path_b, cv2.IMREAD_GRAYSCALE)
    if a is None or b is None or a.shape != b.shape:
        return {"error": "frames could not be compared"}
    diff = cv2.absdiff(a, b)
    changed = float((diff > 30).mean())
    return {"mean_grey_diff": round(float(diff.mean()), 2), "changed_pixels_pct": round(changed * 100, 3),
            "changed": changed > 0.01}


def _write_frame(msg, path, topic, no_profile):
    import cv2

    from ros2_topic import camera_rotation, image_to_bgr
    deg = camera_rotation(topic, no_profile)[0]
    cv2.imwrite(path, image_to_bgr(msg, deg))


def daemon_look(node, params, state):
    """Serve `look` from the fast daemon: one raw (undecoded) camera subscription per topic, kept open."""
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message

    from ros2_utils import get_msg_type

    topic = params.get("topic") or _pick_camera(node)
    if not topic:
        return {"error": "no camera image topic found"}
    timeout = float(params.get("timeout", 5.0))
    cams = state.setdefault("cams", {})
    if topic not in cams:
        ty = dict(node.get_topic_names_and_types())[topic][0]
        cam = {"cls": get_msg_type(ty), "raw": None, "stamp": 0.0}

        def build(hub_node):
            hub_node.create_subscription(cam["cls"], topic, lambda data: cam.update(raw=data, stamp=time.monotonic()),
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
        cam["hub"] = _start_hub("skill_fastd_cam", build)
        cams[topic] = cam
    cam = cams[topic]

    def next_frame(after):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cam["stamp"] > after:
                return deserialize_message(cam["raw"], cam["cls"])
            time.sleep(0.02)
        return None

    first = next_frame(time.monotonic() - 1.0)  # a frame from the last second is fresh enough
    if first is None:
        _stop_hub(cam["hub"])
        del cams[topic]  # rebuild on the next call
        return {"error": f"No image received from {topic} within {timeout} seconds", "topic": topic,
                "hint": _silent_camera_hint(topic)}
    no_profile = params.get("no_profile", False)
    _write_frame(first, params["output"], topic, no_profile)
    result = {"topic": topic, "path": params["output"], "source": "fast daemon"}
    if params.get("diff"):
        time.sleep(float(params["diff"]))
        second = next_frame(time.monotonic() - 0.2)
        if second is None:
            return {"error": f"No second image from {topic}", "topic": topic}
        root, ext = os.path.splitext(params["output"])
        after = f"{root}_2{ext or '.jpg'}"
        _write_frame(second, after, topic, no_profile)
        result.update(path_after=after, seconds_apart=params["diff"], **_frame_difference(params["output"], after))
    return result


def capture_frame(path, timeout=5.0):
    """Save one colour frame to *path* (daemon first, then local). Returns ``{"path": ...}`` or ``{"error": ...}``."""
    from ros2_utils import ROS2CLI, resolve_output_path, ros2_context, try_fastd

    resolved = resolve_output_path(path)
    resp = try_fastd("look", {"topic": None, "output": resolved, "diff": None, "timeout": timeout, "no_profile": False},
                     timeout=timeout * 2 + 5)
    if resp is not None and "error" not in resp:
        return {"path": resp.get("path", resolved), "topic": resp.get("topic")}
    try:
        with ros2_context():
            topic = _pick_camera(ROS2CLI("look"))
            if not topic:
                return {"error": "no camera image topic found"}
            first = _capture(topic, path, timeout, False)
            return dict(first, topic=topic)
    except Exception as exc:  # pragma: no cover - needs a live graph
        return {"error": str(exc)}


def cmd_look(args):
    from ros2_utils import ROS2CLI, output, resolve_output_path, ros2_context, try_fastd

    path = resolve_output_path(args.output)
    resp = try_fastd("look", {"topic": args.topic, "output": path, "diff": args.diff, "timeout": args.timeout,
                              "no_profile": args.no_profile}, timeout=args.timeout * 2 + (args.diff or 0) + 5)
    if resp is not None and "error" not in resp:
        return output(resp)
    try:
        with ros2_context():
            topic = args.topic or _pick_camera(ROS2CLI("look"))
            if not topic:
                return output({"error": "no camera image topic found"})
            first = _capture(topic, args.output, args.timeout, args.no_profile)
            if "error" in first:
                return output(dict(first, topic=topic, hint=_silent_camera_hint(topic)))
            result = {"topic": topic, "path": first["path"]}
            if args.diff:
                time.sleep(args.diff)
                second = _capture(topic, f"{os.path.splitext(args.output)[0]}_2{os.path.splitext(args.output)[1] or '.jpg'}",
                                  args.timeout, args.no_profile)
                if "error" in second:
                    return output(dict(second, topic=topic))
                result.update(path_after=second["path"], seconds_apart=args.diff,
                              **_frame_difference(first["path"], second["path"]))
        output(result)
    except Exception as exc:  # pragma: no cover - needs a live graph
        output({"error": str(exc)})


def _silent_camera_hint(topic):
    from ros2_topic import stream_hint
    return stream_hint(topic)


# ---------------------------------------------------------------------------
# follow: keep a visual target centred and at a distance
# ---------------------------------------------------------------------------

# u, v: pixel centre; bottom: lowest pixel row of the target; width: its width in pixels
Detection = namedtuple("Detection", "u v bottom width")

# HSV ranges (OpenCV scale: H 0-179). A list means the colour wraps around (red).
COLORS = {
    "red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "orange": [((10, 120, 70), (22, 255, 255))],
    "yellow": [((22, 100, 70), (35, 255, 255))],
    "green": [((36, 60, 50), (85, 255, 255))],
    "cyan": [((85, 80, 70), (95, 255, 255))],
    "blue": [((96, 120, 50), (104, 255, 255))],
    "purple": [((105, 50, 70), (150, 255, 255))],
    "pink": [((150, 60, 100), (170, 255, 255))],
}
SHAPES = ("circle", "triangle", "square", "rectangle")
MIN_AREA_PX = 40


def _cv():
    import cv2
    import numpy as np
    return cv2, np


def color_mask(bgr, ranges):
    cv2, np = _cv()
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = None
    for lo, hi in ranges:
        part = cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def parse_hsv(text):
    """``h_lo,h_hi,s_min,v_min`` -> one HSV range."""
    h_lo, h_hi, s_min, v_min = (int(x) for x in text.split(","))
    return [((h_lo, s_min, v_min), (h_hi, 255, 255))]


class ColorDetector:
    def __init__(self, ranges, min_area=MIN_AREA_PX):
        self.ranges, self.min_area = ranges, min_area

    def find(self, bgr):
        cv2, _np = _cv()
        count, _labels, stats, centres = cv2.connectedComponentsWithStats(color_mask(bgr, self.ranges))
        blobs = [(stats[i, cv2.CC_STAT_AREA], i) for i in range(1, count) if stats[i, cv2.CC_STAT_AREA] >= self.min_area]
        if not blobs:
            return None
        i = max(blobs)[1]
        return Detection(float(centres[i][0]), float(centres[i][1]), float(stats[i, cv2.CC_STAT_TOP] + stats[i, cv2.CC_STAT_HEIGHT]),
                         float(stats[i, cv2.CC_STAT_WIDTH]))


def classify_shape(contour):
    """Name of the simple shape *contour* looks like, or None."""
    cv2, np = _cv()
    area, perimeter = cv2.contourArea(contour), cv2.arcLength(contour, True)
    if perimeter <= 0:
        return None
    if 4 * math.pi * area / perimeter ** 2 > 0.8:
        return "circle"
    corners = len(cv2.approxPolyDP(contour, 0.04 * perimeter, True))
    if corners == 3:
        return "triangle"
    if corners == 4:
        _x, _y, w, h = cv2.boundingRect(contour)
        return "square" if 0.85 <= w / max(h, 1) <= 1.18 else "rectangle"
    return None


class ShapeDetector:
    """The largest outline of *shape*, in the colour mask when a colour is given, else in the image edges."""

    def __init__(self, shape, ranges=None, min_area=150):
        self.shape, self.ranges, self.min_area = shape, ranges, min_area

    def _binary(self, bgr):
        cv2, np = _cv()
        if self.ranges:
            return color_mask(bgr, self.ranges)
        edges = cv2.Canny(cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0), 60, 150)
        return cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    def find(self, bgr):
        cv2, _np = _cv()
        contours, _h = cv2.findContours(self._binary(bgr), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            found = classify_shape(contour)
            if area < self.min_area or found is None or not (found == self.shape or (self.shape == "rectangle" and found == "square")):
                continue
            if best is None or area > best[0]:
                best = (area, contour)
        if best is None:
            return None
        x, y, w, h = cv2.boundingRect(best[1])
        return Detection(x + w / 2.0, y + h / 2.0, float(y + h), float(w))


class MarkerDetector:
    """ArUco / AprilTag marker (``aruco``, ``aruco:5x5_100``, ``apriltag``, ``apriltag:25h9``), optionally one id."""

    def __init__(self, spec="aruco", marker_id=None):
        cv2, _np = _cv()
        family, _, variant = spec.partition(":")
        family = family.lower()
        name = ("DICT_APRILTAG_" + (variant or "36h11")) if family == "apriltag" else ("DICT_" + (variant or "4x4_50").upper())
        if family not in ("aruco", "apriltag") or not hasattr(cv2.aruco, name):
            raise ValueError(f"unknown marker dictionary {spec!r}: use aruco[:4x4_50|5x5_100|6x6_250|...] or apriltag[:36h11|25h9|16h5]")
        self.marker_id = marker_id
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        if hasattr(cv2.aruco, "ArucoDetector"):                       # OpenCV 4.7+
            self._detect = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters()).detectMarkers
        else:                                                         # older OpenCV (4.6 on Ubuntu)
            params = cv2.aruco.DetectorParameters_create()
            self._detect = lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)

    def find(self, bgr):
        cv2, np = _cv()
        corners, ids, _rejected = self._detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        best = None
        for quad, ident in zip(corners, [] if ids is None else ids.flatten()):
            if self.marker_id is not None and int(ident) != self.marker_id:
                continue
            pts = quad.reshape(4, 2)
            width = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
            if best is None or width > best.width:
                best = Detection(float(pts[:, 0].mean()), float(pts[:, 1].mean()), float(pts[:, 1].max()), width)
        return best


class TemplateDetector:
    """A reference image, matched at several scales (a quarter-size copy of the frame keeps it fast)."""

    SCALES = (0.5, 0.7, 1.0, 1.4, 2.0)

    def __init__(self, path, threshold=0.65):
        cv2, _np = _cv()
        image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"cannot read the template image {path!r}")
        self.template, self.threshold = image, threshold

    def find(self, bgr):
        cv2, _np = _cv()
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        best = None
        for scale in self.SCALES:
            tpl = cv2.resize(self.template, None, fx=scale, fy=scale)
            if tpl.shape[0] >= gray.shape[0] or tpl.shape[1] >= gray.shape[1]:
                continue
            _min, score, _lo, loc = cv2.minMaxLoc(cv2.matchTemplate(gray, tpl, cv2.TM_CCOEFF_NORMED))
            if score >= self.threshold and (best is None or score > best[0]):
                best = (score, loc, tpl.shape)
        if best is None:
            return None
        _score, (x, y), (h, w) = best
        return Detection(x + w / 2.0, y + h / 2.0, float(y + h), float(w))


class PluginDetector:
    """``path/to/file.py:function``; the function takes a BGR array and returns None or ``(u, v, bottom, width)``."""

    def __init__(self, spec):
        import importlib.util
        path, _, name = spec.rpartition(":")
        if not path or not name:
            raise ValueError("--detector must be path/to/file.py:function")
        module_spec = importlib.util.spec_from_file_location("follow_plugin", path)
        module = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(module)
        self.function = getattr(module, name)

    def find(self, bgr):
        found = self.function(bgr)
        return None if found is None else Detection(*(float(x) for x in found))


def build_detector(args):
    """The detector the command-line options ask for; exactly one kind of target is required."""
    ranges = None
    if getattr(args, "hsv", None):
        ranges = parse_hsv(args.hsv)
    elif getattr(args, "color", None):
        if args.color.lower() not in COLORS:
            raise ValueError(f"unknown colour {args.color!r}: {', '.join(COLORS)} (or --hsv h_lo,h_hi,s_min,v_min)")
        ranges = COLORS[args.color.lower()]
    if getattr(args, "detector", None):
        return PluginDetector(args.detector)
    if getattr(args, "marker", None):
        return MarkerDetector(args.marker, getattr(args, "marker_id", None))
    if getattr(args, "template", None):
        return TemplateDetector(args.template)
    if getattr(args, "shape", None):
        return ShapeDetector(args.shape, ranges)
    if ranges:
        return ColorDetector(ranges)
    raise ValueError("name a target: --color, --hsv, --shape, --marker, --template or --detector")


# --------------------------------------------------------------------------------------------------------------------

def _clip(x, lo, hi):
    return max(lo, min(hi, x))


def _slew(current, want, step):
    return current + _clip(want - current, -step, step)


class Follower:
    """Pixels in, velocity out. Forward, sideways and turn are blended, damped and slew-limited for smooth motion."""

    KW, KY, KD, KX = 0.7, 0.55, 0.12, 0.8   # rotate, strafe, damping, forward gains

    def __init__(self, fx, fy, cx, cy, target_m=None, holonomic=True, camera_height_m=None, object_width_m=None,
                 max_vx=0.12, max_vy=0.12, max_wz=0.6):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.target_m, self.holonomic = target_m, holonomic
        self.camera_height_m, self.object_width_m = camera_height_m, object_width_m
        self.max_vx, self.max_vy, self.max_wz = max_vx, max_vy, max_wz
        self.vx = self.vy = self.wz = 0.0
        self.bearing = None      # smoothed horizontal angle to the target, rad, + = right
        self.distance = None     # smoothed distance, m
        self._prev = None
        self.last_seen = None

    def estimate_distance(self, det, depth_m=None):
        """Depth reading when valid, else the known object width, else the floor line under the target."""
        if depth_m is not None:
            return depth_m
        if self.object_width_m and det.width > 2:
            return self.fx * self.object_width_m / det.width
        if self.camera_height_m and det.bottom - self.cy > 3:
            return self.camera_height_m * self.fy / (det.bottom - self.cy)
        return None

    def update(self, det, now, depth_m=None):
        """Velocity ``(vx, vy, wz)`` for a frame in which the target was seen at *det*."""
        self.last_seen = now
        raw = math.atan((det.u - self.cx) / self.fx)
        self.bearing = raw if self._prev is None else 0.6 * self.bearing + 0.4 * raw
        rate = 0.0 if self._prev is None else (self.bearing - self._prev[0]) / max(1e-3, now - self._prev[1])
        self._prev = (self.bearing, now)
        dist = self.estimate_distance(det, depth_m)
        if dist is not None:
            self.distance = dist if self.distance is None else 0.7 * self.distance + 0.3 * dist
        d = self.distance or 0.5
        wz = _clip(-(self.KW * self.bearing + self.KD * rate), -self.max_wz, self.max_wz)
        vy = _clip(-self.KY * d * math.tan(self.bearing), -self.max_vy, self.max_vy) if self.holonomic else 0.0
        vx = 0.0
        if self.target_m is not None and self.distance:
            vx = _clip(self.KX * (d - self.target_m), 0.0, self.max_vx) * max(0.35, 1 - abs(math.degrees(self.bearing)) / 35)
        self.vx, self.vy, self.wz = _slew(self.vx, vx, 0.012), _slew(self.vy, vy, 0.012), _slew(self.wz, wz, 0.05)
        return self.vx, self.vy, self.wz

    def lost(self, now):
        """Velocity after a frame without the target: ease to a stop once it has been gone for half a second."""
        if self.last_seen is None or now - self.last_seen > 0.5:
            self.vx, self.vy, self.wz = _slew(self.vx, 0, 0.02), _slew(self.vy, 0, 0.02), _slew(self.wz, 0, 0.1)
            self._prev = None
        return self.vx, self.vy, self.wz


# --------------------------------------------------------------------------------------------------------------------

def _profile_facts():
    from ros2_profile_context import guard_inputs
    summary, _over = guard_inputs()
    binding = (summary.get("safety_limits") or {}).get("binding") or {}
    sensing = summary.get("obstacle_sensing") or {}
    depth = next((s for s in sensing.get("sources") or [] if s.get("type") == "depth"), None)
    return summary, binding, depth


def is_holonomic(drive_type):
    """Profile ``drive_type`` of a base that can strafe (``holonomic_omni``, ``holonomic_mecanum``, ...)."""
    return any(k in str(drive_type or "").lower() for k in ("holonomic", "omni", "mecanum"))


def cmd_follow(args):
    from ros2_utils import output
    """Follow the target until --duration, Ctrl-C, or the stream ends; the final JSON says why it ended."""
    try:
        detector = build_detector(args)
    except (ValueError, ImportError, AttributeError, OSError) as exc:
        return output({"error": str(exc)})
    summary, binding, depth_source = _profile_facts()
    topic = args.topic or summary.get("cmd_vel_topic")
    max_vel = args.max_vel or binding.get("linear_x")
    max_ang = args.max_ang or binding.get("angular_z")
    if not topic or not max_vel or not max_ang:
        return output({"error": "no velocity topic or speed limits in the profile: pass --topic, --max-vel and --max-ang"})
    holonomic = args.drive == "holonomic" or (args.drive == "auto" and is_holonomic(summary.get("drive_type")))
    max_vel = min(float(max_vel), args.speed)

    import numpy as np
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    from ros2_topic import camera_rotation, image_to_bgr
    from ros2_utils import ROS2CLI, ros2_context

    state = {"img": None, "info": None, "depth": None, "stamp": 0.0}
    with ros2_context():
        node = ROS2CLI("follow")
        image_topic = args.image_topic
        for _ in range(60 if not image_topic else 0):   # a new node sees the graph only after discovery
            rclpy.spin_once(node, timeout_sec=0.05)
            image_topic = _pick_camera(node)
            if image_topic:
                break
        if not image_topic:
            return output({"error": "no colour camera topic found: pass --image-topic"})
        if camera_rotation(image_topic, False)[0]:
            return output({"error": f"{image_topic} is rotated by the profile; follow needs an upright image (set --image-topic to an unrotated camera)"})
        info_topic = args.info_topic or image_topic.rsplit("/", 1)[0] + "/camera_info"
        depth_topic = args.depth_topic or (depth_source or {}).get("topic")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        def on_image(msg):
            state["img"], state["stamp"] = image_to_bgr(msg, 0), time.time()

        def on_depth(msg):
            if msg.encoding in ("16UC1", "mono16"):
                state["depth"] = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) * 0.001

        node.create_subscription(CameraInfo, info_topic, lambda m: state.__setitem__("info", list(m.k)), qos)
        node.create_subscription(Image, image_topic, on_image, qos)
        if depth_topic and not args.no_depth:
            node.create_subscription(Image, depth_topic, on_depth, qos)

        def spin(seconds):
            end = time.time() + seconds
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.02)

        spin(0.3)
        deadline = time.time() + 5
        while (state["info"] is None or state["img"] is None) and time.time() < deadline:
            spin(0.1)
        if state["info"] is None or state["img"] is None:
            return output({"error": f"no camera data on {image_topic} / {info_topic}"})
        k = state["info"]
        follower = Follower(k[0], k[4], k[2], k[5], target_m=None if args.keep_centered else args.distance, holonomic=holonomic,
                            camera_height_m=args.camera_height, object_width_m=args.size, max_vx=max_vel * 0.8,
                            max_vy=max_vel * 0.8, max_wz=max_ang)

        def depth_at(det):
            d = state["depth"]
            if d is None:
                return None
            h, w = d.shape
            u, v = int(round(det.u)), int(round(det.v))
            window = d[max(0, v - 4):min(h, v + 5), max(0, u - 4):min(w, u + 5)]
            window = window[(window > 0.3) & (window < 8)]
            return float(np.median(window)) if window.size >= 5 else None

        cmd = [sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "ros2_cli.py"), "topics", "publish-stream", topic,
               "--max-vel", str(max_vel), "--max-ang", str(max_ang), "--rate", "20", "--idle-timeout", "0.4",
               "--duration", str(args.duration + 10)]
        for flag, attr in (("--no-obstacle-stop", "no_obstacle_stop"), ("--allow-single-beam", "allow_single_beam")):
            if getattr(args, attr, False):
                cmd.append(flag)
        stream = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        t0, frames, seen, ended = time.time(), 0, 0, "duration"
        try:
            while time.time() - t0 < args.duration:
                if stream.poll() is not None:
                    ended = "stream ended"
                    break
                state["stamp"] = 0
                end = time.time() + 2
                while state["stamp"] == 0 and time.time() < end:
                    rclpy.spin_once(node, timeout_sec=0.02)
                if state["stamp"] == 0:
                    ended = "camera stopped"
                    break
                det, now = detector.find(state["img"]), time.time()
                frames += 1
                if det:
                    seen += 1
                    vx, vy, wz = follower.update(det, now, depth_at(det))
                else:
                    vx, vy, wz = follower.lost(now)
                try:
                    stream.stdin.write(json.dumps({"vx": round(vx, 4), "vy": round(vy, 4), "wz": round(wz, 4)}) + "\n")
                    stream.stdin.flush()
                except BrokenPipeError:
                    ended = "stream ended"
                    break
        except KeyboardInterrupt:
            ended = "interrupted"
        finally:
            out, err = stream.communicate(timeout=10)   # closes stdin: the stream zeroes and ends
    try:
        stream_result = json.loads(out) if out.strip() else {}
    except ValueError:
        stream_result = {"raw": out[:200]}
    result = {"success": ended in ("duration", "interrupted") and stream_result.get("success", True) is not False, "ended_by": ended,
              "seconds": round(time.time() - t0, 1), "frames": frames, "target_seen_frames": seen,
              "final_bearing_deg": None if follower.bearing is None else round(math.degrees(follower.bearing), 1),
              "final_distance_m": None if follower.distance is None else round(follower.distance, 2), "stream": stream_result}
    if err.strip():
        result["stream_events"] = err.strip()[-400:]
    if not seen:
        result["warning"] = "the target was never seen"
    return output(result)

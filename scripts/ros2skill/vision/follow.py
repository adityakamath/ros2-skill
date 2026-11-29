#!/usr/bin/env python3
"""``follow``: keep a visual target centred (and at a set distance) with the base, driven through ``topics publish-stream``.

The target is found by a detector (colour, shape, ArUco/AprilTag marker, template image, or a user function); the
controller is the same for all of them and sends forward, sideways and turning velocity together on a holonomic base.
Detection is read-only; every velocity goes through ``publish-stream`` (limits, obstacle stop, motion lock, e-stop).
"""

import json
import math
import os
import subprocess
import sys
import time
from collections import namedtuple

from ros2skill.paths import CLI_PATH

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
    "purple": [((115, 70, 60), (150, 255, 255))],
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
    kinds = [name for name, given in (("--detector", getattr(args, "detector", None)), ("--marker", getattr(args, "marker", None)),
                                      ("--template", getattr(args, "template", None)),
                                      ("--color/--hsv/--shape", getattr(args, "shape", None) or getattr(args, "color", None) or getattr(args, "hsv", None)))
             if given]
    if len(kinds) > 1:
        raise ValueError(f"choose one kind of target, got {' and '.join(kinds)} (--color and --shape may be combined)")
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

    SEARCH_AFTER_S = 1.0   # lost this long: turn on the spot to find it again
    SEARCH_TURN_RAD = 2 * math.pi + 0.35   # a full turn and a little more, then give up

    def __init__(self, fx, fy, cx, cy, target_m=None, holonomic=True, camera_height_m=None, object_width_m=None,
                 max_vx=0.12, max_vy=0.12, max_wz=0.6, search=True, search_speed=0.4):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.target_m, self.holonomic = target_m, holonomic
        self.camera_height_m, self.object_width_m = camera_height_m, object_width_m
        self.max_vx, self.max_vy, self.max_wz = max_vx, max_vy, max_wz
        self.vx = self.vy = self.wz = 0.0
        self.search, self.search_speed = search, min(search_speed, max_wz)
        self.search_turned = 0.0      # radians turned while searching since the target was last seen
        self.search_direction = 1.0   # + = counter-clockwise (left); towards where the target was last seen
        self.exhausted = False        # a full turn without finding it
        self._lost_at, self._last_lost_call = None, None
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
        self._lost_at = self._last_lost_call = None
        self.search_turned, self.exhausted = 0.0, False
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
        if abs(self.bearing) > 1e-3:
            self.search_direction = -1.0 if self.bearing > 0 else 1.0   # it was to the right: turn clockwise (negative wz)
        self.vx, self.vy, self.wz = _slew(self.vx, vx, 0.012), _slew(self.vy, vy, 0.012), _slew(self.wz, wz, 0.05)
        return self.vx, self.vy, self.wz

    def lost(self, now):
        """Velocity after a frame without the target.

        Gone for half a second: ease to a stop. Gone for ``SEARCH_AFTER_S``: turn on the spot towards where it was last
        seen (left when it was never seen), up to one full turn, then stop and set ``exhausted``.
        """
        if self._lost_at is None:
            self._lost_at = self.last_seen if self.last_seen is not None else now
        dt = 0.0 if self._last_lost_call is None else min(0.2, max(0.0, now - self._last_lost_call))
        self._last_lost_call = now
        gone_for = now - self._lost_at
        if self.search and not self.exhausted and gone_for > self.SEARCH_AFTER_S:
            self.vx, self.vy = _slew(self.vx, 0, 0.02), _slew(self.vy, 0, 0.02)
            self.wz = _slew(self.wz, self.search_direction * self.search_speed, 0.05)
            self.search_turned += abs(self.wz) * dt
            if self.search_turned >= self.SEARCH_TURN_RAD:
                self.exhausted = True
            self._prev = None
        elif self.last_seen is None or gone_for > 0.5 or self.exhausted:
            self.vx, self.vy, self.wz = _slew(self.vx, 0, 0.02), _slew(self.vy, 0, 0.02), _slew(self.wz, 0, 0.1)
            self._prev = None
        return self.vx, self.vy, self.wz


# --------------------------------------------------------------------------------------------------------------------

def _profile_facts():
    from ros2skill.profile.context import guard_inputs
    summary, _over = guard_inputs()
    binding = (summary.get("safety_limits") or {}).get("binding") or {}
    sensing = summary.get("obstacle_sensing") or {}
    depth = next((s for s in sensing.get("sources") or [] if s.get("type") == "depth"), None)
    return summary, binding, depth


def is_holonomic(drive_type):
    """Profile ``drive_type`` of a base that can strafe (``holonomic_omni``, ``holonomic_mecanum``, ...)."""
    return any(k in str(drive_type or "").lower() for k in ("holonomic", "omni", "mecanum"))


def cmd_follow(args):
    """Follow: track the target and drive to ``--distance`` from it, until --duration, Ctrl-C or the stream ends."""
    return _pursue(args, track=False)


def cmd_track(args):
    """Track: find the target and turn on the spot until it is centred within ``--tolerance``; no driving.

    Ends once aligned (``--hold`` keeps it aligned as the target moves, until --duration).
    """
    return _pursue(args, track=True)


def _pursue(args, track):
    from ros2skill.core.utils import output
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
    drive = getattr(args, "drive", "auto")
    holonomic = drive == "holonomic" or (drive == "auto" and is_holonomic(summary.get("drive_type")))
    max_vel = min(float(max_vel), getattr(args, "speed", 0.15))

    import numpy as np
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    from ros2skill.ros.topic import camera_rotation, image_to_bgr
    from ros2skill.core.snapshot import _pick_camera
    from ros2skill.core.utils import ROS2CLI, ros2_context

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
        if image_topic.endswith(("/compressed", "compressedDepth")):
            return output({"error": f"{image_topic} is a compressed image; pass the raw topic with --image-topic"})
        info_topic = args.info_topic or image_topic.rsplit("/", 1)[0] + "/camera_info"
        depth_topic = None if track else (getattr(args, "depth_topic", None) or (depth_source or {}).get("topic"))
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        def on_image(msg):
            state["img"], state["stamp"] = image_to_bgr(msg, 0), time.time()

        def on_depth(msg):
            state["depth_at"] = time.time()
            if msg.encoding in ("16UC1", "mono16"):
                state["depth"] = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) * 0.001

        node.create_subscription(CameraInfo, info_topic, lambda m: state.__setitem__("info", list(m.k)), qos)
        node.create_subscription(Image, image_topic, on_image, qos)
        if depth_topic and not getattr(args, "no_depth", False):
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
        follower = Follower(k[0], k[4], k[2], k[5], target_m=None if track else args.distance, holonomic=holonomic and not track,
                            camera_height_m=getattr(args, "camera_height", None), object_width_m=getattr(args, "size", None), max_vx=max_vel * 0.8,
                            max_vy=max_vel * 0.8, max_wz=max_ang, search=not args.no_search, search_speed=args.search_speed)

        def depth_at(det):
            d = state["depth"]
            if d is None or time.time() - state.get("depth_at", 0.0) > 0.5:   # a stalled depth stream must not steer
                return None
            h, w = d.shape
            ch, cw = state["img"].shape[:2]
            u, v = int(round(det.u * w / cw)), int(round(det.v * h / ch))   # depth may have another resolution than colour
            window = d[max(0, v - 4):min(h, v + 5), max(0, u - 4):min(w, u + 5)]
            window = window[(window > 0.3) & (window < 8)]
            return float(np.median(window)) if window.size >= 5 else None

        cmd = [sys.executable, str(CLI_PATH), "topics", "publish-stream", topic,
               "--max-vel", str(max_vel), "--max-ang", str(max_ang), "--rate", "20", "--idle-timeout", "0.4",
               "--duration", str(args.duration + 10)]
        if getattr(args, "no_obstacle_stop", False):
            cmd.append("--no-obstacle-stop")
        stream = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1,
                                  env=dict(os.environ, ROS2_SKILL_LOCK_PARENT=str(os.getpid())))   # a plan's lock covers this child
        tolerance, hold = math.radians(getattr(args, "tolerance", 3.0)), getattr(args, "hold", False)
        aligned_since = None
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
                    if track:
                        aligned_since = (aligned_since or now) if abs(follower.bearing) <= tolerance else None
                        if aligned_since and not hold and now - aligned_since >= 0.5:
                            ended = "aligned"   # centred within the tolerance for half a second: tracking is done
                            break
                else:
                    aligned_since = None
                    vx, vy, wz = follower.lost(now)
                    if follower.exhausted and abs(wz) < 0.01:
                        ended = "target not found"   # a full turn without it: stop here rather than wander
                        break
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
    failed = "error" in stream_result or stream_result.get("success") is False
    result = {"success": ended in ("duration", "interrupted", "aligned") and not failed, "mode": "track" if track else "follow",
              "ended_by": ended,
              "seconds": round(time.time() - t0, 1), "frames": frames, "target_seen_frames": seen,
              "final_bearing_deg": None if follower.bearing is None else round(math.degrees(follower.bearing), 1),
              "final_distance_m": None if follower.distance is None else round(follower.distance, 2), "stream": stream_result}
    for key in ("error", "stopped_by", "obstacle"):   # what a caller needs to explain a failure, without digging into `stream`
        if key in stream_result:
            result[key] = stream_result[key]
    if err.strip():
        result["stream_events"] = err.strip()[-400:]
    if track and follower.bearing is not None:
        result["aligned"] = abs(follower.bearing) <= tolerance
        result["tolerance_deg"] = getattr(args, "tolerance", 3.0)
    if ended == "target not found":
        result["warning"] = "turned a full circle without finding the target; stopped"
    elif not seen:
        result["warning"] = "the target was never seen"
    return output(result)


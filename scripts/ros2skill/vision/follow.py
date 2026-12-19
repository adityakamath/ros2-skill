#!/usr/bin/env python3
"""``follow``: keep a visual target centred (and at a set distance) with the base, driven through ``topics publish-stream``.

The target is found by a detector (colour, shape, ArUco/AprilTag marker, template image, or a user function); the
controller is the same for all of them and sends forward, sideways and turning velocity together on a holonomic base.
Detection is read-only; every velocity goes through ``publish-stream`` (limits, obstacle stop, motion lock, e-stop).
"""

import math
from collections import namedtuple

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
    "purple": [((116, 45, 70), (150, 255, 255))],
    "pink": [((150, 60, 100), (170, 255, 255))],
}
SHAPES = ("circle", "triangle", "square", "rectangle")
MIN_AREA_PX = 80   # smaller blobs are clutter: a block seen from 3 m is about this big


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
    """The largest solid blob of the colour. Thin streaks and specks (shadows, reflections, a bluish wall) are not a target."""

    def __init__(self, ranges, min_area=MIN_AREA_PX, min_fill=0.45, max_aspect=3.5):
        self.ranges, self.min_area, self.min_fill, self.max_aspect = ranges, min_area, min_fill, max_aspect

    def candidates(self, bgr):
        """Every blob that could be the target: ``(area, Detection, (hue, saturation))``, largest first."""
        cv2, np = _cv()
        count, labels, stats, centres = cv2.connectedComponentsWithStats(color_mask(bgr, self.ranges))
        hsv, found = None, []
        for i in range(1, count):
            x, y, w, h, area = (int(v) for v in stats[i, :5])
            if area < self.min_area or area / (w * h) < self.min_fill or max(w / h, h / w) > self.max_aspect:
                continue
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV) if hsv is None else hsv
            pixels = hsv[y:y + h, x:x + w][labels[y:y + h, x:x + w] == i]
            angle = pixels[:, 0] * (math.pi / 90)   # OpenCV hue is half degrees and wraps (red)
            hue = math.atan2(float(np.sin(angle).mean()), float(np.cos(angle).mean())) * 90 / math.pi % 180
            found.append((area, Detection(float(centres[i][0]), float(centres[i][1]), float(y + h), float(w)),
                          (hue, float(np.median(pixels[:, 1])))))
        return sorted(found, key=lambda c: -c[0])

    def find(self, bgr):
        found = self.candidates(bgr)
        return found[0][1] if found else None


class TargetLock:
    """Stay on the one object first seen, not whatever else matches the detector.

    A target counts only after ``CONFIRM`` frames in a row (at the start, and again after it has been gone). For colour
    targets its own hue and saturation are learned then, and blobs of another shade are ignored for the rest of the run.
    """

    CONFIRM, LOST_AFTER = 3, 5        # frames
    HUE_TOL, SAT_TOL = 7.0, 55.0      # OpenCV units
    NEAR_PX = 120                     # confirming frames must show it in about the same place

    def __init__(self, detector):
        self.detector, self.signature = detector, None
        self.locked, self.streak, self.misses, self.last, self.seen = False, [], 0, None, 0
        self.rejected = 0             # frames where something matched the colour but was not the target

    def _matches(self, sig):
        hue = abs((sig[0] - self.signature[0] + 90) % 180 - 90)
        return hue <= self.HUE_TOL and abs(sig[1] - self.signature[1]) <= self.SAT_TOL

    def _pick(self, bgr):
        if not hasattr(self.detector, "candidates"):
            return self.detector.find(bgr), None
        found = self.detector.candidates(bgr)
        if self.signature is not None:
            same = [c for c in found if self._matches(c[2])]
            self.rejected += bool(found) and not same
            found = same
        if not found:
            return None, None
        if self.locked and self.last is not None:   # of two look-alikes, the one where the target just was
            best = min(found, key=lambda c: math.hypot(c[1].u - self.last.u, c[1].v - self.last.v))
        else:
            best = found[0]
        return best[1], best[2]

    def find(self, bgr):
        det, sig = self._pick(bgr)
        if det is None:
            self.streak, self.misses = [], self.misses + 1
            self.locked = self.locked and self.misses < self.LOST_AFTER
            return None
        self.misses = 0
        if not self.locked:
            if self.streak and math.hypot(det.u - self.streak[-1][0].u, det.v - self.streak[-1][0].v) > self.NEAR_PX:
                self.streak = []
            self.streak.append((det, sig))
            if len(self.streak) < self.CONFIRM:
                return None
            self.locked = True
            if self.signature is None and sig is not None:
                sigs = [s for _, s in self.streak]
                self.signature = (sorted(s[0] for s in sigs)[len(sigs) // 2], sorted(s[1] for s in sigs)[len(sigs) // 2])
        self.last = det
        return det

    def report(self):
        if self.signature is None:
            return {}
        return {"target_signature": {"hue": round(self.signature[0]), "saturation": round(self.signature[1])},
                "other_objects_ignored_frames": self.rejected}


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

    REVERSE_DEADBAND_M = 0.08   # closer than this much inside the target distance: back away
    DISTANCE_STALE_S = 0.5   # no fresh distance for this long: do not drive forward on an old one
    SEARCH_AFTER_S = 1.0   # lost this long: turn on the spot to find it again
    SEARCH_TURN_RAD = 2 * math.pi + 0.35   # one full turn and a little more: the unit of `search_turns`

    def __init__(self, fx, fy, cx, cy, target_m=None, holonomic=True, camera_height_m=None, object_width_m=None,
                 max_vx=0.12, max_vy=0.12, max_wz=0.6, search=True, search_speed=0.4, allow_reverse=True, search_turns=1.0):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.target_m, self.holonomic = target_m, holonomic
        self.camera_height_m, self.object_width_m = camera_height_m, object_width_m
        self.max_vx, self.max_vy, self.max_wz = max_vx, max_vy, max_wz
        self.vx = self.vy = self.wz = 0.0
        self.search, self.search_speed = search, min(search_speed, max_wz)
        self.allow_reverse = allow_reverse   # back away when closer than the target distance
        self.max_search_rad = None if search_turns is None else search_turns * self.SEARCH_TURN_RAD   # full turns before giving up; None: no limit
        self.search_turned = 0.0      # radians turned while searching since the target was last seen
        self.search_direction = 1.0   # + = counter-clockwise (left); towards where the target was last seen
        self.exhausted = False        # a full turn without finding it
        self._lost_at, self._last_lost_call = None, None
        self.bearing = None      # smoothed horizontal angle to the target, rad, + = right
        self.distance = None     # smoothed distance, m
        self._distance_at = None   # when a distance was last measured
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
            fresh = self._distance_at is not None and now - self._distance_at <= self.DISTANCE_STALE_S
            self.distance = dist if self.distance is None or not fresh else 0.7 * self.distance + 0.3 * dist   # after a search, start from the new reading
            self._distance_at = now
        d = self.distance or 0.5
        wz = _clip(-(self.KW * self.bearing + self.KD * rate), -self.max_wz, self.max_wz)
        vy = _clip(-self.KY * d * math.tan(self.bearing), -self.max_vy, self.max_vy) if self.holonomic else 0.0
        vx = 0.0
        known = self._distance_at is not None and now - self._distance_at <= self.DISTANCE_STALE_S
        if self.target_m is not None and self.distance and known:   # an old distance must not drive the base
            error = d - self.target_m
            low = -0.5 * self.max_vx if self.allow_reverse and error < -self.REVERSE_DEADBAND_M else 0.0   # reverse at half speed
            vx = _clip(self.KX * error, low, self.max_vx) * max(0.35, 1 - abs(math.degrees(self.bearing)) / 35)
        if abs(self.bearing) > 1e-3:
            self.search_direction = -1.0 if self.bearing > 0 else 1.0   # it was to the right: turn clockwise (negative wz)
        self.vx, self.vy, self.wz = _slew(self.vx, vx, 0.012), _slew(self.vy, vy, 0.012), _slew(self.wz, wz, 0.05)
        return self.vx, self.vy, self.wz

    def lost(self, now):
        """Velocity after a frame without the target.

        Gone for half a second: ease to a stop. Gone for ``SEARCH_AFTER_S``: turn on the spot towards where it was last
        seen (left when it was never seen), until it is found again or ``search_turns`` full turns (default 1) have been made, then stop and set ``exhausted``.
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
            if self.max_search_rad is not None and self.search_turned >= self.max_search_rad:
                self.exhausted = True
            self._prev = None
        elif self.last_seen is None or gone_for > 0.5 or self.exhausted:
            self.vx, self.vy, self.wz = _slew(self.vx, 0, 0.02), _slew(self.vy, 0, 0.02), _slew(self.wz, 0, 0.1)
            self._prev = None
        else:   # just lost: stop driving at once, keep turning towards where it went
            self.vx, self.vy = _slew(self.vx, 0, 0.02), _slew(self.vy, 0, 0.02)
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


def camera_topics(summary, depth_source):
    """Colour image and camera_info topics from what the profile knows, else None (the caller then looks at the graph).

    A depth source named ``<prefix>/depth/...`` (the usual driver layout) and a fitted ``gemini2`` both give the colour
    topics next to it, so no graph discovery (about 1 s) is needed.
    """
    prefix = None
    topic = (depth_source or {}).get("topic") or ""
    if "/depth" in topic:
        prefix = topic.split("/depth", 1)[0]
    elif (summary.get("hardware_fitted") or {}).get("gemini2"):
        prefix = "/gemini2"
    if prefix is None:
        return None
    return {"image_topic": f"{prefix}/color/image_raw", "info_topic": f"{prefix}/color/camera_info"}


def prepare_params(args, track):
    """Validate the request and gather everything a run needs, as plain data. Returns ``(error, params)``."""
    try:
        build_detector(args)
    except (ValueError, ImportError, AttributeError, OSError) as exc:
        return {"error": str(exc)}, None
    summary, binding, depth_source = _profile_facts()
    topic = args.topic or summary.get("cmd_vel_topic")
    max_vel = args.max_vel or binding.get("linear_x")
    max_ang = args.max_ang or binding.get("angular_z")
    if not topic or not max_vel or not max_ang:
        return {"error": "no velocity topic or speed limits in the profile: pass --topic, --max-vel and --max-ang"}, None
    drive = getattr(args, "drive", "auto")
    params = {k: getattr(args, k, None) for k in ("color", "hsv", "shape", "marker", "marker_id", "template", "detector",
                                                  "size", "camera_height", "image_topic", "info_topic")}
    params.update(
        track=track, topic=topic, max_vel=min(float(max_vel), getattr(args, "speed", 0.15)), max_ang=float(max_ang),
        holonomic=drive == "holonomic" or (drive == "auto" and is_holonomic(summary.get("drive_type"))),
        distance=getattr(args, "distance", 0.5), until_reached=getattr(args, "until_reached", False),
        reverse=not getattr(args, "no_reverse", False), duration=float(args.duration), no_search=bool(args.no_search),
        search_speed=args.search_speed, search_turns=getattr(args, "search_turns", 1.0), tolerance=getattr(args, "tolerance", 3.0), hold=getattr(args, "hold", False),
        trace=getattr(args, "trace", False),
        depth_topic=None if track or getattr(args, "no_depth", False) else (getattr(args, "depth_topic", None) or (depth_source or {}).get("topic")))
    if not params["image_topic"]:
        params.update(camera_topics(summary, depth_source) or {})
    params["info_topic"] = params["info_topic"] or (params["image_topic"] or "").rsplit("/", 1)[0] + "/camera_info" \
        if params["image_topic"] else None
    if not track:   # driving is guarded; turning on the spot is not (RULES-MOTION Rule 25)
        from ros2skill.motion.core import prepare_guard
        err, guard = prepare_guard(args, {"linear": {"x": params["max_vel"], "y": 0.0, "z": 0.0}, "angular": {"z": 0.0}}, topic, "")
        if err:
            return err, None
        params["guard"] = guard
    return None, params


def cmd_follow(args):
    """Follow: track the target and drive to ``--distance`` from it, until --duration, Ctrl-C or it is stopped."""
    return _pursue(args, track=False)


def cmd_track(args):
    """Track: find the target and turn on the spot until it is centred within ``--tolerance``; no driving.

    Ends once aligned (``--hold`` keeps it aligned as the target moves, until --duration).
    """
    return _pursue(args, track=True)


def _pursue(args, track):
    from ros2skill.core.utils import output
    err, params = prepare_params(args, track)
    if err:
        return output(err)
    from ros2skill.fastd.motion import try_pursuit
    served = try_pursuit(params)   # the daemon has the camera, sensors and publisher warm
    if served is not None:
        return output(served)
    try:
        return output(run_local(params))
    except KeyboardInterrupt:
        return output({"success": False, "cancelled": True, "error": "interrupted: velocity zeroed"})


def run_local(params):
    """The same run in this process (the daemon is not up): slower to start, identical in behaviour."""
    import rclpy

    from ros2skill.core.snapshot import _pick_camera
    from ros2skill.core.utils import ROS2CLI, dict_to_msg, get_msg_type, resolve_topic_type, ros2_context
    from ros2skill.core.safety import validate_publish
    from ros2skill.motion import obstacle
    from ros2skill.motion.stream import VelocityStream
    from ros2skill.ros.topic import TopicPublisher, _zero_burst, camera_rotation
    from ros2skill.vision.pursuit import Camera, build_follower, detector_args, final_result, pursuit_loop

    guard = obstacle.CommandGuard(params.get("guard"))
    with ros2_context(), guard:
        node = ROS2CLI("follow")
        from ros2skill.core.preflight import drive_blocker
        blocked = drive_blocker(node)
        if blocked:
            return blocked
        image_topic = params["image_topic"]
        for _ in range(60 if not image_topic else 0):   # a new node sees the graph only after discovery
            rclpy.spin_once(node, timeout_sec=0.05)
            image_topic = _pick_camera(node)
            if image_topic:
                break
        if not image_topic:
            return {"error": "no colour camera topic found on the running stack",
                    "hint": "Pass --image-topic if a camera publishes under another name. Otherwise tell the user this stack "
                            "has no camera. Do not move to a real robot or restart without sim unless the user asks."}
        if image_topic.endswith("compressedDepth"):
            return {"error": f"{image_topic} is a compressed depth image; pass a colour topic with --image-topic"}
        if camera_rotation(image_topic, False)[0]:
            return {"error": f"{image_topic} is rotated by the profile; follow needs an upright image (set --image-topic to an unrotated camera)"}
        info_topic = params["info_topic"] or image_topic.rsplit("/", 1)[0] + "/camera_info"
        camera = Camera(node, image_topic, info_topic, params["depth_topic"], spin=lambda s: rclpy.spin_once(node, timeout_sec=s))
        if not camera.ready():
            return {"error": f"no camera data on {image_topic} / {info_topic}"}
        follower = build_follower(params, camera.k)
        detector = build_detector(detector_args(params))
        msg_type = resolve_topic_type(node, params["topic"], None)
        if not msg_type or not obstacle.is_twist_type(msg_type):
            return {"error": f"needs a Twist or TwistStamped velocity topic, got {msg_type}"}
        msg_class, publisher = get_msg_type(msg_type), TopicPublisher(params["topic"], msg_type)
        stamped = msg_type.endswith("TwistStamped")

        def payload(vx, vy, wz):
            twist = {"linear": {"x": vx, "y": vy, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": wz}}
            return {"header": {"stamp": {"sec": 0}, "frame_id": ""}, "twist": twist} if stamped else twist

        stream = VelocityStream(
            publish=lambda data: publisher.pub.publish(dict_to_msg(msg_class, data)),
            zero=lambda last: _zero_burst(publisher, msg_class, last), payload=payload, max_vel=params["max_vel"],
            max_ang=params["max_ang"], guard=guard, validate=lambda data: validate_publish(params["topic"], data, msg_type)).start()
        try:
            try:
                run = pursuit_loop(params, camera, detector, follower, stream.set, lambda: False)
            except KeyboardInterrupt:
                run = {"ended_by": "interrupted", "seconds": None, "frames": None, "target_seen_frames": None}
        finally:
            stream.finish()
            camera.close()
        result = final_result(params, run, follower, stream.stats())
        return guard.annotate(result, met=True) if guard.host is not None else result

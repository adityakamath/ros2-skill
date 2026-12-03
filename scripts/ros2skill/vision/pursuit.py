#!/usr/bin/env python3
"""The control loop behind ``track`` and ``follow``: camera frame in, velocity out, until it is done.

It runs in the fast daemon (camera, range sensors and the velocity publisher already warm: the command starts in
tens of milliseconds) or, when the daemon is not up, in the command's own process. Both use the same ``Camera``,
``pursuit_loop`` and ``VelocityStream`` (``ros2skill.motion.stream``); only where the ROS handles come from differs.
"""

import math
import threading
import time
from types import SimpleNamespace

DEPTH_MIN_M = 0.1   # the depth camera reads a block at 0.27 m: only 0 (no reading) is discarded, not the close range
REACHED_TOLERANCE_M = 0.06   # `follow --until-reached` is done at the distance within this
DETECTOR_KEYS = ("color", "hsv", "shape", "marker", "marker_id", "template", "detector")


def detector_args(params):
    return SimpleNamespace(**{k: params.get(k) for k in DETECTOR_KEYS})


class Camera:
    """Latest colour frame, camera intrinsics and (optionally) depth, from three subscriptions on *node*.

    With *spin* (a callable taking seconds) the caller's thread does the spinning, as in a command's own process; without
    it the node is spun by an executor thread elsewhere (the daemon) and ``next_frame`` waits on a condition.
    """

    def __init__(self, node, image_topic, info_topic, depth_topic=None, spin=None):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image

        self._qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node, self.spin, self.cond = node, spin, threading.Condition()
        self.k = None
        self._image = self._depth_msg = self._depth_cache = None
        self._seq = self._taken = 0
        self.arrived = 0
        self._depth_at = 0.0
        self.image_topic = image_topic
        self._depth_sub = self._depth_topic = None
        self._subs = [node.create_subscription(CameraInfo, info_topic, self._on_info, self._qos),
                      node.create_subscription(CompressedImage if image_topic.endswith("/compressed") else Image, image_topic,
                                               self._on_image, self._qos)]
        self.use_depth(depth_topic)

    def use_depth(self, topic):
        """Subscribe to depth only while a run needs it: every depth frame costs the thread that serves the colour ones."""
        from sensor_msgs.msg import Image
        if topic == self._depth_topic:
            return
        if self._depth_sub is not None:
            self.node.destroy_subscription(self._depth_sub)
            self._depth_sub = self._depth_msg = self._depth_cache = None
        self._depth_topic = topic
        if topic:
            self._depth_sub = self.node.create_subscription(Image, topic, self._on_depth, self._qos)

    def close(self):
        for sub in self._subs + ([self._depth_sub] if self._depth_sub is not None else []):
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                pass

    def _on_info(self, msg):
        self.k = list(msg.k)

    def _on_image(self, msg):
        with self.cond:
            self._image, self._seq = msg, self._seq + 1
            self.arrived += 1
            self.cond.notify_all()

    def _on_depth(self, msg):
        self._depth_msg, self._depth_at = msg, time.time()   # decoded only when a frame is actually used

    def _depth_array(self):
        import numpy as np
        msg = self._depth_msg
        if msg is None or msg.encoding not in ("16UC1", "mono16"):
            return None
        if self._depth_cache is None or self._depth_cache[0] is not msg:
            depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) * 0.001
            self._depth_cache = (msg, depth)
        return self._depth_cache[1]

    def _wait(self, seconds):
        if self.spin is not None:
            self.spin(seconds)
        else:
            with self.cond:
                self.cond.wait(seconds)

    def ready(self, timeout=5.0):
        """True once intrinsics and a first frame have arrived."""
        end = time.time() + timeout
        while time.time() < end:
            if self.k is not None and self._image is not None:
                return True
            self._wait(0.05)
        return False

    def next_frame(self, timeout=2.0):
        """The newest colour frame as a BGR array that this caller has not seen yet, or None on timeout."""
        from ros2skill.ros.topic import image_to_bgr
        end = time.time() + timeout
        if self.spin is None:   # another thread spins: wait on the condition, checking under its lock so no frame's wake-up is missed
            with self.cond:
                while self._seq == self._taken or self._image is None:
                    remaining = end - time.time()
                    if remaining <= 0:
                        return None
                    self.cond.wait(remaining)
                self._taken, msg = self._seq, self._image
            return image_to_bgr(msg, 0)
        while time.time() < end:
            if self._seq != self._taken and self._image is not None:
                self._taken, msg = self._seq, self._image
                return image_to_bgr(msg, 0)
            self._wait(0.02)
        return None

    def depth_at(self, det, shape):
        """Median valid depth (m) in a small window at the target, or None. *shape* is the colour frame's (h, w)."""
        import numpy as np
        if time.time() - self._depth_at > 0.5:   # a stalled depth stream must not steer
            return None
        d = self._depth_array()
        if d is None:
            return None
        h, w = d.shape
        ch, cw = shape[:2]
        u, v = int(round(det.u * w / cw)), int(round(det.v * h / ch))   # depth may have another resolution than colour
        window = d[max(0, v - 4):min(h, v + 5), max(0, u - 4):min(w, u + 5)]
        window = window[(window > DEPTH_MIN_M) & (window < 8)]
        return float(np.median(window)) if window.size >= 5 else None


def pursuit_loop(params, camera, detector, follower, send, cancelled):
    """Run until ``duration``, a cancel, aligned (track), a full unsuccessful search, or the camera stops.

    *send* takes ``(vx, vy, wz)``; *cancelled* returns True when the caller wants out. Returns a dict of what happened.
    """
    track = bool(params["track"])
    tolerance, hold = math.radians(params.get("tolerance", 3.0)), bool(params.get("hold"))
    aligned_since = reached_since = None
    t0, frames, seen, ended, arrived0 = time.time(), 0, 0, "duration", camera.arrived
    busy = waiting = 0.0
    from ros2skill.vision.follow import TargetLock
    detector = TargetLock(detector)
    trace, next_trace = [], 0.0   # --trace: what the controller saw and commanded, every quarter second
    while time.time() - t0 < params["duration"]:
        if cancelled():
            ended = "interrupted"
            break
        waited = time.perf_counter()
        img = camera.next_frame(2.0)
        if img is None:
            ended = "camera stopped"
            break
        working = time.perf_counter()
        det, now = detector.find(img), time.time()
        busy += time.perf_counter() - working
        waiting += working - waited
        frames += 1
        if det:
            seen += 1
            command = follower.update(det, now, None if track else camera.depth_at(det, img.shape))
            send(*command)
            if params.get("trace") and now >= next_trace:
                next_trace = now + 0.25
                trace.append([round(now - t0, 2), round(math.degrees(follower.bearing), 1), round(command[2], 2), int(det.width), None,
                              round(command[0], 3), round(command[1], 3), None if follower.distance is None else round(follower.distance, 2)])
            if track:
                aligned_since = (aligned_since or now) if abs(follower.bearing) <= tolerance else None
                if aligned_since and not hold and now - aligned_since >= 0.5:
                    ended = "aligned"   # centred within the tolerance for half a second: tracking is done
                    break
            elif params.get("until_reached") and follower.distance is not None:
                at_distance = abs(follower.distance - params["distance"]) <= REACHED_TOLERANCE_M and abs(follower.bearing) <= tolerance
                reached_since = (reached_since or now) if at_distance else None
                if reached_since and now - reached_since >= 1.0:
                    ended = "reached"   # at the distance and centred for a second: the approach is done
                    break
        else:
            aligned_since = reached_since = None
            vx, vy, wz = follower.lost(now)
            send(vx, vy, wz)
            if params.get("trace") and now >= next_trace:
                next_trace = now + 0.25
                trace.append([round(now - t0, 2), None, round(wz, 2), 0, round(follower.search_turned, 2)])
            if follower.exhausted and abs(wz) < 0.01:
                ended = "target not found"   # a full turn without it: stop here rather than wander
                break
    extra = {"trace": trace} if trace else {}
    extra.update(detector.report())
    return {**extra, "ended_by": ended, "seconds": round(time.time() - t0, 1), "frames": frames, "target_seen_frames": seen,
            "camera_frames_arrived": camera.arrived - arrived0,
            "detect_ms_avg": round(1000 * busy / frames, 1) if frames else None,
            "frame_wait_ms_avg": round(1000 * waiting / frames, 1) if frames else None}


def build_follower(params, k):
    from ros2skill.vision.follow import Follower
    track = bool(params["track"])
    max_vel = float(params["max_vel"])
    return Follower(k[0], k[4], k[2], k[5], target_m=None if track else params["distance"],
                    holonomic=bool(params["holonomic"]) and not track, camera_height_m=params.get("camera_height"),
                    object_width_m=params.get("size"), max_vx=max_vel * 0.8, max_vy=max_vel * 0.8,
                    max_wz=float(params["max_ang"]), search=not params.get("no_search"),
                    search_speed=params.get("search_speed", 0.4), search_turns=params.get("search_turns", 1.0), allow_reverse=bool(params.get("reverse", True)))


def final_result(params, run, follower, stream_stats, extra=None):
    """The command's JSON, from the loop's summary and the follower's final state."""
    track = bool(params["track"])
    tolerance = float(params.get("tolerance", 3.0))
    ended = run["ended_by"]
    result = {"success": ended in ("duration", "aligned", "reached"), "mode": "track" if track else "follow", **run,
              "final_bearing_deg": None if follower.bearing is None else round(math.degrees(follower.bearing), 1),
              "final_distance_m": None if follower.distance is None else round(follower.distance, 2), "stream": stream_stats}
    if track and follower.bearing is not None:
        result["aligned"] = abs(math.degrees(follower.bearing)) <= tolerance
        result["tolerance_deg"] = tolerance
    if ended == "interrupted":   # a stop request: the plan must not go on to its next motion step
        result["cancelled"] = True
    if ended == "target not found":
        result["warning"] = "turned a full circle without finding the target; stopped"
    elif not run["target_seen_frames"]:
        result["warning"] = "the target was never seen"
    result.update(extra or {})
    return result

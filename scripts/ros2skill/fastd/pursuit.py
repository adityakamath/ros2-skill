#!/usr/bin/env python3
"""``track`` and ``follow`` hosted by the fast daemon (client side: ``fastd.motion.try_pursuit``).

The camera subscriptions, the obstacle guard and the velocity publisher are kept warm, so a run starts in tens of
milliseconds instead of paying rclpy start-up and graph discovery (about 3 s). Halting is the same contract as moves:
the loop runs only while the client's socket is open and no cancel is set (Ctrl-C, ``kill``, ``stop`` and ``estop``
all end it); a ``finally`` zeroes the robot; if the daemon dies, the controller's ``cmd_vel_timeout`` ends the motion.
"""

import threading
import time

from ros2skill.fastd import host

_EYES = {}
_EYES_LOCK = threading.Lock()
_COUNTER = [0]


class _Eyes:
    """A node with its own executor thread and one ``Camera`` on it, kept for the daemon's life."""

    def __init__(self, image_topic, info_topic):
        import rclpy
        from rclpy.node import Node

        from ros2skill.vision.pursuit import Camera

        _COUNTER[0] += 1
        self.node = Node(f"skill_fastd_eyes_{_COUNTER[0]}")
        self.camera = Camera(self.node, image_topic, info_topic)
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def stale(self):
        """True when the camera has stopped publishing since the last run (the stack restarted)."""
        cam = self.camera
        return cam.k is None or not all(s.get_publisher_count() > 0 for s in cam._subs[:2])

    def retire(self):
        try:
            self.camera.close()
            self.executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass


def _eyes(image_topic, info_topic):
    key = (image_topic, info_topic)
    with _EYES_LOCK:
        eyes = _EYES.get(key)
        if eyes is not None and eyes.stale():
            time.sleep(0.3)
            if eyes.stale():
                _EYES.pop(key, None)
                eyes.retire()
                eyes = None
        if eyes is None:
            eyes = _EYES[key] = _Eyes(image_topic, info_topic)
        return eyes


def keep_warm():
    """Subscribe the profile's colour camera ahead of the first run, and load OpenCV (a noticeable fraction of a second)."""
    import cv2  # noqa: F401
    import numpy  # noqa: F401

    from ros2skill.profile.profile import load_profile_summary
    from ros2skill.vision.follow import camera_topics
    summary = load_profile_summary(readonly=True) or {}
    sensing = summary.get("obstacle_sensing") or {}
    depth = next((s for s in sensing.get("sources") or [] if s.get("type") == "depth"), None)
    topics = camera_topics(summary, depth)
    if topics:
        _eyes(topics["image_topic"], topics["info_topic"])


def run_pursuit(node, params, conn=None, tf_buffer=None):
    from ros2skill.core.safety import validate_publish
    from ros2skill.core.utils import get_msg_type
    from ros2skill.motion import obstacle
    from ros2skill.motion.stream import VelocityStream
    from ros2skill.vision.follow import build_detector
    from ros2skill.vision.pursuit import build_follower, detector_args, final_result, pursuit_loop

    if not host._MOVE_LOCK.acquire(blocking=False):
        return {"error": "another move is already running in the fast daemon", "blocked": True}
    guard = None
    stream = None
    try:
        host._CANCEL.clear()
        from ros2skill.core.preflight import drive_blocker
        blocked = drive_blocker(node)
        if blocked:
            return blocked
        topic = params["topic"]
        vtype = host._types(node, topic, None)
        if not vtype or not obstacle.is_twist_type(vtype) or not params.get("image_topic") or not get_msg_type(vtype):
            return {"fallback": True}   # unknown topic or camera: the command's own process can discover them
        try:
            detector = build_detector(detector_args(params))
            hub = host._hub([(topic, vtype)], None, None)
            eyes = _eyes(params["image_topic"], params["info_topic"])
            eyes.camera.use_depth(params.get("depth_topic"))   # follow reads depth; track does not, and then it is not even subscribed
        except Exception:
            return {"fallback": True}
        if not eyes.camera.ready(3.0):
            return {"error": f"no camera data on {params['image_topic']}", "blocked": True}
        guard = obstacle.CommandGuard(params.get("guard"))
        if guard.active:
            try:
                guard.borrow(host._guard_host(params["guard"]["sensing"], tf_buffer))
            except Exception as exc:
                return {"error": f"obstacle stop could not start: {type(exc).__name__}: {exc}", "blocked": True,
                        "obstacle_stop_blocked": True}
        stamped = vtype.endswith("TwistStamped")

        def payload(vx, vy, wz):
            twist = {"linear": {"x": vx, "y": vy, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": wz}}
            return {"header": {"stamp": {"sec": 0}, "frame_id": ""}, "twist": twist} if stamped else twist

        def zero(_last):
            for _ in range(4):   # committed: the stop must go out whatever happened above
                try:
                    hub.zero(topic)
                except Exception:
                    pass
                time.sleep(0.05)

        follower = build_follower(params, eyes.camera.k)
        stream = VelocityStream(publish=lambda data: hub.publish(topic, data), zero=zero, payload=payload,
                                max_vel=params["max_vel"], max_ang=params["max_ang"], guard=guard,
                                validate=lambda data: validate_publish(topic, data, vtype)).start()
        run = pursuit_loop(params, eyes.camera, detector, follower, stream.set,
                           lambda: host._CANCEL.is_set() or host._client_gone(conn))
        stream.finish()
        stats, stream = stream.stats(), None
        result = final_result(params, run, follower, stats, {"source": "fast daemon"})
        if run["ended_by"] == "interrupted":
            result.update(cancelled=True, error="interrupted: velocity zeroed")
        return guard.annotate(result, met=True) if guard.host is not None else result
    finally:
        if stream is not None:
            stream.finish()
        if guard is not None:
            guard.close()
        host._MOVE_LOCK.release()

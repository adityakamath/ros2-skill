#!/usr/bin/env python3
"""`stop-check`: how the base stops when a publisher goes silent, on the unselected input, and with the e-stop.

Publishes velocity directly, with no obstacle stop: it only runs with the wheels off the ground (``--on-stand``).
"""

import time

from ros2skill.core.utils import ROS2CLI, call_ros_service, get_msg_type, output, ros2_context

_MOVING = 0.03       # m/s or rad/s: above encoder noise (one tick reads about 0.02 at rest)
_RATE_HZ = 20.0
_ENGAGE_S = 1.5      # how long a command is held before the thing being measured


def speed_of(odom):
    t = odom.twist.twist
    return max(abs(t.linear.x), abs(t.linear.y), abs(t.angular.z))


def stop_time(samples, since):
    """Seconds from *since* until the speed stays below the threshold, from ``(time, speed)`` samples; None if it never does."""
    after = [(t, v) for t, v in samples if t >= since]
    last_moving = max((i for i, (_t, v) in enumerate(after) if v > _MOVING), default=-1)
    if not after or last_moving == len(after) - 1:
        return None
    return round(after[last_moving + 1][0] - since, 2)


def peak(samples, since, until=None):
    return round(max((v for t, v in samples if t >= since and (until is None or t <= until)), default=0.0), 3)


class _Rig:
    def __init__(self, node, summary, speed):
        from nav_msgs.msg import Odometry

        from ros2skill.motion.core import odom_topic_of
        chain = summary.get("velocity_chain") or {}
        self.node, self.speed = node, speed
        self.teleop, self.nav2 = chain.get("teleop_input") or summary.get("cmd_vel_topic"), chain.get("nav2_input")
        self.mode_service = chain.get("mode_service")
        self.estop_service = (summary.get("estop_config") or {}).get("service_name")
        self.odom = odom_topic_of(summary)
        types = {t.get("topic"): t.get("type") for t in summary.get("velocity_topics") or [] if isinstance(t, dict)}
        self.msg = get_msg_type(types.get(summary.get("cmd_vel_topic")) or "geometry_msgs/msg/Twist")
        self.pubs = {t: node.create_publisher(self.msg, t, 10) for t in (self.teleop, self.nav2) if t}
        self.samples = []
        node.create_subscription(Odometry, self.odom, lambda m: self.samples.append((time.monotonic(), speed_of(m))), 20)

    def message(self, speed):
        msg = self.msg()
        twist = getattr(msg, "twist", msg)
        if twist is not msg:
            msg.header.stamp = self.node.get_clock().now().to_msg()
        twist.linear.x = float(speed)
        return msg

    def run(self, seconds, topic=None, speed=None):
        """Spin for *seconds*, publishing on *topic* if given. Returns the start time."""
        import rclpy
        begin = tick = time.monotonic()
        while time.monotonic() - begin < seconds:
            if topic and time.monotonic() >= tick:
                self.pubs[topic].publish(self.message(self.speed if speed is None else speed))
                tick += 1.0 / _RATE_HZ
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return begin

    def zero(self):
        for topic in self.pubs:
            self.run(0.2, topic, 0.0)

    def stationary(self):
        self.run(0.5)
        return bool(self.samples) and time.monotonic() - self.samples[-1][0] < 0.5 and self.samples[-1][1] <= _MOVING

    def set_bool(self, service, value):
        from std_srvs.srv import SetBool
        result, err = call_ros_service(self.node, SetBool, service, SetBool.Request(data=value), 5.0)
        if err or not result.success:
            raise RuntimeError(f"{service} data={value} failed: {(err or {}).get('error') or result.message}")


def _silent_publisher(rig):
    begin = rig.run(_ENGAGE_S, rig.teleop)
    silent = time.monotonic()   # no final zero
    rig.run(3.0)
    seconds = stop_time(rig.samples, silent)
    moved = peak(rig.samples, begin, silent)
    return {"ok": moved > _MOVING and seconds is not None, "peak_speed": moved, "stopped_after_s": seconds}


def _unselected_input(rig):
    begin = rig.run(_ENGAGE_S, rig.nav2)
    rig.run(0.5)
    moved = peak(rig.samples, begin)
    return {"ok": moved <= _MOVING, "topic": rig.nav2, "peak_speed": moved}


def _estop(rig):
    from std_srvs.srv import SetBool

    begin = rig.run(_ENGAGE_S, rig.teleop)
    if peak(rig.samples, begin) <= _MOVING:
        return {"ok": False, "error": "the wheels did not move before the e-stop"}
    client = rig.node.create_client(SetBool, rig.estop_service)
    if not client.wait_for_service(timeout_sec=5.0):
        return {"ok": False, "error": f"{rig.estop_service} not available"}
    engaged_at = time.monotonic()
    future = client.call_async(SetBool.Request(data=True))
    rig.run(2.0, rig.teleop)   # keep commanding: the e-stop must win
    seconds = stop_time(rig.samples, engaged_at)
    held = peak(rig.samples, engaged_at + 1.0)
    if not (future.done() and future.result().success):
        return {"ok": False, "error": "the e-stop call did not succeed"}
    rig.zero()
    if not rig.stationary():
        return {"ok": False, "error": "still moving with the e-stop engaged: it is left engaged"}
    released = time.monotonic()
    rig.set_bool(rig.estop_service, False)
    rig.run(2.0)
    after = peak(rig.samples, released)
    return {"ok": seconds is not None and held <= _MOVING and after <= _MOVING, "stopped_after_s": seconds,
            "peak_while_engaged_and_commanded": held, "peak_after_release": after}


def cmd_stop_check(args):
    from ros2skill.core.preflight import motion_battery_blocker
    from ros2skill.core.state import read_setbool_states
    from ros2skill.motion.core import motion_lock
    from ros2skill.profile.profile import load_profile_summary

    if not args.on_stand:
        return output({"error": "stop-check drives with no obstacle stop: run it only with the wheels off the ground (--on-stand)"})
    summary = load_profile_summary(readonly=True) or {}
    limit = float(((summary.get("safety_limits") or {}).get("binding") or {}).get("linear_x") or 0.1)
    try:
        with ros2_context(), motion_lock("stop-check"):
            node = ROS2CLI("skill_stop_check")
            rig = _Rig(node, summary, min(args.speed, limit))
            if not rig.teleop or not rig.odom:
                return output({"error": "the profile needs a velocity topic and an odometry topic"})
            states = read_setbool_states(node, [s for s in (rig.estop_service, rig.mode_service) if s], 1.0)
            if states.get(rig.estop_service):
                return output({"error": "the e-stop is already engaged", "blocked": True})
            if states.get(rig.mode_service):
                return output({"error": "the twist switch is on the Nav2 input: switch to teleop first", "blocked": True})
            blocked = motion_battery_blocker(node)
            if blocked:
                return output({"error": blocked, "blocked": True})
            rig.run(1.0)
            if not rig.stationary():
                return output({"error": f"not stationary, or no data on {rig.odom}", "blocked": True})
            checks, skipped = {}, []
            try:
                checks["publisher_goes_silent"] = _silent_publisher(rig)
                if rig.nav2 and rig.mode_service:
                    checks["unselected_input_ignored"] = _unselected_input(rig)
                else:
                    skipped.append("unselected_input_ignored: no twist switch")
                if rig.estop_service:
                    checks["estop"] = _estop(rig)
                else:
                    skipped.append("estop: no e-stop service")
            finally:
                rig.zero()
            still = rig.stationary()
            output({"ok": still and all(c["ok"] for c in checks.values()), "speed": rig.speed, "odom": rig.odom,
                    "checks": checks, "skipped": skipped, "stationary_at_end": still})
    except KeyboardInterrupt:
        output({"ok": False, "cancelled": True, "warning": "interrupted: zero velocity sent; check the e-stop state"})
    except Exception as e:
        output({"ok": False, "error": str(e)})

#!/usr/bin/env python3
"""The in-process velocity commands with the obstacle stop: what actually reaches the velocity topic."""

import contextlib
import json
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from ros2skill.motion import obstacle as obstacle_stop  # noqa: E402
import test_obstacle as fakes  # noqa: E402


def _import_topic():
    """``topic_cmds`` with ROS stood in for, without leaving the stand-ins behind for other tests."""
    try:
        import rclpy  # noqa: F401
        from ros2skill.ros import topic as topic_cmds
        return topic_cmds, None
    except ImportError:
        pass
    node = types.ModuleType("rclpy.node")
    node.Node = type("Node", (), {})
    stubs = {name: MagicMock() for name in ("rclpy", "rclpy.qos", "rclpy.action")}
    stubs["rclpy.node"] = node
    stubs["rclpy"].node = node
    before, added = set(sys.modules), set()
    try:
        with patch.dict(sys.modules, stubs):
            from ros2skill.ros import topic as topic_cmds
            added = set(sys.modules) - before
        return topic_cmds, None
    except Exception as exc:
        return None, exc
    finally:
        # sys.modules is restored on exit, but a package keeps the submodules imported meanwhile: drop those, so later
        # imports build fresh modules against the real (or another test's) rclpy
        for name in added:
            parent, _, leaf = name.rpartition(".")
            if parent in sys.modules and hasattr(sys.modules[parent], leaf):
                delattr(sys.modules[parent], leaf)


topic_cmds, IMPORT_ERROR = _import_topic()


def speed(msg):
    lin, ang = msg.get("linear", {}), msg.get("angular", {})
    return (lin.get("x", 0.0), lin.get("y", 0.0), ang.get("z", 0.0))


@unittest.skipIf(fakes.np is None or topic_cmds is None, f"needs numpy and an importable topic_cmds: {IMPORT_ERROR}")
class TestInProcessPublish(unittest.TestCase):
    def setUp(self):
        self.sent, self.results, self.scan = [], [], fakes.scan()
        self.on_publish = lambda msg: None
        case = self

        class Guard(fakes.FakeGuard):
            """Real decisions; each look sees the scan the test currently provides."""

            def _survey(self):
                if case.scan is not None:
                    self._on_data(self.slots[0], case.scan)
                return super()._survey()

        def publish(msg):
            self.sent.append(speed(msg))
            self.on_publish(msg)

        publisher = types.SimpleNamespace(pub=types.SimpleNamespace(publish=publish))

        def host(sensing, tf_buffer=None):
            return types.SimpleNamespace(guard=Guard(fakes.FakeNode(), sensing, None), node=None, close=lambda: None)

        summary = fakes.summary(cmd_vel_topic="/cmd_vel")
        for target, name, value in (
                (topic_cmds, "ros2_context", contextlib.nullcontext), (topic_cmds, "ROS2CLI", MagicMock()),
                (topic_cmds, "resolve_topic_type", lambda *a: "geometry_msgs/msg/Twist"),
                (topic_cmds, "get_msg_type", lambda _t: object), (topic_cmds, "dict_to_msg", lambda _c, d: d),
                (topic_cmds, "TopicPublisher", lambda *a: publisher), (topic_cmds, "output", self.results.append),
                (topic_cmds, "validate_publish", lambda t, d, m: (True, "ok", None, {})),
                (topic_cmds, "heartbeat_touch", lambda: None),
                (obstacle_stop, "GuardHost", host), (obstacle_stop, "confirm_sources", lambda *a: None),
                (obstacle_stop, "READY_TIMEOUT_S", 0.2), (obstacle_stop, "COLD_TIMEOUT_S", 0.2),
                (obstacle_stop, "ONE_SHOT_S", 0.15)):
            patcher = patch.object(target, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        patcher = patch("ros2skill.profile.context.guard_inputs", lambda: (summary, {}))
        patcher.start()
        self.addCleanup(patcher.stop)

    def args(self, **extra):
        base = dict(topic="/cmd_vel", msg_type=None, max_vel=None, max_ang=None, rate=20.0, duration=None, timeout=None,
                    dry_run=False)
        base.update(extra)
        return types.SimpleNamespace(**base)

    def publish(self, msg, **extra):
        topic_cmds.cmd_topics_publish(self.args(msg=json.dumps(msg), **extra))
        return self.results[-1]

    def sequence(self, messages, durations):
        topic_cmds.cmd_topics_publish_sequence(
            self.args(messages=json.dumps(messages), durations=json.dumps(durations)))
        return self.results[-1]

    def test_a_single_velocity_message_is_withdrawn(self):
        result = self.publish(fakes.twist(0.2))
        self.assertTrue(result["success"], result)
        self.assertEqual(self.sent[0], (0.2, 0.0, 0.0))
        self.assertEqual(self.sent[1:], [(0.0, 0.0, 0.0)] * 4)

    def test_a_single_message_towards_an_obstacle_is_never_sent(self):
        self.scan = fakes.scan([(0, 0.3, 20)])
        result = self.publish(fakes.twist(0.2))
        self.assertFalse(result["success"])
        self.assertEqual(set(self.sent), {(0.0, 0.0, 0.0)})

    def test_a_timed_publish_stops_when_something_appears(self):
        def appear(_msg):
            if len(self.sent) == 3:
                self.scan = fakes.scan([(0, 0.3, 20)])

        self.on_publish = appear
        result = self.publish(fakes.twist(0.2), duration=3.0)
        self.assertEqual(result["stopped_by"], "obstacle", result)
        self.assertFalse(result["success"])
        self.assertEqual(self.sent[3:], [(0.0, 0.0, 0.0)] * 4)

    def test_the_guard_closes_while_ros_is_still_up(self):
        order = []

        @contextlib.contextmanager
        def context():
            yield
            order.append("ros shut down")

        with patch.object(topic_cmds, "ros2_context", context), \
                patch.object(obstacle_stop, "confirm_sources", lambda *a: order.append("guard closed")):
            self.publish(fakes.twist(0.2), duration=0.1)
            self.sequence([fakes.twist(0.2), fakes.twist()], [0.1, 0.1])
        self.assertEqual(order, ["guard closed", "ros shut down"] * 2)

    def test_a_sequence_may_turn_and_stop_after_driving(self):
        steps = [fakes.twist(0.2), fakes.twist(wz=0.5), fakes.twist()]
        result = self.sequence(steps, [0.15, 0.15, 0.1])
        self.assertTrue(result["success"], result)
        self.assertNotIn("stopped_at_index", result)
        self.assertIn((0.0, 0.0, 0.5), self.sent)

    def test_a_sequence_holds_and_stops_before_an_unwatched_direction(self):
        self.scan = fakes.scan(angle_min=-1.2, angle_max=1.2, beams=120)   # looks forward only
        result = self.sequence([fakes.twist(0.2), fakes.twist(-0.2)], [0.15, 0.5])
        self.assertEqual(result["stopped_at_index"], 1, result)
        self.assertFalse(result["success"])
        self.assertFalse([s for s in self.sent if s[0] < 0])
        self.assertEqual(self.sent[-1], (0.0, 0.0, 0.0))

    def test_a_step_without_velocity_after_a_trip_still_withdraws_the_previous_command(self):
        # the trip becomes visible between the steps: the next payload ({}) carries no velocity, the last one did
        trips = types.SimpleNamespace(on=False)

        def tripped(_self):
            return {"stopped_by": "obstacle", "obstacle": {}} if len(self.sent) >= 2 and trips.on else None

        trips.on = True
        with patch.object(obstacle_stop.CommandGuard, "tripped", property(tripped)):
            result = self.sequence([fakes.twist(0.2), {}], [0.12, 0.1])
        self.assertEqual(result["stopped_at_index"], 1, result)
        self.assertEqual(self.sent[-3:], [(0.0, 0.0, 0.0)] * 3)

    def test_a_sequence_that_never_drives_publishes_no_stop(self):
        result = self.sequence([fakes.twist(), {}], [0.05, 0.05])
        self.assertTrue(result["success"], result)

    def test_a_dry_run_shows_the_obstacle_stop_instead_of_refusing(self):
        with patch("ros2skill.profile.context.guard_inputs", lambda: ({}, {})):
            result = self.publish(fakes.twist(0.2), dry_run=True)
        self.assertTrue(result["dry_run"], result)
        self.assertTrue(result["obstacle_stop"]["would_block"])
        self.assertEqual(self.sent, [])

    def stream(self, lines, *, duration=0.6, idle_timeout=0.4, delay=0.05, **extra):
        """Run publish-stream with *lines* fed to its stdin over time; return what it printed at the end."""
        import os

        read_end, write_end = os.pipe()
        old_stdin = sys.stdin
        sys.stdin = os.fdopen(read_end, "r")

        def feed():
            for line in lines:
                os.write(write_end, (json.dumps(line) + "\n").encode())
                time.sleep(delay)
            if extra.pop("close", True):
                os.close(write_end)

        feeder = threading.Thread(target=feed)
        feeder.start()
        try:
            topic_cmds.cmd_topics_publish_stream(self.args(max_vel=0.15, max_ang=0.6, rate=40.0, duration=duration,
                                                           idle_timeout=idle_timeout, **extra))
        finally:
            feeder.join()
            sys.stdin = old_stdin
        return self.results[-1]

    def test_a_stream_carries_all_three_velocities_together_clamped_and_ends_at_zero(self):
        result = self.stream([{"vx": 0.1, "vy": -0.05, "wz": 0.3}, {"vx": 0.9, "vy": 0.0, "wz": -2.0}] * 3, no_obstacle_stop=True)
        self.assertEqual(result["ended_by"], "end of input", result)
        self.assertIn((0.1, -0.05, 0.3), self.sent)                       # a blend of forward, strafe and turn goes out as one command
        self.assertIn((0.15, 0.0, -0.6), self.sent)                       # clamped to --max-vel / --max-ang
        self.assertEqual(self.sent[-4:], [(0.0, 0.0, 0.0)] * 4)           # and the robot is stopped when the input ends

    def test_a_silent_controller_stops_the_robot_and_an_obstacle_cuts_only_the_driving(self):
        self.stream([{"vx": 0.1, "vy": 0.0, "wz": 0.3}], duration=1.2, idle_timeout=0.15, close=False, no_obstacle_stop=True)
        before = self.sent.index((0.1, 0.0, 0.3))
        self.assertIn((0.0, 0.0, 0.0), self.sent[before:])                # dead-man: no new command, so zero
        self.sent.clear()
        self.scan = fakes.scan([(0, 0.3, 20)])                            # something close ahead
        result = self.stream([{"vx": 0.1, "vy": 0.0, "wz": 0.3}] * 4)
        self.assertGreater(result["blocked_ticks"], 0, result)
        self.assertFalse([s for s in self.sent if s[0] > 0])              # no forward motion at all ...
        self.assertIn((0.0, 0.0, 0.3), self.sent)                         # ... while turning goes on


if __name__ == "__main__":
    unittest.main()


class TestVelocityStream(unittest.TestCase):
    """The publishing loop shared by publish-stream, follow/track and the daemon (no ROS needed)."""

    class FakeGuard:
        def __init__(self, trips=None):
            self.active, self.trips, self.armed, self.polls, self.paused, self.current = True, list(trips or []), [], 0, 0, None

        def arm(self, data, event):
            self.armed.append(data)
            self.current = self.trips.pop(0) if self.trips else None
            return self.current

        def poll(self):
            self.polls += 1
            return self.current   # a real guard keeps reporting its trip until the next look says clear

        def pause(self):
            self.paused += 1

    def stream(self, guard=None, **kw):
        from ros2skill.motion.stream import VelocityStream
        self.sent, self.events, self.zeroed = [], [], []
        stamped = lambda vx, vy, wz: {"linear": {"x": vx, "y": vy, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": wz}}
        return VelocityStream(publish=self.sent.append, zero=self.zeroed.append, payload=stamped, max_vel=0.15, max_ang=0.6,
                              guard=guard, on_event=lambda **f: self.events.append(f), **kw)

    @staticmethod
    def speed(data):
        return (data["linear"]["x"], data["linear"]["y"], data["angular"]["z"])

    def test_the_latest_command_is_clamped_and_published_every_tick_then_goes_stale_to_zero(self):
        s = self.stream(idle_timeout=0.4)
        s.set(0.5, 0.0, -2.0)
        now = s.last_command_at
        self.assertEqual(self.speed(s.tick(now)), (0.15, 0.0, -0.6))
        self.assertEqual(self.speed(s.tick(now + 0.2)), (0.15, 0.0, -0.6))
        self.assertEqual(self.speed(s.tick(now + 1.0)), (0.0, 0.0, 0.0))          # nobody wrote for 1 s
        s.finish()
        self.assertEqual(self.speed(self.zeroed[0]), (0.0, 0.0, 0.0))             # the stop goes out at the end

    def test_a_tiny_reversal_still_re_arms_the_guard(self):
        guard = self.FakeGuard()
        s = self.stream(guard)
        s.set(0.01, 0.0, 0.0)
        s.tick(s.last_command_at)
        self.assertEqual(len(guard.armed), 1)
        s.set(-0.01, 0.0, 0.0)                    # only 0.02 apart, but the other way
        s.tick(s.last_command_at)
        self.assertEqual(len(guard.armed), 2)

    def test_a_command_that_expired_while_arming_is_zero_not_stale_motion(self):
        s = self.stream(None, idle_timeout=0.4)
        guard = self.FakeGuard()

        def slow_arm(data, event):
            s.last_command_at -= 5.0              # arming waited seconds for sensor coverage
            return None
        guard.arm = slow_arm
        s.guard = guard
        s.set(0.1, 0.0, 0.2)
        data = s.tick(s.last_command_at)
        self.assertEqual(self.speed(data), (0.0, 0.0, 0.0))

    def test_a_slow_publish_rate_does_not_stretch_the_safety_checks(self):
        from ros2skill.motion.stream import tick_period
        self.assertAlmostEqual(tick_period(20.0, 0.4, True), 0.05)
        self.assertAlmostEqual(tick_period(0.2, 0.4, True), 0.1)      # guarded: at least every 0.1 s
        self.assertAlmostEqual(tick_period(0.2, 0.4, False), 0.2)     # unguarded: half the idle timeout
        self.assertAlmostEqual(tick_period(0.2, 10.0, False), 5.0)    # a long idle timeout allows a slow stream

    def test_a_blocked_way_cuts_driving_but_not_turning_and_clears_when_free(self):
        guard = self.FakeGuard(trips=[{"stopped_by": "obstacle", "obstacle": {"distance_m": 0.1}}])
        s = self.stream(guard)
        s.set(0.1, 0.0, 0.3)
        t = s.last_command_at
        self.assertEqual(self.speed(s.tick(t)), (0.0, 0.0, 0.3))
        self.assertEqual(self.events[0]["event"], "blocked")
        s.last_command_at = t + 0.7                                                  # the controller is still writing
        self.assertEqual(self.speed(s.tick(t + 0.7)), (0.1, 0.0, 0.3))               # looked again after the cooldown: clear
        self.assertEqual(self.events[-1]["event"], "clear")

    def test_a_blocked_stream_does_not_look_again_on_every_tick(self):
        guard = self.FakeGuard(trips=[{"stopped_by": "no_sensor", "obstacle": None}] * 5)
        s = self.stream(guard)
        s.set(0.1, 0.0, 0.0)
        t = s.last_command_at
        for i in range(6):
            s.tick(t + i * 0.05)
        self.assertEqual(len(guard.armed), 1)                                       # one arm in the first 0.3 s, polls after that
        self.assertGreaterEqual(guard.polls, 4)

    def test_a_slow_ramp_does_not_drag_the_armed_command_along_and_a_reversal_withdraws_the_old_one(self):
        guard = self.FakeGuard()
        s = self.stream(guard)
        t = 100.0
        for i, vx in enumerate((0.10, 0.08, 0.06, 0.04, 0.02)):
            s.set(vx, 0.0, 0.0)
            s.tick(t + i * 0.05)
        self.assertEqual(len(guard.armed), 3)                                       # a fresh look each time the ramp moved 0.03
        self.sent.clear()
        s.set(-0.05, 0.0, 0.0)
        s.tick(t + 1.0)
        self.assertEqual(self.speed(self.sent[0]), (0.0, 0.0, 0.0))                 # withdrawn while arming for the reverse
        self.assertEqual(self.speed(self.sent[1]), (-0.05, 0.0, 0.0))

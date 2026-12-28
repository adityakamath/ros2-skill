#!/usr/bin/env python3
"""Moves hosted by the fast daemon: stop conditions, halting on cancel / client loss / timeout, and the client contract."""

import socket
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.motion import core as motion_core  # noqa: E402
from ros2skill.fastd import motion as fastd_motion  # noqa: E402
from ros2skill.fastd import host  # noqa: E402


def odom(x=0.0, y=0.0, yaw=0.0):
    import math
    return {"pose": {"pose": {"position": {"x": x, "y": y, "z": 0.0},
                              "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}}},
            "twist": {"twist": {"linear": {"x": 0.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}}}}


class FakeHub:
    """Stands in for the rclpy hub: records publishes and lets a test play the odometry."""

    def __init__(self):
        self.tracker = None
        self.sent, self.zeros = [], 0
        self.node = None
        self.latest = None
        self.sub = object()
        self._to_dict = lambda m: m

    def publish(self, topic, data):
        self.sent.append(data)

    def zero(self, topic=None):
        self.zeros += 1

    def feed(self, *messages, delay=0.02):
        for msg in messages:
            time.sleep(delay)
            if self.tracker is not None:
                self.tracker.update(msg)


MOVE = {"topic": "/cmd_vel", "msg": {"linear": {"x": 0.1, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}},
        "msg_type": "geometry_msgs/msg/Twist", "monitor": "/odom", "monitor_msg_type": "nav_msgs/msg/Odometry",
        "fields": ["pose.pose.position"], "euclidean": True, "threshold": 0.3, "rotate": None, "timeout": 2.0, "rate": 50.0}


class TestConditionTracker(unittest.TestCase):
    def test_euclidean_distance_met(self):
        stop = threading.Event()
        t = motion_core.ConditionTracker(["pose.pose.position"], "delta", 0.3, stop, euclidean=True)
        t.update(odom(0, 0))
        t.update(odom(0.2, 0))
        self.assertFalse(stop.is_set())
        t.update(odom(0.1, 0.3))
        self.assertTrue(stop.is_set())
        self.assertIsNotNone(t.end_msg)

    def test_rotation_accumulates_and_unwraps(self):
        stop = threading.Event()
        t = motion_core.ConditionTracker("pose.pose.orientation", None, None, stop, rotate=1.0)
        for yaw in (0.0, 0.4, 0.8, 1.05):
            t.update(odom(yaw=yaw))
        self.assertTrue(stop.is_set())
        self.assertAlmostEqual(t.rotation_delta, 1.05, places=3)

    def test_missing_field_is_an_error_not_a_hang(self):
        stop = threading.Event()
        t = motion_core.ConditionTracker(["pose.pose.nothing"], "delta", 0.3, stop, euclidean=True)
        t.update(odom())
        self.assertTrue(stop.is_set())
        self.assertIn("not found", t.field_error)


@patch.object(host, "_types", lambda node, topic, given: given)
@patch("ros2skill.core.safety.validate_publish", lambda topic, data, mtype: (True, "ok", None, {}))
class TestRunMove(unittest.TestCase):
    def setUp(self):
        self.hub = FakeHub()
        patcher = patch.object(host, "_hub", lambda *a, **k: self.hub)
        patcher.start()
        self.addCleanup(patcher.stop)
        host._CANCEL.clear()

    def run_in_thread(self, params, conn=None):
        box = {}
        thread = threading.Thread(target=lambda: box.update(r=host.run_move(None, params, conn)))
        thread.start()
        return thread, box

    def test_move_finishes_on_the_condition_and_zeroes_velocity(self):
        thread, box = self.run_in_thread(dict(MOVE))
        time.sleep(0.15)
        self.hub.feed(odom(0, 0), odom(0.15, 0), odom(0.31, 0))
        thread.join(5)
        result = box["r"]
        self.assertTrue(result["success"] and result["condition_met"], result)
        self.assertGreater(len(self.hub.sent), 2)
        self.assertGreaterEqual(self.hub.zeros, 4)
        self.assertEqual(result["source"], "fast daemon")
        self.assertNotIn("covariance", str(result["end_msg"]))

    def test_cancel_stops_publishing_and_zeroes(self):
        thread, box = self.run_in_thread(dict(MOVE, timeout=30.0))
        time.sleep(0.2)
        self.assertTrue(host.cancel_motion()["cancelled"])
        thread.join(3)
        self.assertFalse(thread.is_alive())
        self.assertTrue(box["r"]["cancelled"])
        self.assertGreaterEqual(self.hub.zeros, 4)

    def test_client_that_disappears_halts_the_move(self):
        server, client = socket.socketpair()
        thread, box = self.run_in_thread(dict(MOVE, timeout=30.0), conn=server)
        time.sleep(0.2)
        client.close()  # Ctrl-C, kill -9 or a crash on the client side
        thread.join(3)
        server.close()
        self.assertFalse(thread.is_alive())
        self.assertTrue(box["r"]["cancelled"])
        self.assertGreaterEqual(self.hub.zeros, 4)

    def test_timeout_reports_not_met_and_still_zeroes(self):
        with patch("ros2skill.profile.profile.load_profile_summary", lambda readonly=False: None):
            thread, box = self.run_in_thread(dict(MOVE, timeout=0.3))
            thread.join(5)
        self.assertFalse(box["r"]["success"])
        self.assertIn("Timeout", box["r"]["error"])
        self.assertGreaterEqual(self.hub.zeros, 4)

    def test_slow_down_zone_scales_the_command_near_the_target(self):
        thread, box = self.run_in_thread(dict(MOVE, slow_zone=0.2, slow_factor=0.25, timeout=1.0))
        time.sleep(0.1)
        self.hub.feed(odom(0, 0), odom(0.25, 0))   # 0.05 m left, inside the 0.2 m zone
        time.sleep(0.2)
        self.hub.feed(odom(0.31, 0))
        thread.join(5)
        speeds = [m["linear"]["x"] for m in self.hub.sent]
        self.assertAlmostEqual(speeds[0], 0.1)
        self.assertLess(min(speeds), 0.1)

    def test_cancel_with_nothing_running_is_harmless(self):
        self.assertFalse(host.cancel_motion()["cancelled"])

    def test_only_one_move_at_a_time(self):
        thread, _box = self.run_in_thread(dict(MOVE, timeout=30.0))
        time.sleep(0.2)
        second = host.run_move(None, dict(MOVE), None)
        self.assertTrue(second["blocked"])
        host.cancel_motion()
        thread.join(3)


class TestClientContract(unittest.TestCase):
    PLAN = {"dry_run": False, "euclidean": True, "rotate_angle": None, "operator": "delta", "threshold": 0.3,
            "msg_data": {}, "field_paths": ["pose.pose.position"], "use_degrees": False, "clamp_notices": [],
            "safety_action": "ok", "safety_warning": None}
    ARGS = types.SimpleNamespace(topic="/cmd_vel", msg_type=None, monitor="/odom", monitor_msg_type=None, timeout=5,
                                 rate=None, slow_last=None, slow_factor=0.25)

    def test_no_socket_means_run_locally(self):
        with patch.object(fastd_motion, "_request", lambda *a: ("unavailable", None)):
            self.assertIsNone(fastd_motion.try_publish_until(self.ARGS, self.PLAN))

    def test_a_request_that_may_have_been_received_is_never_retried_locally(self):
        stops = []
        with patch.object(fastd_motion, "_request", lambda *a: ("lost", None)), \
                patch.object(fastd_motion, "stop_robot", lambda *a, **k: stops.append(1)):
            result = fastd_motion.try_publish_until(self.ARGS, self.PLAN)
        self.assertTrue(result["cancelled"])
        self.assertEqual(stops, [1])           # velocity zeroed, and no second move

    def test_daemon_declining_before_moving_falls_back(self):
        with patch.object(fastd_motion, "_request", lambda *a: ("ok", {"fallback": True})):
            self.assertIsNone(fastd_motion.try_publish_until(self.ARGS, self.PLAN))

    def test_dry_run_and_generic_conditions_stay_local(self):
        self.assertIsNone(fastd_motion.try_publish_until(self.ARGS, dict(self.PLAN, dry_run=True)))
        self.assertIsNone(fastd_motion.try_publish_until(self.ARGS, dict(self.PLAN, euclidean=False, operator="above")))

    def test_kill_switch_env_disables_the_daemon_path(self):
        with patch.dict("os.environ", {"ROS2_SKILL_NO_FASTD": "1"}):
            self.assertEqual(fastd_motion._request("stop", {}, 1), ("unavailable", None))


class TestPreflightInDaemon(unittest.TestCase):
    def test_blocks_when_odometry_is_moving_and_reports_state(self):
        from ros2skill.core import preflight
        moving = odom()
        moving["twist"]["twist"]["linear"]["x"] = 0.2
        params = {"controller": "base_controller", "odom_topic": "/odom"}
        ctrls = lambda p: {"controllers": [{"name": "base_controller", "state": "active", "type": "x"}]}   # noqa: E731
        with patch.object(preflight, "_robot_state_augmenter", lambda args: (lambda data: data)), \
                patch("time.sleep", lambda s: None):
            blocked = preflight.preflight_in_daemon(params, ctrls, lambda p: {"msg": moving})
            self.assertFalse(blocked["ready_for_motion"])
            ready = preflight.preflight_in_daemon(params, ctrls, lambda p: {"msg": odom()})
            self.assertTrue(ready["ready_for_motion"])

    def test_missing_odometry_is_an_error_with_the_controller(self):
        from ros2skill.core import preflight
        out = preflight.preflight_in_daemon(
            {"controller": "c", "odom_topic": "/odom"}, lambda p: {"controllers": []}, lambda p: {"error": "Timeout"})
        self.assertEqual(out["error"], "Timeout")


if __name__ == "__main__":
    unittest.main()


class TestHubHealth(unittest.TestCase):
    class Pub:
        def __init__(self, n):
            self.n = n

        def get_subscription_count(self):
            return self.n

    class Sub:
        def __init__(self, n):
            self.n = n

        def get_publisher_count(self):
            return self.n

    def hub(self, listeners, feeders):
        return types.SimpleNamespace(pubs={"/cmd_vel": self.Pub(listeners)}, sub=self.Sub(feeders))

    def test_healthy_hub_is_kept(self):
        self.assertFalse(host._hub_stale(self.hub(1, 1)))

    def test_lost_listener_or_feeder_marks_the_hub_stale(self):
        self.assertTrue(host._hub_stale(self.hub(0, 1)))   # nothing subscribes to the command topic any more
        self.assertTrue(host._hub_stale(self.hub(1, 0)))   # odometry publisher gone

    def test_a_broken_hub_counts_as_stale(self):
        self.assertTrue(host._hub_stale(types.SimpleNamespace(pubs=object(), sub=None)))


class TestSingleBeamGuard(unittest.TestCase):
    """publish-until --above/--below on one LiDAR beam is not an obstacle stop: refused unless overridden."""

    def args(self, **kw):
        base = dict(topic="/cmd_vel", msg='{"linear":{"x":0.1,"y":0,"z":0},"angular":{"x":0,"y":0,"z":0}}', monitor="/scan",
                    field=["ranges.0"], euclidean=False, delta=None, above=None, below=0.5, equals=None, rotate=None,
                    degrees=False, msg_type=None, max_vel=None, max_ang=None, dry_run=True, allow_single_beam=False,
                    no_obstacle_stop=True, until_obstacle=False, obstacle_stop=None, robot_radius=None)
        base.update(kw)
        return types.SimpleNamespace(**base)

    def test_a_single_beam_condition_is_refused_with_a_hint(self):
        from ros2skill.motion.core import prepare_publish_until
        for field in ("ranges.0", "ranges.180", "ranges[3]", "ranges.-1", "ranges.+0", "ranges[-2]"):
            err, plan = prepare_publish_until(self.args(field=[field]))
            self.assertIsNone(plan, field)
            self.assertTrue(err["blocked"])
            self.assertIn("--allow-single-beam", err["hint"])

    def test_override_other_fields_and_distance_moves_are_not_affected(self):
        from ros2skill.motion.core import prepare_publish_until
        with patch("ros2skill.core.safety.validate_publish", lambda *a, **k: (True, "ok", None, {})), \
                patch("ros2skill.core.safety.heartbeat_touch", lambda *a, **k: None):
            self.assertIsNone(prepare_publish_until(self.args(allow_single_beam=True))[0])
            self.assertIsNone(prepare_publish_until(self.args(field=["range"]))[0])
            self.assertIsNone(prepare_publish_until(self.args(field=["pose.pose.position"], euclidean=True, delta=0.3,
                                                              below=None))[0])


class TestNav2GoalRunners(unittest.TestCase):
    """rotate_run / navigate_run: the code the daemon and the command's own process both run."""

    class Future:
        def __init__(self, value=None, done=True):
            self._value, self._done = value, done

        def done(self):
            return self._done

        def result(self):
            return self._value

        def cancel(self):
            self._done = True

    def runners(self, status=4, accepted=True, result_done=True):
        from ros2skill.nav import nav2
        cases = self
        log = []

        class Handle:
            def __init__(self):
                self.accepted = accepted

            def get_result_async(self):
                return cases.Future(types.SimpleNamespace(status=status, result=None), done=result_done)

            def cancel_goal_async(self):
                log.append("cancel goal")
                return cases.Future()

        class Client:
            def wait_for_server(self, timeout_sec):
                return True

            def send_goal_async(self, goal, feedback_callback=None):
                return cases.Future(Handle())

        goal_class = types.SimpleNamespace(Goal=object)
        patches = [patch.object(nav2, "get_action_type", lambda _t: goal_class), patch.object(nav2, "dict_to_msg", lambda c, d: d),
                   patch.object(nav2, "_action_client", lambda *a: Client()), patch.object(nav2.rclpy, "spin_once", lambda *a, **k: None),
                   patch.object(nav2, "_publish_zero_burst", lambda node: log.append("zero burst"))]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        return nav2, log

    def test_a_spin_that_succeeds_reports_the_command_shape(self):
        nav2, _log = self.runners(status=4)
        out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
        self.assertEqual((out["success"], out["status"], out["degrees"]), (True, "SUCCEEDED", 90))

    def test_a_rotation_is_checked_against_odometry_read_before_and_after(self):
        nav2, _log = self.runners(status=4)
        readings = iter([(0.0, 0.0, 10.0), (0.0, 0.0, 100.5)])
        with patch.object(nav2, "_odom_pose", lambda node, timeout=1.5: next(readings)), patch.object(nav2, "_settled_odom", lambda node: next(readings)):
            out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
        self.assertEqual((out["odometry"]["turned_deg"], out["odometry"]["error_deg"], out["odometry"]["within_tolerance"]), (90.5, 0.5, True))
        self.assertNotIn("warning", out)

    def test_a_rotation_that_ends_off_target_carries_a_warning_and_the_numbers(self):
        nav2, _log = self.runners(status=4)
        readings = iter([(0.0, 0.0, 0.0), (0.0, 0.0, 113.0)])
        with patch.object(nav2, "_odom_pose", lambda node, timeout=1.5: next(readings)), patch.object(nav2, "_settled_odom", lambda node: next(readings)):
            out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
        self.assertFalse(out["odometry"]["within_tolerance"])
        self.assertEqual(out["odometry"]["error_deg"], 23.0)
        self.assertIn("23.0° off", out["warning"])
        self.assertTrue(out["success"])   # Nav2 finished the goal; the check is reported, it does not undo it

    def test_a_rotation_without_odometry_says_it_could_not_verify(self):
        nav2, _log = self.runners(status=4)
        with patch.object(nav2, "_odom_pose", lambda node, timeout=1.5: None), patch.object(nav2, "_settled_odom", lambda node: None):
            out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
        self.assertFalse(out["odometry"]["verified"])

    def test_the_check_tolerance_comes_from_the_flag_then_the_nav2_goal_checker_then_the_default(self):
        nav2, _log = self.runners(status=4)
        profile = {"nav2_config": {"xy_goal_tolerance": 0.1, "yaw_goal_tolerance": 0.15}}
        for summary, explicit, expected in ((profile, None, (8.6, "profile nav2_config.yaw_goal_tolerance", True)),
                                            (profile, 3.0, (3.0, "--tolerance", False)),
                                            ({}, None, (5.0, "default", False))):
            readings = iter([(0.0, 0.0, 0.0), (0.0, 0.0, 96.0)])
            with patch.object(nav2, "_motion_blocker", lambda node: None), patch.object(nav2, "_odom_pose", lambda node, timeout=1.5: next(readings)), \
                    patch.object(nav2, "_settled_odom", lambda node: next(readings)), \
                    patch("ros2skill.profile.profile.load_profile_summary", lambda **k: summary):
                check = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5, "tolerance": explicit})["odometry"]
            self.assertEqual((check["tolerance_deg"], check["tolerance_source"], check["within_tolerance"]), expected)
        with patch("ros2skill.profile.profile.load_profile_summary", lambda **k: profile):
            self.assertEqual(nav2._check_tolerance(None, "xy_goal_tolerance", 0.15), (0.1, "profile nav2_config.xy_goal_tolerance"))

    def test_the_position_and_wrapped_angle_checks(self):
        from ros2skill.nav import nav2
        self.assertEqual(nav2.verify_rotation((0, 0, 170.0), (0, 0, -170.0), 20, 5)["error_deg"], 0.0)   # across the +-180 wrap
        near = nav2.verify_position((0, 0, 0), (1.05, 0.0, 0), (1.0, 0.0), 0.15)
        far = nav2.verify_position((0, 0, 0), (1.3, 0.0, 0), (1.0, 0.0), 0.15)
        self.assertTrue(near["within_tolerance"])
        self.assertFalse(far["within_tolerance"])

    def test_a_goal_is_refused_below_the_battery_gate_and_runs_above_it(self):
        nav2, _log = self.runners()
        for pct, blocked in ((14.0, True), (15.0, False), (60.0, False)):
            with patch("ros2skill.core.preflight._start_battery_read", lambda node, topic, p=pct: (lambda timeout=0.5: {"percent": p, "voltage": 11.5, "current": -1.0})), \
                    patch("ros2skill.profile.profile.load_profile_summary", lambda **k: {"hardware_fitted": {"battery_monitor": True}}):
                out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
            self.assertEqual(bool(out.get("blocked")), blocked, pct)
            if blocked:
                self.assertIn("battery is critical", out["error"])
                self.assertEqual(out["battery_percent"], 14.0)

    def test_a_goal_is_refused_below_the_voltage_floor_whatever_the_percentage_says(self):
        nav2, _log = self.runners()
        for volts, amps, blocked in ((10.4, -1.7, True), (10.8, -1.0, False), (10.4, 1.3, False), (11.5, -1.0, False)):
            reading = {"percent": 33.0, "voltage": volts, "current": amps}
            with patch("ros2skill.core.preflight._start_battery_read", lambda node, topic, r=reading: (lambda timeout=0.5: r)), \
                    patch("ros2skill.profile.profile.load_profile_summary", lambda **k: {
                        "hardware_fitted": {"battery_monitor": True}, "battery_config": {"min_operating_voltage_v": 10.8}}):
                out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
            self.assertEqual(bool(out.get("blocked")), blocked, (volts, amps))
            if blocked:
                self.assertIn("battery voltage", out["error"])
                self.assertEqual(out["battery_voltage"], volts)

    def test_a_robot_with_no_voltage_floor_in_its_profile_is_gated_on_percentage_only(self):
        nav2, _log = self.runners()
        reading = {"percent": 33.0, "voltage": 6.0, "current": -1.7}
        with patch("ros2skill.core.preflight._start_battery_read", lambda node, topic: (lambda timeout=0.5: reading)), \
                patch("ros2skill.profile.profile.load_profile_summary", lambda **k: {"hardware_fitted": {"battery_monitor": True}}):
            self.assertTrue(nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})["success"])

    def test_an_unknown_battery_never_blocks_a_goal(self):
        nav2, _log = self.runners()
        with patch("ros2skill.core.preflight._start_battery_read", lambda node, topic: (lambda timeout=0.5: None)), \
                patch("ros2skill.profile.profile.load_profile_summary", lambda **k: {"hardware_fitted": {"battery_monitor": True}}):
            self.assertTrue(nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})["success"])

    def test_a_goal_is_refused_at_once_when_the_twist_switch_is_on_teleop(self):
        nav2, _log = self.runners()
        summary = {"velocity_chain": {"mode_service": "/twist_switch"}}
        with patch("ros2skill.profile.profile.load_profile_summary", lambda **k: summary), \
                patch("ros2skill.core.state.read_setbool_states", lambda node, services, timeout=2.0: {"/twist_switch": False}):
            for out in (nav2.rotate_run(object(), {"degrees": 90, "timeout": 5}),
                        nav2.navigate_run(object(), {"x": 1.0, "y": 2.0, "yaw": None, "frame": "map", "timeout": 5})):
                self.assertTrue(out["blocked"])
                self.assertIn("services call /twist_switch '{\"data\": true}'", out["error"])

    def test_a_goal_runs_when_the_twist_switch_is_on_nav2_or_unknown(self):
        nav2, _log = self.runners()
        summary = {"velocity_chain": {"mode_service": "/twist_switch"}}
        for state in (True, None):
            with patch("ros2skill.profile.profile.load_profile_summary", lambda **k: summary), \
                    patch("ros2skill.core.state.read_setbool_states", lambda node, services, timeout=2.0, s=state: {"/twist_switch": s}):
                self.assertTrue(nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})["success"])

    def test_a_rejected_goal_and_a_failed_spin_say_so(self):
        nav2, _ = self.runners(accepted=False)
        self.assertEqual(nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})["status"], "ABORTED")
        nav2, _ = self.runners(status=6)
        out = nav2.rotate_run(object(), {"degrees": 90, "timeout": 5})
        self.assertFalse(out["success"])
        self.assertIn("aborted", out["error"])

    def test_a_cancel_from_the_caller_cancels_the_goal_and_zeroes_the_base(self):
        nav2, log = self.runners(result_done=False)
        with self.assertRaises(KeyboardInterrupt):
            nav2.rotate_run(object(), {"degrees": 90, "timeout": 5}, cancelled=lambda: True)
        self.assertIn("zero burst", log)                   # cancelled while the goal was being accepted or run: the base is zeroed

    def test_a_navigate_goal_reports_the_goal_and_result(self):
        nav2, _ = self.runners(status=4)
        with patch.object(nav2, "_build_nav2_goal", lambda x, y, yaw, frame: {"x": x}), \
                patch.object(nav2, "_odom_pose", lambda node, timeout=1.5: None), patch.object(nav2, "_settled_odom", lambda node: None), \
                patch.object(nav2, "_tf_pose", lambda node, frame: None):
            out = nav2.navigate_run(object(), {"x": 1.0, "y": 2.0, "yaw": 90, "frame": "map", "timeout": 5, "feedback": False})
        self.assertEqual((out["success"], out["status_name"], out["goal"]), (True, "SUCCEEDED", {"x": 1.0, "y": 2.0, "frame": "map", "yaw_deg": 90}))


class TestNav2GoalClient(unittest.TestCase):
    def test_the_daemon_is_asked_with_the_goal_and_a_missing_daemon_means_run_it_here(self):
        from ros2skill.fastd import motion
        args = types.SimpleNamespace(degrees=90.0, timeout=30.0)
        seen = {}

        def request(op, params, timeout):
            seen.update(op=op, params=params, timeout=timeout)
            return "ok", {"success": True, "status": "SUCCEEDED"}

        with patch.object(motion, "_request", request):
            self.assertEqual(motion.try_nav2_goal("rotate", args)["status"], "SUCCEEDED")
        self.assertEqual((seen["op"], seen["params"]), ("nav2_goal", {"kind": "rotate", "degrees": 90.0, "timeout": 30.0, "tolerance": None}))
        with patch.object(motion, "_request", lambda *a: ("unavailable", None)):
            self.assertIsNone(motion.try_nav2_goal("rotate", args))
        with patch.object(motion, "_request", lambda *a: ("ok", {"fallback": True})):
            self.assertIsNone(motion.try_nav2_goal("rotate", args))

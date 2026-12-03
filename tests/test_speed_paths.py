#!/usr/bin/env python3
"""Start-up cost fixes: one rclpy init per process, no live decel sweep in Path A, cached profile reads."""

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

try:
    from ros2skill.core import utils
    from ros2skill.ros import topic
    from ros2skill.profile import profile as robot_profile
    _ERR = None
except Exception as exc:  # no ROS 2 environment
    _ERR = exc


@unittest.skipIf(_ERR, f"ROS 2 python not importable: {_ERR}")
class TestSpeedPaths(unittest.TestCase):
    def test_nested_contexts_share_one_init_and_one_shutdown(self):
        utils._ensure_rclpy()  # rclpy is imported lazily
        with patch.object(utils.rclpy, "init") as init, patch.object(utils.rclpy, "shutdown") as shutdown:
            with utils.ros2_context():
                with utils.ros2_context():
                    init.assert_called_once()
                shutdown.assert_not_called()
            shutdown.assert_called_once()

    def test_decel_params_without_a_node_use_defaults_instantly(self):
        with patch("ros2skill.motion.core.load_braking", return_value=None):  # a stored measurement would replace the default
            zone, factor, meta = topic.compute_decel_params({"linear": {"x": 0.2}}, 1.0, False, False, node=None)
        self.assertEqual(meta["params_source"], "defaults")
        self.assertAlmostEqual(zone, 0.05)
        self.assertAlmostEqual(factor, 0.5)

    def test_profile_record_is_cached_until_the_file_changes(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "bot_profile.json"
            path.write_text(json.dumps({"robot_name": "bot", "summary": {"x": 1}}))
            with patch.object(robot_profile, "_load_profile_record_uncached", wraps=robot_profile._load_profile_record_uncached) as slow:
                first = robot_profile.load_profile_record(profiles_dir=d)
                second = robot_profile.load_profile_record(profiles_dir=d)
                self.assertEqual(first, second)
                self.assertEqual(slow.call_count, 1)
                path.write_text(json.dumps({"robot_name": "bot", "summary": {"x": 2, "more": True}}))
                self.assertEqual(robot_profile.load_profile_record(profiles_dir=d)["summary"]["x"], 2)
                self.assertEqual(slow.call_count, 2)


@unittest.skipIf(_ERR, f"ROS 2 python not importable: {_ERR}")
class TestRunCli(unittest.TestCase):
    def setUp(self):   # a live daemon on the machine running the tests must not answer for the handlers under test
        patcher = patch.dict(os.environ, {"ROS2_SKILL_NO_FASTD": "1"})
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_in_process_commands_get_the_same_defaults_as_main(self):
        """Without main()'s global overrides, --retries stayed None and `services call` crashed."""
        import ros2_cli
        from ros2skill.motion import plan
        seen = {}

        def handler(args):
            seen["retries"] = args.retries
            print(json.dumps({"success": True}))

        with patch.dict(ros2_cli.DISPATCH, {("services", "call"): handler}):
            out, rc = plan.run_cli(["services", "call", "/s", "{}"])
        self.assertEqual((out, rc), ({"success": True}, 0))
        self.assertIsNotNone(seen["retries"])

    def test_handler_errors_come_back_as_json_not_exceptions(self):
        import ros2_cli
        from ros2skill.motion import plan
        def boom(args):
            raise RuntimeError("nope")

        with patch.dict(ros2_cli.DISPATCH, {("services", "call"): boom}):
            out, rc = plan.run_cli(["services", "call", "/s", "{}"])
        self.assertEqual(rc, 1)
        self.assertIn("nope", out["error"])


if __name__ == "__main__":
    unittest.main()


class TestGraphSettle(unittest.TestCase):
    """A new node's first graph query waits for discovery when it sees almost nothing (needs rclpy to build the class)."""

    def make(self):
        try:
            import rclpy.node
            from ros2skill.core.utils import _get_ROS2CLI_class
            cls = _get_ROS2CLI_class()
        except Exception:
            self.skipTest("needs a real rclpy")
        if not isinstance(cls, type) or not isinstance(rclpy.node.Node, type):  # a stand-in rclpy (other tests install one)
            self.skipTest("needs a real rclpy")
        return object.__new__(cls)

    def test_waits_until_the_graph_fills_in_then_stops_waiting(self):
        import rclpy.node
        node = self.make()
        answers = iter([[("/rosout", [])], [("/rosout", [])], [("/rosout", []), ("/scan", []), ("/odom", [])]])
        calls = []

        def fake(self, no_demangle=False):
            calls.append(1)
            return next(answers)
        with patch.object(rclpy.node.Node, "get_topic_names_and_types", fake):
            self.assertEqual(len(node.get_topic_names_and_types()), 3)
            self.assertEqual(len(calls), 3)

    def test_only_the_first_query_waits(self):
        import rclpy.node
        node = self.make()
        calls = []

        def fake(self, no_demangle=False):
            calls.append(1)
            return [("/rosout", [])]
        with patch.object(rclpy.node.Node, "get_topic_names_and_types", fake), patch("time.sleep"), \
                patch("time.time", side_effect=[0.0, 0.0, 5.0]):
            node.get_topic_names_and_types()
            first = len(calls)
            node.get_topic_names_and_types()
        self.assertEqual(len(calls), first + 1)   # the second query is a single call, no waiting


class TestFastPath(unittest.TestCase):
    """Read-only commands answered from the daemon before their modules load."""

    def serve(self, command, sub, args, replies):
        from ros2skill.fastd import fastpath
        calls = []

        def fake(op, params, timeout=10.0):
            calls.append((op, params))
            return replies.get(op)

        with patch.object(fastpath, "try_fastd", fake):
            return fastpath.serve(command, sub, SimpleNamespace(**args)), calls

    def test_topics_list_honours_the_limit(self):
        reply = {"list_topics": {"topics": ["/a", "/b", "/c"], "types": ["A", "B", "C"], "count": 3}}
        out, _ = self.serve("topics", "list", {"limit": 2}, reply)
        self.assertEqual((out["topics"], out["total"], out["truncated"]), (["/a", "/b"], 3, True))
        out, _ = self.serve("topics", "list", {"limit": 0}, reply)
        self.assertEqual(out["count"], 3)

    def test_a_daemon_that_is_down_or_errors_means_the_normal_handler_runs(self):
        self.assertIsNone(self.serve("topics", "type", {"topic": "/x"}, {})[0])
        self.assertIsNone(self.serve("topics", "type", {"topic": "/x"}, {"topic_type": {"error": "boom"}})[0])
        self.assertIsNone(self.serve("topics", "echo", {}, {})[0])   # not a fast-path command

    def test_services_call_passes_the_request_and_shapes_the_answer(self):
        args = {"request": '{"data": false}', "extra_request": None, "service": "/twist_switch", "service_type": None,
                "timeout": 5.0, "retries": 1}
        out, calls = self.serve("services", "call", args, {"call_service": {"result": {"success": True}}})
        self.assertEqual(out, {"service": "/twist_switch", "success": True, "result": {"success": True}})
        self.assertEqual(calls[0][1]["request_data"], {"data": False})
        out, _ = self.serve("services", "call", args, {"call_service": {"error": "no server"}})
        self.assertFalse(out["success"])
        self.assertIsNone(self.serve("services", "call", dict(args, retries=3), {})[0])           # retries: normal path
        self.assertIsNone(self.serve("services", "call", dict(args, request="{bad"), {})[0])      # bad JSON: the handler reports it

    def test_services_state_reads_the_daemons_replayed_events(self):
        out, _ = self.serve("services", "state", {"services": ["/emergency_stop", "/twist_switch"]},
                            {"snapshot": {"service_state": {"/emergency_stop": False}}})
        self.assertEqual(out["states"], {"/emergency_stop": False, "/twist_switch": None})

    def test_lifecycle_nodes_and_actions_come_from_the_graph_listing(self):
        services = {"list_services": {"services": ["/a/get_state", "/b/get_state", "/c/other"],
                                      "types": ["lifecycle_msgs/srv/GetState", "lifecycle_msgs/srv/GetState", "x/srv/Y"], "count": 3}}
        out, _ = self.serve("lifecycle", "nodes", {}, services)
        self.assertEqual(out["managed_nodes"], ["/a", "/b"])
        topics = {"list_topics": {"topics": ["/nav/_action/status", "/nav/_action/feedback", "/other"], "types": ["", "", ""], "count": 3}}
        out, _ = self.serve("actions", "list", {}, topics)
        self.assertEqual(out["actions"], ["/nav"])
        self.assertIsNone(out["has_active_goals"]["/nav"])

    def test_tf_frames_parameter_names_and_nav2_status_come_from_the_daemon(self):
        out, _ = self.serve("tf", "list", {}, {"tf_frames": {"frames": ["odom", "base_link"], "count": 2}})
        self.assertEqual(out["count"], 2)
        self.assertIsNone(self.serve("tf", "list", {}, {"tf_frames": {"frames": [], "count": 0}})[0])   # nothing heard yet: look yourself
        out, calls = self.serve("params", "list", {"node": "controller_server:x", "timeout": 5.0, "retries": 1},
                                {"list_parameters": {"node": "/controller_server", "parameters": [], "count": 0}})
        self.assertEqual(calls[0][1]["node_name"], "/controller_server")
        self.assertEqual(out["count"], 0)
        self.assertIsNone(self.serve("params", "list", {"node": "/n", "timeout": 5.0, "retries": 3}, {"list_parameters": {"count": 1}})[0])
        out, _ = self.serve("nav2", "status", {"timeout": 5.0}, {"nav2_status": {"nav2_available": True, "active_goal": None}})
        self.assertTrue(out["nav2_available"])

    def test_battery_tf_echo_and_hz_come_from_the_daemon_with_the_same_shape(self):
        listing = {"list_topics": {"topics": ["/battery_state", "/scan"], "types": ["sensor_msgs/msg/BatteryState", "sensor_msgs/msg/LaserScan"], "count": 2},
                   "subscribe_once": {"msg": {"percentage": 0.15, "voltage": 11.0, "power_supply_status": 2}}}
        out, _ = self.serve("system", "battery", {"threshold": 20, "warn": 30, "timeout": 5, "topic": None}, listing)
        self.assertEqual(out["health"], "critical")
        self.assertEqual(out["batteries"][0]["status_name"], "DISCHARGING")
        self.assertIn("STOP", out["action"])
        self.assertIsNone(self.serve("system", "battery", {"timeout": 5, "topic": "/nope"}, listing)[0])          # unknown: the handler explains
        frame = {"tf_lookup": {"translation": {"x": 1.0, "y": 2.0, "z": 0.0}, "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}, "timestamp": "t"}}
        out, _ = self.serve("tf", "echo", {"source": "a", "target": "b", "timeout": 5.0, "once": True}, frame)
        self.assertEqual(out["count"], 1)
        self.assertEqual(out["transforms"][0]["translation"], {"x": 1.0, "y": 2.0, "z": 0.0})
        self.assertIsNone(self.serve("tf", "echo", {"source": "a", "target": "b", "timeout": 5.0, "once": True}, {"tf_lookup": {"error": "x"}})[0])
        out, _ = self.serve("topics", "hz", {"topic": "/scan", "window": 10, "timeout": 5.0, "duration": None},
                            {"topic_hz": {"timestamps": [0.0, 0.1, 0.2, 0.3]}})
        self.assertEqual((out["rate"], out["samples"]), (10.0, 3))
        out, _ = self.serve("topics", "hz", {"topic": "/scan", "window": 10, "timeout": 5.0, "duration": None}, {"topic_hz": {"timestamps": [0.0]}})
        self.assertIn("Fewer than 2 messages", out["error"])


class TestDaemonExecutorSurvives(unittest.TestCase):
    """A handle error in the background executor must not leave the daemon's subscriptions dead."""

    def test_spin_starts_again_after_an_error_and_ends_when_it_returns(self):
        from ros2skill.fastd import daemon

        class Executor:
            def __init__(self):
                self.calls = 0

            def spin(self):
                self.calls += 1
                if self.calls < 3:
                    raise RuntimeError("cannot use Destroyable because destruction was requested")

        executor = Executor()
        with patch("sys.stderr"):
            daemon._spin_forever(executor, pause=0)
        self.assertEqual(executor.calls, 3)

    def test_nav2_status_uses_the_probe_node_for_its_short_lived_subscriptions(self):
        try:
            from ros2skill.nav import nav2
        except ImportError as exc:   # no ROS 2 python in this environment
            self.skipTest(f"ROS 2 python not importable: {exc}")

        class Node:
            def __init__(self, name):
                self.name, self.created, self.destroyed = name, [], []

            def get_topic_names_and_types(self):
                return [("/navigate_to_pose/_action/feedback", ["x"])]

            def create_subscription(self, cls, topic, callback, qos):
                self.created.append(topic)
                return topic

            def destroy_subscription(self, sub):
                self.destroyed.append(sub)

        shared, probe = Node("shared"), Node("probe")
        fake_action = SimpleNamespace(Impl=SimpleNamespace(FeedbackMessage=object))   # no ROS message packages needed
        with patch.object(nav2, "_goal_in_progress", lambda n, t, sp: n is probe), \
                patch.object(nav2, "get_action_type", lambda name: fake_action), \
                patch.object(nav2, "get_msg_type", lambda name: object):
            result = nav2.nav2_status_data(shared, 0.2, lambda seconds: None, probe=probe)
        self.assertEqual(shared.created, [])      # nothing was created or destroyed on the daemon's shared node
        self.assertEqual(shared.destroyed, [])
        self.assertTrue(probe.created)            # the feedback and collision-monitor subscriptions went to the probe
        self.assertIn("active_goal", result)


class TestDaemonSubscriptionCache(unittest.TestCase):
    """The daemon's per-topic cache must not do work for topics nobody is reading."""

    def make(self):
        from ros2skill.fastd import daemon

        class Node:
            def __init__(self, name):
                self.callback = None

            def create_subscription(self, cls, topic, callback, depth):
                self.callback = callback
                return object()

            def destroy_node(self):
                pass

        return daemon, daemon._PersistentSubscriber(Node, "/cam/image", object, "sensor_msgs/msg/Image")

    def test_messages_are_converted_only_when_read_and_only_once(self):
        daemon, sub = self.make()
        converted = []
        with patch("ros2skill.core.utils.msg_to_dict", lambda m: (converted.append(m), {"n": m})[1]):
            for n in range(100):                       # a camera: 100 frames, nobody asks
                sub._callback(n)
            self.assertEqual(converted, [])
            self.assertEqual(sub.latest, {"n": 99})
            self.assertEqual(sub.latest, {"n": 99})    # asked twice: converted once
            self.assertEqual(converted, [99])
            sub._callback(100)
            self.assertEqual(sub.latest, {"n": 100})

    def test_a_topic_nobody_reads_is_unsubscribed_after_a_while(self):
        daemon, sub = self.make()
        removed = []
        daemon._TOPIC_CACHE["/cam/image"] = sub
        with patch.object(daemon, "_BG_EXECUTOR", SimpleNamespace(remove_node=removed.append)):
            self.assertEqual(daemon._drop_idle_subscriptions(sub.last_used + 10), [])
            self.assertEqual(daemon._drop_idle_subscriptions(sub.last_used + daemon.SUBSCRIPTION_IDLE_S + 1), ["/cam/image"])
        self.assertEqual(len(removed), 1)
        self.assertNotIn("/cam/image", daemon._TOPIC_CACHE)

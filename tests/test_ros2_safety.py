#!/usr/bin/env python3
"""Unit tests for safety_policy and safety hooks in topic/action commands."""

import copy
import json
import os
import sys
import tempfile
import types
import unittest
from unittest.mock import patch


sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))


from ros2skill.core import safety as safety_policy  # noqa: E402


class TestSafetyCore(unittest.TestCase):
    def test_validate_publish_modes(self):
        msg = {"linear": {"x": 1.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}}

        cfg_reject = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg_reject["velocity_limits"]["on_violation"] = "reject"
        ok, action, capped, detail = safety_policy.validate_publish("/cmd_vel", msg, "geometry_msgs/msg/Twist", config=cfg_reject)
        self.assertFalse(ok)
        self.assertEqual(action, "block")
        self.assertIsNone(capped)
        self.assertIn("violations", detail)

        cfg_warn = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg_warn["velocity_limits"]["on_violation"] = "warn"
        ok, action, capped, _ = safety_policy.validate_publish("/cmd_vel", msg, "geometry_msgs/msg/Twist", config=cfg_warn)
        self.assertTrue(ok)
        self.assertEqual(action, "warn")
        self.assertIsNone(capped)

        cfg_cap = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg_cap["velocity_limits"]["on_violation"] = "cap"
        ok, action, capped, _ = safety_policy.validate_publish("/cmd_vel", msg, "geometry_msgs/msg/Twist", config=cfg_cap)
        self.assertTrue(ok)
        self.assertEqual(action, "cap")
        self.assertIsInstance(capped, dict)
        self.assertLessEqual(abs(float(capped["linear"]["x"])), cfg_cap["velocity_limits"]["linear_max_norm"])

    def test_untyped_velocity_payload_is_still_limited(self):
        cfg = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg["velocity_limits"]["on_violation"] = "reject"
        fast = {"linear": {"x": 5.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}}
        for payload in (fast, {"twist": fast}):
            ok, action, _, _ = safety_policy.validate_publish("/cmd_vel", payload, "", config=cfg)
            self.assertFalse(ok)
            self.assertEqual(action, "block")
        ok, _, _, _ = safety_policy.validate_publish("/chatter", {"data": "hi"}, "", config=cfg)
        self.assertTrue(ok)

    def test_check_command_modes_and_exceptions(self):
        cfg_block = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg_block["command_filter"].update({
            "enabled": True,
            "mode": "blocklist",
            "blocklist": ["topics publish", "nav2"],
        })
        allowed, reason, _ = safety_policy.check_command("topics", "publish", config=cfg_block)
        self.assertFalse(allowed)
        self.assertIn("blocked", reason)

        allowed, _, _ = safety_policy.check_command("nav2", "go", config=cfg_block)
        self.assertFalse(allowed)

        # Safety and estop commands are always allowed to avoid lockout.
        self.assertTrue(safety_policy.check_command("safety", "show", config=cfg_block)[0])
        self.assertTrue(safety_policy.check_command("estop", None, config=cfg_block)[0])

        cfg_allow = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg_allow["command_filter"].update({
            "enabled": True,
            "mode": "allowlist",
            "allowlist": ["topics list"],
        })
        self.assertTrue(safety_policy.check_command("topics", "list", config=cfg_allow)[0])
        self.assertFalse(safety_policy.check_command("topics", "publish", config=cfg_allow)[0])

    def test_check_geofence_circle_and_rectangle(self):
        cfg = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg["geofence"].update({"enabled": True, "mode": "circle"})
        cfg["geofence"]["circle"].update({"center_x": 0.0, "center_y": 0.0, "radius_m": 1.0})
        self.assertTrue(safety_policy.check_geofence(0.5, 0.5, config=cfg)[0])
        self.assertFalse(safety_policy.check_geofence(2.0, 0.0, config=cfg)[0])

        cfg["geofence"].update({"mode": "rectangle"})
        cfg["geofence"]["rectangle"].update({"x_min": -1.0, "x_max": 1.0, "y_min": -2.0, "y_max": 2.0})
        self.assertTrue(safety_policy.check_geofence(0.0, -1.5, config=cfg)[0])
        self.assertFalse(safety_policy.check_geofence(3.0, 0.0, config=cfg)[0])

    def test_heartbeat_touch_creates_or_updates_sentinel(self):
        with tempfile.TemporaryDirectory() as tmp:
            sentinel = os.path.join(tmp, "heartbeat.sentinel")
            with patch.object(safety_policy, "_ARTIFACTS_DIR", tmp), \
                 patch.object(safety_policy, "_HEARTBEAT_SENTINEL", sentinel):
                result = safety_policy.heartbeat_touch()
                self.assertTrue(os.path.exists(sentinel))
                self.assertEqual(result["path"], sentinel)

    def test_config_paths_are_modular_and_generic(self):
        with tempfile.TemporaryDirectory() as tmp:
            base_dir = os.path.join(tmp, "robot_runtime")
            cfg = safety_policy.load_config(base_dir=base_dir)
            self.assertTrue(os.path.exists(os.path.join(base_dir, ".presets", "safety.json")))
            self.assertIn("velocity_limits", cfg)

            custom_cfg = copy.deepcopy(cfg)
            custom_cfg["command_filter"].update({
                "enabled": True,
                "mode": "blocklist",
                "always_allowed": ["custom_guard"],
            })
            saved = safety_policy.save_config(custom_cfg, base_dir=base_dir)
            self.assertEqual(saved["command_filter"]["always_allowed"], ["custom_guard"])

            allowed, reason, detail = safety_policy.check_command("custom_guard", None, config=saved)
            self.assertTrue(allowed)
            self.assertEqual(detail.get("mode"), "blocklist")

    def test_profile_overlay_prefers_matching_namespace_and_transport(self):
        with tempfile.TemporaryDirectory() as tmp:
            profiles_dir = os.path.join(tmp, ".profiles")
            os.makedirs(profiles_dir, exist_ok=True)

            matching_profile = {
                "robot_name": "robot1",
                "namespace": "/robot1",
                "transport": "zenoh",
                "summary": {
                    "namespace": "/robot1",
                    "transport": "zenoh",
                    "robot_type": "mobile_base",
                },
                "safety_overrides": {
                    "velocity_limits": {"linear_max_norm": 0.12},
                },
            }
            other_profile = {
                "robot_name": "robot2",
                "namespace": "/robot2",
                "transport": "dds",
                "summary": {
                    "namespace": "/robot2",
                    "transport": "dds",
                    "robot_type": "mobile_base",
                },
                "safety_overrides": {
                    "velocity_limits": {"linear_max_norm": 0.9},
                },
            }

            with open(os.path.join(profiles_dir, "robot1_profile.json"), "w", encoding="utf-8") as fh:
                json.dump(matching_profile, fh)
            with open(os.path.join(profiles_dir, "robot2_profile.json"), "w", encoding="utf-8") as fh:
                json.dump(other_profile, fh)

            with patch.dict(os.environ, {"ROS_NAMESPACE": "/robot1", "RMW_IMPLEMENTATION": "rmw_zenoh_cpp"}, clear=False):
                cfg = safety_policy.load_config(base_dir=tmp)

            self.assertEqual(cfg["velocity_limits"]["linear_max_norm"], 0.12)


class TestSafetyHooks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from ros2skill.ros import action as action_cmds
        from ros2skill.ros import topic as topic_cmds
        cls.ros2_action = action_cmds
        cls.ros2_topic = topic_cmds

    def test_publish_blocked_by_safety_before_ros_context(self):
        args = types.SimpleNamespace(
            topic="/cmd_vel",
            msg=json.dumps({"linear": {"x": 1.0}, "angular": {"z": 0.0}}),
            msg_type="geometry_msgs/msg/Twist",
            max_vel=None,
            max_ang=None,
            dry_run=False,
            rate=None,
            duration=None,
            timeout=None,
        )
        detail = {"violations": ["too fast"], "limits": {"linear_max_norm": 0.5}, "actual": {"linear_norm": 1.0}}
        with patch.object(self.ros2_topic, "validate_publish", return_value=(False, "block", None, detail)), \
             patch.object(self.ros2_topic, "ros2_context", side_effect=AssertionError("ros2_context should not be called")), \
             patch.object(self.ros2_topic, "output") as mock_output:
            self.ros2_topic.cmd_topics_publish(args)
            payload = mock_output.call_args[0][0]
            self.assertTrue(payload.get("blocked"))
            self.assertIn("safety", payload.get("error", "").lower())

    def test_action_send_blocked_by_geofence_before_action_client(self):
        goal = {
            "pose": {
                "pose": {
                    "position": {"x": 10.0, "y": 10.0, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                }
            }
        }
        args = types.SimpleNamespace(action="/navigate_to_pose", goal=json.dumps(goal), timeout=2.0)
        cfg = copy.deepcopy(safety_policy.DEFAULT_CONFIG)
        cfg["geofence"].update({"enabled": True, "on_violation": "reject"})

        with patch.object(self.ros2_action, "load_config", return_value=cfg), \
             patch.object(self.ros2_action, "check_geofence", return_value=(False, "outside", {"mode": "circle"})), \
             patch.object(self.ros2_action, "ros2_context", side_effect=AssertionError("ros2_context should not be called")), \
             patch.object(self.ros2_action, "output") as mock_output:
            self.ros2_action.cmd_actions_send(args)
            payload = mock_output.call_args[0][0]
            self.assertTrue(payload.get("blocked"))
            self.assertIn("geofence", payload.get("error", "").lower())


if __name__ == "__main__":
    unittest.main()

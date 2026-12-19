"""Fixes from the live prompt runs: stale behavior trees, geofence on every motion, stale TF, goal heading, mission
pause, relocalize on the wrong map and one speed limit for Nav2."""
import json
import math
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.core import safety  # noqa: E402
from ros2skill.motion import obstacle  # noqa: E402
from ros2skill.nav import bt, mission, speed_limit  # noqa: E402

CIRCLE = {"enabled": True, "geofence": {"enabled": True, "frame_id": "map", "mode": "circle", "on_violation": "reject",
                                        "circle": {"center_x": 0.0, "center_y": 0.0, "radius_m": 1.0}}}
SUMMARY = {"cmd_vel_topic": "/cmd_vel", "tf_frames": {"base_frame": "base_footprint"}}


def twist(vx, wz=0.0):
    return {"linear": {"x": vx, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": wz}}


class TreeFiles(unittest.TestCase):
    def test_name_changes_with_content_and_old_ones_go(self):
        with tempfile.TemporaryDirectory() as d:
            d = pathlib.Path(d)
            first = bt.tree_file(d, "run", "<a/>")
            self.assertEqual(bt.tree_file(d, "run", "<a/>"), first)
            second = bt.tree_file(d, "run", "<b/>")
            self.assertNotEqual(first.name, second.name)
            self.assertEqual([p.name for p in d.iterdir()], [second.name])

    def test_a_longer_stem_is_not_removed(self):
        with tempfile.TemporaryDirectory() as d:
            d = pathlib.Path(d)
            other = bt.tree_file(d, "run_two", "<a/>")
            bt.tree_file(d, "run", "<b/>")
            self.assertTrue(other.exists())

    def test_goals_written_in_a_tree_are_read(self):
        xml = bt.build_tree([("go", 1.5, -2.0, 90.0)])
        self.assertEqual(bt.literal_goals(xml), [(1.5, -2.0)])


class Geofence(unittest.TestCase):
    def test_excess(self):
        gf = CIRCLE["geofence"]
        self.assertEqual(safety.geofence_excess(0.5, 0.0, gf), 0.0)
        self.assertAlmostEqual(safety.geofence_excess(2.0, 0.0, gf), 1.0)
        rect = {"mode": "rectangle", "rectangle": {"x_min": -1, "x_max": 1, "y_min": -1, "y_max": 1}}
        self.assertAlmostEqual(safety.geofence_excess(4.0, 5.0, rect), 5.0)

    def test_goal_outside_is_blocked(self):
        with mock.patch.object(safety, "load_config", return_value=CIRCLE):
            self.assertTrue(safety.geofence_goal_blocker([(0.0, 3.0)])["blocked"])
            self.assertIsNone(safety.geofence_goal_blocker([(0.0, 0.5)]))
            self.assertTrue(safety.geofence_goal_blocker([(0.0, 0.5)], "odom")["blocked"])

    def test_a_velocity_command_is_fenced_without_range_sensors(self):
        with mock.patch.object(safety, "load_config", return_value=CIRCLE):
            cfg = obstacle.resolve(SUMMARY, twist(0.2), "/cmd_vel", disabled=True)
            self.assertTrue(cfg["active"] and cfg["fence_only"])
            self.assertEqual(cfg["move"]["fence"]["base_frame"], "base_footprint")
            self.assertFalse(obstacle.resolve(SUMMARY, twist(0.0, 0.5), "/cmd_vel", disabled=True)["active"])

    def test_no_fence_no_change(self):
        with mock.patch.object(safety, "load_config", return_value={"enabled": True}):
            self.assertFalse(obstacle.resolve(SUMMARY, twist(0.2), "/cmd_vel", disabled=True)["active"])

    def _guard(self, x, yaw_deg, vx):
        half = math.radians(yaw_deg) / 2
        found = mock.Mock()
        found.transform.translation.x, found.transform.translation.y = x, 0.0
        q = found.transform.rotation
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(half), math.cos(half)
        found.header.stamp.sec, found.header.stamp.nanosec = 1, 0
        guard = obstacle.ObstacleGuard.__new__(obstacle.ObstacleGuard)
        guard.tf = mock.Mock(lookup_transform=mock.Mock(return_value=found))
        guard.clock, guard.tripped, guard.stop_event, guard.fence_stamp = (lambda: 0.0), None, None, None
        guard.motion = {"velocity": (vx, 0.0, 0.0),
                        "move": {"fence": {"geofence": CIRCLE["geofence"], "base_frame": "b", "decel": 0.5}}}
        guard._check_fence()
        return guard.tripped

    def test_guard_stops_before_the_fence_and_lets_the_robot_come_back(self):
        self.assertIsNone(self._guard(0.0, 0.0, 0.2))
        self.assertEqual(self._guard(0.98, 0.0, 0.2)["stopped_by"], "geofence")   # would coast past it
        self.assertEqual(self._guard(1.5, 0.0, 0.2)["stopped_by"], "geofence")    # further out
        self.assertIsNone(self._guard(1.5, 180.0, 0.2))                           # back towards it

    def test_outcome_is_a_failure_even_when_driving_until_an_obstacle(self):
        out = obstacle.outcome({"stopped_by": "geofence", "obstacle": {"reason": "r"}}, {"until": True})
        self.assertFalse(out["success"])


class RouteWatch(unittest.TestCase):
    def test_a_route_that_leaves_the_fence_is_noted_and_coming_back_is_not(self):
        from ros2skill.nav import nav2
        at = lambda x: mock.Mock(**{"current_pose.pose.position.x": x, "current_pose.pose.position.y": 0.0})
        with mock.patch.object(safety, "load_config", return_value=CIRCLE):
            watch, breach = nav2._fence_watch("map")
            for x in (2.0, 1.5, 0.5):
                watch(at(x))
            self.assertEqual(breach, [])
            watch(at(1.2))
            self.assertEqual(breach, [(1.2, 0.0)])
            self.assertIsNone(nav2._fence_watch("odom")[0])


class Missions(unittest.TestCase):
    def test_indented_step_output_is_parsed(self):
        result = mission._capture_output(lambda a: print(json.dumps({"success": False, "error": "no"}, indent=2)), None)
        self.assertFalse(mission._is_success(result))

    def test_unreadable_output_is_a_failure(self):
        self.assertFalse(mission._is_success(mission._capture_output(lambda a: print("boom"), None)))

    def test_what_is_left_after_a_pause(self):
        self.assertEqual(mission._remaining({"type": "move_timed", "duration": 5}, 2, None)["duration"], 3)
        self.assertEqual(mission._remaining({"type": "rotate", "degrees": 90}, 1, 30.0)["degrees"], 60.0)
        self.assertEqual(mission._remaining({"type": "go", "x": 1}, 9, None), {"type": "go", "x": 1})
        self.assertAlmostEqual(mission._turned(0.0, -90.0, 270.0), 270.0)

    def test_pause_signal_interrupts_only_a_step(self):
        mission._on_pause(None, None)
        with mock.patch.object(mission, "_in_step", True), self.assertRaises(mission._Paused):
            mission._on_pause(None, None)


class SpeedLimit(unittest.TestCase):
    ORIGINAL = {"max_velocity": [0.4, 0.0, 1.5], "min_velocity": [-0.3, 0.0, -1.5]}

    def test_capped_never_raises_a_value(self):
        self.assertEqual(speed_limit.capped(self.ORIGINAL, 0.1, 2.0),
                         {"max_velocity": [0.1, 0.0, 1.5], "min_velocity": [-0.1, 0.0, -1.5]})

    def test_defaults_do_not_limit_nav2(self):
        self.assertIsNone(speed_limit._limits({"velocity_limits": {"linear_max_norm": 0.5, "angular_max_norm": 1.0}}))
        self.assertEqual(speed_limit._limits({"velocity_limits": {"nav2": True, "linear_max_norm": 0.2,
                                                                  "angular_max_norm": 1.0}}), (0.2, 1.0))


if __name__ == "__main__":
    unittest.main()

"""Where maps are saved, and the goal check across the map and odometry frames."""

import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import test_ros2_cli  # noqa: E402,F401  (installs the ROS stubs)
from ros2skill.nav import nav2  # noqa: E402


class TestMapsDir(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        patch = mock.patch.dict(os.environ, {"ROS2_SKILL_MAPS_DIR": ""})
        patch.start()
        self.addCleanup(patch.stop)

    def test_follows_the_existing_maps_layout_not_the_current_directory(self):
        maps = os.path.join(self.tmp.name, "pkg", "maps")
        os.makedirs(maps)
        summary = {"maps": [{"type": "occupancy", "path": os.path.join(maps, "a", "map.yaml")}]}
        self.assertEqual(nav2.default_maps_dir(summary), (maps, True))
        with mock.patch.object(nav2, "default_maps_dir", return_value=(maps, True)):
            self.assertEqual(nav2._map_stem("kitchen"), os.path.join(maps, "kitchen", "map"))

    def test_a_path_is_kept(self):
        self.assertEqual(nav2._map_stem("/x/y/z.yaml"), "/x/y/z")


class TestGoalFrame(unittest.TestCase):
    def test_odometry_is_turned_into_the_map_frame(self):
        # the odometry frame is turned 90 degrees against the map: 1 m along odom x is 1 m along map y
        start_pose = {"position": {"x": 2.0, "y": 0.0}, "orientation": {"z": 0.7071068, "w": 0.7071068}}
        x, y = nav2._odom_in_goal_frame((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), start_pose)
        self.assertAlmostEqual(x, 2.0, places=3)
        self.assertAlmostEqual(y, 1.0, places=3)


if __name__ == "__main__":
    unittest.main()

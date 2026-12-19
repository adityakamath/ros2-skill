"""Behavior tree steps, map picture and scan-to-map position fitting."""

import math
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import numpy as np  # noqa: E402
import test_ros2_cli  # noqa: E402,F401  (installs the ROS stubs)
from ros2skill.nav import bt, nav2  # noqa: E402

RES, ORIGIN = 0.05, (0.0, 0.0)


def _room():
    """A 6 x 4 m room with one block, so that no two poses look alike; row 0 is y = 0."""
    occupied = np.zeros((80, 120), bool)
    occupied[0, :] = occupied[-1, :] = True
    occupied[:, 0] = occupied[:, -1] = True
    occupied[10:30, 80:95] = True
    return occupied, ~occupied


def _scan(occupied, x, y, yaw):
    """What a LiDAR at the pose would see, in the base frame."""
    points = []
    for deg in range(0, 360, 2):
        a = math.radians(deg)
        for i in range(1, 400):
            r = i * 0.02
            col, row = int((x + r * math.cos(yaw + a)) / RES), int((y + r * math.sin(yaw + a)) / RES)
            if occupied[row, col]:
                points.append((r * math.cos(a), r * math.sin(a)))
                break
    return points


class TestMatchScan(unittest.TestCase):
    def test_finds_the_pose_the_scan_was_taken_from(self):
        occupied, free = _room()
        truth = (1.7, 2.6, math.radians(117))
        best, other = nav2.match_scan(occupied, free, RES, ORIGIN, _scan(occupied, *truth))
        self.assertLess(math.hypot(best[1] - truth[0], best[2] - truth[1]), 0.1)
        self.assertLess(abs(math.degrees(math.remainder(best[3] - truth[2], math.tau))), 3)
        self.assertGreater(best[0] - other[0], 0.05)


class TestMapPicture(unittest.TestCase):
    def test_saved_map_becomes_a_png(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "a.pgm").write_bytes(b"P5\n# c\n4 2\n255\n" + bytes([0, 254, 205, 254] * 2))
            (Path(tmp) / "a.yaml").write_text("image: a.pgm\nresolution: 0.05\norigin: [-1.0, 2.0, 0]\n")
            pixels, resolution, origin = nav2._read_map(str(Path(tmp) / "a.yaml"))
            self.assertEqual((pixels.shape, resolution, origin), ((2, 4), 0.05, (-1.0, 2.0, 0.0)))
            self.assertTrue(nav2._png(pixels).startswith(b"\x89PNG"))


class TestTree(unittest.TestCase):
    PLACES = [{"name": "Home", "x": 1.0, "y": 2.0, "yaw_deg": 90.0}]

    def _build(self, entries, **kwargs):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.xml"
            path.write_text(bt.build_tree(bt.parse_steps(entries, self.PLACES), **kwargs))
            return bt.validate_tree(str(path), generated=True), path.read_text()

    def test_every_step_kind_builds_a_valid_tree(self):
        check, xml = self._build(["home", "go:-1,2", "spin:-90", "backup:0.3", "wait:2", "clear"], keep_going=True)
        self.assertEqual(check["errors"], [])
        self.assertIn("0;map;1.0;2.0;0;0;0;0.707107;0.707107", xml)

    def test_endless_patrol_only_for_a_generated_tree(self):
        check, xml = self._build(["0,0", "1,0"], repeat=-1)
        self.assertTrue(check["valid"])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.xml"
            path.write_text(xml)
            self.assertFalse(bt.validate_tree(str(path))["valid"])

    def test_goal_without_yaw_faces_the_direction_of_travel(self):
        self.assertIn("0;map;1.0;1.0;0;0;0;0.707107;0.707107", self._build(["1,0", "1,1"])[1])

    def test_bad_steps_are_refused(self):
        for bad in ("nowhere", "1,2,3,4", "spin:720", "backup:2", "wait:0", "jump:1", "nan,0"):
            with self.assertRaises(ValueError, msg=bad):
                bt.parse_steps([bad], self.PLACES)

    def test_arrivals_count_rounds_and_missed_goals(self):
        tally = {"reached": 0, "missed": 0, "next": 0}
        feed = nav2._track_arrivals([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], tally)
        for x in (0.0, 0.1, 0.5, 2.0, 0.0):
            feed(mock.Mock(**{"current_pose.pose.position.x": x, "current_pose.pose.position.y": 0.0}))
        self.assertEqual((tally["reached"], tally["missed"], tally["next"]), (3, 1, 4))


if __name__ == "__main__":
    unittest.main()

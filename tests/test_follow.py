#!/usr/bin/env python3
"""``follow``: the detectors find their targets in synthetic frames; the controller blends and smooths its output."""

import sys
import types
import unittest
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

try:
    import cv2
    import numpy as np
    from ros2skill.vision import follow
except ImportError as exc:   # no numpy/opencv/rclpy: nothing to test here
    cv2 = None
    IMPORT_ERROR = exc


def frame():
    return np.full((360, 640, 3), 90, np.uint8)


def ns(**kw):
    base = dict(color=None, hsv=None, shape=None, marker=None, marker_id=None, template=None, detector=None)
    base.update(kw)
    return types.SimpleNamespace(**base)


@unittest.skipIf(cv2 is None, "needs opencv and numpy")
class TestDetectors(unittest.TestCase):
    def test_a_named_colour_is_found_and_other_colours_are_not(self):
        img = frame()
        cv2.rectangle(img, (400, 200), (460, 260), (200, 60, 120), -1)    # BGR purple
        det = follow.build_detector(ns(color="purple")).find(img)
        self.assertAlmostEqual(det.u, 429.5, delta=2)
        self.assertAlmostEqual(det.bottom, 261, delta=2)
        self.assertIsNone(follow.build_detector(ns(color="green")).find(img))

    def test_specks_and_thin_streaks_are_not_a_target(self):
        img = frame()
        cv2.rectangle(img, (100, 100), (106, 106), (200, 60, 120), -1)      # a 6 px speck
        cv2.rectangle(img, (200, 50), (300, 56), (200, 60, 120), -1)        # a thin streak: 100 x 6
        self.assertIsNone(follow.build_detector(ns(color="purple")).find(img))
        cv2.rectangle(img, (400, 200), (460, 250), (200, 60, 120), -1)      # a solid block
        self.assertAlmostEqual(follow.build_detector(ns(color="purple")).find(img).u, 429.5, delta=2)

    def test_a_pale_purple_block_in_dim_light_is_still_found_whole(self):
        img = frame()
        cv2.rectangle(img, (300, 200), (380, 250), (170, 110, 130), -1)     # hue ~ 123, saturation ~ 64
        det = follow.build_detector(ns(color="purple")).find(img)
        self.assertGreaterEqual(det.width, 78)

    def test_red_is_found_across_the_hue_wrap(self):
        img = frame()
        cv2.circle(img, (100, 100), 30, (0, 0, 220), -1)
        self.assertIsNotNone(follow.build_detector(ns(color="red")).find(img))

    def test_shapes_are_told_apart(self):
        img = frame()
        cv2.circle(img, (150, 180), 40, (255, 255, 255), -1)
        cv2.rectangle(img, (400, 120), (520, 160), (255, 255, 255), -1)
        circle = follow.build_detector(ns(shape="circle")).find(img)
        wide = follow.build_detector(ns(shape="rectangle")).find(img)
        self.assertAlmostEqual(circle.u, 150, delta=3)
        self.assertAlmostEqual(wide.u, 460, delta=3)
        self.assertIsNone(follow.build_detector(ns(shape="triangle")).find(img))

    def test_a_marker_is_found_by_family_and_id(self):
        for spec, dictionary in (("aruco:4x4_50", cv2.aruco.DICT_4X4_50), ("apriltag:36h11", cv2.aruco.DICT_APRILTAG_36h11)):
            img = frame()
            d = cv2.aruco.getPredefinedDictionary(dictionary)
            tag = cv2.aruco.generateImageMarker(d, 7, 80) if hasattr(cv2.aruco, "generateImageMarker") else cv2.aruco.drawMarker(d, 7, 80)
            img[:] = 255                                                         # white quiet zone around the marker
            img[100:180, 300:380] = cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR)
            det = follow.build_detector(ns(marker=spec, marker_id=7)).find(img)
            self.assertIsNotNone(det, spec)
            self.assertAlmostEqual(det.u, 340, delta=3)
            self.assertAlmostEqual(det.width, 80, delta=6)
            self.assertIsNone(follow.build_detector(ns(marker=spec, marker_id=3)).find(img))

    def test_a_template_is_found_at_another_scale(self):
        rng = np.random.default_rng(1)
        patch = rng.integers(0, 255, (40, 40), dtype=np.uint8)
        img = frame()
        img[150:230, 200:280] = cv2.cvtColor(cv2.resize(patch, (80, 80), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
        path = str(Path(__file__).with_name("_follow_template.png"))
        cv2.imwrite(path, patch)
        self.addCleanup(lambda: Path(path).unlink(missing_ok=True))
        det = follow.build_detector(ns(template=path)).find(img)
        self.assertIsNotNone(det)
        self.assertAlmostEqual(det.u, 240, delta=6)

    def test_a_plugin_function_is_the_detector(self):
        path = Path(__file__).with_name("_follow_plugin.py")
        path.write_text("def find(bgr):\n    return (10, 20, 30, 40)\n")
        self.addCleanup(lambda: path.unlink(missing_ok=True))
        self.assertEqual(follow.build_detector(ns(detector=f"{path}:find")).find(frame()), follow.Detection(10, 20, 30, 40))

    def test_bad_requests_are_explained(self):
        for kw in ({}, {"color": "mauve"}, {"marker": "qr"}):
            with self.assertRaises(ValueError):
                follow.build_detector(ns(**kw))


@unittest.skipIf(cv2 is None, "needs opencv and numpy")
class TestFollower(unittest.TestCase):
    def follower(self, **kw):
        return follow.Follower(500.0, 500.0, 320.0, 180.0, target_m=0.5, camera_height_m=0.113, **kw)

    def test_a_target_to_the_right_turns_right_and_strafes_right_while_driving_forward(self):
        f, out = self.follower(), None
        for i in range(30):
            out = f.update(follow.Detection(450, 200, 245, 60), i * 0.05)
        vx, vy, wz = out
        self.assertGreater(vx, 0.0)
        self.assertLess(vy, 0.0)                 # ROS: +y is left, so strafing right is negative
        self.assertLess(wz, 0.0)                 # ROS: clockwise (towards the right) is negative

    def test_it_stops_at_the_distance_and_backs_away_when_too_close(self):
        f = self.follower(object_width_m=0.1)
        for i in range(30):
            out = f.update(follow.Detection(320, 200, 300, 100), i * 0.05)   # 500*0.1/100 = 0.5 m
        self.assertAlmostEqual(out[0], 0.0, places=2)
        for i in range(30):
            out = f.update(follow.Detection(320, 200, 300, 400), 2.0 + i * 0.05)   # far too close: 0.125 m
        self.assertLess(out[0], 0.0)

    def test_it_never_reverses_when_backing_away_is_switched_off(self):
        f = self.follower(object_width_m=0.1, allow_reverse=False)
        for i in range(30):
            out = f.update(follow.Detection(320, 200, 300, 400), i * 0.05)
        self.assertEqual(out[0], 0.0)

    def test_an_old_distance_does_not_drive_the_base_forward(self):
        f = follow.Follower(500.0, 500.0, 320.0, 180.0, target_m=0.5)   # no size and no camera height: depth is the only source
        for i in range(30):
            f.update(follow.Detection(320, 200, 300, 60), i * 0.05, depth_m=2.0)   # far: drives forward
        self.assertGreater(f.vx, 0.0)
        for i in range(60):
            out = f.update(follow.Detection(320, 150, 200, 60), 2.0 + i * 0.05, depth_m=None)   # no depth, no way to tell
        self.assertEqual(out[0], 0.0)

    def test_driving_stops_at_once_when_the_target_is_lost(self):
        f = self.follower()
        for i in range(30):
            f.update(follow.Detection(320, 200, 300, 60), i * 0.05, depth_m=2.0)
        before = f.vx
        out = f.lost(1.6)    # the first lost frame
        self.assertLess(out[0], before)

    def test_depth_close_to_the_camera_is_used(self):
        import time
        import numpy as np
        from ros2skill.vision import pursuit
        cam = object.__new__(pursuit.Camera)
        cam._depth_at = time.time()
        det = follow.Detection(320, 200, 300, 100)
        cam._depth_array = lambda: np.full((360, 640), 0.27, np.float32)
        self.assertAlmostEqual(cam.depth_at(det, (360, 640, 3)), 0.27, places=3)     # a block 27 cm away is measured
        cam._depth_array = lambda: np.zeros((360, 640), np.float32)
        self.assertIsNone(cam.depth_at(det, (360, 640, 3)))                           # 0 means no reading

    def test_a_base_that_cannot_strafe_only_turns(self):
        f = self.follower(holonomic=False)
        out = f.update(follow.Detection(500, 200, 300, 60), 0.0)
        self.assertEqual(out[1], 0.0)

    def test_commands_ramp_smoothly_and_ease_to_zero_when_the_target_is_lost(self):
        f = self.follower(search=False)
        first = f.update(follow.Detection(600, 200, 300, 60), 0.0)
        self.assertLessEqual(abs(first[2]), 0.05 + 1e-9)                    # slew limit
        for i in range(20):
            f.update(follow.Detection(600, 200, 300, 60), 0.05 * i)
        for i in range(60):
            out = f.lost(2.0 + i * 0.05)
        self.assertEqual(out, (0.0, 0.0, 0.0))

    def test_the_profile_drive_types_that_can_strafe(self):
        for kind, strafes in (('holonomic_omni', True), ('holonomic_mecanum', True), ('differential', False), ('ackermann', False), (None, False)):
            self.assertEqual(follow.is_holonomic(kind), strafes, kind)

    def lose(self, f, seconds, step=0.05, start=10.0):
        """Feed frames without the target for *seconds*; returns the last command."""
        out, t = (0.0, 0.0, 0.0), start
        while t < start + seconds:
            out, t = f.lost(t), t + step
        return out

    def test_a_target_lost_to_the_right_is_searched_for_clockwise_after_a_pause(self):
        f = self.follower()
        for i in range(20):
            f.update(follow.Detection(560, 200, 245, 60), i * 0.05)   # right of centre
        t0 = 1.0
        self.assertEqual(f.lost(t0)[2] <= 0.0, True)
        early = self.lose(f, 0.8, start=t0)                           # still within the hold: no search yet
        self.assertGreaterEqual(early[2], -0.15)
        late = self.lose(f, 3.0, start=t0 + 0.8)
        self.assertLess(late[2], -0.3)                                # turning clockwise (negative wz), towards where it left
        self.assertEqual((late[0], late[1]), (0.0, 0.0))             # on the spot: never driving blind

    def test_a_target_lost_to_the_left_is_searched_for_counter_clockwise(self):
        f = self.follower()
        for i in range(20):
            f.update(follow.Detection(80, 200, 245, 60), i * 0.05)
        self.assertGreater(self.lose(f, 4.0, start=1.0)[2], 0.3)

    def test_a_target_never_seen_is_searched_for_to_the_left(self):
        self.assertGreater(self.lose(self.follower(), 4.0)[2], 0.3)

    def test_finding_it_again_ends_the_search(self):
        f = self.follower()
        self.lose(f, 3.0)
        self.assertGreater(f.search_turned, 0.0)
        f.update(follow.Detection(320, 200, 245, 60), 20.0)
        self.assertEqual((f.search_turned, f.exhausted), (0.0, False))

    def test_a_search_with_no_limit_keeps_turning_until_the_target_is_found(self):
        f = self.follower(search_turns=None)
        out = self.lose(f, 120.0)                     # many turns
        self.assertFalse(f.exhausted)
        self.assertGreater(abs(out[2]), 0.3)
        self.assertGreater(f.search_turned, 3 * 2 * 3.14159)

    def test_a_distance_from_before_the_search_does_not_blend_into_the_new_one(self):
        f = self.follower()
        for i in range(30):
            f.update(follow.Detection(320, 200, 300, 60), i * 0.05, depth_m=2.0)
        self.lose(f, 10.0, start=5.0)
        f.update(follow.Detection(320, 200, 300, 60), 20.0, depth_m=0.4)
        self.assertAlmostEqual(f.distance, 0.4, places=3)

    def test_one_full_turn_without_the_target_is_the_default_limit_then_it_stops(self):
        f = self.follower()
        out = self.lose(f, 40.0)
        self.assertTrue(f.exhausted)
        self.assertAlmostEqual(out[2], 0.0, places=1)
        self.assertLess(f.search_turned, follow.Follower.SEARCH_TURN_RAD + 0.4)   # about one turn, not more

    def test_search_can_be_switched_off(self):
        f = follow.Follower(500.0, 500.0, 320.0, 180.0, target_m=0.5, camera_height_m=0.113, search=False)
        self.assertEqual(self.lose(f, 5.0), (0.0, 0.0, 0.0))

    def test_a_follower_without_a_distance_only_turns_which_is_what_track_uses(self):
        f = follow.Follower(500.0, 500.0, 320.0, 180.0, target_m=None, holonomic=False)
        for i in range(20):
            vx, vy, wz = f.update(follow.Detection(450, 200, 300, 60), i * 0.05)
        self.assertEqual((vx, vy), (0.0, 0.0))
        self.assertLess(wz, 0.0)                      # turning towards a target on the right

    def test_distance_comes_from_depth_then_size_then_the_floor_line(self):
        f = self.follower(object_width_m=0.1)
        det = follow.Detection(320, 200, 300, 100)
        self.assertEqual(f.estimate_distance(det, 0.8), 0.8)
        self.assertAlmostEqual(f.estimate_distance(det), 0.5)
        floor = self.follower()
        self.assertAlmostEqual(floor.estimate_distance(det), 0.113 * 500 / 120, places=3)


class TestDriveBlocker(unittest.TestCase):
    def test_track_and_follow_are_refused_when_the_twist_switch_ignores_their_input(self):
        from ros2skill.core import preflight
        summary = {"velocity_chain": {"mode_service": "/twist_switch"}, "estop_config": {"service_name": "/emergency_stop"}}
        for states, expected in (({"/twist_switch": True}, "ignored"), ({"/emergency_stop": True}, "emergency stop"), ({"/twist_switch": False}, None)):
            with patch("ros2skill.profile.profile.load_profile_summary", lambda **k: summary), \
                    patch("ros2skill.core.state.read_setbool_states", lambda node, services, timeout, s=states: s):
                out = preflight.input_blocker(None, "teleop")
            self.assertIsNone(out) if expected is None else self.assertIn(expected, out["error"])


class TestTargetLock(unittest.TestCase):
    """A run stays on the object it first saw."""

    class Fake:
        def __init__(self):
            self.frame = []

        def candidates(self, _bgr):
            return self.frame

    def blob(self, u, hue, sat=120.0, area=500):
        from ros2skill.vision.follow import Detection
        return (area, Detection(float(u), 200.0, 220.0, 30.0), (hue, sat))

    def test_needs_three_frames_then_ignores_another_shade_even_when_bigger(self):
        from ros2skill.vision.follow import TargetLock
        fake = self.Fake()
        lock = TargetLock(fake)
        fake.frame = [self.blob(320, 125)]
        self.assertEqual([lock.find(None) is not None for _ in range(3)], [False, False, True])
        fake.frame = [self.blob(100, 145, area=5000)]
        self.assertTrue(all(lock.find(None) is None for _ in range(10)))
        fake.frame = [self.blob(100, 145, area=5000), self.blob(500, 126)]
        self.assertEqual([getattr(lock.find(None), "u", None) for _ in range(3)], [None, None, 500.0])
        self.assertEqual(lock.report()["target_signature"]["hue"], 125)
        self.assertEqual(lock.report()["other_objects_ignored_frames"], 10)

    def test_a_single_glimpse_does_not_count_and_a_short_dropout_keeps_the_lock(self):
        from ros2skill.vision.follow import TargetLock
        fake = self.Fake()
        lock = TargetLock(fake)
        for frame in ([self.blob(320, 125)], []) * 3:
            fake.frame = frame
            self.assertIsNone(lock.find(None))
        fake.frame = [self.blob(320, 125)]
        [lock.find(None) for _ in range(3)]
        fake.frame = []
        lock.find(None)
        fake.frame = [self.blob(330, 125)]
        self.assertIsNotNone(lock.find(None))


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(cv2 is None, "needs opencv and numpy")
class TestFollowRequests(unittest.TestCase):
    def test_two_kinds_of_target_are_refused_but_colour_with_shape_is_one(self):
        with self.assertRaises(ValueError):
            follow.build_detector(ns(color="purple", marker="aruco"))
        with self.assertRaises(ValueError):
            follow.build_detector(ns(template="a.png", detector="x.py:f"))
        self.assertIsNotNone(follow.build_detector(ns(color="red", shape="circle")))


@unittest.skipIf(cv2 is None, "needs opencv and numpy")
class TestPursuitLoop(unittest.TestCase):
    """The loop that both the daemon and the command's own process run, with a fake camera and detector."""

    class Camera:
        def __init__(self, frames, shape=(360, 640, 3)):
            self.frames, self.shape, self.arrived = list(frames), shape, 0

        def next_frame(self, timeout=2.0):
            if not self.frames:
                return None
            import time
            time.sleep(0.02)   # a camera delivers at its own pace; "aligned for half a second" is wall time
            self.arrived += 1
            self.frames.pop(0)
            return np.zeros(self.shape, np.uint8)

        def depth_at(self, det, shape):
            return None

    class Detector:
        def __init__(self, detections):
            self.detections = list(detections)

        def find(self, img):
            return self.detections.pop(0) if self.detections else None

    def go(self, frames, detections, track=True, **extra):
        from ros2skill.vision import pursuit
        params = dict(track=track, duration=30.0, tolerance=3.0, hold=False, max_vel=0.15, max_ang=0.6, distance=0.5,
                      holonomic=True, no_search=True, search_speed=0.4)
        params.update(extra)
        follower = pursuit.build_follower(params, [500.0, 0, 320.0, 0, 500.0, 180.0, 0, 0, 1])
        sent = []
        run = pursuit.pursuit_loop(params, self.Camera(frames), self.Detector(detections), follower,
                                   lambda *c: sent.append(c), lambda: False)
        return run, follower, sent, params

    def test_tracking_ends_once_the_target_has_been_centred_for_half_a_second(self):
        centred = follow.Detection(321, 200, 245, 40)
        run, follower, sent, params = self.go([1] * 40, [centred] * 40)
        self.assertEqual(run["ended_by"], "aligned")
        self.assertEqual(run["target_seen_frames"], run["frames"] - follow.TargetLock.CONFIRM + 1)   # confirmed before it counts
        self.assertTrue(all(vx == 0.0 and vy == 0.0 for vx, vy, _wz in sent))             # track never drives

    def test_hold_keeps_tracking_until_the_camera_ends(self):
        centred = follow.Detection(321, 200, 245, 40)
        run, *_ = self.go([1] * 10, [centred] * 10, hold=True)
        self.assertEqual(run["ended_by"], "camera stopped")

    def test_a_target_never_seen_with_search_off_just_stays_put(self):
        run, follower, sent, _ = self.go([1] * 6, [], no_search=True)
        self.assertEqual(run["target_seen_frames"], 0)
        self.assertTrue(all(c == (0.0, 0.0, 0.0) for c in sent))

    def test_cancel_ends_the_run_at_once(self):
        from ros2skill.vision import pursuit
        params = dict(track=True, duration=30.0, tolerance=3.0, hold=False, max_vel=0.15, max_ang=0.6, distance=0.5,
                      holonomic=False, no_search=True, search_speed=0.4)
        follower = pursuit.build_follower(params, [500.0, 0, 320.0, 0, 500.0, 180.0, 0, 0, 1])
        run = pursuit.pursuit_loop(params, self.Camera([1] * 10), self.Detector([]), follower, lambda *c: None, lambda: True)
        self.assertEqual(run["ended_by"], "interrupted")

    def test_the_final_result_says_where_it_ended(self):
        from ros2skill.vision import pursuit
        centred = follow.Detection(321, 200, 245, 40)
        run, follower, _sent, params = self.go([1] * 40, [centred] * 40)
        result = pursuit.final_result(params, run, follower, {"published_count": 3}, {"source": "test"})
        self.assertTrue(result["success"] and result["aligned"] and result["mode"] == "track")
        self.assertLess(abs(result["final_bearing_deg"]), 3.0)
        self.assertEqual(result["source"], "test")

    def test_an_interrupted_run_is_a_cancellation_not_a_success(self):
        from ros2skill.vision import pursuit
        centred = follow.Detection(321, 200, 245, 40)
        run, follower, _sent, params = self.go([1] * 40, [centred] * 40)
        result = pursuit.final_result(params, dict(run, ended_by="interrupted"), follower, {})
        self.assertFalse(result["success"])
        self.assertTrue(result["cancelled"])

    def test_camera_topics_come_from_the_profile_without_looking_at_the_graph(self):
        depth = {"type": "depth", "topic": "/gemini2/depth/image_raw"}
        self.assertEqual(follow.camera_topics({}, depth),
                         {"image_topic": "/gemini2/color/image_raw", "info_topic": "/gemini2/color/camera_info"})
        self.assertEqual(follow.camera_topics({"hardware_fitted": {"gemini2": True}}, None)["image_topic"], "/gemini2/color/image_raw")
        self.assertIsNone(follow.camera_topics({}, None))


@unittest.skipIf(cv2 is None, "needs opencv and numpy")
class TestApproachEnds(TestPursuitLoop):
    def test_an_approach_ends_when_it_is_at_the_distance_and_centred_for_a_second(self):
        # distance from the apparent width: 500 * 0.1 m / 100 px = 0.5 m, dead centre
        there = follow.Detection(320, 200, 245, 100)
        run, follower, _sent, params = self.go([1] * 80, [there] * 80, track=False, until_reached=True, distance=0.5,
                                               object_width_m=None, size=0.1, holonomic=False)
        self.assertEqual(run["ended_by"], "reached")
        from ros2skill.vision import pursuit
        result = pursuit.final_result(params, run, follower, {})
        self.assertTrue(result["success"])

    def test_a_follow_without_until_reached_keeps_going(self):
        there = follow.Detection(320, 200, 245, 100)
        run, *_ = self.go([1] * 60, [there] * 60, track=False, until_reached=False, distance=0.5, size=0.1, holonomic=False)
        self.assertEqual(run["ended_by"], "camera stopped")

#!/usr/bin/env python3
"""SetBool state extraction from replayed service-introspection events."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.core.state import last_setbool_state  # pure function: no ROS needed


def ev(etype, seq, request=None, response=None, gid=(1, 2)):
    return {"info": {"event_type": etype, "client_gid": list(gid), "sequence_number": seq},
            "request": [{"data": request}] if request is not None else [],
            "response": [{"success": response}] if response is not None else []}


class TestLastSetBoolState(unittest.TestCase):
    def test_successful_call_sets_state(self):
        self.assertTrue(last_setbool_state([ev(1, 7, request=True), ev(2, 7, response=True)]))
        self.assertFalse(last_setbool_state([ev(1, 7, request=False), ev(2, 7, response=True)]))

    def test_failed_response_is_ignored(self):
        self.assertIsNone(last_setbool_state([ev(1, 7, request=True), ev(2, 7, response=False)]))

    def test_last_successful_call_wins(self):
        events = [ev(1, 1, request=True), ev(2, 1, response=True), ev(1, 2, request=False), ev(2, 2, response=True)]
        self.assertFalse(last_setbool_state(events))

    def test_unmatched_response_and_no_events_are_unknown(self):
        self.assertIsNone(last_setbool_state([ev(2, 9, response=True)]))
        self.assertIsNone(last_setbool_state([]))

    def test_requests_from_different_clients_do_not_mix(self):
        events = [ev(1, 1, request=True, gid=(1,)), ev(1, 1, request=False, gid=(2,)), ev(2, 1, response=True, gid=(1,))]
        self.assertTrue(last_setbool_state(events))


if __name__ == "__main__":
    unittest.main()


try:
    from ros2skill.core.preflight import _drop_keys, robot_state_blockers
    _PREFLIGHT_ERR = None
except Exception as exc:  # no ROS 2 environment
    _PREFLIGHT_ERR = exc


@unittest.skipIf(_PREFLIGHT_ERR, f"ros2_preflight not importable: {_PREFLIGHT_ERR}")
class TestRobotStateBlockers(unittest.TestCase):
    def test_estop_engaged_blocks(self):
        self.assertIn("emergency stop", robot_state_blockers(True, False, "teleop", "/twist_switch")[0])

    def test_mode_mismatch_blocks_with_fix_command(self):
        msg = robot_state_blockers(False, False, "nav2", "/twist_switch")[0]   # switch is teleop, command uses nav2
        self.assertIn("teleop mode", msg)
        self.assertIn('services call /twist_switch \'{"data": true}\'', msg)
        self.assertEqual(len(robot_state_blockers(False, True, "teleop", "/twist_switch")), 1)

    def test_matching_or_unknown_state_does_not_block(self):
        self.assertEqual(robot_state_blockers(False, False, "teleop", "/twist_switch"), [])
        self.assertEqual(robot_state_blockers(False, True, "nav2", "/twist_switch"), [])
        self.assertEqual(robot_state_blockers(None, None, "nav2", "/twist_switch"), [])
        self.assertEqual(robot_state_blockers(None, True, "nav2", None), [])

    def test_drop_keys_is_recursive(self):
        self.assertEqual(_drop_keys({"a": {"covariance": [0] * 36, "x": 1}, "b": [{"covariance": 1, "y": 2}]}, {"covariance"}),
                         {"a": {"x": 1}, "b": [{"y": 2}]})


@unittest.skipIf(_PREFLIGHT_ERR, f"ros2_preflight not importable: {_PREFLIGHT_ERR}")
class TestBattery(unittest.TestCase):
    def test_percent_accepts_fraction_or_percent_scales(self):
        from ros2skill.core.preflight import battery_percent
        self.assertEqual(battery_percent(0.5), 50.0)
        self.assertEqual(battery_percent(62.8), 62.8)
        self.assertIsNone(battery_percent(None))

    def test_blockers_and_warnings_use_system_battery_thresholds(self):
        from ros2skill.core.preflight import battery_blockers
        self.assertIn("critical", battery_blockers(14)[0][0])
        self.assertEqual(battery_blockers(15)[0], [])         # the built-in gate is below 15%
        self.assertEqual(battery_blockers(25)[0], [])
        self.assertIn("low", battery_blockers(25)[1][0])
        self.assertEqual(battery_blockers(80), ([], []))
        self.assertEqual(battery_blockers(None), ([], []))
        self.assertIn("voltage", battery_blockers(33, 10.4, -1.7, 10.8)[0][0])   # the percentage is fine, the pack is not
        self.assertEqual(battery_blockers(33, 10.8, -1.7, 10.8)[0], [])           # the floor is the profile's value
        self.assertEqual(battery_blockers(33, 10.4, 1.3, 10.8)[0], [])            # charging: not held to the floor
        self.assertIn("voltage", battery_blockers(None, 10.4, None, 10.8)[0][0])  # unknown percentage, low voltage
        self.assertEqual(battery_blockers(33, 6.0, -1.7)[0], [])                  # no floor in the profile: percentage only


class TestBatteryFloorFromProfile(unittest.TestCase):

    def test_the_floor_comes_from_the_profile_summary_only(self):
        from ros2skill.core.preflight import battery_min_volts
        self.assertEqual(battery_min_volts({"battery_config": {"min_operating_voltage_v": 10.8}}), 10.8)
        self.assertIsNone(battery_min_volts({}))
        self.assertIsNone(battery_min_volts({"battery_config": {"min_operating_voltage_v": 0}}))
        self.assertIsNone(battery_min_volts(None))

    def test_the_scan_reads_it_from_a_battery_params_file(self):
        from ros2skill.core.config import extract_robot_config
        doc = {"/**/battery_service": {"ros__parameters": {"cell_count": 3, "min_operating_voltage_v": 10.8}}}
        out = extract_robot_config(["/x/battery.yaml"], lambda path: doc)
        self.assertEqual(out["battery_config"], {"min_operating_voltage_v": 10.8, "source": "battery.yaml"})
        self.assertNotIn("battery_config", extract_robot_config(["/x/other.yaml"], lambda path: {"a": {"ros__parameters": {"x": 1}}}))

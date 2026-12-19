"""Regressions: daemon node spinning, byte levels, undeclared parameters, odometry source order."""
import sys
from unittest import mock

import pytest

pytest.importorskip("rclpy")
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.core import doctor, stack, utils  # noqa: E402
from ros2skill.motion import core, plan, record, stop_check  # noqa: E402
from ros2skill.nav import explore  # noqa: E402
from ros2skill.process import launch, launch_test  # noqa: E402
from ros2skill.profile import profile  # noqa: E402
from ros2skill.ros import param  # noqa: E402

EKF = {"localization_config": {"frequency_hz": 30.0, "fused_sources": {"odom0": "/wheel/odom"}}}


def test_background_spun_node_is_never_handed_to_another_executor():
    node = mock.Mock(_spun_in_background=True)
    with mock.patch.object(utils, "rclpy", create=True) as rclpy:
        utils.spin_node(node, 0.01)
    rclpy.spin_once.assert_not_called()


def test_diagnostic_level_is_a_byte():
    assert doctor._level(b"\x02") == 2 and doctor._level(1) == 1


def test_undeclared_parameter_does_not_hide_the_others():
    def call(node, srv, name, request, *a):
        values = [] if "nope" in request.names else [param._infer_param_value(1.5) for _ in request.names]
        return mock.Mock(values=values), None

    with mock.patch.object(param, "_call_service", call):
        values, err = param._get_values(None, "/n", ["a", "nope"], 1.0)
    assert err is None and [v.type for v in values] == [3, 0]


def test_filtered_odometry_first_then_the_raw_topic():
    assert core.filtered_odom_of(EKF) == "/odometry/filtered"
    assert core.filtered_odom_of({}) is None
    with mock.patch.object(core, "_publishes", return_value=True):
        assert core.live_odom_topic(EKF) == "/odometry/filtered"
    with mock.patch.object(core, "_publishes", return_value=False):
        assert core.live_odom_topic(EKF) == "/wheel/odom"


def test_stack_report_finds_split_tf_double_parents_and_duplicate_nodes():
    tf = stack.tf_report({"base": {"odom", "map"}, "lens": {"camera"}})
    report = {"lifecycle": {"/a": "inactive"}, "rates_hz": {"/scan": None}, "tf": tf,
              "duplicate_nodes": stack.duplicate_names([("n", "/"), ("n", "/"), ("m", "/")])}
    assert tf["roots"] == ["camera", "map", "odom"] and tf["multiple_parents"] == {"base": ["map", "odom"]}
    assert report["duplicate_nodes"] == ["/n"] and len(stack.problems_of(report)) == 5


def test_controllers_spawned_only_inside_an_if_are_conditional(tmp_path):
    launch = tmp_path / "x.launch.py"
    launch.write_text("a = Node(executable='spawner', arguments=['base'])\n"
                      "if sim:\n    b = Node(executable='spawner', arguments=['imu', '-c', 'cm'])\n")
    assert profile._extract_conditional_controllers([launch]) == {"imu": "sim"}


def test_show_arguments_names_are_read_from_indented_lines():
    text = "Arguments (pass arguments as '<name>:=<value>'):\n\n    'mission':\n        Text.\n        (default: '')\n\n    'map_name':\n        Text."
    assert launch._parse_show_arguments(text) == ["mission", "map_name"]


def test_launch_log_reports_started_died_and_errors_once():
    log = ("[INFO] [a-1]: process started with pid [10]\n[ERROR] [a-1]: process has died [pid 10, exit code -11, cmd 'a'].\n"
           "[x-2] [ERROR] [1.5] [x]: boom\n[x-2] [ERROR] [2.5] [x]: boom\n")
    got = launch_test.parse_log(log)
    assert got["started"] == {10: "a-1"} and got["died"][0]["exit_code"] == -11
    assert got["error_count"] == 2 and got["errors"][0].endswith("(x2)")


def test_on_stand_uses_raw_odometry_and_no_nav2_spin():
    summary = {"cmd_vel_topic": "/cmd_vel", "capabilities": {"rotate_to_heading": {}, "navigate_to_pose": {}}, **EKF}
    commands = lambda **kw: plan.compile_plan("turn left 90", summary, odom_topic="/odometry/filtered", **kw)["steps"][-1]["commands"]
    assert commands()[0].startswith("nav2 rotate")
    assert "--monitor /wheel/odom" in commands(on_stand=True)[0]


def test_stop_time_is_when_the_speed_stays_down():
    samples = [(0.0, 0.1), (0.1, 0.1), (0.2, 0.0), (0.3, 0.05), (0.4, 0.0), (0.5, 0.0)]
    assert stop_check.stop_time(samples, 0.1) == 0.3
    assert stop_check.stop_time([(0.0, 0.1), (0.1, 0.1)], 0.0) is None


def test_record_unwraps_yaw_and_times_the_stop_from_the_last_command():
    assert record.summarise({"yaw_deg": [(0, 170.0), (1, -170.0)]})["yaw_deg"]["change"] == 20.0
    command = {"vx": [(0.0, 0.1), (1.0, 0.1), (1.1, 0.0)]}
    odom = {k: [(0.0, 0.0), (1.0, 0.0), (1.3, 0.0)] for k in ("vy", "wz")}
    odom["vx"] = [(0.0, 0.1), (1.0, 0.1), (1.3, 0.0)]
    assert record.stop_seconds(command, odom) == 0.3


def test_explore_goal_is_on_the_edge_of_unknown_space_and_clear_of_walls():
    np = pytest.importorskip("numpy")
    grid = np.full((40, 40), -1)
    grid[5:35, 5:25] = 0
    grid[5:35, 5] = 100
    goal = explore.pick_goals(grid, 0.05, (0.0, 0.0), (0.4, 1.0), [], 0.15)[0]
    assert goal["x"] > 0.4 and explore.pick_goals(grid, 0.05, (0.0, 0.0), (0.4, 1.0), [(goal["x"], goal["y"])], 0.15) != [goal]


def test_explore_drops_unreachable_goals_and_takes_the_nearest_of_equals():
    goals = [{"x": x, "y": 0.0, "cells": 100} for x in (1.0, 2.0, 3.0)]
    ranked, unreachable = explore.rank_by_path(goals, lambda x, y: {1.0: 9.0, 2.0: 2.0, 3.0: None}[x])
    assert [g["x"] for g in ranked] == [2.0, 1.0] and unreachable == 1


def test_explore_sends_the_next_goal_before_arriving(monkeypatch):
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    sent, position, running = [], [0.0], SimpleNamespace(done=lambda: position[0] > 2.0, result=lambda: SimpleNamespace(status=4))
    goals = [{"x": 1.0, "y": 0.0, "cells": 9, "path_m": 1.0}, {"x": 2.0, "y": 0.0, "cells": 9, "path_m": 1.0}]
    live = SimpleNamespace(frames=("map", "odom", "base"), node=None, path_length=None,
                           refresh=lambda s: position.__setitem__(0, position[0] + 0.25), pose=lambda f: (position[0], 0.0),
                           grid=lambda: (None, 0.05, (0, 0)),
                           starts={}, heading=lambda: (position[0], 0.0, 0.0),
                           trail=[], routes={}, vias={}, send=lambda x, y: sent.append((x, position[0])) or SimpleNamespace(get_result_async=lambda: running))
    monkeypatch.setattr(explore, "pick_goals", lambda *a: [g for g in goals if (g["x"], g["y"]) not in a[4]])
    monkeypatch.setattr(explore, "rank_by_path", lambda found, f, **k: (found, 0))
    monkeypatch.setattr(explore, "still_frontier", lambda *a: True)
    monkeypatch.setattr(explore, "free_area", lambda *a: 1.0)
    monkeypatch.setattr(explore, "_cancel_goal_and_halt", lambda *a: None)
    monkeypatch.setattr("ros2skill.core.preflight.motion_battery_blocker", lambda node: None)
    report = {"goals": []}
    explore.drive(live, SimpleNamespace(duration=60, goal_timeout=60, switch_at=0.6, max_goals=2), 0.2, report)
    assert sent[1][1] < 1.0 and report["goals"][0]["outcome"] == "switched"


def test_explore_teleop_steering_turns_before_driving():
    assert explore.steer((0.0, 0.0, 0.0), [(0.0, 0.0), (1.0, 0.0)], 0.2, 0.8) == (0.2, 0.0, 0.0)
    vx, vy, wz = explore.steer((0.0, 0.0, 0.0), [(0.0, 0.0), (-1.0, 0.0)], 0.2, 0.8)
    assert vx == 0.0 and abs(wz) == 0.8


def test_explore_own_planner_goes_around_a_wall():
    np = pytest.importorskip("numpy")
    grid = np.zeros((40, 40))
    grid[:30, 20] = 100
    path = explore.grid_path(grid, 0.05, (0.0, 0.0), (0.5, 0.5), (1.5, 0.5), 0.1)
    assert path and max(y for _x, y in path) > 1.55
    grid[:, 20] = 100
    assert explore.grid_path(grid, 0.05, (0.0, 0.0), (0.5, 0.5), (1.5, 0.5), 0.1) is None


def test_explore_never_swaps_to_a_goal_behind_while_moving():
    goals = [{"x": -1.0, "y": 0.0, "cells": 200}, {"x": 1.0, "y": 0.0, "cells": 120}]
    turn = lambda g: 0.0 if g["x"] > 0 else 3.14  # noqa: E731
    assert explore.rank_by_path(goals, lambda x, y: 1.0, turn_to=turn)[0][0]["x"] == 1.0
    assert [g["x"] for g in explore.rank_by_path(goals, lambda x, y: 1.0, turn_to=turn, ahead_only=True)[0]] == [1.0]


def test_explore_leaves_a_gap_the_way_it_came_in():
    trail = [(x / 10, 0.0) for x in range(11)]
    points = explore.way_out(trail, (1.0, 0.0))
    assert points[0] == (0.9, 0.0) and points[-1] == (0.4, 0.0)


def test_explore_refuses_a_narrow_gap_but_not_a_single_wall():
    np = pytest.importorskip("numpy")
    route = [(x / 20, 1.0) for x in range(41)]
    grid = np.zeros((40, 40))
    grid[16, :] = 100                       # one wall 0.18 m beside the route
    assert not explore.squeezes(grid, 0.05, (0.0, 0.0), route, 0.5)
    grid[23, 18:22] = 100                   # something on the other side too: a 0.35 m gap
    assert explore.squeezes(grid, 0.05, (0.0, 0.0), route, 0.5)


def test_explore_goes_back_over_driven_ground_only_as_a_last_resort():
    trail = [(x / 10, 0.0) for x in range(31)]                       # drove 3 m along +x
    back, new = [(3.0 - x / 10, 0.0) for x in range(21)], [(3.0, x / 10) for x in range(11)]
    assert explore.retraces(back, trail) and not explore.retraces(new, trail)
    goals = [{"x": 1.0, "y": 0.0, "cells": 500}, {"x": 3.0, "y": 1.0, "cells": 30}]
    length = lambda x, y: 0.5 if x == 1.0 else 4.0  # noqa: E731
    ranked, _ = explore.rank_by_path(goals, length, turn_to=lambda g: 0.0, back=lambda g: g["x"] == 1.0)
    assert [g["x"] for g in ranked] == [3.0, 1.0]


def test_explore_finds_goals_on_a_ring_of_unknown_around_the_robot():
    np = pytest.importorskip("numpy")
    rows, cols = np.mgrid[0:100, 0:100]
    grid = np.where(np.hypot(rows - 50, cols - 50) < 30, 0, -1)
    goals = explore.pick_goals(grid, 0.05, (0.0, 0.0), (2.5, 2.5), [], 0.2)
    assert len(goals) >= 3 and all(g["distance_m"] > 0.8 for g in goals)


def test_explore_does_not_chase_pinholes_in_the_map():
    np = pytest.importorskip("numpy")
    grid = np.zeros((40, 40), int)
    grid[5:35:3, 5:35:3] = -1                   # lone unknown cells
    assert not explore.frontiers(grid, 5)
    grid[:, 30:] = -1                           # real unknown space
    assert explore.frontiers(grid, 5)


def test_explore_looks_past_the_first_batch_before_turning_back():
    goals = [{"x": float(i), "y": 0.0, "cells": 30, "distance_m": float(i)} for i in range(1, 9)]
    turn = lambda g: 0.0 if g["x"] == 8.0 else 3.14  # noqa: E731
    ranked, _ = explore.rank_by_path(goals, lambda x, y: x, turn_to=turn)
    assert ranked[0]["x"] == 8.0

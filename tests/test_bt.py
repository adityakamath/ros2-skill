"""Static validation of behavior trees for ``nav2 go --bt``."""
import glob
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from ros2skill.nav.bt import validate_tree  # noqa: E402

HERE = os.path.dirname(__file__)


def _write(tmp_path, body, fmt='BTCPP_format="4"'):
    f = tmp_path / "t.xml"
    f.write_text(f'<root {fmt} main_tree_to_execute="M"><BehaviorTree ID="M">{body}</BehaviorTree></root>')
    return str(f)


def test_shipped_example_is_valid():
    assert validate_tree(os.path.join(HERE, "..", "references", "bt", "retry_go.xml"))["valid"]


def test_missing_file_and_bad_xml(tmp_path):
    assert not validate_tree(str(tmp_path / "none.xml"))["valid"]
    f = tmp_path / "x.xml"
    f.write_text("<root>")
    assert not validate_tree(str(f))["valid"]


def test_requires_format_4(tmp_path):
    assert not validate_tree(_write(tmp_path, "<FollowPath/>", fmt=""))["valid"]


def test_unknown_node_refused(tmp_path):
    r = validate_tree(_write(tmp_path, "<Sequence><LaunchMissiles/><FollowPath/></Sequence>"))
    assert not r["valid"] and "LaunchMissiles" in r["errors"][0]


def test_unbounded_loops_refused(tmp_path):
    assert not validate_tree(_write(tmp_path, "<KeepRunningUntilFailure><FollowPath/></KeepRunningUntilFailure>"))["valid"]
    assert not validate_tree(_write(tmp_path, "<RetryUntilSuccessful><FollowPath/></RetryUntilSuccessful>"))["valid"]
    assert not validate_tree(_write(tmp_path, '<RetryUntilSuccessful num_attempts="-1"><FollowPath/></RetryUntilSuccessful>'))["valid"]
    assert not validate_tree(_write(tmp_path, '<RecoveryNode number_of_retries="99"><FollowPath/><Wait/></RecoveryNode>'))["valid"]


def test_motion_limits(tmp_path):
    assert not validate_tree(_write(tmp_path, '<Sequence><FollowPath/><BackUp backup_dist="2.0" backup_speed="0.1"/></Sequence>'))["valid"]
    assert not validate_tree(_write(tmp_path, '<Sequence><FollowPath/><BackUp backup_dist="0.2" backup_speed="0.5"/></Sequence>'))["valid"]
    assert not validate_tree(_write(tmp_path, '<Sequence><FollowPath/><Wait wait_duration="600"/></Sequence>'))["valid"]
    assert validate_tree(_write(tmp_path, '<Sequence><FollowPath/><BackUp backup_dist="{d}" backup_speed="0.1"/></Sequence>'))["valid"]


def test_no_motion_node_warns(tmp_path):
    r = validate_tree(_write(tmp_path, "<AlwaysSuccess/>"))
    assert r["valid"] and r["warnings"]


def test_stock_nav2_trees_that_are_bounded_pass():
    for f in glob.glob("/opt/ros/*/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"):
        assert validate_tree(f)["valid"]


def test_go_params_make_the_tree_path_absolute():
    import argparse
    from ros2skill.nav.nav2 import go_params
    a = argparse.Namespace(x=0.0, y=0.0, yaw=None, frame="map", timeout=5.0, bt="references/bt/retry_go.xml")
    assert os.path.isabs(go_params(a)["bt"])

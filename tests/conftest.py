"""Shared pytest config: `--sim` enables the smoke tests against a running graph."""

import os
import tempfile

os.environ.setdefault("ROS2_SKILL_NO_AUTOSTART", "1")  # unit tests must not spawn a background daemon
os.environ.setdefault("ROS2_SKILL_NO_AUTOPROFILE", "1")  # nor scan a workspace to build a profile
os.environ.setdefault("ROS2_SKILL_NO_AUTONOTES", "1")  # nor write into the real notes
os.environ.setdefault("ROS2_SKILL_MAPS_DIR", tempfile.mkdtemp(prefix="skill_maps_"))  # nor into the robot's maps


def pytest_addoption(parser):
    parser.addoption("--sim", action="store_true", default=False,
                     help="run smoke tests against an already-running graph (sim:=true or the robot; sets ROS2_SIM_TESTS=1)")


def pytest_configure(config):
    if config.getoption("--sim"):
        os.environ["ROS2_SIM_TESTS"] = "1"

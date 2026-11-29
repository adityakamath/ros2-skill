"""`nodes kill` must only ever signal the process of the exact node asked for. No ROS needed."""

import argparse
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
from ros2skill.ros import node as node_cmds  # noqa: E402

PREFIXES = ["/opt/ros/jazzy"]


def remap(*rules):
    argv = ["/ws/lib/pkg/driver", "--ros-args"]
    for rule in rules:
        argv += ["-r", rule]
    return argv


def matches(argv, name="camera", namespace="/"):
    return node_cmds._is_node_process(argv, name, namespace, PREFIXES)


class TestIsNodeProcess(unittest.TestCase):
    def test_exact_node_remap(self):
        self.assertTrue(matches(remap("__node:=camera")))
        self.assertTrue(matches(remap("__name:=camera")))

    def test_substrings_do_not_match(self):
        for other in ("camera_info", "front_camera", "cam"):
            self.assertFalse(matches(remap("__node:=" + other)), other)
        self.assertFalse(matches(["vim", "/home/u/camera.py"]))
        self.assertFalse(matches(["bash", "-c", "ros2 run p e --ros-args -r __node:=camera"]))

    def test_parameter_is_not_a_remap(self):
        self.assertFalse(matches(["/ws/lib/pkg/driver", "--ros-args", "-p", "__node:=camera"]))

    def test_name_remap_targeted_at_another_node_does_not_match(self):
        self.assertFalse(matches(remap("other_node:__name:=camera")))

    def test_namespace_must_match(self):
        argv = remap("__node:=camera", "__ns:=/front")
        self.assertTrue(matches(argv, namespace="/front"))
        self.assertFalse(matches(argv))
        self.assertFalse(matches(argv, namespace="/rear"))
        self.assertFalse(matches(remap("__node:=camera"), namespace="/front"))

    def test_executable_name_without_remap(self):
        self.assertTrue(matches(["/opt/ros/jazzy/lib/pkg/camera"]))
        self.assertTrue(matches(["/usr/bin/python3", "-u", "/opt/ros/jazzy/lib/pkg/camera"]))
        self.assertTrue(matches(["/ws/install/pkg/lib/pkg/camera", "--ros-args"]))
        self.assertFalse(matches(["/usr/local/bin/camera"]))

    def test_renamed_executable_does_not_match(self):
        self.assertFalse(matches(["/opt/ros/jazzy/lib/pkg/camera", "--ros-args", "-r", "__node:=rear"]))


class TestFindNodePids(unittest.TestCase):
    def test_scans_proc(self):
        with tempfile.TemporaryDirectory() as root:
            for pid, name in (("101", "camera"), ("102", "camera_info")):
                os.mkdir(os.path.join(root, pid))
                Path(root, pid, "cmdline").write_bytes(("\0".join(remap("__node:=" + name)) + "\0").encode())
            self.assertEqual(node_cmds._find_node_pids("camera", "/", proc_root=root), [101])


class TestCmdNodesKill(unittest.TestCase):
    def test_no_match_reports_not_killed_and_signals_nothing(self):
        args = argparse.Namespace(node="/camera", confirm=True, timeout=1.0)
        out = io.StringIO()
        with mock.patch.object(node_cmds.subprocess, "run", side_effect=FileNotFoundError), \
                mock.patch.object(node_cmds, "_find_node_pids", return_value=[]), \
                mock.patch.object(node_cmds, "_node_in_graph", return_value=True), \
                mock.patch.object(node_cmds.os, "kill") as kill, \
                contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            node_cmds.cmd_nodes_kill(args)
        self.assertFalse(json.loads(out.getvalue())["killed"])
        kill.assert_not_called()


if __name__ == "__main__":
    unittest.main()


class TestRemapSemantics(unittest.TestCase):
    """Behaviour verified against rcl itself (rclpy Node with the same -r rules): the first applicable rule wins,
    a name rule's target is the name the node was created with, a namespace rule's target is its final name."""

    def test_first_name_rule_wins(self):
        argv = remap("__node:=front", "__node:=camera")
        self.assertTrue(matches(argv, name="front"))
        self.assertFalse(matches(argv, name="camera"))

    def test_first_namespace_rule_wins_even_if_a_targeted_one_follows(self):
        argv = remap("__node:=camera", "__ns:=/global", "camera:__ns:=/private")
        self.assertTrue(matches(argv, namespace="/global"))
        self.assertFalse(matches(argv, namespace="/private"))
        argv = remap("__node:=camera", "camera:__ns:=/private", "__ns:=/global")
        self.assertTrue(matches(argv, namespace="/private"))

    def test_name_rule_targets_the_original_name_and_namespace_rule_the_final_one(self):
        # the process's executable is "driver"; rcl renames driver -> camera, then moves camera into /r1
        argv = remap("driver:__node:=camera", "camera:__ns:=/r1")
        self.assertTrue(matches(argv, name="camera", namespace="/r1"))
        self.assertFalse(matches(argv, name="driver", namespace="/r1"))
        # a name rule aimed at the final name does not apply
        self.assertFalse(matches(remap("camera:__node:=other", "__node:=camera"), name="other"))

    def test_name_rule_aimed_at_an_unknown_original_name_never_matches(self):
        # real node: minimal_publisher -> front -> /r1/front. The executable (publisher_member_function) does not
        # reveal the original name, so neither /r1/camera nor /r1/front may be picked.
        argv = ["/ws/lib/pkg/publisher_member_function", "--ros-args", "-r", "minimal_publisher:__node:=front",
                "-r", "__node:=camera", "-r", "__ns:=/r1"]
        self.assertFalse(matches(argv, name="camera", namespace="/r1"))
        self.assertFalse(matches(argv, name="front", namespace="/r1"))
        self.assertFalse(matches(remap("other:__node:=z"), name="driver"))

    def test_remaps_outside_ros_args_are_not_remaps(self):
        self.assertFalse(matches(["grep", "-r", "__node:=camera", "."]))
        self.assertFalse(matches(["/ws/lib/pkg/driver", "--ros-args", "-p", "x:=1", "--", "-r", "__node:=camera"]))

    def test_python_launcher_vs_executables_that_start_with_python(self):
        self.assertTrue(matches(["python3", "/ws/lib/pkg/camera", "--ros-args"]))
        self.assertTrue(matches(["/usr/bin/python3.12", "-u", "/ws/lib/pkg/camera", "--ros-args"]))
        self.assertTrue(matches(["/ws/lib/pkg/python_bridge", "--ros-args"], name="python_bridge"))
        self.assertTrue(node_cmds._is_node_process(["/ws/install/pkg/lib/pkg/pythonic_driver"], "pythonic_driver", "/",
                                                   ["/ws/install/pkg"]))


class TestProcessEnvironment(unittest.TestCase):
    def test_install_prefix_comes_from_the_process_not_the_cli(self):
        with tempfile.TemporaryDirectory() as root:
            os.mkdir(os.path.join(root, "201"))
            Path(root, "201", "cmdline").write_bytes(b"/other/ws/lib/pkg/camera\0")
            Path(root, "201", "environ").write_bytes(b"HOME=/x\0AMENT_PREFIX_PATH=/other/ws:/opt/ros/jazzy\0")
            with mock.patch.dict(os.environ, {"AMENT_PREFIX_PATH": "/somewhere/else"}):
                self.assertEqual(node_cmds._find_node_pids("camera", "/", proc_root=root), [201])
            Path(root, "201", "environ").write_bytes(b"HOME=/x\0")           # no prefix known: not provably ROS
            with mock.patch.dict(os.environ, {"AMENT_PREFIX_PATH": "/somewhere/else"}):
                self.assertEqual(node_cmds._find_node_pids("camera", "/", proc_root=root), [])

    def test_unreadable_environ_falls_back_to_the_cli_prefixes(self):
        with tempfile.TemporaryDirectory() as root:
            os.mkdir(os.path.join(root, "202"))
            Path(root, "202", "cmdline").write_bytes(b"/opt/ros/jazzy/lib/pkg/camera\0")
            with mock.patch.dict(os.environ, {"AMENT_PREFIX_PATH": "/opt/ros/jazzy"}):
                self.assertEqual(node_cmds._find_node_pids("camera", "/", proc_root=root), [202])


def run_kill(node, found=(), signalled=None, in_graph=False, lifecycle_ok=False):
    args = argparse.Namespace(node=node, confirm=True, timeout=1.0)
    out = io.StringIO()
    run = mock.Mock(returncode=0 if lifecycle_ok else 1)
    with mock.patch.object(node_cmds.subprocess, "run", return_value=run), \
            mock.patch.object(node_cmds, "_find_node_pids", return_value=list(found)) as find, \
            mock.patch.object(node_cmds, "_signal_pids", side_effect=signalled or (lambda pids, sig: list(pids))), \
            mock.patch.object(node_cmds, "_node_in_graph", return_value=in_graph), \
            mock.patch.object(node_cmds.time, "sleep"), \
            contextlib.redirect_stdout(out):
        try:
            node_cmds.cmd_nodes_kill(args)
        except SystemExit:  # output() exits after printing
            pass
    return json.loads(out.getvalue()), find


class TestKillOutcomes(unittest.TestCase):
    def test_trailing_slash_is_ignored(self):
        _out, find = run_kill("/ns/camera/", found=[])
        find.assert_called_once_with("camera", "/ns")

    def test_empty_name_is_rejected(self):
        out, find = run_kill("/", found=[])
        self.assertIn("not a node name", out["error"])
        find.assert_not_called()

    def test_node_that_is_already_gone_is_not_an_error(self):
        out, _ = run_kill("/camera", found=[], in_graph=False)
        self.assertTrue(out["node_gone"])
        self.assertNotIn("error", out)

    def test_node_still_in_the_graph_with_no_process_is_an_error_with_a_hint(self):
        out, _ = run_kill("/camera", found=[], in_graph=True)
        self.assertIn("no process matches", out["error"])
        self.assertIn("component unload", out["hint"])

    def test_found_but_not_signalable_says_so(self):
        out, _ = run_kill("/camera", found=[301], signalled=lambda pids, sig: [])
        self.assertEqual(out["matched_pids"], [301])
        self.assertIn("could not signal", out["error"])
        self.assertNotIn("no process matches", out["error"])

    def test_sigkill_only_goes_to_survivors(self):
        calls = []

        def signalled(pids, sig):
            calls.append((list(pids), sig))
            return [] if sig == 0 else list(pids)      # nothing survived the SIGTERM
        out, _ = run_kill("/camera", found=[301], signalled=signalled)
        self.assertTrue(out["killed"])
        self.assertEqual([c for c in calls if c[1] == node_cmds.signal.SIGKILL], [([], node_cmds.signal.SIGKILL)])

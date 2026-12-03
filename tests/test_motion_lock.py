#!/usr/bin/env python3
"""Motion lock: one motion command at a time; estop interrupts the owner."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.motion import core as ml
class TestMotionLock(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        patcher = patch.object(ml, "LOCK_PATH", Path(self.tmp.name) / "motion.lock")
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(self.tmp.cleanup)

    def _foreign_owner(self):
        """A live process whose cmdline looks like a skill command (the lock checks for 'ros2_cli')."""
        # SIGINT back to its default in the child, even when this test run itself was started with SIGINT ignored
        proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)", "ros2_cli"],
                                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        self.addCleanup(lambda: (proc.kill(), proc.wait()))
        ml.LOCK_PATH.write_text(json.dumps({"pid": proc.pid, "command": "topics publish-until"}))
        return proc

    def test_two_commands_starting_together_never_both_get_the_lock(self):
        """The check and the take are one atomic step: of N processes that start at the same moment, one holds the lock."""
        script = (
            "import sys, time\n"
            f"sys.path.insert(0, {str(Path(__file__).resolve().parents[1] / 'scripts')!r})\n"
            "from pathlib import Path\n"
            "from ros2skill.motion import core\n"
            "core.LOCK_PATH = Path(sys.argv[1])\n"
            "start = float(sys.argv[2])\n"
            "while time.time() < start:\n"
            "    pass\n"
            "try:\n"
            "    with core.motion_lock('test'):\n"
            "        time.sleep(0.6)\n"
            "    print('got')\n"
            "except core.MotionBusy:\n"
            "    print('busy')\n"
        )
        lock = str(ml.LOCK_PATH)
        start = time.time() + 1.5
        procs = [subprocess.Popen([sys.executable, "-c", script, lock, str(start)], stdout=subprocess.PIPE, text=True)
                 for _ in range(6)]
        outputs = [p.communicate(timeout=30)[0].strip() for p in procs]
        self.assertEqual(outputs.count("got"), 1, outputs)
        self.assertEqual(outputs.count("busy"), 5, outputs)

    def test_a_command_that_wraps_another_keeps_the_lock_until_the_outer_one_ends(self):
        with ml.motion_lock("plan --run"):
            with ml.motion_lock("nav2 go"):
                pass
            self.assertTrue(ml.LOCK_PATH.exists(), "the inner command must not release the outer lock")
        self.assertFalse(ml.LOCK_PATH.exists())

    def test_lock_is_taken_and_released(self):
        with ml.motion_lock("nav2 go"):
            self.assertEqual(json.loads(ml.LOCK_PATH.read_text())["pid"], os.getpid())
        self.assertFalse(ml.LOCK_PATH.exists())

    def test_second_motion_is_refused_while_owner_alive(self):
        proc = self._foreign_owner()
        with self.assertRaises(ml.MotionBusy) as ctx:
            with ml.motion_lock("nav2 go"):
                self.fail("must not run")
        self.assertEqual(ctx.exception.owner["pid"], proc.pid)

    def test_dead_owner_lock_is_ignored(self):
        ml.LOCK_PATH.write_text(json.dumps({"pid": 2 ** 22 + 12345, "command": "x"}))
        with ml.motion_lock("nav2 go"):
            pass

    def test_lock_released_when_command_raises(self):
        with self.assertRaises(RuntimeError):
            with ml.motion_lock("nav2 go"):
                raise RuntimeError("boom")
        self.assertFalse(ml.LOCK_PATH.exists())

    def test_estop_interrupts_owner_and_clears_lock(self):
        proc = self._foreign_owner()
        owner = ml.interrupt_owner()
        self.assertEqual(owner["pid"], proc.pid)
        self.assertFalse(ml.LOCK_PATH.exists())
        deadline = time.time() + 5
        while proc.poll() is None and time.time() < deadline:
            time.sleep(0.05)
        self.assertEqual(proc.returncode, -signal.SIGINT.value if proc.returncode < 0 else proc.returncode)
        self.assertIsNotNone(proc.returncode)

    def test_a_process_whose_arguments_are_not_visible_yet_is_still_the_owner(self):
        proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])   # no 'ros2_cli' in its arguments
        self.addCleanup(lambda: (proc.kill(), proc.wait()))
        real = Path

        class Empty(type(real("/"))):
            def read_bytes(self):
                return b"" if str(self).endswith("/cmdline") else super().read_bytes()

        with patch.object(ml, "Path", Empty):
            self.assertTrue(ml._alive(proc.pid))                  # empty command line, running: treated as alive
        proc.kill()
        proc.wait()
        self.assertFalse(ml._alive(proc.pid))                    # gone: not alive

    def test_which_commands_count_as_motion(self):
        self.assertTrue(ml.is_motion("topics", "publish-until"))
        self.assertTrue(ml.is_motion("nav2", "place", SimpleNamespace(place_subcommand="go")))
        self.assertFalse(ml.is_motion("nav2", "place", SimpleNamespace(place_subcommand="list")))
        self.assertFalse(ml.is_motion("topics", "subscribe"))
        self.assertFalse(ml.is_motion("estop", None))


if __name__ == "__main__":
    unittest.main()


class TestEstopRelease(unittest.TestCase):
    """``estop --release`` only lets go once the emergency is over."""

    def setUp(self):
        from ros2skill.ros import topic as topic_cmds
        self.topic_cmds, self.results, self.calls = topic_cmds, [], []
        summary = {"estop_config": {"service_name": "/emergency_stop"},
                   "localization_config": {"fused_sources": {"odom0": "/odom"}}}
        for target, name, value in (
                (topic_cmds, "output", self.results.append),
                ("ros2skill.profile.profile.load_profile_summary", None, lambda readonly=True: summary)):
            patcher = patch.object(target, name, value) if name else patch(target, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def run_release(self, owner=None, stationary=True, service_ok=True):
        def run(argv, **kw):
            self.calls.append([a for a in argv if not a.endswith(".py") and a != sys.executable])
            if "stop" in argv:
                out = {"verified_stationary": stationary}
            else:
                out = {"success": service_ok, "result": {"success": service_ok, "message": "Emergency stop released"}}
            return SimpleNamespace(stdout=json.dumps(out), stderr="", returncode=0)

        with patch.object(ml, "current_owner", lambda: owner), patch("subprocess.run", run):
            self.topic_cmds.cmd_estop(SimpleNamespace(release=True, service=None, verify_odom_topic=None))
        return self.results[-1]

    def test_releases_when_nothing_runs_and_the_robot_is_stationary(self):
        out = self.run_release()
        self.assertTrue(out["released"], out)
        self.assertTrue(out["verified_stationary"])
        self.assertEqual(self.calls[0][0], "stop")                                  # zero velocity first, verified
        self.assertEqual(self.calls[1][:3], ["services", "call", "/emergency_stop"])   # then the release

    def test_refuses_while_a_motion_command_runs(self):
        out = self.run_release(owner={"pid": 123, "command": "topics publish-until"})
        self.assertFalse(out["released"])
        self.assertEqual(self.calls, [])

    def test_refuses_while_the_robot_is_not_confirmed_stationary(self):
        out = self.run_release(stationary=False)
        self.assertFalse(out["released"])
        self.assertEqual([c[0] for c in self.calls], ["stop"])                        # the service was never called


class TestStopEndsTheRunningCommand(unittest.TestCase):
    def test_interrupt_owner_waits_for_the_command_to_exit(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        with patch.object(ml, "LOCK_PATH", Path(tmp.name) / "motion.lock"):
            proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)", "ros2_cli"],
                                    preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
            self.addCleanup(lambda: (proc.kill(), proc.wait()))
            ml.LOCK_PATH.write_text(json.dumps({"pid": proc.pid, "command": "follow --color purple"}))
            owner = ml.interrupt_owner(wait=3.0)
            self.assertEqual(owner["command"], "follow --color purple")
            self.assertIsNotNone(proc.wait(timeout=3))
            self.assertFalse(ml.LOCK_PATH.exists())

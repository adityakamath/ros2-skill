#!/usr/bin/env python3
"""`mcp` command group: token file, host rules, server argv, install fallback. No robot, no tmux, no mcp package."""

import contextlib
import io
import json
import os
import stat
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.process import mcp_cmd as mc


def call(fn, **kwargs):
    """Run a command handler and return the JSON it prints (output() exits on an error result)."""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            fn(SimpleNamespace(**kwargs))
        except SystemExit:
            pass
    return json.loads(buf.getvalue())


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        d = self.tmp.name
        for name, value in (("MCP_DIR", d), ("VENV_DIR", os.path.join(d, "venv")),
                            ("TOKEN_PATH", os.path.join(d, "token")), ("STATE_PATH", os.path.join(d, "state.json")),
                            ("ENV_PATH", os.path.join(d, "env.sh"))):
            p = patch.object(mc, name, value)
            p.start()
            self.addCleanup(p.stop)


class TestToken(Base):
    def test_created_with_mode_600_and_kept(self):
        self.assertTrue(mc._ensure_token())
        mode = stat.S_IMODE(os.stat(mc.TOKEN_PATH).st_mode)
        self.assertEqual(mode, 0o600)
        first = mc._read_token()
        self.assertGreaterEqual(len(first), 32)
        self.assertFalse(mc._ensure_token())
        self.assertEqual(mc._read_token(), first)

    def test_rotate_replaces(self):
        mc._ensure_token()
        first = mc._read_token()
        self.assertTrue(mc._ensure_token(rotate=True))
        self.assertNotEqual(mc._read_token(), first)

    def test_command_hides_token_unless_asked(self):
        out = call(mc.cmd_mcp_token, rotate=False, show=False)
        self.assertNotIn("token", out)
        out = call(mc.cmd_mcp_token, rotate=False, show=True)
        self.assertEqual(out["token"], mc._read_token())


class TestHost(Base):
    def test_loopback(self):
        self.assertTrue(mc._is_loopback("127.0.0.1"))
        self.assertFalse(mc._is_loopback("100.64.0.1"))

    def test_tailscale_host_resolved(self):
        with patch.object(mc, "run_cmd", return_value=("100.64.0.9\n", "", 0)):
            self.assertEqual(mc._resolve_host("tailscale"), ("100.64.0.9", None))
        with patch.object(mc, "run_cmd", return_value=("", "not found", 1)):
            host, err = mc._resolve_host("tailscale")
            self.assertIsNone(host)
            self.assertTrue(err)
        self.assertEqual(mc._resolve_host("10.0.0.5"), ("10.0.0.5", None))

    def test_network_host_creates_token_loopback_does_not(self):
        with patch.object(mc, "_server_python", return_value=sys.executable):
            python, host, port, err = mc._prepare_serve(SimpleNamespace(host="127.0.0.1", port=8000, python=None))
            self.assertIsNone(err)
            self.assertFalse(os.path.exists(mc.TOKEN_PATH))
            python, host, port, err = mc._prepare_serve(SimpleNamespace(host="10.0.0.5", port=8001, python=None))
            self.assertIsNone(err)
            self.assertEqual(port, 8001)
            self.assertTrue(os.path.exists(mc.TOKEN_PATH))

    def test_missing_package_points_to_install(self):
        with patch.object(mc, "_server_python", return_value=None):
            _, _, _, err = mc._prepare_serve(SimpleNamespace(host="127.0.0.1", port=8000, python=None))
        self.assertIn("mcp install", err["suggestion"])


class TestServerArgv(Base):
    def test_argv_has_cli_python_and_token_only_when_present(self):
        argv = mc._server_argv("/venv/python", "10.0.0.5", 8000)
        self.assertEqual(argv[:2], ["/venv/python", mc.SERVER_PATH])
        self.assertEqual(argv[argv.index("--cli-python") + 1], sys.executable)
        self.assertNotIn("--token-file", argv)
        mc._ensure_token()
        self.assertEqual(mc._server_argv("/p", "10.0.0.5", 8000)[-2:], ["--token-file", mc.TOKEN_PATH])


class TestInstall(Base):
    def run_install(self, method, results):
        calls = []

        def fake_run(cmd, **kwargs):
            calls.append(cmd)
            rc, err = results.pop(0)
            return SimpleNamespace(returncode=rc, stderr=err, stdout="")

        with patch.object(mc.subprocess, "run", side_effect=fake_run), \
                patch.object(mc, "_can_serve", return_value=True):
            return call(mc.cmd_mcp_install, method=method), calls

    def test_system_uses_break_system_packages(self):
        out, calls = self.run_install("system", [(0, "")])
        self.assertEqual(out["status"], "installed")
        self.assertIn("--break-system-packages", calls[0])
        self.assertTrue(os.path.exists(mc.TOKEN_PATH))

    def test_old_pip_retries_without_the_flag(self):
        out, calls = self.run_install("system", [(2, "no such option: --break-system-packages"), (0, "")])
        self.assertEqual(out["status"], "installed")
        self.assertNotIn("--break-system-packages", calls[1])

    def test_user_method(self):
        out, calls = self.run_install("user", [(0, "")])
        self.assertIn("--user", calls[0])
        self.assertNotIn("--break-system-packages", calls[0])

    def test_failure_reports_error_and_other_methods(self):
        out, _ = self.run_install("user", [(1, "boom")])
        self.assertIn("error", out)
        self.assertIn("method", out["suggestion"])


if __name__ == "__main__":
    unittest.main()


class TestEnable(Base):
    def test_cli_path_goes_to_the_server(self):
        argv = mc._server_argv("/p", "127.0.0.1", 8000, "/skill/scripts/ros2_cli.py")
        self.assertEqual(argv[argv.index("--cli-path") + 1], "/skill/scripts/ros2_cli.py")

    def test_enable_writes_unit_and_script_then_disable_removes_it(self):
        unit_dir = os.path.join(self.tmp.name, "units")
        calls = []
        with patch.object(mc, "UNIT_DIR", unit_dir), patch.object(mc, "_server_python", return_value="/p"), \
                patch.object(mc, "run_cmd", side_effect=lambda c: (calls.append(c), ("", "", 0))[1]), \
                patch.object(mc, "session_exists", return_value=False):
            out = call(mc.cmd_mcp_enable, host="127.0.0.1", port=8000, python=None, cli_path="/skill/ros2_cli.py")
            self.assertEqual(out["status"], "enabled")
            unit = open(os.path.join(unit_dir, mc.UNIT_NAME)).read()
            self.assertIn("ExecStart=/bin/bash " + os.path.join(self.tmp.name, "run.sh"), unit)
            self.assertIn("/skill/ros2_cli.py", open(os.path.join(self.tmp.name, "run.sh")).read())
            self.assertIn("systemctl --user restart " + mc.UNIT_NAME, calls)
            call(mc.cmd_mcp_disable)
            self.assertFalse(os.path.exists(os.path.join(unit_dir, mc.UNIT_NAME)))


class TestSetup(Base):
    def test_lan_host_is_a_local_address_and_loopback_gets_a_tunnel_hint(self):
        ip, err = mc._resolve_host("lan")
        self.assertTrue(ip or err)
        self.assertIn("ssh_tunnel", mc._access("127.0.0.1", 8000))
        self.assertIn("warning", mc._access("192.168.1.5", 8000))

    def test_setup_installs_only_when_needed_and_prints_the_client_command(self):
        mc._ensure_token()
        steps = []

        def fake(*argv):
            steps.append(argv[:2])
            return ({"status": "started", "url": "http://127.0.0.1:8000/mcp"}, 0)

        with patch.object(mc, "_can_serve", return_value=False), patch.object(mc, "_server_python", return_value="/p"), \
                patch.object(mc, "_cli_json", side_effect=fake):
            out = call(mc.cmd_mcp_setup, host="127.0.0.1", port=8000, method="system", boot=False, cli_path=None)
        self.assertEqual(steps, [("mcp", "install"), ("mcp", "start")])
        self.assertIn("Bearer " + mc._read_token(), out["client_command"])


class TestScriptEnv(Base):
    def test_middleware_settings_are_carried_into_the_script(self):
        with patch.dict(os.environ, {"RMW_IMPLEMENTATION": "rmw_zenoh_cpp", "ROS_DOMAIN_ID": "7", "HOME_SECRET": "x"}):
            text = "\n".join(mc._script_lines(["/p", "s"]))
        self.assertIn("export RMW_IMPLEMENTATION=rmw_zenoh_cpp", text)
        self.assertIn("export ROS_DOMAIN_ID=7", text)
        self.assertNotIn("HOME_SECRET", text)


class TestStdio(Base):
    def test_stdio_script_keeps_stdout_clean_and_uses_the_saved_env(self):
        with patch.dict(os.environ, {"RMW_IMPLEMENTATION": "rmw_zenoh_cpp", "ROS_DISTRO": "lyrical"}):
            mc._save_env()
        with patch.dict(os.environ, {}, clear=True):
            text = "\n".join(mc._script_lines(["/p", "s", "--stdio"], stdio=True))
        self.assertNotIn("exec 2>&1", text)
        self.assertIn("export RMW_IMPLEMENTATION=rmw_zenoh_cpp", text)
        self.assertIn("source /opt/ros/lyrical/setup.bash", text)   # an ssh command has no ROS_DISTRO of its own

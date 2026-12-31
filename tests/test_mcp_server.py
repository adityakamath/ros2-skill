#!/usr/bin/env python3
"""MCP server: argument checks, signal order on timeout/cancel, bearer auth. No robot and no `mcp` package needed,
except the one tool-list test, which is skipped when `mcp` is not installed."""

import asyncio
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.process import mcp_server as ms


def run(coro):
    return asyncio.run(coro)


# A fake CLI: prints JSON, or sleeps until interrupted and records which signal reached it.
FAKE_CLI = r"""
import json, signal, sys, time
mode, marker = sys.argv[1], sys.argv[2]
if mode == "json":
    print(json.dumps({"ok": True, "argv": sys.argv[1:]}))
elif mode == "text":
    print("not json")
    sys.exit(3)
elif mode == "sleep":
    def stop(signum, frame):
        open(marker, "w").write(signal.Signals(signum).name)
        print(json.dumps({"stopped": signal.Signals(signum).name}))
        sys.exit(130)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    time.sleep(60)
"""


class TestArgs(unittest.TestCase):
    def test_command_of_skips_global_options(self):
        self.assertEqual(ms.command_of(["topics", "list"]), "topics")
        self.assertEqual(ms.command_of(["--timeout", "5", "topics", "list"]), "topics")
        self.assertEqual(ms.command_of(["--retries", "2", "--timeout", "5", "mcp", "stop"]), "mcp")
        self.assertIsNone(ms.command_of(["--help"]))

    def test_check_args(self):
        self.assertIsNone(ms.check_args(["topics", "list"]))
        self.assertIsNone(ms.check_args(["--help"]))
        for bad in ([], "topics list", ["topics", 1], None):
            self.assertIsNotNone(ms.check_args(bad))
        self.assertIsNotNone(ms.check_args(["mcp", "stop"]))
        self.assertIsNotNone(ms.check_args(["--timeout", "5", "mcp", "start"]))

    def test_is_loopback(self):
        for host in ("127.0.0.1", "localhost", "::1", "127.1.2.3"):
            self.assertTrue(ms.is_loopback(host))
        for host in ("0.0.0.0", "100.64.0.9", "192.168.1.2"):
            self.assertFalse(ms.is_loopback(host))


class TestRunCli(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.cli = Path(self.tmp.name) / "fake_cli.py"
        self.cli.write_text(FAKE_CLI)
        self.marker = str(Path(self.tmp.name) / "signal")

    def argv(self, mode):
        return [sys.executable, str(self.cli), mode, self.marker]

    def test_json_output_and_exit_code(self):
        r = run(ms.run_cli(self.argv("json"), 20))
        self.assertEqual(r["exit_code"], 0)
        self.assertFalse(r["timed_out"])
        self.assertTrue(r["output"]["ok"])

    def test_text_output_and_nonzero_exit(self):
        r = run(ms.run_cli(self.argv("text"), 20))
        self.assertEqual(r["exit_code"], 3)
        self.assertEqual(r["output"].strip(), "not json")

    def test_timeout_sends_sigint_first(self):
        r = run(ms.run_cli(self.argv("sleep"), 1, grace=5))
        self.assertTrue(r["timed_out"])
        self.assertEqual(Path(self.marker).read_text(), "SIGINT")
        self.assertEqual(r["output"], {"stopped": "SIGINT"})

    def test_cancel_sends_sigint_and_still_raises(self):
        async def scenario():
            task = asyncio.ensure_future(ms.run_cli(self.argv("sleep"), 60, grace=5))
            await asyncio.sleep(1.0)
            task.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await task
        run(scenario())
        self.assertEqual(Path(self.marker).read_text(), "SIGINT")

    def test_client_disconnect_sends_sigint(self):
        polls = []

        async def disconnected():
            polls.append(1)
            return len(polls) >= 3   # the client is gone from the third check on

        r = run(ms.run_cli(self.argv("sleep"), 60, grace=5, disconnected=disconnected))
        self.assertFalse(r["timed_out"])
        self.assertEqual(Path(self.marker).read_text(), "SIGINT")

    def test_connected_client_does_not_stop_the_command(self):
        async def disconnected():
            return False

        r = run(ms.run_cli(self.argv("json"), 20, disconnected=disconnected))
        self.assertEqual(r["exit_code"], 0)

    def test_timeout_is_capped(self):
        r = run(ms.run_cli(self.argv("json"), 10 ** 6))
        self.assertEqual(r["exit_code"], 0)


class TestBearerAuth(unittest.TestCase):
    def call(self, token, headers, scope_type="http"):
        sent, reached = [], []

        async def app(scope, receive, send):
            reached.append(scope["type"])

        async def send(message):
            sent.append(message)

        scope = {"type": scope_type, "headers": headers}
        run(ms.BearerAuth(app, token)(scope, None, send))
        return sent, reached

    def test_missing_wrong_and_right_token(self):
        sent, reached = self.call("s3cret", [])
        self.assertEqual(sent[0]["status"], 401)
        self.assertEqual(reached, [])
        sent, reached = self.call("s3cret", [(b"authorization", b"Bearer nope")])
        self.assertEqual(sent[0]["status"], 401)
        sent, reached = self.call("s3cret", [(b"authorization", b"Basic s3cret")])
        self.assertEqual(sent[0]["status"], 401)
        sent, reached = self.call("s3cret", [(b"authorization", b"Bearer s3cret")])
        self.assertEqual((sent, reached), ([], ["http"]))

    def test_no_token_means_open_and_lifespan_passes(self):
        self.assertEqual(self.call("", [])[1], ["http"])
        self.assertEqual(self.call("s3cret", [], scope_type="lifespan")[1], ["lifespan"])


class TestServerTools(unittest.TestCase):
    def test_tools_registered(self):
        try:
            from mcp.server.mcpserver import MCPServer  # noqa: F401
        except ImportError:
            self.skipTest("mcp 2.x is not installed")
        server = ms.create_server(sys.executable, "cli.py")
        names = sorted(t.name for t in run(server.list_tools()))
        self.assertEqual(names, ["estop", "ros2"])


if __name__ == "__main__":
    unittest.main()

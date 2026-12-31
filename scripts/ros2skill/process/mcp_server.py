#!/usr/bin/env python3
"""MCP server for external clients: runs the ros2-skill CLI on the robot and returns its JSON.

Claude or Codex running on the robot do not need this; they call the CLI directly. This server lets a client on
another computer (over a LAN or VPN) do the same through the Model Context Protocol.

Every call is one CLI subprocess, so the CLI's safety filter, motion lock, obstacle stop and watchdog all still apply.

This file imports only the standard library at module level. ``mcp`` and ``uvicorn`` are imported when the server
starts, so the rest of ros2-skill (and its tests, on Python 3.9) never need them. It can run under a different Python
than the CLI: ``--cli-python`` is the interpreter that has rclpy.
"""

import argparse
import asyncio
import hmac
import json
import signal
import sys
from pathlib import Path

DEFAULT_TIMEOUT = 30.0
MAX_TIMEOUT = 600.0
GRACE = 5.0          # seconds a signal gets before the next, harder one
DISCONNECT_POLL = 0.5  # how often a running call checks that its client is still connected
OUTPUT_LIMIT = 20000  # characters of text kept when the CLI output is not JSON
_GLOBAL_WITH_VALUE = ("--timeout", "--retries")
_BLOCKED_COMMANDS = ("mcp",)  # a client must not start, stop or reconfigure the server that serves it

INSTRUCTIONS = (
    "Controls a ROS 2 robot through the ros2-skill CLI. Use the ros2 tool: args is the CLI argument list, for example "
    '["topics", "list"] or ["--help"]. Each call returns the CLI JSON. Call estop first if the robot must stop.'
)


def command_of(args):
    """The CLI command word in *args* (global options such as ``--timeout 5`` come first), or None."""
    i = 0
    while i < len(args):
        token = args[i]
        if token in _GLOBAL_WITH_VALUE:
            i += 2
        elif token.startswith("-"):
            if token in ("-h", "--help"):
                return None
            i += 1
        else:
            return token
    return None


def check_args(args):
    """Return an error text if *args* may not run, else None."""
    if not isinstance(args, list) or not args or not all(isinstance(a, str) for a in args):
        return "args must be a non-empty list of strings"
    if command_of(args) in _BLOCKED_COMMANDS:
        return "the mcp command group is not available through the MCP server"
    return None


async def _escalate(proc, done_task, grace):
    """Stop *proc* the way an operator would: SIGINT, then SIGTERM, then SIGKILL as the last resort.

    The CLI turns SIGINT and SIGTERM into an interrupt and its ``finally`` block halts the robot; SIGKILL skips that.
    """
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if proc.returncode is not None:
            return
        try:
            proc.send_signal(sig)
        except ProcessLookupError:
            return
        await asyncio.wait({done_task}, timeout=grace)
        if done_task.done():
            return


def _decode(raw):
    text = raw.decode("utf-8", "replace")
    try:
        return json.loads(text)
    except ValueError:
        return text[-OUTPUT_LIMIT:]


async def run_cli(argv, timeout=DEFAULT_TIMEOUT, grace=GRACE, disconnected=None):
    """Run *argv* and return ``{exit_code, timed_out, output, stderr}``.

    On timeout, when the client cancels the call, or when *disconnected* (an async callable) says the client's
    connection dropped, the process gets SIGINT first. A cancel still raises.
    """
    timeout = max(1.0, min(float(timeout), MAX_TIMEOUT))
    proc = await asyncio.create_subprocess_exec(
        *argv, stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
    comm = asyncio.ensure_future(proc.communicate())
    timed_out = False
    try:
        loop = asyncio.get_running_loop()
        end = loop.time() + timeout
        while not comm.done():
            left = end - loop.time()
            if left <= 0:
                timed_out = True
                break
            await asyncio.wait({comm}, timeout=min(DISCONNECT_POLL, left))
            if not comm.done() and disconnected is not None and await disconnected():
                break   # the client is gone: stop the command as a cancel would
        if not comm.done():
            await _escalate(proc, comm, grace)
        out, err = await comm
    except asyncio.CancelledError:
        await asyncio.shield(_escalate(proc, comm, grace))
        raise
    return {
        "exit_code": proc.returncode,
        "timed_out": timed_out,
        "output": _decode(out),
        "stderr": err.decode("utf-8", "replace")[-2000:],
    }


class BearerAuth:
    """ASGI middleware: HTTP requests need ``Authorization: Bearer <token>``. Other scope types pass through."""

    def __init__(self, app, token):
        self.app = app
        self.token = (token or "").encode()

    async def __call__(self, scope, receive, send):
        if scope["type"] == "http" and self.token:
            header = dict(scope["headers"]).get(b"authorization", b"").decode("latin-1")
            given = header[7:].strip().encode() if header[:7].lower() == "bearer " else b""
            if not hmac.compare_digest(given, self.token):
                body = b'{"error":"unauthorized"}'
                await send({"type": "http.response.start", "status": 401, "headers": [
                    (b"content-type", b"application/json"), (b"content-length", str(len(body)).encode()),
                    (b"www-authenticate", b"Bearer")]})
                await send({"type": "http.response.body", "body": body})
                return
        await self.app(scope, receive, send)


def create_server(cli_python, cli_path):
    """The MCP server object with the ``ros2`` and ``estop`` tools. Needs the ``mcp`` package."""
    from mcp.server.mcpserver import Context, MCPServer

    server = MCPServer("ros2-skill", instructions=INSTRUCTIONS)

    def dropped(ctx):
        """An async callable that is True once the HTTP client has gone (None where there is no HTTP request)."""
        request = getattr(ctx.request_context, "request", None)
        return request.is_disconnected if request is not None and hasattr(request, "is_disconnected") else None

    @server.tool()
    async def ros2(args: list[str], ctx: Context, timeout: float = DEFAULT_TIMEOUT) -> dict:
        """Run one ros2-skill CLI command. args example: ["topics", "list"]. Returns exit_code, timed_out, output."""
        error = check_args(args)
        if error:
            return {"exit_code": 2, "timed_out": False, "output": {"error": error}, "stderr": ""}
        return await run_cli([cli_python, str(cli_path), *args], timeout, disconnected=dropped(ctx))

    @server.tool()
    async def estop() -> dict:
        """Emergency stop: halt the robot now. Works while another motion command runs."""
        return await run_cli([cli_python, str(cli_path), "estop"], 20.0)

    return server


def is_loopback(host):
    return host in ("localhost", "::1") or host.startswith("127.")


def load_token(path):
    try:
        return Path(path).read_text(encoding="utf-8").strip()
    except OSError:
        return ""


def main(argv=None):
    here = Path(__file__).resolve()
    p = argparse.ArgumentParser(description="ros2-skill MCP server")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--token-file", default="")
    p.add_argument("--cli-python", default=sys.executable)
    p.add_argument("--cli-path", default=str(here.parents[2] / "ros2_cli.py"))
    p.add_argument("--stdio", action="store_true", help="talk MCP on stdin/stdout (no port, no token), e.g. through ssh")
    a = p.parse_args(argv)

    if a.stdio:   # the client started this process itself (an ssh login is the credential)
        create_server(a.cli_python, a.cli_path).run("stdio")
        return

    token = load_token(a.token_file) if a.token_file else ""
    if not token and not is_loopback(a.host):
        print("warning: %s:%d is open to every host that can reach it (no --token-file)" % (a.host, a.port), file=sys.stderr)

    import uvicorn

    app = BearerAuth(create_server(a.cli_python, a.cli_path).streamable_http_app(host=a.host), token)
    uvicorn.run(app, host=a.host, port=a.port, log_level="info")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""``mcp`` command group: run the ros2-skill MCP server on the robot for clients on other computers.

``mcp install``  install the ``mcp`` package (system, user or venv) and create the access token
``mcp start``    run the server in a tmux session (``mcp serve`` runs it in the foreground)
``mcp stop`` / ``mcp status`` / ``mcp token``

The server (``mcp_server.py``) is optional: nothing else in ros2-skill needs the ``mcp`` package.
"""

import json
import os
import secrets
import shlex
import socket
import subprocess
import sys
import tempfile
import time

from ros2skill.core.utils import check_tmux, kill_session, output, run_cmd, session_exists, source_local_ws
from ros2skill.paths import CLI_PATH, SCRIPTS_DIR, SKILL_ROOT

SESSION = "ros2_skill_mcp"
MCP_DIR = os.path.join(str(SKILL_ROOT), ".mcp")
VENV_DIR = os.path.join(MCP_DIR, "venv")
TOKEN_PATH = os.path.join(MCP_DIR, "token")
STATE_PATH = os.path.join(MCP_DIR, "state.json")
ENV_PATH = os.path.join(MCP_DIR, "env.sh")   # the ROS/RMW settings of the shell that ran start/enable
SERVER_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mcp_server.py")
PIN = "mcp>=2.4,<3"
DEFAULT_PORT = 8000
CLIENT_NAME = "ros2-skill"
ENV_PREFIXES = ("ROS_", "RMW_", "ZENOH_", "RCUTILS_", "FASTRTPS_", "FASTDDS_", "CYCLONEDDS_")


def _venv_python():
    return os.path.join(VENV_DIR, "bin", "python")


def _can_serve(python):
    """True if *python* can import what the server needs."""
    try:
        return subprocess.run([python, "-c", "import mcp.server.mcpserver, uvicorn"],
                              capture_output=True, timeout=60).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def _server_python(requested=None):
    """The interpreter that runs the server: --python, else the venv, else this Python; None if none can."""
    candidates = [requested] if requested else [_venv_python(), sys.executable]
    for python in candidates:
        if python and os.path.exists(python) and _can_serve(python):
            return python
    return None


def _is_loopback(host):
    return host in ("localhost", "::1") or host.startswith("127.")


def _resolve_host(host):
    """``tailscale`` becomes this machine's Tailscale IPv4 address, ``lan`` the address of its default network route."""
    if host == "lan":
        try:   # a UDP connect sends nothing: it only makes the OS pick the outgoing interface
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect(("192.0.2.1", 9))
                return sock.getsockname()[0], None
        except OSError as exc:
            return None, str(exc)
    if host != "tailscale":
        return host, None
    out, err, rc = run_cmd("tailscale ip -4")
    ip = out.splitlines()[0].strip() if rc == 0 and out else ""
    return (ip, None) if ip else (None, err or "tailscale ip -4 returned no address")


def _ensure_token(rotate=False):
    """Create ``.mcp/token`` (mode 600) if missing, or replace it with *rotate*. Returns True if it was written."""
    if os.path.exists(TOKEN_PATH) and not rotate:
        return False
    os.makedirs(MCP_DIR, exist_ok=True)
    fd = os.open(TOKEN_PATH, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(secrets.token_urlsafe(32) + "\n")
    os.chmod(TOKEN_PATH, 0o600)
    return True


def _read_token():
    try:
        with open(TOKEN_PATH, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def _server_argv(python, host, port, cli_path=None):
    # The CLI the server runs uses the interpreter that has rclpy: the one running this command.
    argv = [python, SERVER_PATH, "--host", host, "--port", str(port),
            "--cli-python", sys.executable, "--cli-path", str(cli_path or CLI_PATH)]
    if os.path.exists(TOKEN_PATH):
        argv += ["--token-file", TOKEN_PATH]
    return argv


def _port_open(host, port):
    try:
        with socket.create_connection((host, port), timeout=1.0):
            return True
    except OSError:
        return False


def _url(host, port):
    return "http://%s:%d/mcp" % (host, port)


def _client_hint(url, token="<token>"):
    return ('claude mcp add --transport http %s %s --header "Authorization: Bearer %s"'
            % (CLIENT_NAME, url, token))


def _access(host, port):
    """How a client reaches the server: an SSH tunnel for a loopback server, a warning for plain HTTP on a network."""
    if _is_loopback(host):
        return {"ssh_tunnel": "ssh -N -L %d:127.0.0.1:%d <user>@<robot>   (then the client uses %s)"
                              % (port, port, _url("127.0.0.1", port))}
    return {"warning": "HTTP is not encrypted: use this only on a trusted network or VPN, or run with the default "
                       "127.0.0.1 and reach it through an SSH tunnel"}


def _cli_path(args):
    """The CLI the server runs: --cli-path, else the one of this checkout."""
    return os.path.abspath(os.path.expanduser(getattr(args, "cli_path", None) or str(CLI_PATH)))


def _prepare_serve(args):
    """Shared checks for serve and start. Returns (python, host, port, error)."""
    host, err = _resolve_host(getattr(args, "host", "127.0.0.1"))
    if err:
        return None, None, None, {"error": "cannot resolve the host", "detail": err}
    port = int(getattr(args, "port", DEFAULT_PORT))
    python = _server_python(getattr(args, "python", None))
    if not python:
        return None, None, None, {
            "error": "the mcp package is not installed for the server Python",
            "suggestion": "Run: ros2_cli.py mcp install   (--method system|user|venv)",
        }
    if not _is_loopback(host):
        _ensure_token()   # a server on the network always needs a token
    return python, host, port, None


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------

def cmd_mcp_install(args):
    method = getattr(args, "method", "system")
    if method == "venv":
        python = _venv_python()
        if not os.path.exists(python):
            os.makedirs(MCP_DIR, exist_ok=True)
            proc = subprocess.run([sys.executable, "-m", "venv", VENV_DIR], capture_output=True, text=True)
            if proc.returncode != 0:
                return output({"error": "could not create the venv", "detail": proc.stderr.strip()[-500:]})
        cmd = [python, "-m", "pip", "install", "--quiet", PIN]
    else:
        python = sys.executable
        cmd = [python, "-m", "pip", "install", "--quiet", PIN]
        if method == "system":
            cmd.insert(4, "--break-system-packages")
        else:
            cmd.insert(4, "--user")
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0 and "--break-system-packages" in cmd and "no such option" in proc.stderr.lower():
        cmd.remove("--break-system-packages")   # pip older than 23.0.1 has no such flag and no such restriction
        proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        return output({"error": "pip install failed", "command": " ".join(cmd), "detail": proc.stderr.strip()[-800:],
                       "suggestion": "Try another --method (system, user, venv)"})
    if not _can_serve(python):
        return output({"error": "installed, but the server imports still fail", "python": python})
    created = _ensure_token()
    return output({"status": "installed", "method": method, "python": python, "token_file": TOKEN_PATH,
                   "token_created": created, "next": "ros2_cli.py mcp start --host tailscale"})


def cmd_mcp_token(args):
    created = _ensure_token(rotate=getattr(args, "rotate", False))
    result = {"token_file": TOKEN_PATH, "created": created}
    if getattr(args, "show", False):
        result["token"] = _read_token()
    return output(result)


def cmd_mcp_serve(args):
    if getattr(args, "stdio", False):   # the client (e.g. Pi Roam over ssh) starts this process and speaks MCP on stdin/stdout
        python = _server_python(getattr(args, "python", None))
        if not python:
            return output({"error": "the mcp package is not installed for the server Python",
                           "suggestion": "Run: ros2_cli.py mcp install   (--method system|user|venv)"})
        argv = [python, SERVER_PATH, "--stdio", "--cli-python", sys.executable, "--cli-path", _cli_path(args)]
        sys.stdout.flush()
        os.dup2(sys.stdout.fileno(), 1)   # main() pointed fd 1 at stderr to shield the JSON; the MCP stream needs the real stdout back
        os.execv("/bin/bash", ["bash", "-c", "\n".join(_script_lines(argv, stdio=True))])
    python, host, port, error = _prepare_serve(args)
    if error:
        return output(error)
    sys.stdout.flush()
    os.execv(python, _server_argv(python, host, port, _cli_path(args)))


def _env_exports(saved=False):
    """export lines for the ROS/RMW settings: of the saved start/enable shell, or of this one."""
    if saved and os.path.exists(ENV_PATH):
        with open(ENV_PATH) as f:
            return [l.rstrip("\n") for l in f if l.startswith("export ")]
    return ["export %s=%s" % (k, shlex.quote(os.environ[k])) for k in sorted(os.environ) if k.startswith(ENV_PREFIXES)]


def _save_env():
    os.makedirs(MCP_DIR, exist_ok=True)
    with open(ENV_PATH, "w") as f:
        f.write("\n".join(_env_exports()) + "\n")


def _script_lines(argv, stdio=False):
    """Shell script that sources ROS and the local workspace, then runs the server (replaces the shell)."""
    # stdout is the protocol in stdio mode: no stderr merge. A systemd unit or an ssh command has no ~/.bashrc, so the
    # middleware settings (RMW, domain, zenoh/dds config) come from this shell, or from the shell that ran start/enable.
    lines = ["#!/bin/bash"] + ([] if stdio else ["exec 2>&1"]) + _env_exports(saved=stdio)
    distro = os.environ.get("ROS_DISTRO", "") or next(
        (shlex.split(l)[1].split("=", 1)[1] for l in lines if l.startswith("export ROS_DISTRO=")), "")
    if distro:
        lines.append("source %s" % shlex.quote("/opt/ros/%s/setup.bash" % distro))
    ws_path, ws_status = source_local_ws()
    if ws_status == "found" and ws_path:
        lines.append("source %s" % shlex.quote(ws_path))
    lines.append("cd %s && exec %s" % (shlex.quote(str(SCRIPTS_DIR)), " ".join(shlex.quote(a) for a in argv)))
    return lines


def cmd_mcp_start(args):
    if not check_tmux():
        return output({"error": "tmux is not installed", "suggestion": "Install with: sudo apt install tmux"})
    python, host, port, error = _prepare_serve(args)
    if error:
        return output(error)
    if session_exists(SESSION):
        if _port_open(host, port):
            return output({"status": "already_running", "session": SESSION, "url": _url(host, port)})
        kill_session(SESSION)   # a stale session with nothing listening

    _save_env()
    lines = _script_lines(_server_argv(python, host, port, _cli_path(args)))
    os.makedirs(MCP_DIR, exist_ok=True)
    fd, script = tempfile.mkstemp(prefix="mcp_", suffix=".sh", dir=MCP_DIR)
    with os.fdopen(fd, "w") as f:
        f.write("\n".join(lines) + "\n")
    os.chmod(script, 0o700)
    _, err, rc = run_cmd("tmux new-session -d -s %s bash %s" % (SESSION, shlex.quote(script)))
    if rc != 0:
        return output({"error": "failed to start the tmux session", "detail": err})

    deadline = time.time() + 15.0
    while time.time() < deadline and not _port_open(host, port):
        time.sleep(0.3)
    if not _port_open(host, port):
        return output({"error": "the server did not open its port", "session": SESSION,
                       "suggestion": "Run `tmux attach -t %s` to read its log, or `mcp serve` in the foreground" % SESSION})
    with open(STATE_PATH, "w", encoding="utf-8") as f:
        json.dump({"host": host, "port": port, "url": _url(host, port), "started": int(time.time())}, f)
    return output({"status": "started", "session": SESSION, "url": _url(host, port),
                   "token_file": TOKEN_PATH if os.path.exists(TOKEN_PATH) else None,
                   "client_command": _client_hint(_url(host, port)), **_access(host, port)})


def cmd_mcp_stop(args):
    if session_exists(SESSION):
        kill_session(SESSION)
        status = "stopped"
    else:
        status = "not_running"
    try:
        os.remove(STATE_PATH)
    except OSError:
        pass
    return output({"status": status, "session": SESSION})


def cmd_mcp_status(args):
    try:
        with open(STATE_PATH, encoding="utf-8") as f:
            state = json.load(f)
    except (OSError, ValueError):
        state = {}
    running = session_exists(SESSION)
    listening = bool(state) and _port_open(state.get("host", ""), int(state.get("port", 0)))
    result = {"running": running and listening, "session": SESSION,
              "server_python": _server_python(), "token_file": TOKEN_PATH if os.path.exists(TOKEN_PATH) else None}
    if state:
        result.update({"url": state.get("url"), "started": state.get("started"),
                       "client_command": _client_hint(state.get("url", ""))})
    if getattr(args, "show_token", False):
        result["token"] = _read_token()
    return output(result)


UNIT_DIR = os.path.join(os.path.expanduser("~"), ".config", "systemd", "user")
UNIT_NAME = "ros2-skill-mcp.service"


def cmd_mcp_enable(args):
    """Start the server at boot: a systemd user unit that runs the same script as ``mcp start``."""
    python, host, port, error = _prepare_serve(args)
    if error:
        return output(error)
    _save_env()
    os.makedirs(MCP_DIR, exist_ok=True)
    script = os.path.join(MCP_DIR, "run.sh")
    with open(script, "w") as f:
        f.write("\n".join(_script_lines(_server_argv(python, host, port, _cli_path(args)))) + "\n")
    os.chmod(script, 0o700)
    os.makedirs(UNIT_DIR, exist_ok=True)
    with open(os.path.join(UNIT_DIR, UNIT_NAME), "w") as f:
        f.write("[Unit]\nDescription=ros2-skill MCP server\nAfter=network-online.target tailscaled.service\n\n"
                "[Service]\nExecStart=/bin/bash %s\nRestart=on-failure\nRestartSec=5\n\n"
                "[Install]\nWantedBy=default.target\n" % shlex.quote(script))
    for cmd in ("systemctl --user daemon-reload", "systemctl --user enable " + UNIT_NAME, "systemctl --user restart " + UNIT_NAME):
        _, err, rc = run_cmd(cmd)
        if rc != 0:
            return output({"error": "systemctl failed: " + cmd, "detail": err.strip()[-300:]})
    if session_exists(SESSION):
        kill_session(SESSION)   # the unit owns the port now
    return output({"status": "enabled", "unit": UNIT_NAME, "url": _url(host, port), **_access(host, port),
                   "note": "To start at boot without a login, run once: sudo loginctl enable-linger $USER"})


def cmd_mcp_disable(args):
    run_cmd("systemctl --user disable --now " + UNIT_NAME)
    try:
        os.remove(os.path.join(UNIT_DIR, UNIT_NAME))
    except OSError:
        pass
    run_cmd("systemctl --user daemon-reload")
    return output({"status": "disabled", "unit": UNIT_NAME})


def _cli_json(*argv):
    """Run one of this CLI's commands and return (its JSON output or {}, exit code)."""
    proc = subprocess.run([sys.executable, str(CLI_PATH), *argv], capture_output=True, text=True)
    try:
        return json.loads(proc.stdout), proc.returncode
    except ValueError:
        return {"error": (proc.stderr or proc.stdout).strip()[-500:]}, proc.returncode


def cmd_mcp_setup(args):
    """install + token + start (or enable at boot) in one command; prints the command for the client."""
    host, port = getattr(args, "host", "127.0.0.1"), str(getattr(args, "port", DEFAULT_PORT))
    _ensure_token()   # even a loopback server (reached through a tunnel) checks it
    if not _can_serve(_server_python(None)):
        data, rc = _cli_json("mcp", "install", "--method", getattr(args, "method", "system"))
        if rc != 0:
            return output(data)
    extra = ["--cli-path", args.cli_path] if getattr(args, "cli_path", None) else []
    data, rc = _cli_json("mcp", "enable" if getattr(args, "boot", False) else "start",
                         "--host", host, "--port", port, *extra)
    if rc != 0:
        return output(data)
    url = data.get("url", "")
    data["client_command"] = _client_hint(url if not _is_loopback(host) else _url("127.0.0.1", int(port)), _read_token())
    data["token_file"] = TOKEN_PATH if os.path.exists(TOKEN_PATH) else None
    return output(data)

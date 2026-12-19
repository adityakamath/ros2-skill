#!/usr/bin/env python3
"""`launch test`: start a launch file, wait until ready, stop it, and report errors, crashes and leftover processes."""

import os
import re
import shlex
import signal
import subprocess
import sys
import time

from ros2skill.core.utils import ROS2CLI, output, ros2_context, source_local_ws
from ros2skill.paths import ARTIFACTS_DIR

_STARTED = re.compile(r"\[([^\]\s]+)\]: process started with pid \[(\d+)\]")
_DIED = re.compile(r"\[([^\]\s]+)\]: process has died \[pid (\d+), exit code (-?\d+)")
_ERROR = re.compile(r"\[(ERROR|FATAL)\]|^Traceback |Caught exception in launch")
_ANSI = re.compile(r"\x1b\[[0-9;]*m")
_MAX_ERRORS = 30


def parse_log(text):
    """Processes started, processes that exited non-zero, and error lines (repeats counted once)."""
    started, died, errors = {}, [], {}
    for line in _ANSI.sub("", text).splitlines():
        if m := _STARTED.search(line):
            started[int(m.group(2))] = m.group(1)
        if m := _DIED.search(line):
            died.append({"process": m.group(1), "pid": int(m.group(2)), "exit_code": int(m.group(3))})
        elif _ERROR.search(line):
            key = re.sub(r"\[\d+\.\d+\]|\d+", "#", line)
            errors.setdefault(key, [line.strip()[:300], 0])[1] += 1
    return {"started": started, "died": died,
            "errors": [line if n == 1 else f"{line} (x{n})" for line, n in list(errors.values())[:_MAX_ERRORS]],
            "error_count": sum(n for _l, n in errors.values())}


def _alive(session, pids):
    """Live processes in the launch's session, or among the pids it reported: ``{pid: command}``."""
    out = {}
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            with open(f"/proc/{pid}/stat") as f:
                state = f.read().rsplit(")", 1)[1].split()[0]
            if state != "Z" and (os.getsid(pid) == session or pid in pids):
                with open(f"/proc/{pid}/cmdline", "rb") as f:
                    out[pid] = f.read().replace(b"\0", b" ").decode(errors="replace").strip()[:160]
        except OSError:
            continue
    return out


class _Launch:
    """One ``ros2 launch`` in its own session, logging to a file, with default SIGINT so Ctrl-C is a real test."""

    def __init__(self, package, launch_file, args, log_path):
        ws, status = source_local_ws()
        source = f"source {shlex.quote(ws)} && " if status == "found" else ""
        self.log_path = log_path
        with open(log_path, "wb") as log:
            self.proc = subprocess.Popen(
                ["bash", "-c", source + 'exec ros2 launch "$@"', "bash", package, launch_file, *args],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                env=dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_LOGGING_BUFFERED_STREAM="0"),
                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))

    def read(self):
        with open(self.log_path, errors="replace") as f:
            return parse_log(f.read())

    def stop(self, timeout):
        """SIGINT, then SIGTERM, then SIGKILL. Returns what was needed and what survived the polite signals."""
        pids = set(self.read()["started"])
        used, start, left = [], time.monotonic(), {}
        for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 3.0)):
            self.proc.poll()
            alive = _alive(self.proc.pid, pids)
            if not alive:
                break
            if sig == signal.SIGKILL:
                left = alive
            used.append(sig.name)
            if sig == signal.SIGINT and self.proc.poll() is None:
                self.proc.send_signal(sig)   # as Ctrl-C reaches launch, which forwards it to its processes
            else:
                for pid in alive:
                    try:
                        os.kill(pid, sig)
                    except OSError:
                        pass
            end = time.monotonic() + wait
            while time.monotonic() < end and (self.proc.poll() is None or _alive(self.proc.pid, pids)):
                time.sleep(0.2)
        return {"signals": used, "seconds": round(time.monotonic() - start, 1), "exit_code": self.proc.poll(),
                "left_running": [{"pid": p, "command": c} for p, c in left.items()]}


def _wait_ready(launch, node, timeout, settle, required):
    """Ready: processes started, every required node present, and the node list unchanged for *settle* seconds."""
    import rclpy
    begin = changed = time.monotonic()
    before = seen = {f"{ns.rstrip('/')}/{n}" for n, ns in node.get_node_names_and_namespaces()}
    while time.monotonic() - begin < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = {f"{ns.rstrip('/')}/{n}" for n, ns in node.get_node_names_and_namespaces()}
        if now != seen:
            seen, changed = now, time.monotonic()
        if launch.proc.poll() is not None:
            return False, "the launch exited by itself", sorted(now - before)
        missing = [r for r in required if "/" + r.lstrip("/") not in now]
        if launch.read()["started"] and not missing and time.monotonic() - changed >= settle:
            return True, None, sorted(now - before)
    missing = [r for r in required if "/" + r.lstrip("/") not in seen]
    why = f"required nodes missing: {', '.join(missing)}" if missing else "the node list did not settle"
    return False, why, sorted(seen - before)


def _bad_case(args, launch_args, log_path):
    """A bad argument list must end the launch by itself without starting any process."""
    launch = _Launch(args.package, args.launch_file, launch_args, log_path)
    try:
        end = time.monotonic() + args.bad_timeout
        while time.monotonic() < end and launch.proc.poll() is None and not launch.read()["started"]:
            time.sleep(0.1)
        exited = launch.proc.poll() is not None
    finally:
        stop = launch.stop(args.shutdown_timeout)
    log = launch.read()
    return {"args": launch_args, "ok": exited and not log["started"], "exited_by_itself": exited,
            "processes_started": sorted(log["started"].values()), "errors": log["errors"][:3],
            "left_running": stop["left_running"], "log": log_path}


def cmd_launch_test(args):
    from ros2skill.process.launch import _find_duplicate_launch

    running = _find_duplicate_launch(args.package, args.launch_file)
    if running:
        return output({"error": f"{args.launch_file} is already running in session '{running}': stop it before testing it"})

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)   # the finally blocks below must stop the launch
    ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
    stem = str(ARTIFACTS_DIR / f"launch_test_{int(time.time())}")
    report = {"package": args.package, "launch_file": args.launch_file, "ok": True}
    try:
        bad = [_bad_case(args, shlex.split(b), f"{stem}_bad{i}.log") for i, b in enumerate(args.bad or [], 1)]
        if bad:
            report["bad_args"] = bad
            report["ok"] = all(b["ok"] and not b["left_running"] for b in bad)
        if not args.bad_only:
            sys.argv = sys.argv[:1]   # rclpy would read the launch's name:=value arguments as remaps of this node
            with ros2_context():
                node = ROS2CLI("skill_launch_test")
                launch = _Launch(args.package, args.launch_file, list(args.args or []), f"{stem}.log")
                try:
                    begin = time.monotonic()
                    ready, why, nodes = _wait_ready(launch, node, args.ready_timeout, args.settle, args.require_node or [])
                    ready_s = round(time.monotonic() - begin, 1)
                    if ready and args.hold:
                        time.sleep(args.hold)
                    running_log = launch.read()
                finally:
                    stop = launch.stop(args.shutdown_timeout)
            log = launch.read()
            report.update(ready=ready, ready_after_s=ready_s, not_ready_because=why, args=list(args.args or []),
                          processes_started=len(log["started"]), new_nodes=len(nodes), died=log["died"],
                          errors=running_log["errors"], errors_during_shutdown=log["error_count"] - running_log["error_count"],
                          shutdown_errors=[e for e in log["errors"] if e not in running_log["errors"]][:5],
                          shutdown=stop, log=launch.log_path)
            report["ok"] = report["ok"] and ready and not log["died"] and not stop["left_running"]
    except KeyboardInterrupt:
        report.update(ok=False, cancelled=True)
    output(report)

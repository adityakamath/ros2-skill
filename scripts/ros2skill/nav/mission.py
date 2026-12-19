#!/usr/bin/env python3
"""File-backed Nav2 mission runner for pause/resume/cancel control.

This runner executes a mission spec stored in a JSON state file. The CLI
creates the state file and spawns this process detached; pause/resume/cancel
commands update the same file. If the state file disappears or becomes
unreadable while a mission is active, the runner fails closed by calling
Nav2 cancel and sending a zero-velocity burst.
"""

import argparse
import copy
import io
import json
import os
import pathlib
import signal
import sys
import time
import uuid
from contextlib import redirect_stdout
from datetime import datetime, timezone
from types import SimpleNamespace
from ros2skill.paths import SKILL_ROOT

_SKILL_ROOT = SKILL_ROOT
_MISSION_DIR = _SKILL_ROOT / ".artifacts" / "missions"


def _now():
    return datetime.now(timezone.utc).isoformat()


def _mission_path(mission_id: str) -> pathlib.Path:
    _MISSION_DIR.mkdir(parents=True, exist_ok=True)
    safe_id = "".join(ch for ch in mission_id if ch.isalnum() or ch in ("-", "_")) or "mission"
    return _MISSION_DIR / f"{safe_id}.json"


def load_state(mission_id: str):
    path = _mission_path(mission_id)
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def save_state(state):
    path = _mission_path(state["mission_id"])
    state = copy.deepcopy(state)
    state["updated_at"] = _now()
    path.write_text(json.dumps(state, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return path


def _capture_output(func, args):
    buf = io.StringIO()
    with redirect_stdout(buf):
        try:
            func(args)
        except SystemExit:   # a command that prints an error ends the process: the error is in the output, the mission goes on to fail
            pass
        except Exception as exc:   # a step must fail the mission with a reason, never kill the runner and leave it "running"
            buf.write(json.dumps({"error": f"{type(exc).__name__}: {exc}"}) + "\n")
    text = buf.getvalue().strip()
    if not text:
        return {}
    for candidate in (text, text.splitlines()[-1], text[text.find("{"):]):
        try:
            return json.loads(candidate)
        except ValueError:
            pass
    return {"error": f"unreadable step result: {text[-300:]}"}


def _is_success(result):
    if not isinstance(result, dict):
        return False
    if "error" in result:
        return False
    if "success" in result:
        return bool(result["success"])
    if result.get("blocked"):
        return False
    return True


class _Paused(KeyboardInterrupt):
    """``mission pause`` interrupts the step like a cancel (its cleanup cancels the goal), but the mission goes on."""


_in_step = False


def _on_pause(signum, frame):
    if _in_step:
        raise _Paused()


def _remaining(step, elapsed_s, turned_deg):
    """The part of an interrupted step still to do. A goal is simply sent again; timed and relative moves are not repeated."""
    kind, rest = (step.get("type") or "").strip().lower(), dict(step)
    if kind == "move_timed" and rest.get("duration") is not None:
        rest["duration"] = max(0.0, float(rest["duration"]) - elapsed_s)
    elif kind == "rotate" and rest.get("degrees") is not None and turned_deg is not None:
        rest["degrees"] = round(float(rest["degrees"]) - turned_deg, 1)
    return rest


def _yaw_now():
    try:
        from ros2skill.core.utils import ROS2CLI, ros2_context
        from ros2skill.nav.nav2 import _odom_pose
        with ros2_context():
            pose = _odom_pose(ROS2CLI())
        return pose[2] if pose else None
    except Exception:
        return None


def _turned(before, after, asked):
    if before is None or after is None:
        return None
    turned = (after - before + 180.0) % 360.0 - 180.0
    longer = turned + 360.0 * (1 if asked > 0 else -1)   # a turn past half a circle reads as the other way round
    return longer if turned * asked < 0 and abs(longer) <= abs(asked) else turned


def uninterruptible():
    from ros2skill.core.utils import uninterruptible as _u  # noqa: PLC0415
    return _u()


def _mission_fail_safe(mission_id: str, reason: str):
    from ros2skill.nav.nav2 import cmd_nav2_cancel  # noqa: PLC0415

    try:
        cancel_args = SimpleNamespace(action="/navigate_to_pose", timeout=5.0)
        _capture_output(cmd_nav2_cancel, cancel_args)
    except Exception:
        pass

    state = load_state(mission_id)
    if state:
        state["status"] = "failed"
        state["failure_reason"] = reason
        save_state(state)


def _wait_for_resume(mission_id: str, poll_interval: float = 0.25):
    while True:
        state = load_state(mission_id)
        if state is None:
            _mission_fail_safe(mission_id, "mission state vanished")
            return None
        status = state.get("status", "")
        if status == "paused":
            time.sleep(poll_interval)
            continue
        if status == "canceling":
            return state
        return state


def _step_defaults(step_type):
    """The command's own argparse defaults for a step type (``go`` -> ``nav2 go``), so a step only needs the keys it changes."""
    try:
        import argparse

        import ros2_cli
        parser = ros2_cli.build_parser()
        for action in parser._actions:   # walk down: top-level command nav2, then its subcommand (map_load -> map load)
            if isinstance(action, argparse._SubParsersAction):
                node = action.choices["nav2"]
                break
        for part in step_type.replace("_", "-").split("-") if step_type in ("map_load", "mode_set") else [step_type.replace("_", "-")]:
            sub = next(a for a in node._actions if isinstance(a, argparse._SubParsersAction))
            node = sub.choices[part]
        return {a.dest: a.default for a in node._actions if a.dest not in ("help", argparse.SUPPRESS) and a.default is not argparse.SUPPRESS}
    except Exception:
        return {}


def _build_step_args(step):
    step_type = (step.get("type") or "").strip().lower()
    base = dict(step)
    base.pop("type", None)
    return step_type, SimpleNamespace(**{**_step_defaults(step_type), **base})


def _step_handlers():
    from ros2skill.nav.nav2 import (
        cmd_nav2_costmap_clear, cmd_nav2_go, cmd_nav2_initial_pose,
        cmd_nav2_localize, cmd_nav2_map_load, cmd_nav2_mode_set,
        cmd_nav2_move_timed, cmd_nav2_rotate,
    )

    return {
        "go": cmd_nav2_go,
        "rotate": cmd_nav2_rotate,
        "move_timed": cmd_nav2_move_timed,
        "initial_pose": cmd_nav2_initial_pose,
        "localize": cmd_nav2_localize,
        "costmap_clear": cmd_nav2_costmap_clear,
        "map_load": cmd_nav2_map_load,
        "mode_set": cmd_nav2_mode_set,
    }


def run_mission(mission_id: str):
    state = load_state(mission_id)
    if state is None:
        return 1

    if state.get("status") != "paused":
        state["status"] = "running"
    state["runner_pid"] = os.getpid()
    state.setdefault("history", [])
    save_state(state)

    handlers = _step_handlers()
    steps = list(state.get("steps", []))

    for index, step in enumerate(steps):
        while True:   # again after a pause, with what is left of the step
            state = _wait_for_resume(mission_id)
            if state is None:
                return 1
            if state.get("status") == "canceling":
                _mission_fail_safe(mission_id, "mission canceled")
                return 2

            handler = handlers.get((step.get("type") or "").strip().lower())
            if handler is None:
                state = load_state(mission_id) or state
                state["status"] = "failed"
                state["failure_reason"] = f"unknown step type: {step.get('type')}"
                save_state(state)
                return 1

            state = load_state(mission_id) or state
            state["current_step"] = index
            state["current_step_type"] = step.get("type")
            save_state(state)

            global _in_step
            turning = (step.get("type") or "").strip().lower() == "rotate"
            yaw, started = _yaw_now() if turning else None, time.monotonic()
            try:
                _in_step = True
                try:
                    result = _capture_output(handler, _build_step_args(step)[1])
                finally:
                    _in_step = False
            except _Paused:
                turned = _turned(yaw, _yaw_now(), float(step.get("degrees") or 0)) if turning else None
                step = _remaining(step, time.monotonic() - started, turned)
                continue
            except KeyboardInterrupt:  # `mission cancel` signals the runner: the step's own cleanup has cancelled the goal
                with uninterruptible():
                    _mission_fail_safe(mission_id, "mission canceled")
                return 2
            break
        state = load_state(mission_id) or state
        state.setdefault("history", []).append({
            "index": index,
            "type": step.get("type"),
            "result": result,
            "ok": _is_success(result),
        })
        save_state(state)

        if not _is_success(result):
            state["status"] = "failed"
            state["failure_reason"] = result.get("error") or f"step {index} failed"
            save_state(state)
            return 1

    state = load_state(mission_id) or state
    state["status"] = "completed"
    save_state(state)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="Run a file-backed Nav2 mission")
    parser.add_argument("--mission-id", required=True)
    args = parser.parse_args(argv)
    signal.signal(signal.SIGINT, signal.default_int_handler)  # both unwind like Ctrl-C, also between steps
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGUSR1, _on_pause)
    try:
        return run_mission(args.mission_id)
    except KeyboardInterrupt:
        with uninterruptible():
            _mission_fail_safe(args.mission_id, "mission canceled")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
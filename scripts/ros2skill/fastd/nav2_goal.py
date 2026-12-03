#!/usr/bin/env python3
"""``nav2 rotate`` and ``nav2 go`` hosted by the fast daemon (client side: ``fastd.motion.try_nav2_goal``).

Starting a Nav2 goal from a fresh process costs about 1.6 s before anything is sent, 0.85 s of it importing
``nav2_msgs.action``. The daemon has that loaded, a node of its own and an action client already matched to the server,
and runs the very same ``rotate_run`` / ``navigate_run`` the command runs in-process. Halting is the move contract: the
goal is followed only while the client's socket is open and no cancel is set (Ctrl-C, ``kill``, ``stop`` and ``estop``
all end it); the interrupt path cancels the Nav2 goal and zeroes the base.
"""

from ros2skill.fastd import host

_NODE = []   # the kept node, created on first use; spun inline by the request thread (never by an executor)


def _kept_node():
    if not _NODE:
        from rclpy.node import Node
        _NODE.append(Node("skill_fastd_nav2"))
    return _NODE[0]


def run_nav2_goal(node, params, conn=None, tf_buffer=None):
    from ros2skill.core.utils import _ensure_rclpy
    from ros2skill.nav import nav2

    _ensure_rclpy()   # the helpers spin through the utils module's rclpy handle, which a command's context normally sets

    if not host._MOVE_LOCK.acquire(blocking=False):
        return {"error": "another move is already running in the fast daemon", "blocked": True}
    try:
        host._CANCEL.clear()
        kind, kept = params["kind"], _kept_node()
        cancelled = lambda: host._CANCEL.is_set() or host._client_gone(conn)   # noqa: E731
        try:
            if kind == "rotate":
                return nav2.rotate_run(kept, params, cancelled=cancelled)
            if kind == "go":
                return nav2.navigate_run(kept, params, cancelled=cancelled)
            return {"fallback": True}
        except KeyboardInterrupt:   # the interrupt path has already cancelled the goal and zeroed the base
            return {"success": False, "cancelled": True, "error": "interrupted: goal cancelled, velocity zeroed"}
        except Exception as exc:
            return {"error": str(exc)}
    finally:
        host._MOVE_LOCK.release()

#!/usr/bin/env python3
"""Read-only commands answered by the fast daemon before their (rclpy-importing) modules are loaded.

Loading ``ros2skill.ros.topic`` or ``service`` costs 0.3-0.8 s of imports, more than the daemon needs to answer.
``serve`` is called from ``fastd.motion.try_serve``, ahead of the handler import; it returns the command's result,
or None to let the normal handler run (daemon down, an error, or options the daemon does not cover).
Keep this module light: no rclpy, no ROS message imports.
"""

import json

from ros2skill.core.utils import try_fastd


def _ok(resp):
    return resp if isinstance(resp, dict) and "error" not in resp else None


def _topics_list(args):
    resp = _ok(try_fastd("list_topics", {}))
    if resp is None:
        return None
    limit = getattr(args, "limit", 0) or 0
    if limit > 0 and resp["count"] > limit:
        return {"topics": resp["topics"][:limit], "types": resp["types"][:limit], "count": limit,
                "total": resp["count"], "truncated": True}
    return resp


def _topics_type(args):
    return _ok(try_fastd("topic_type", {"topic_name": args.topic}))


def _topics_details(args):
    return _ok(try_fastd("topic_details", {"topic_name": args.topic}))


def _topics_subscribe(args):
    if args.duration or getattr(args, "throttle_rate_ms", None) is not None or getattr(args, "max_bytes", None) is not None:
        return None
    resp = try_fastd("subscribe_once", {"topic": args.topic, "timeout": args.timeout, "msg_type": args.msg_type},
                     timeout=args.timeout + 2.0)
    if resp is None:
        return None
    return resp if "error" in resp else {"msg": resp["msg"]}


def _services_list(args):
    return _ok(try_fastd("list_services", {}))


def _services_type(args):
    return _ok(try_fastd("service_type", {"service_name": args.service}))


def _services_details(args):
    return _ok(try_fastd("service_details", {"service_name": args.service}))


def _services_call(args):
    if getattr(args, "retries", 1) != 1:
        return None
    if getattr(args, "extra_request", None) is not None:
        service_type, request_json = args.request, args.extra_request
    else:
        service_type, request_json = None, args.request
    try:
        request_data = json.loads(request_json)
    except (ValueError, TypeError):
        return None   # the handler reports the bad JSON
    resp = try_fastd("call_service", {"service_name": args.service, "srv_type": service_type or args.service_type,
                                      "request_data": request_data, "timeout": args.timeout}, timeout=args.timeout + 2.0)
    if resp is None:
        return None
    if "error" in resp:
        return {"service": args.service, "success": False, **resp}
    return {"service": args.service, "success": True, "result": resp["result"]}


def _services_state(args):
    resp = _ok(try_fastd("snapshot", {"only": ["state"], "services": list(args.services)}, timeout=5.0))
    states = (resp or {}).get("service_state")
    if states is None:
        return None
    return {"states": {s: states.get(s) for s in args.services},
            "note": "null means no replayed introspection event (unknown), not false"}


def _actions_list(args):
    resp = _ok(try_fastd("list_topics", {}))
    if resp is None:
        return None
    actions, seen, status_topics = [], set(), set()
    for name in resp.get("topics", []):
        if "/_action/" in name:
            action = name.split("/_action/")[0]
            if action not in seen:
                seen.add(action)
                actions.append(action)
            if name.endswith("/_action/status"):
                status_topics.add(action)
    return {"actions": actions, "count": len(actions),
            "has_active_goals": {a: (None if a in status_topics else False) for a in actions}}


def _tf_list(args):
    resp = _ok(try_fastd("tf_frames", {}))
    return resp if resp and resp["frames"] else None


def _params_list(args):
    name = args.node.split(":", 1)[0]
    resp = try_fastd("list_parameters", {"node_name": name if name.startswith("/") else "/" + name, "timeout": args.timeout},
                     timeout=args.timeout + 2.0)
    if resp is None or getattr(args, "retries", 1) != 1:
        return None
    return resp   # an error reply (no such node ...) is the answer too, in the same shape the handler gives


def _nav2_status(args):
    return _ok(try_fastd("nav2_status", {"timeout": args.timeout}, timeout=args.timeout + 4.0))


def _lifecycle_nodes(args):
    resp = _ok(try_fastd("list_services", {}))
    if resp is None:
        return None
    managed = sorted(name[:-len("/get_state")] for name, kind in zip(resp["services"], resp["types"])
                     if kind == "lifecycle_msgs/srv/GetState" and name.endswith("/get_state") and len(name) > len("/get_state"))
    return {"managed_nodes": managed, "count": len(managed)}


_TABLE = {
    ("tf", "list"): _tf_list,
    ("params", "list"): _params_list,
    ("nav2", "status"): _nav2_status,
    ("lifecycle", "nodes"): _lifecycle_nodes,
    ("topics", "list"): _topics_list,
    ("topics", "type"): _topics_type,
    ("topics", "details"): _topics_details,
    ("topics", "subscribe"): _topics_subscribe,
    ("services", "list"): _services_list,
    ("services", "type"): _services_type,
    ("services", "details"): _services_details,
    ("services", "call"): _services_call,
    ("services", "state"): _services_state,
    ("actions", "list"): _actions_list,
}


def serve(command, sub, args):
    """The result of ``command sub`` from the daemon, or None to run the normal handler."""
    handler = _TABLE.get((command, sub))
    if handler is None:
        return None
    try:
        return handler(args)
    except Exception:   # a fast path must never turn into a failure: the normal handler decides
        return None

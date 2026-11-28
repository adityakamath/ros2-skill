#!/usr/bin/env python3
"""ROS 2 node commands."""

import os
import re
import signal
import subprocess
import time

from ros2_utils import ROS2CLI, output, ros2_context, try_fastd


def _split_node_path(full_name):
    """Split '/namespace/node_name' into (node_name, namespace)."""
    s = full_name.lstrip('/')
    if '/' in s:
        idx = s.rindex('/')
        return s[idx + 1:], '/' + s[:idx]
    return s, '/'


def _ros_remaps(argv):
    """``(target, key, value)`` of each ``-r``/``--remap`` rule inside a ``--ros-args ... --`` section, in order.

    ``target`` is "" for a rule without a ``NODE:`` prefix. Flags outside such a section (``grep -r __node:=x``)
    are not remaps.
    """
    rules, in_ros = [], False
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg == "--ros-args":
            in_ros = True
        elif arg == "--":
            in_ros = False
        elif in_ros and arg in ("-r", "--remap") and i + 1 < len(argv) and ":=" in argv[i + 1]:
            lhs, value = argv[i + 1].split(":=", 1)
            target, _, key = lhs.rpartition(":")
            rules.append((target, key, value))
            i += 1
        i += 1
    return rules


def _is_node_process(argv, node_name, namespace, prefixes):
    """True if the process command line *argv* belongs to the node *namespace*/*node_name*.

    Follows rcl's remapping, checked against rcl itself: the FIRST applicable rule wins; a
    ``__node``/``__name`` rule applies when its target is empty or the name the node was created with
    (taken to be the executable's name); a ``__ns`` rule applies when its target is empty or the node's
    final name; the namespace is "/" without one. A name rule aimed at any other name is ambiguous (it may be
    the node's real original name, which the command line does not show), so such a process never matches: a
    miss is safe, signalling the wrong node is not. A node that was not renamed must run an executable named
    like the node and be recognisably ROS (``--ros-args``, or installed under ``<prefix>/lib/<package>/``).
    Never matches on substrings.
    """
    exe = argv[0] if argv else ""
    if re.fullmatch(r"python[\d.]*", os.path.basename(exe)) and len(argv) > 1:  # python3 [-u] <script>
        exe = next((a for a in argv[1:] if not a.startswith("-")), "")
    original = os.path.basename(exe)
    rules = _ros_remaps(argv)
    name_rules = [(t, v) for t, k, v in rules if k in ("__node", "__name")]
    if any(t not in ("", original) for t, _v in name_rules):
        return False  # aimed at a name the node may have been created with, which the command line does not show
    renamed = name_rules[0][1] if name_rules else None
    final = original if renamed is None else renamed
    if final != node_name:
        return False
    ns = next(("/" + v.strip("/") for t, k, v in rules if k == "__ns" and t in ("", final)), "/")
    if ns != namespace:
        return False
    if renamed is not None:
        return True
    lib_dir = os.path.dirname(os.path.dirname(exe))
    return "--ros-args" in argv or any(lib_dir == os.path.join(p, "lib") for p in prefixes)


def _ament_prefixes(environ_text):
    return [p.rstrip("/") for p in environ_text.split(os.pathsep) if p]


def _process_prefixes(proc_root, entry):
    """AMENT_PREFIX_PATH of the process itself (its /proc environ), or [] when it cannot be read."""
    try:
        with open(os.path.join(proc_root, entry, "environ"), "rb") as f:
            for item in f.read().split(b"\0"):
                if item.startswith(b"AMENT_PREFIX_PATH="):
                    return _ament_prefixes(item.split(b"=", 1)[1].decode(errors="replace"))
    except OSError:
        pass
    return []


def _find_node_pids(node_name, namespace, proc_root="/proc"):
    """PIDs of the processes running the node, found by scanning /proc (the pkill
    binary was found to hang in this environment). A node that sets its name or
    namespace only in code, or runs inside a component container, is not found.
    An un-remapped node is recognised by its install prefix: the process's own
    AMENT_PREFIX_PATH when readable, else this CLI's.
    """
    own = _ament_prefixes(os.environ.get("AMENT_PREFIX_PATH", ""))
    try:
        entries = os.listdir(proc_root)
    except OSError:
        return []
    pids = []
    for entry in entries:
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        try:
            with open(os.path.join(proc_root, entry, "cmdline"), "rb") as f:
                argv = f.read().decode(errors="replace").rstrip("\0").split("\0")
        except OSError:
            continue
        if _is_node_process(argv, node_name, namespace, _process_prefixes(proc_root, entry) + own):
            pids.append(int(entry))
    return pids


def _signal_pids(pids, sig):
    """Send *sig* to each PID; return those that accepted it."""
    signaled = []
    for pid in pids:
        try:
            os.kill(pid, sig)
            signaled.append(pid)
        except OSError:
            pass
    return signaled


def _pids_alive(pids):
    """The PIDs that still exist (signal 0 delivers nothing; it only probes)."""
    return _signal_pids(pids, 0)


def _node_in_graph(full_name, wait_gone=0.0):
    """True if *full_name* is in the ROS graph; with *wait_gone*, poll up to that many seconds for it to leave.

    Uses the fast daemon when it is up, else one rclpy node. Returns None when the graph cannot be read.
    """
    deadline = time.time() + wait_gone
    try:
        daemon_up = try_fastd("list_nodes", {}) is not None
        if daemon_up:
            while True:
                names = (try_fastd("list_nodes", {}) or {}).get("nodes", [])
                if full_name not in names or time.time() >= deadline:
                    return full_name in names
                time.sleep(0.2)
        with ros2_context():
            cli = ROS2CLI()
            while True:
                names = [f"{ns.rstrip('/')}/{n}" for n, ns in cli.get_node_names_and_namespaces()]
                if full_name not in names or time.time() >= deadline:
                    return full_name in names
                time.sleep(0.3)
    except Exception:
        return None


def cmd_nodes_list(args):
    # Fast path: persistent daemon, no rclpy.init() for this call at all.
    daemon_resp = try_fastd("list_nodes", {})
    if daemon_resp is not None:
        return output(daemon_resp)

    try:
        with ros2_context():
            node = ROS2CLI()
            node_info = node.get_node_names_and_namespaces()
        names = [f"{ns.rstrip('/')}/{n}" for n, ns in node_info]
        output({"nodes": names, "count": len(names)})
    except Exception as e:
        output({"error": str(e)})


def cmd_nodes_details(args):
    # Fast path: persistent daemon, no rclpy.init() for this call at all.
    daemon_resp = try_fastd("node_details", {"node": args.node})
    if daemon_resp is not None:
        return output(daemon_resp)

    try:
        with ros2_context():
            node = ROS2CLI()
            node_name, namespace = _split_node_path(args.node)
            publishers = node.get_publisher_names_and_types_by_node(node_name, namespace)
            subscribers = node.get_subscriber_names_and_types_by_node(node_name, namespace)
            services = node.get_service_names_and_types_by_node(node_name, namespace)
            result = {
                "node": args.node,
                "publishers": [topic for topic, _ in publishers],
                "subscribers": [topic for topic, _ in subscribers],
                "services": [svc for svc, _ in services],
            }
            try:
                result["action_servers"] = [
                    name for name, _ in
                    node.get_action_server_names_and_types_by_node(node_name, namespace)
                ]
                result["action_clients"] = [
                    name for name, _ in
                    node.get_action_client_names_and_types_by_node(node_name, namespace)
                ]
            except AttributeError:
                result["action_servers"] = []
                result["action_clients"] = []
        output(result)
    except Exception as e:
        output({"error": str(e)})


def cmd_nodes_kill(args):
    """Terminate a running ROS 2 node.

    Attempts graceful lifecycle shutdown first; falls back to signalling the
    process whose node name and namespace match exactly. Requires ``--confirm``
    as a safety gate.
    """
    if not getattr(args, "confirm", False):
        return output({
            "error": "Safety gate: --confirm is required to kill a node",
            "hint": f"Re-run with: nodes kill {args.node} --confirm",
        })

    target = args.node.strip().rstrip("/")
    node_name, namespace = _split_node_path(target)
    if not node_name:
        return output({"error": f"'{args.node}' is not a node name", "hint": "Give the node as /name or /namespace/name"})
    full_name = target if target.startswith("/") else f"/{target}"
    timeout = getattr(args, "timeout", 10.0)
    # Most nodes are NOT lifecycle-managed, so this is a quick probe, not
    # a real wait. Previously this used the full --timeout (default 10s)
    # for the external `ros2 lifecycle set` subprocess, so killing a
    # plain node ate up to 10s just to discover it has no /change_state
    # service before falling through to the process kill.
    probe_timeout = min(timeout, 2.0)

    method = None
    killed = False

    # 1. Graceful: lifecycle shutdown via ros2 CLI subprocess (short probe)
    try:
        r = subprocess.run(
            ["ros2", "lifecycle", "set", full_name, "shutdown"],
            capture_output=True, text=True, timeout=probe_timeout,
        )
        if r.returncode == 0:
            method = "lifecycle_shutdown"
            killed = True
    except (subprocess.TimeoutExpired, FileNotFoundError):
        pass

    # 2. Fallback: signal the node's own process (exact match, see
    # _is_node_process). SIGTERM first, then SIGKILL for anything still
    # alive a moment later.
    if not killed:
        found = _find_node_pids(node_name, namespace)
        if not found:
            still_there = _node_in_graph(full_name)
            if still_there is False:  # nothing to kill because it already exited: not an error
                return output({"killed": False, "node": full_name, "node_gone": True,
                               "message": "the node is not running (already gone from the graph)"})
            return output({
                "killed": False,
                "node": full_name,
                "node_gone": False if still_there else None,
                "error": "Could not kill node: lifecycle shutdown failed and no process "
                         "matches this node name and namespace exactly",
                "hint": "Stop it through its session (launch kill / run kill / component kill), "
                        "or unload it from its container (component unload)",
            })
        matched_pids = _signal_pids(found, signal.SIGTERM)
        if not matched_pids:
            return output({
                "killed": False,
                "node": full_name,
                "matched_pids": found,
                "error": f"Found the node's process {found} but could not signal it (permission denied?)",
                "hint": "It probably runs as another user: stop it as that user (or with sudo), or through its launch session",
            })
        time.sleep(0.3)
        _signal_pids(_pids_alive(matched_pids), signal.SIGKILL)
        killed = True
        method = "kill_by_name"

    # 3. Verify the node left the graph (up to 3 s).
    node_gone = _node_in_graph(full_name, wait_gone=3.0) is False

    return output({
        "killed": killed,
        "node": full_name,
        "method": method,
        "node_gone": node_gone,
    })


if __name__ == "__main__":
    import sys
    _mod = os.path.basename(__file__)
    _cli = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ros2_cli.py")
    print(
        f"[ros2-skill] '{_mod}' is an internal module — do not run it directly.\n"
        "Use the main entry point:\n"
        f"  python3 {_cli} <command> [subcommand] [args]\n"
        f"See all commands:  python3 {_cli} --help",
        file=sys.stderr,
    )
    sys.exit(1)

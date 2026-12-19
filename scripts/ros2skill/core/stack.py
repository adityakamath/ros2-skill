#!/usr/bin/env python3
"""`doctor stack`: lifecycle states, topic rates, the TF tree and duplicate node names in one read-only call."""

import collections
import time

from ros2skill.core.utils import ROS2CLI, get_msg_type, output, ros2_context


def tf_report(parents):
    """*parents* maps each child frame to the set of parents seen publishing it."""
    every = set().union(*parents.values()) if parents else set()
    return {"frames": len(every | set(parents)), "roots": sorted(every - set(parents)),
            "multiple_parents": {c: sorted(p) for c, p in sorted(parents.items()) if len(p) > 1}}


def duplicate_names(nodes):
    """Full names that more than one node uses, from ``(name, namespace)`` pairs."""
    counts = collections.Counter(f"{ns.rstrip('/')}/{name}" for name, ns in nodes)
    return sorted(n for n, c in counts.items() if c > 1)


def problems_of(report):
    out = [f"{n} is {s}" for n, s in report["lifecycle"].items() if s != "active"]
    out += [f"no messages on {t}" for t, hz in report["rates_hz"].items() if not hz]
    tf = report["tf"]
    if not tf["frames"]:
        out.append("no TF received")
    elif len(tf["roots"]) > 1:
        out.append(f"TF has {len(tf['roots'])} roots: {', '.join(tf['roots'])}")
    out += [f"frame {c} has parents {', '.join(p)}" for c, p in tf["multiple_parents"].items()]
    out += [f"duplicate node name {n}" for n in report["duplicate_nodes"]]
    return out


def _default_topics():
    from ros2skill.motion.core import filtered_odom_of, odom_topic_of
    from ros2skill.profile.profile import load_profile_summary
    s = load_profile_summary(readonly=True) or {}
    topics = [s.get("lidar_scan_topic"), filtered_odom_of(s), odom_topic_of(s), "/joint_states"]
    conditional = s.get("conditional_controllers") or {}
    topics += [e.get("topic") for e in s.get("imu_topics") or [] if e.get("controller") not in conditional]
    return list(dict.fromkeys(t for t in topics if t))


def cmd_doctor_stack(args):
    try:
        import rclpy
        from lifecycle_msgs.srv import GetState
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from tf2_msgs.msg import TFMessage

        topics = ["/" + t.lstrip("/") for t in args.topics or _default_topics()]
        with ros2_context():
            node = ROS2CLI("skill_stack_check")
            parents, stamps, subscribed = collections.defaultdict(set), collections.defaultdict(list), set()

            def on_tf(msg):
                for t in msg.transforms:
                    parents[t.child_frame_id].add(t.header.frame_id)

            node.create_subscription(TFMessage, "/tf", on_tf, QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
            node.create_subscription(TFMessage, "/tf_static", on_tf,
                                     QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

            def subscribe():
                types = dict(node.get_topic_names_and_types())
                for topic in topics:
                    cls = get_msg_type(types[topic][0]) if topic in types and topic not in subscribed else None
                    if cls:
                        subscribed.add(topic)
                        node.create_subscription(cls, topic, lambda _m, t=topic: stamps[t].append(time.monotonic()),
                                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)

            def spin(seconds):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.02)

            spin(1.0)  # discovery
            subscribe()
            managed = {name[:-len("/get_state")]: node.create_client(GetState, name)
                       for name, types in node.get_service_names_and_types()
                       if name.endswith("/get_state") and "lifecycle_msgs/srv/GetState" in types
                       and not name.endswith("_rclcpp_node/get_state")}   # Nav2 helper nodes: not part of the stack
            futures = {}
            end = time.monotonic() + args.window
            while time.monotonic() < end:
                for name, client in managed.items():
                    if name not in futures and client.service_is_ready():
                        futures[name] = client.call_async(GetState.Request())
                spin(0.1)
            rates = {}
            for topic in topics:
                s = stamps.get(topic, [])
                rates[topic] = round((len(s) - 1) / (s[-1] - s[0]), 1) if len(s) > 1 and s[-1] > s[0] else None
            report = {
                "lifecycle": {n: (futures[n].result().current_state.label if n in futures and futures[n].done() else "no answer")
                              for n in sorted(managed)},
                "rates_hz": rates, "tf": tf_report(parents),
                "duplicate_nodes": duplicate_names(node.get_node_names_and_namespaces()),
                "nodes": len(node.get_node_names_and_namespaces()), "window_s": args.window,
            }
        problems = problems_of(report)
        output(dict({"ok": not problems, "problems": problems}, **report))
    except Exception as e:
        output({"error": str(e)})

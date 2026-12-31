#!/usr/bin/env python3
"""Robot-specific facts from config YAML that the generic profile scan doesn't capture.

Pure functions (no ROS, no I/O besides the injected ``load_yaml``). Each key is omitted when the
robot's configs don't declare it:

- ``estop_config``: idempotent SetBool e-stop service from a toggle config (``bool_toggle_node`` style)
- ``robot_services``: services bound to joystick buttons (record_waypoint, save_map, ...)
- ``velocity_chain``: twist-switch inputs/output and the mode service
- ``hardware_fitted``: boolean switches from a ``hardware.yaml``
- ``launch_managers`` and ``graph_services``: ``ros2_launch_manager`` style nodes and other std_srvs services found in the live graph (see ``graph_extras``)
- ``battery_config``: ``min_operating_voltage_v``, the pack voltage below which motion is refused (from a battery params file)
"""

import pathlib

_ESTOP_NAMES = ("emergency_stop", "estop", "e_stop")


def _slash(name):
    return name if name.startswith("/") else "/" + name


def _params_blocks(data):
    """Yield every ``ros__parameters`` dict in a parsed ROS params YAML."""
    if isinstance(data, dict):
        for key, value in data.items():
            if key == "ros__parameters" and isinstance(value, dict):
                yield value
            else:
                yield from _params_blocks(value)


def extract_robot_config(yaml_files, load_yaml):
    out = {}
    toggles, services, chain = {}, {}, {}
    teleop, scales = None, {}
    battery = {}
    for path in yaml_files:
        fname = pathlib.Path(path).name
        data = load_yaml(path)
        if not isinstance(data, dict):
            continue
        if fname == "hardware.yaml":
            flags = {k: v for k, v in data.items() if isinstance(v, bool)}
            if flags:
                out["hardware_fitted"] = flags
        for block in _params_blocks(data):
            volts = block.get("min_operating_voltage_v")
            if isinstance(volts, (int, float)) and not isinstance(volts, bool) and volts > 0:
                battery = {"min_operating_voltage_v": float(volts), "source": fname}
            names = block.get("toggles")
            if isinstance(names, list):
                for name in names:
                    cfg = block.get(name)
                    if isinstance(cfg, dict) and cfg.get("target_service"):
                        toggles[str(name)] = {
                            "service": _slash(cfg["target_service"]),
                            "toggle_service": _slash(cfg["trigger_service"]) if cfg.get("trigger_service") else None,
                        }
            for key, value in block.items():
                if isinstance(value, dict) and value.get("type") == "service" and value.get("service_name"):
                    entry = {"service": _slash(value["service_name"]), "type": value.get("interface_type")}
                    if isinstance(value.get("service_request"), dict):
                        entry["request"] = value["service_request"]
                    services[str(key)] = entry
            for key, value in block.items():
                if isinstance(value, dict) and value.get("type") == "topic" and value.get("topic_name") \
                        and isinstance(value.get("axis_mappings"), dict) and teleop is None:
                    teleop = {"config_file": fname, "cmd_vel_topic": _slash(value["topic_name"]),
                              "msg_type": value.get("interface_type")}
                    if value.get("deadman_buttons"):
                        teleop["deadman_buttons"] = value["deadman_buttons"]
                    for axis, name in (("twist-linear-x", "linear_x"), ("twist-linear-y", "linear_y"),
                                       ("twist-angular-z", "angular_z")):
                        scale = (value["axis_mappings"].get(axis) or {}).get("scale")
                        if isinstance(scale, (int, float)) and scale:
                            scales[name] = abs(float(scale))
            if "input_topic_default" in block and "output_topic" in block:
                chain = {"teleop_input": _slash(block["input_topic_default"]),
                         "nav2_input": _slash(block.get("input_topic_switched", "")) if block.get("input_topic_switched") else None,
                         "output": _slash(block["output_topic"])}
    for name, cfg in toggles.items():
        if name in _ESTOP_NAMES:
            out["estop_config"] = {"service_name": cfg["service"], "service_type": "std_srvs/srv/SetBool",
                                   "toggle_service": cfg["toggle_service"], "source": "toggles"}
    if services:
        out["robot_services"] = services
    if chain:
        if "twist_switch" in toggles:
            chain["mode_service"] = toggles["twist_switch"]["service"]  # SetBool: true = Nav2 input, false = teleop input
        out["velocity_chain"] = {k: v for k, v in chain.items() if v}
    if teleop:
        if scales:
            teleop["scales"] = scales
            out["teleop_limits"] = {"sources": [dict(file=teleop["config_file"], **scales)], "binding": dict(scales)}
        out["teleop_config"] = teleop
    if battery:
        out["battery_config"] = battery
    if toggles:
        out["toggles"] = {k: v["service"] for k, v in toggles.items()}
    return out


_STD_SRVS = ("std_srvs/srv/Trigger", "std_srvs/srv/SetBool", "std_srvs/srv/Empty")
_MAX_GRAPH_SERVICES = 60


def _type(types):
    return (types[0] if isinstance(types, (list, tuple)) and types else types) or ""


def graph_extras(services, topics, known=()):
    """Third-party control surfaces seen in the live graph; pure, so it needs no ROS.

    *services* and *topics* map a name to its type (or list of types). *known* holds service names the profile already has.

    - ``launch_managers``: a node that has ``<node>/stop`` (Trigger) and ``<node>/state`` (DiagnosticArray) is a launch manager
      (``ros2_launch_manager``); its ``<node>/<entry>`` SetBool services are the entries.
    - ``graph_services``: every other std_srvs Trigger, SetBool or Empty service, grouped by node (capped).
    """
    services = {n: _type(t) for n, t in services.items()}
    topics = {n: _type(t) for n, t in topics.items()}
    managers = []
    for name, typ in sorted(services.items()):
        prefix = name[: -len("/stop")]
        if (typ != "std_srvs/srv/Trigger" or not name.endswith("/stop") or not prefix
                or topics.get(prefix + "/state") != "diagnostic_msgs/msg/DiagnosticArray"):
            continue
        entries = {n[len(prefix) + 1:]: n for n, t in sorted(services.items())
                   if t == "std_srvs/srv/SetBool" and n.startswith(prefix + "/") and "/" not in n[len(prefix) + 1:]}
        managers.append({"node": prefix, "stop_service": name, "state_topic": prefix + "/state", "entries": entries})
    taken = {n for m in managers for n in (m["stop_service"], *m["entries"].values())} | set(known)
    grouped, count = {}, 0
    for name, typ in sorted(services.items()):
        if typ in _STD_SRVS and name not in taken and count < _MAX_GRAPH_SERVICES:
            grouped.setdefault(name.rsplit("/", 1)[0] or "/", {})[name] = typ
            count += 1
    out = {}
    if managers:
        out["launch_managers"] = managers
    if grouped:
        out["graph_services"] = grouped
    return out


def manager_states(statuses):
    """Entries of a launch manager from the ``status`` list of one ``~/state`` message: ``{entry: {state, group, options}}``.

    Each status is ``{name, hardware_id, message, values: [{key, value}]}`` (``hardware_id`` is ``entry`` for an entry).
    """
    out = {}
    for st in statuses:
        if st.get("hardware_id") != "entry":
            continue
        entry = {"state": st.get("message")}
        options = {}
        for kv in st.get("values") or []:
            key, value = kv.get("key", ""), kv.get("value")
            if key == "group":
                entry["group"] = value
            elif key.startswith("choice:"):
                opt = options.setdefault(key[7:], {"choices": 0})
                opt["choices"] += 1   # only the count: the list changes (new maps) and the state topic always has it
            elif key.startswith("value:"):
                options.setdefault(key[6:], {"choices": 0})["default"] = value
        if options:
            entry["options"] = options
        out[st.get("name")] = entry
    return out

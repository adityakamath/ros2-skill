"""Hold Nav2 to the speed limit set with ``safety set-velocity``: its velocity_smoother gets the same maximum.

The smoother's own values are kept in ``.presets/nav2_speed.json`` and put back when the limit goes."""

import json

from ros2skill.core.safety import load_config
from ros2skill.core.utils import get_srv_type
from ros2skill.paths import SKILL_ROOT

STORE = SKILL_ROOT / ".presets" / "nav2_speed.json"
NODE = "velocity_smoother"
PARAMS = ("max_velocity", "min_velocity")   # [x, y, theta]


def capped(original, linear, angular):
    """The smoother's ``max_velocity``/``min_velocity`` no faster than *linear* (m/s) and *angular* (rad/s)."""
    limits = (linear, linear, angular)
    return {"max_velocity": [min(v, lim) for v, lim in zip(original["max_velocity"], limits)],
            "min_velocity": [max(v, -lim) for v, lim in zip(original["min_velocity"], limits)]}


def _limits(cfg):
    """``(linear, angular)`` asked for, or None when Nav2 keeps its own speeds."""
    vlim = cfg.get("velocity_limits", {})
    if not (cfg.get("enabled", True) and vlim.get("enabled", True) and vlim.get("nav2")):
        return None
    axis = vlim.get("per_axis") or {}
    linear = min(v for v in (vlim.get("linear_max_norm"), axis.get("linear_x_max")) if v is not None)
    angular = min(v for v in (vlim.get("angular_max_norm"), axis.get("angular_z_max")) if v is not None)
    return float(linear), float(angular)


def _call(node, name, request_of, timeout):
    from ros2skill.nav.nav2 import _call_service
    srv = get_srv_type(f"rcl_interfaces/srv/{name}")
    service = f"/{NODE}/{'get' if name.startswith('Get') else 'set'}_parameters"
    response, error = _call_service(node, service, srv, request_of(srv), timeout=timeout)
    if error:
        raise RuntimeError(error)
    return response


def sync_nav2_speed(node, timeout=5.0):
    """Apply or remove the limit on a running Nav2. Returns None when there is nothing to do, else a report."""
    wanted = _limits(load_config())
    try:
        stored = json.loads(STORE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        stored = None
    if wanted is None and stored is None:
        return None
    if NODE not in node.get_node_names():
        return {"applied": False, "reason": f"no {NODE} node: Nav2 speed is not limited"}
    try:
        def read(srv):
            request = srv.Request()
            request.names = list(PARAMS)
            return request

        current = {n: list(v.double_array_value) for n, v in zip(PARAMS, _call(node, "GetParameters", read, timeout).values)}
        if not all(len(current.get(n, [])) == 3 for n in PARAMS):
            return {"applied": False, "reason": f"{NODE} has no readable max_velocity / min_velocity"}
        # Values that differ from what was last written are the stack's own again (restart, or set by hand).
        original = stored["original"] if stored and stored.get("applied") == current else current
        target = capped(original, *wanted) if wanted else original
        if target != current:
            from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

            def write(srv):
                request = srv.Request()
                request.parameters = [Parameter(name=n, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                                                double_array_value=[float(v) for v in target[n]])) for n in PARAMS]
                return request

            refused = [r.reason for r in _call(node, "SetParameters", write, timeout).results if not r.successful]
            if refused:
                return {"applied": False, "reason": f"{NODE} refused the limit: {refused[0]}"}
    except RuntimeError as exc:
        return {"applied": False, "reason": str(exc)}
    if wanted:
        STORE.parent.mkdir(parents=True, exist_ok=True)
        STORE.write_text(json.dumps({"original": original, "applied": target}), encoding="utf-8")
    else:
        STORE.unlink(missing_ok=True)
    return {"applied": True, "max_velocity": target["max_velocity"], "limited": bool(wanted)}

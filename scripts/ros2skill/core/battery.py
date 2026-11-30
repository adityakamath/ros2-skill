#!/usr/bin/env python3
"""BatteryState readings as plain data: parsing and the health summary, shared by ``system battery`` and its fast path.

No ROS imports: the fast daemon path (``fastd.fastpath``) uses this before ``rclpy`` is loaded.
"""

BATTERY_BLOCK_PCT = 15   # built-in motion gate: below this no motion command runs (preflight and direct nav2 commands alike)
BATTERY_BLOCK_VOLTS = 10.8   # second gate, on the measured voltage (3S pack, 3.6 V per cell): the coulomb-counter percentage can drift (33% was shown at the 10.4 V cutoff)

BATTERY_TYPES = {f"sensor_msgs{q}BatteryState" for q in ("/msg/", "/")}

# Numeric code → human-readable name (mirrors BatteryState constants).
_BATTERY_POWER_SUPPLY_STATUS = {
    0: "UNKNOWN", 1: "CHARGING", 2: "DISCHARGING", 3: "NOT_CHARGING", 4: "FULL",
}
_BATTERY_POWER_SUPPLY_HEALTH = {
    0: "UNKNOWN", 1: "GOOD", 2: "OVERHEAT", 3: "DEAD", 4: "OVERVOLTAGE",
    5: "UNSPEC_FAILURE", 6: "COLD", 7: "WATCHDOG_TIMER_EXPIRE", 8: "SAFETY_TIMER_EXPIRE",
}
_BATTERY_POWER_SUPPLY_TECHNOLOGY = {
    0: "UNKNOWN", 1: "NIMH", 2: "LION", 3: "LIPO", 4: "LIFE", 5: "NICD", 6: "LIMN",
}


def nan_to_none(v):
    """Return None for float NaN (which is invalid JSON); pass other values through."""
    if isinstance(v, float) and v != v:
        return None
    return v


def parse_battery_state(msg_dict):
    """Convert a msg_to_dict() BatteryState into a clean summary dict.

    All float fields use NaN to signal 'unmeasured' per the sensor_msgs spec;
    those are converted to null so the output is valid JSON.  percentage is
    scaled from the 0.0–1.0 ROS convention to 0–100 for readability.
    """
    pct = msg_dict.get("percentage", float("nan"))
    status_code = msg_dict.get("power_supply_status", 0)
    health_code = msg_dict.get("power_supply_health", 0)
    tech_code = msg_dict.get("power_supply_technology", 0)

    raw_cell_v = msg_dict.get("cell_voltage", []) or []
    raw_cell_t = msg_dict.get("cell_temperature", []) or []

    return {
        "percentage": (pct * 100) if pct == pct else None,
        "voltage": nan_to_none(msg_dict.get("voltage")),
        "current": nan_to_none(msg_dict.get("current")),
        "charge": nan_to_none(msg_dict.get("charge")),
        "capacity": nan_to_none(msg_dict.get("capacity")),
        "design_capacity": nan_to_none(msg_dict.get("design_capacity")),
        "temperature": nan_to_none(msg_dict.get("temperature")),
        "present": msg_dict.get("present"),
        "power_supply_status": status_code,
        "status_name": _BATTERY_POWER_SUPPLY_STATUS.get(status_code, str(status_code)),
        "power_supply_health": health_code,
        "health_name": _BATTERY_POWER_SUPPLY_HEALTH.get(health_code, str(health_code)),
        "power_supply_technology": tech_code,
        "technology_name": _BATTERY_POWER_SUPPLY_TECHNOLOGY.get(tech_code, str(tech_code)),
        "cell_voltage": [nan_to_none(v) for v in raw_cell_v],
        "cell_temperature": [nan_to_none(v) for v in raw_cell_t],
        "location": msg_dict.get("location", ""),
        "serial_number": msg_dict.get("serial_number", ""),
    }



def summarize_batteries(readings, threshold_pct, warn_pct, timeout_sec):
    """The ``system battery`` answer from ``[(topic, BatteryState dict or None), ...]``."""
    results = []
    for topic_name, msg in readings:
        if msg is None:
            results.append({
                "topic": topic_name,
                "error": "Timeout — no message received",
                "hint": (f"Increase --timeout (current: {timeout_sec}s) "
                         "or check that the publisher is active."),
            })
            continue
        parsed = parse_battery_state(msg)
        pct = parsed.get("percentage")   # 0–100 or None
        critical = (pct is not None) and (pct < threshold_pct)
        warning = (not critical) and (pct is not None) and (pct < warn_pct)
        entry = {
            "topic": topic_name, "percentage": pct, "voltage": parsed.get("voltage"), "current": parsed.get("current"),
            "status_name": parsed.get("status_name"), "health_name": parsed.get("health_name"),
            "present": parsed.get("present"), "critical": critical, "warning": warning,
            "threshold_pct": threshold_pct, "warn_pct": warn_pct,
        }
        location = parsed.get("location", "")
        if location:   # optional field: only when non-empty
            entry["location"] = location
        results.append(entry)

    any_critical = any(r.get("critical") for r in results)
    any_warning = any(r.get("warning") for r in results)
    response = {"health": "critical" if any_critical else ("warning" if any_warning else "ok"),
                "batteries": results, "count": len(results)}
    if any_critical:
        response["action"] = (f"STOP — one or more batteries are below the critical threshold "
                              f"({threshold_pct}%). Halt operation and charge immediately.")
    elif any_warning:
        response["action"] = (f"WARNING — one or more batteries are below the warning threshold "
                              f"({warn_pct}%). Complete the current task, then charge.")
    return response

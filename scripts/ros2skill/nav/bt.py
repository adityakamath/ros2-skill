"""Build a Nav2 behavior tree (BehaviorTree.CPP XML) from steps, and check a tree before it goes to bt_navigator."""
import hashlib
import math
import re
import os
import xml.etree.ElementTree as ET

BT_FORMAT = "4"
# Control, decorator and condition nodes BehaviorTree.CPP and Nav2 register by default.
_KNOWN = frozenset("""
Sequence ReactiveSequence SequenceWithMemory PipelineSequence Fallback ReactiveFallback RoundRobin RecoveryNode IfThenElse
Inverter ForceSuccess ForceFailure Timeout Delay RetryUntilSuccessful Repeat RateController DistanceController SpeedController
GoalUpdatedController SingleTrigger PathLongerOnApproach GoalUpdater PathExpiringTimer
AlwaysSuccess AlwaysFailure SubTree BehaviorTree
GoalUpdated GlobalUpdatedGoal IsPathValid IsStuck IsStopped IsBatteryLow IsBatteryCharging GoalReached TimeExpired DistanceTraveled
TransformAvailable InitialPoseReceived ArePosesNear WouldAControllerRecoveryHelp WouldAPlannerRecoveryHelp WouldARouteRecoveryHelp
ComputePathToPose ComputePathThroughPoses FollowPath NavigateToPose NavigateThroughPoses SmoothPath ClearEntireCostmap ClearCostmapExceptRegion
ClearCostmapAroundRobot ClearCostmapAroundPose Spin BackUp DriveOnHeading Wait CancelControl TruncatePath ConcatenatePaths GetCurrentPose
GetPoseFromPath RemovePassedGoals GetNextFewGoals AppendGoalPoseToGoals ControllerSelector PlannerSelector GoalCheckerSelector
ProgressCheckerSelector ComputeRoute ExtractRouteNodesAsGoals
PathHandlerSelector SmootherSelector IsGoalNearby ValidatePath TruncatePathLocal IsWithinPathTrackingBounds AreErrorCodesPresent
WouldASmootherRecoveryHelp
""".split())
# Nodes that can repeat or run forever: refused without an explicit, bounded count.
_FORBIDDEN = {"KeepRunningUntilFailure": "runs forever; use RetryUntilSuccessful or Repeat with a bound"}
# attribute -> (largest allowed value, why)
_LIMITS = {
    "RecoveryNode": ("number_of_retries", 10),
    "RetryUntilSuccessful": ("num_attempts", 10),
    "Repeat": ("num_cycles", 10),
    "Wait": ("wait_duration", 30.0),
    "BackUp": ("backup_dist", 0.5),
    "DriveOnHeading": ("dist_to_travel", 0.5),
    "Spin": ("spin_dist", 6.3),
}
_SPEED_LIMITS = {"BackUp": ("backup_speed", 0.2), "DriveOnHeading": ("speed", 0.2)}


def _num(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def validate_tree(path, generated=False):
    """Return {valid, errors, warnings, nodes, path}; *generated* lifts the Repeat limit for a tree from ``build_tree``."""
    out = {"path": os.path.abspath(path), "errors": [], "warnings": [], "nodes": 0}
    if not os.path.isfile(path):
        out["errors"].append("file not found")
        out["valid"] = False
        return out
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        out["errors"].append(f"not valid XML: {exc}")
        out["valid"] = False
        return out
    if root.tag != "root":
        out["errors"].append("the top element must be <root>")
    elif root.get("BTCPP_format") != BT_FORMAT:
        out["errors"].append(f'<root> needs BTCPP_format="{BT_FORMAT}"')
    trees = {t.get("ID"): t for t in root.findall("BehaviorTree")}
    if not trees:
        out["errors"].append("no <BehaviorTree ID=...> element")
    main = root.get("main_tree_to_execute")
    if main and main not in trees:
        out["errors"].append(f"main_tree_to_execute={main!r} is not a defined tree")
    elif not main and len(trees) > 1:
        out["errors"].append("several trees but no main_tree_to_execute")
    for elem in root.iter():
        if elem.tag in ("root", "BehaviorTree", "TreeNodesModel"):
            continue
        out["nodes"] += 1
        tag = elem.tag
        if tag in _FORBIDDEN:
            out["errors"].append(f"<{tag}> {_FORBIDDEN[tag]}")
        elif tag not in _KNOWN and tag not in trees:
            out["errors"].append(f"<{tag}> is not a node bt_navigator loads, and not a defined SubTree ID")
        attr = None if generated and tag == "Repeat" else _LIMITS.get(tag)
        if attr:
            name, limit = attr
            raw = elem.get(name)
            if raw is not None and not raw.startswith("{"):
                value = _num(raw)
                if value is not None and tag == "Spin":   # negative turns right
                    value = abs(value)
                if value is None or value < 0 or value > limit:
                    out["errors"].append(f"<{tag} {name}={raw!r}> must be between 0 and {limit:g}")
            elif raw is None and tag in ("RetryUntilSuccessful", "Repeat"):
                out["errors"].append(f"<{tag}> needs an explicit {name} (at most {limit:g})")
        speed = _SPEED_LIMITS.get(tag)
        if speed:
            raw = elem.get(speed[0])
            if raw is not None and not raw.startswith("{") and (_num(raw) is None or abs(_num(raw)) > speed[1]):
                out["errors"].append(f"<{tag} {speed[0]}={raw!r}> must not exceed {speed[1]:g}")
    if out["nodes"] and not any(e.tag in ("FollowPath", "NavigateToPose", "NavigateThroughPoses") for e in root.iter()):
        out["warnings"].append("no FollowPath or navigation node: the goal will not move the robot")
    out["valid"] = not out["errors"]
    return out


def parse_steps(entries, places=None):
    """``x,y[,yaw]``, a saved place name, ``spin:DEG``, ``backup:M``, ``wait:S`` or ``clear`` -> step tuples."""
    places = {p["name"].lower(): p for p in places or []}
    steps = []
    for entry in entries:
        kind, sep, value = entry.partition(":")
        kind = kind.strip().lower()
        if not sep:
            kind, value = ("clear", "") if kind == "clear" else ("go", entry)
        if kind == "go":
            place = places.get(value.strip().lower())
            if place:
                steps.append(("go", float(place["x"]), float(place["y"]), place.get("yaw_deg")))
                continue
            try:
                parts = [float(v) for v in value.split(",")]
            except ValueError:
                parts = []
            if len(parts) not in (2, 3) or not all(map(math.isfinite, parts)):
                raise ValueError(f"'{entry}' is not x,y[,yaw] or a saved place")
            steps.append(("go", parts[0], parts[1], parts[2] if len(parts) == 3 else None))
        elif kind in ("spin", "backup", "wait"):
            number = _num(value)
            limit = {"spin": 360.0, "backup": 0.5, "wait": 30.0}[kind]
            if number is None or not (abs(number) <= limit if kind == "spin" else 0 < number <= limit):
                raise ValueError(f"'{entry}': the value must be at most {limit:g}" + ("" if kind == "spin" else " and more than 0"))
            steps.append((kind, number))
        elif kind == "clear":
            steps.append(("clear",))
        else:
            raise ValueError(f"'{entry}': unknown step '{kind}'")
    return steps


def _headings(steps):
    """A goal without a yaw keeps the direction of travel, so the base does not turn to 0 at each point."""
    goals = [s for s in steps if s[0] == "go"]
    out, i = [], 0
    for step in steps:
        if step[0] == "go":
            if step[3] is None:
                px, py = goals[i - 1][1:3] if len(goals) > 1 else (step[1] - 1.0, step[2])
                step = (*step[:3], round(math.degrees(math.atan2(step[2] - py, step[1] - px)), 1))
            i += 1
        out.append(step)
    return out


def tree_file(directory, stem, xml):
    """Write *xml* under a name that changes with its content: Nav2 keeps the tree it loaded while the name stays the same."""
    stem = re.sub(r"[^A-Za-z0-9_-]", "_", stem)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{stem}.{hashlib.sha1(xml.encode()).hexdigest()[:10]}.xml"
    for old in directory.glob(f"{stem}.*.xml"):
        if old != path:
            old.unlink(missing_ok=True)
    path.write_text(xml, encoding="utf-8")
    return path


def literal_goals(xml):
    """``(x, y)`` of every goal written into a tree (``stamp;frame;x;y;...``)."""
    return [(float(x), float(y)) for x, y in re.findall(r'goals?="[\d.]+;[\w/]*;(-?[\d.eE+-]+);(-?[\d.eE+-]+);', xml)]


def _clear_nodes(parent):
    for layer in ("local", "global"):
        ET.SubElement(parent, "ClearEntireCostmap", service_name=f"{layer}_costmap/clear_entirely_{layer}_costmap")


def build_tree(steps, repeat=1, retries=2, keep_going=False, frame="map"):
    """XML text of one tree that runs *steps* in order; *repeat* rounds (-1: until cancelled). No server ids: one plugin each."""
    root = ET.Element("root", BTCPP_format=BT_FORMAT, main_tree_to_execute="SkillTree")
    tree = ET.SubElement(root, "BehaviorTree", ID="SkillTree")
    if repeat != 1:
        tree = ET.SubElement(tree, "Repeat", num_cycles=str(repeat))
    seq = ET.SubElement(tree, "Sequence")
    for n, step in enumerate(_headings(steps), 1):
        parent = ET.SubElement(seq, "ForceSuccess") if keep_going else seq
        kind = step[0]
        if kind == "go":
            x, y, half = step[1], step[2], math.radians(step[3]) / 2.0
            node = ET.SubElement(parent, "RecoveryNode", number_of_retries=str(retries), name=f"go{n}")
            pipe = ET.SubElement(node, "PipelineSequence", name=f"drive{n}")
            rate = ET.SubElement(pipe, "RateController", hz="1.0")
            ET.SubElement(rate, "ComputePathToPose", goal=f"0;{frame};{x};{y};0;0;0;{math.sin(half):.6f};{math.cos(half):.6f}",
                          path=f"{{path{n}}}", error_code_id="{compute_path_error_code}")
            ET.SubElement(pipe, "FollowPath", path=f"{{path{n}}}", error_code_id="{follow_path_error_code}")
            recover = ET.SubElement(node, "Sequence")
            _clear_nodes(recover)
            ET.SubElement(recover, "Wait", wait_duration="2.0")
        elif kind == "spin":
            ET.SubElement(parent, "Spin", spin_dist=f"{math.radians(step[1]):.4f}", time_allowance="40.0",
                          is_recovery="false", error_code_id="{spin_error_code}")
        elif kind == "backup":
            ET.SubElement(parent, "BackUp", backup_dist=str(step[1]), backup_speed="0.1", time_allowance="20.0",
                          error_code_id="{backup_error_code}")
        elif kind == "wait":
            ET.SubElement(parent, "Wait", wait_duration=str(step[1]))
        else:
            _clear_nodes(ET.SubElement(parent, "Sequence"))
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"

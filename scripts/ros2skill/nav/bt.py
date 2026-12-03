"""Static check of a Nav2 behavior tree (BehaviorTree.CPP XML) before ``nav2 go --bt FILE`` sends it to bt_navigator."""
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


def validate_tree(path):
    """Return {valid, errors, warnings, nodes, path}; valid only when there are no errors."""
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
        attr = _LIMITS.get(tag)
        if attr:
            name, limit = attr
            raw = elem.get(name)
            if raw is not None and not raw.startswith("{"):
                value = _num(raw)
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

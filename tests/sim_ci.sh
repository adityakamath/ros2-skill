#!/usr/bin/env bash
# Run the skill's smoke tests (including the motion and estop-interrupt tests) against lekiwi_ros2 in MuJoCo.
# Needs a sourced ROS 2 + built lekiwi_ros2 workspace (see .github/workflows/sim.yml). Usage: tests/sim_ci.sh [launch-log]
set -u
LOG="${1:-sim_launch.log}"
SKILL="$(cd "$(dirname "$0")/.." && pwd)"

# `profile scan` below rewrites the robot profile: on a developer machine that would replace the real one.
if [ -z "${CI:-}" ] && [ -z "${SIM_CI_FORCE:-}" ] && ls "$SKILL"/.profiles/*_profile.json >/dev/null 2>&1; then
  echo "refusing: $SKILL/.profiles has a profile that 'profile scan' would overwrite. Back it up, then set SIM_CI_FORCE=1." >&2
  exit 4
fi

# rmw_zenoh needs its router; start one unless something already listens on its port (the robot runs one)
ROUTER=""
if [ "${RMW_IMPLEMENTATION:-}" = "rmw_zenoh_cpp" ] && ! (ss -ltn 2>/dev/null | grep -q ':7447 '); then
  setsid ros2 run rmw_zenoh_cpp rmw_zenohd >"$LOG.router" 2>&1 &
  ROUTER=$!
  sleep 3
fi

setsid ros2 launch lekiwi_bringup lekiwi.launch.py sim:=true >"$LOG" 2>&1 &
LAUNCH=$!
cleanup() {
  kill -INT "$LAUNCH" 2>/dev/null; sleep 5; pkill -INT -f "[r]os2 launch lekiwi_bringup" 2>/dev/null
  [ -n "$ROUTER" ] && kill -INT "$ROUTER" 2>/dev/null
  return 0
}
trap cleanup EXIT

# The graph is ready once /scan, the odometry and the velocity chain are all visible.
ready=0
for _ in $(seq 1 90); do
  topics="$(ros2 topic list 2>/dev/null)"
  if grep -qx "/scan" <<<"$topics" && grep -qx "/base_controller/odom" <<<"$topics" && grep -qx "/cmd_vel_presafety" <<<"$topics"; then
    ready=1; break
  fi
  sleep 2
done
if [ "$ready" != 1 ]; then echo "sim graph never came up; see $LOG" >&2; exit 2; fi
sleep 10  # controllers need a moment after the topics appear

# SIM_CI_WORKSPACE: the colcon workspace (src/ and install/) when it is not the usual ~/ros2_ws
if ! scan_out="$(python3 "$SKILL/scripts/ros2_cli.py" profile scan --name lekiwi --packages lekiwi ${SIM_CI_WORKSPACE:+--workspace "$SIM_CI_WORKSPACE"} 2>&1)"; then
  echo "profile scan failed:" >&2; echo "$scan_out" | tail -20 >&2; exit 3
fi
if grep -q '"error"' <<<"$scan_out"; then echo "profile scan reported an error:" >&2; echo "$scan_out" | tail -20 >&2; exit 3; fi
cd "$SKILL" && ROS2_SIM_MOTION=1 python3 -m pytest tests/test_sim_smoke.py --sim -v

#!/usr/bin/env python3
"""`explore`: drive to frontiers of the live map until none are left. Without ``--run`` it only shows the next goals."""

import collections
import heapq
import json
import math
import subprocess
import sys
import tempfile
import time
from contextlib import nullcontext
from types import SimpleNamespace

from ros2skill.core.safety import active_geofence, geofence_excess, geofence_goal_blocker
from ros2skill.core.utils import ROS2CLI, output, ros2_context, uninterruptible
from ros2skill.motion.core import motion_lock
from ros2skill.nav.nav2 import _cancel_goal_and_halt, _motion_blocker
from ros2skill.paths import CLI_PATH

_OCCUPIED = 50
_SAME_GOAL_M = 0.35
_STUCK_M, _STUCK_S = 0.2, 10.0
_AHEAD_RAD, _BACK_RAD = math.radians(90), math.radians(120)
_TRAVELLED_M = 0.35


def _open_unknown(grid):
    """Unknown cells with at least two unknown neighbours: lone pinholes in the SLAM map are not worth a visit."""
    import numpy as np
    unknown = np.pad(grid < 0, 1, constant_values=True)
    rows, cols = grid.shape
    around = sum(unknown[r:r + rows, c:c + cols].astype(np.int8) for r in range(3) for c in range(3))
    return (grid < 0) & (around >= 3)


def frontiers(grid, min_cells):
    """Clusters of free cells next to unknown ones (8-connected), as lists of ``(row, col)``. *grid*: -1 unknown, 0-100."""
    import numpy as np
    free, unknown = (grid >= 0) & (grid < _OCCUPIED), np.pad(_open_unknown(grid), 1, constant_values=False)
    beside = unknown[:-2, 1:-1] | unknown[2:, 1:-1] | unknown[1:-1, :-2] | unknown[1:-1, 2:]
    left = set(zip(*map(np.ndarray.tolist, np.nonzero(free & beside))))
    clusters = []
    while left:
        cluster, queue = [], collections.deque([left.pop()])
        while queue:
            r, c = queue.popleft()
            cluster.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if (r + dr, c + dc) in left:
                        left.remove((r + dr, c + dc))
                        queue.append((r + dr, c + dc))
        if len(cluster) >= min_cells:
            clusters.append(cluster)
    return clusters


def goal_cell(grid, cluster, clearance_cells):
    """The free cell nearest the cluster's middle with no occupied cell within *clearance_cells*, or None."""
    import numpy as np
    mr = sum(r for r, _ in cluster) / len(cluster)
    mc = sum(c for _, c in cluster) / len(cluster)
    occupied = np.argwhere(grid >= _OCCUPIED)
    reach = 2 * clearance_cells + 2
    near = [(r, c) for r in range(max(0, int(mr) - reach), min(grid.shape[0], int(mr) + reach + 1))
            for c in range(max(0, int(mc) - reach), min(grid.shape[1], int(mc) + reach + 1))
            if 0 <= grid[r, c] < _OCCUPIED]
    for r, c in sorted(near, key=lambda p: (p[0] - mr) ** 2 + (p[1] - mc) ** 2):
        if not len(occupied) or ((occupied - (r, c)) ** 2).sum(axis=1).min() > clearance_cells ** 2:
            return r, c
    return None


def pieces(cluster, size):
    """A long edge cut into *size*-cell squares: a ring round the robot has its middle on the robot, not on the edge."""
    parts = collections.defaultdict(list)
    for r, c in cluster:
        parts[r // size, c // size].append((r, c))
    return list(parts.values())


def pick_goals(grid, resolution, origin, robot, visited, radius, min_cells=20):
    """Candidate goals ``{x, y, cells, distance_m}`` in the map frame, best (large and near) first."""
    goals = []
    size = max(1, int(round(1.0 / resolution)))
    for cluster in [p for c in frontiers(grid, min_cells) for p in pieces(c, size) if len(p) >= min_cells // 2]:
        cell = goal_cell(grid, cluster, int(math.ceil(radius / resolution)))
        if cell is None or min(math.dist(cell, other) for other in cluster) * resolution > 0.5:
            continue
        x, y = origin[0] + (cell[1] + 0.5) * resolution, origin[1] + (cell[0] + 0.5) * resolution
        distance = math.hypot(x - robot[0], y - robot[1])
        if distance < _SAME_GOAL_M or any(math.hypot(x - vx, y - vy) < _SAME_GOAL_M for vx, vy in visited):
            continue
        goals.append({"x": round(x, 2), "y": round(y, 2), "cells": len(cluster), "distance_m": round(distance, 2)})
    return sorted(goals, key=lambda g: -g["cells"] / (1.0 + g["distance_m"]))


def squeezes(grid, resolution, origin, points, gap, leaving=0.35):
    """Whether the route passes between obstacles on opposite sides less than *gap* apart (one wall alongside is fine).

    The first *leaving* metres are not judged, so a robot already in a tight spot may get out.
    """
    import numpy as np
    occupied = np.argwhere(grid >= _OCCUPIED)
    if not len(occupied):
        return False
    cells = np.column_stack((origin[0] + (occupied[:, 1] + 0.5) * resolution, origin[1] + (occupied[:, 0] + 0.5) * resolution))
    checked = None
    for point in points:
        if math.dist(point, points[0]) < leaving or (checked is not None and math.dist(point, checked) < 0.08):
            continue
        checked = point
        away = cells - point
        distance = np.hypot(away[:, 0], away[:, 1])
        near = (distance < gap) & (distance > 0)
        if near.sum() < 2:
            continue
        v, d = away[near], distance[near]
        opposite = (v @ v.T) / np.outer(d, d) < -0.7
        if (opposite & (d[:, None] + d[None, :] < gap)).any():
            return True
    return False


def retraces(points, trail, skip=0.5):
    """Whether most of the route, past its first *skip* metres, or its end, is ground the robot has already driven."""
    if not points or len(trail) < 2:
        return False
    old = trail[:-8]   # not the ground it is standing on
    near = lambda p: any(math.dist(p, q) < _TRAVELLED_M for q in old)  # noqa: E731
    rest = [p for p in points if math.dist(p, points[0]) > skip]
    return near(points[-1]) or (bool(rest) and sum(map(near, rest)) > len(rest) / 2)


def rank_by_path(goals, path_length, limit=12, turn_to=None, ahead_only=False, back=None, batch=6):
    """Reachable goals (new ground first, then ahead first, then shortest path) and how many have no path.

    Only the nearest *batch* are planned, then more (up to *limit*) if none of them is on new ground; goals whose way
    goes back over driven ground (``back(goal)``) come last. *ahead_only* (the robot is moving) keeps new ground within
    90 degrees of the heading (``turn_to(goal)``), so a moving robot never turns round.
    """
    near = sorted(goals, key=lambda g: g.get("distance_m", 0.0))[:limit]
    found, unreachable = [], 0
    for start in range(0, len(near), batch):
        for goal in near[start:start + batch]:
            length = path_length(goal["x"], goal["y"])
            if length is None:
                unreachable += 1
            else:
                found.append((bool(back and back(goal)), dict(goal, path_m=round(length, 2))))
        if any(not old and not (turn_to and abs(turn_to(g)) > _AHEAD_RAD) for old, g in found):
            break
    behind = lambda g: bool(turn_to) and abs(turn_to(g)) > _AHEAD_RAD
    found.sort(key=lambda item: (item[0], behind(item[1]), item[1]["path_m"]))
    return [g for old, g in found if not (ahead_only and (old or behind(g)))], unreachable


def still_frontier(grid, resolution, origin, goal, within=0.5):
    """Whether unknown space still borders the neighbourhood of *goal*."""
    return any(math.hypot(origin[0] + (c + 0.5) * resolution - goal["x"], origin[1] + (r + 0.5) * resolution - goal["y"]) <= within
               for cluster in frontiers(grid, 3) for r, c in cluster)


class _Live:
    """The latest map and the robot's pose in the map and odometry frames."""

    def __init__(self, node, map_frame, odom_frame, base_frame):
        import tf2_ros
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.node, self.frames, self.map, self.planner = node, (map_frame, odom_frame, base_frame), None, None
        self.navigator, self.headings = None, {}
        self.starts, self.trail, self.min_gap, self.routes, self.vias = {}, [], 0.0, {}, {}
        self.buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self.buffer, node)
        node.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

    def refresh(self, seconds=2.0):
        import rclpy
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            self._breadcrumb()

    def _breadcrumb(self):
        """Where the robot has been, so it can leave the way it came in."""
        try:
            here = self.pose(self.frames[0], wait=0.0)
        except Exception:   # TF not there yet
            return
        if not self.trail or math.dist(here, self.trail[-1]) > 0.05:
            self.trail = self.trail[-2000:] + [here]

    def path(self, x, y, seconds=5.0):
        """Points of Nav2's path from the robot to (x, y), or None when the planner finds none."""
        import rclpy
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient
        if self.planner is None:
            self.planner = ActionClient(self.node, ComputePathToPose, "/compute_path_to_pose")
            if not self.planner.wait_for_server(timeout_sec=seconds):
                raise RuntimeError("no /compute_path_to_pose server: is Nav2 running?")
        request = ComputePathToPose.Goal()
        request.goal.header.frame_id = self.frames[0]
        request.goal.pose.position.x, request.goal.pose.position.y = float(x), float(y)
        request.goal.pose.orientation.w = 1.0
        sent = self.planner.send_goal_async(request)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=seconds)
        if not sent.done() or not sent.result().accepted:
            return None
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=seconds)
        if not done.done() or done.result().status != 4:
            return None
        points = [(p.pose.position.x, p.pose.position.y) for p in done.result().result.path.poses]
        if len(points) > 1:
            first = next((p for p in points if math.dist(points[0], p) >= 0.6), points[-1])
            self.routes[(x, y)] = points
            self.starts[(x, y)] = math.atan2(first[1] - points[0][1], first[0] - points[0][0])
        if len(points) > 1:   # arrive facing the way of travel, so Nav2 does not turn on the spot at the goal
            self.headings[(x, y)] = math.atan2(points[-1][1] - points[-2][1], points[-1][0] - points[-2][0])
        return points or None

    def path_length(self, x, y):
        """Length of the way to (x, y); None without one, or when it goes through a gap too narrow to risk."""
        points = self.path(x, y)
        self.vias.pop((x, y), None)
        if points is not None and self.min_gap and squeezes(*self.grid(), points, self.min_gap):
            # the shortest way squeezes: go the wide way round, one leg at a time, if there is one
            grid, resolution, origin = self.grid()
            wide = grid_path(grid.clip(0), resolution, origin, self.pose(self.frames[0]), (x, y), self.min_gap / 2)   # unknown is open, as for Nav2
            if wide is None:
                return None
            self.vias[(x, y)] = next((p for p in wide if math.dist(wide[0], p) >= 1.2), wide[-1])
            self.routes[(x, y)], points = wide, wide
        return None if points is None else sum(math.dist(a, b) for a, b in zip(points, points[1:]))

    def send(self, x, y):
        """Send a NavigateToPose goal, taking over from any active one without stopping. Returns the handle or None."""
        import rclpy
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        if self.navigator is None:
            self.navigator = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
            if not self.navigator.wait_for_server(timeout_sec=5.0):
                raise RuntimeError("no /navigate_to_pose server: is Nav2 running?")
        self.path_length(x, y)
        goal_yaw = self.headings.get((x, y), 0.0)
        x, y = self.vias.get((x, y), (x, y))
        request, yaw = NavigateToPose.Goal(), self.headings.get((x, y), goal_yaw)
        request.pose.header.frame_id = self.frames[0]
        request.pose.pose.position.x, request.pose.pose.position.y = float(x), float(y)
        request.pose.pose.orientation.z, request.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        sent = self.navigator.send_goal_async(request)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=5.0)
        return sent.result() if sent.done() and sent.result().accepted else None

    def _transform(self, parent, wait=15.0):
        """The robot in *parent*; a loaded computer can hold SLAM's transform back, so wait for it."""
        import rclpy
        end = time.monotonic() + wait
        while True:
            try:
                return self.buffer.lookup_transform(parent, self.frames[2], rclpy.time.Time()).transform
            except Exception:
                if time.monotonic() >= end:
                    raise
                rclpy.spin_once(self.node, timeout_sec=0.1)

    def pose(self, parent, wait=15.0):
        t = self._transform(parent, wait).translation
        return t.x, t.y

    def heading(self):
        """``(x, y, yaw)`` of the robot in the map frame."""
        t = self._transform(self.frames[0])
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def grid(self):
        import numpy as np
        info = self.map.info
        data = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        return data, info.resolution, (info.origin.position.x, info.origin.position.y)


def free_area(grid, resolution):
    return round(float(((grid >= 0) & (grid < _OCCUPIED)).sum()) * resolution ** 2, 2)


def steer(pose, path, speed, turn, lookahead=0.35):
    """``(vx, vy, wz)`` towards the point *lookahead* metres along *path* from *pose* ``(x, y, yaw)``, facing it."""
    x, y, yaw = pose
    near = min(range(len(path)), key=lambda i: math.dist((x, y), path[i]))
    target = next((p for p in path[near:] if math.dist((x, y), p) >= lookahead), path[-1])
    error = math.atan2(target[1] - y, target[0] - x) - yaw
    error = math.atan2(math.sin(error), math.cos(error))
    v = speed * max(0.0, math.cos(error)) * min(1.0, 0.3 + math.dist((x, y), path[-1]))   # turn first, so the camera leads
    return v * math.cos(error), v * math.sin(error), max(-turn, min(turn, 2.0 * error))


class _Teleop(_Live):
    """Drives the Nav2 planner's path itself on the teleop input, through the guarded ``topics publish-stream``."""

    def __init__(self, *args, topic, speed, turn, clearance, own_planner=False, radius=0.25):
        super().__init__(*args)
        self.own_planner, self.radius = own_planner, radius
        self.speed, self.turn, self.target, self.points, self.planned, self.child = speed, turn, None, None, 0.0, None
        self._argv = ["topics", "publish-stream", topic, "--max-vel", str(speed), "--max-ang", str(turn),
                      "--idle-timeout", "0.8", "--obstacle-stop", str(clearance), "--duration", "3600"]
        self.log = None

    def _write(self, vx, vy, wz):
        if self.child is None:
            self.log = tempfile.TemporaryFile("w+")
            self.child = subprocess.Popen([sys.executable, str(CLI_PATH), *self._argv], stdin=subprocess.PIPE,
                                          stdout=self.log, stderr=self.log, text=True)
        if self.child.poll() is not None:   # `stop`, `estop` or a refusal ended the stream: end the exploration too
            self.log.seek(0)
            raise RuntimeError(f"velocity stream ended: {self.log.read()[-300:]}")
        self.child.stdin.write(json.dumps({"vx": round(vx, 3), "vy": round(vy, 3), "wz": round(wz, 3)}) + "\n")
        self.child.stdin.flush()

    def path(self, x, y, seconds=5.0):
        if not self.own_planner:
            return super().path(x, y, seconds)
        return grid_path(*self.grid(), self.pose(self.frames[0]), (x, y), self.radius)

    def go_home(self, home, timeout=180.0):
        """Drive to ``(x, y, yaw)`` and turn to it."""
        handle, end = self.send(*home[:2]), time.monotonic() + timeout
        while not handle.get_result_async().done() and time.monotonic() < end:
            self.refresh(0.2)
        arrived = math.dist(self.pose(self.frames[0]), home[:2]) < 0.2
        self.target = None
        while arrived and time.monotonic() < end:
            error = math.remainder(home[2] - self.heading()[2], math.tau)
            if abs(error) < 0.1:
                break
            self._write(0.0, 0.0, max(-self.turn, min(self.turn, 1.5 * error)))
            super().refresh(0.1)
        self._cancel()
        return {"success": arrived}

    def send(self, x, y):
        self.target, self.points, self.planned = (x, y), None, 0.0
        reached = SimpleNamespace(done=lambda: self.target != (x, y) or math.dist(self.pose(self.frames[0]), (x, y)) < 0.15,
                                  result=lambda: SimpleNamespace(status=4))
        return SimpleNamespace(get_result_async=lambda: reached, cancel_goal_async=self._cancel)

    def _cancel(self):
        self.target = None
        if self.child is not None and self.child.poll() is None:
            self._write(0.0, 0.0, 0.0)
        return SimpleNamespace(done=lambda: True)

    def refresh(self, seconds=2.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            super().refresh(0.1)
            if self.target is None:
                continue
            if time.monotonic() - self.planned > 1.0:   # replan: the costmaps hold what the sensors see now
                self.points, self.planned = self.path(*self.target), time.monotonic()
            if self.points:
                self._write(*steer(self.heading(), self.points, self.speed, self.turn))
            else:
                self._write(0.0, 0.0, 0.0)

    def close(self):
        if self.child is not None and self.child.poll() is None:
            self.child.stdin.close()   # end of input: the stream zeroes the velocity
            self.child.wait(timeout=10)


def grid_path(grid, resolution, origin, start, goal, radius):
    """A* over the SLAM map's free cells, kept *radius* from walls: the planner when Nav2's is down. Points or None."""
    import numpy as np
    blocked = grid >= _OCCUPIED
    reach = int(math.ceil(radius / resolution))
    wide = blocked.copy()
    padded = np.pad(blocked, reach)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if dr * dr + dc * dc <= reach * reach:
                wide |= padded[reach + dr:reach + dr + grid.shape[0], reach + dc:reach + dc + grid.shape[1]]
    free = (grid >= 0) & ~wide

    def cell(point):
        return int((point[1] - origin[1]) / resolution), int((point[0] - origin[0]) / resolution)

    first, last = cell(start), cell(goal)
    queue, came, cost = [(0.0, first)], {first: None}, {first: 0.0}
    while queue:
        _, here = heapq.heappop(queue)
        if here == last:
            points = []
            while here is not None:
                points.append((origin[0] + (here[1] + 0.5) * resolution, origin[1] + (here[0] + 0.5) * resolution))
                here = came[here]
            return points[::-1]
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            there = here[0] + dr, here[1] + dc
            if not (0 <= there[0] < grid.shape[0] and 0 <= there[1] < grid.shape[1]):
                continue
            # a robot already inside the margin may leave it
            if not free[there] and (blocked[there] or math.dist(there, first) > reach):
                continue
            new = cost[here] + math.hypot(dr, dc)
            if new < cost.get(there, math.inf):
                cost[there], came[there] = new, here
                heapq.heappush(queue, (new + math.dist(there, last), there))
    return None


def inactive_nodes(node, names, timeout=3.0):
    """Which of the lifecycle nodes *names* are not there or not active."""
    import rclpy
    from lifecycle_msgs.srv import GetState
    down = []
    for name in names:
        client = node.create_client(GetState, f"/{name}/get_state")
        future = client.call_async(GetState.Request()) if client.wait_for_service(timeout_sec=timeout) else None
        if future:
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not (future and future.done() and future.result().current_state.label == "active"):
            down.append(name)
        node.destroy_client(client)
    return down


def server_timed_out(result):
    """Whether Nav2 aborted for lack of time (a slow server or a late transform), not because of the goal."""
    answer = getattr(result.result(), "result", None) if result is not None else None
    message = str(getattr(answer, "error_msg", ""))
    return "timed out" in message or "transform" in message


def way_out(trail, here, back=0.6):
    """The latest points of *trail*, newest first, up to one *back* metres from *here*."""
    points = []
    for point in reversed(trail):
        if math.dist(point, here) > 0.08:
            points.append(point)
        if math.dist(point, here) >= back:
            break
    return points


def escape(live, topic, mode_service, speed=0.08, seconds=15.0):
    """Retrace the way in on the teleop input: no Nav2 margins, the collision monitor still guards. Metres moved."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    begin = live.pose(live.frames[0])
    points = way_out(live.trail, begin)
    if not points:
        return 0.0
    publisher = live.node.create_publisher(TwistStamped, topic, 10)

    def send(vx=0.0, vy=0.0):
        message = TwistStamped()
        message.twist.linear.x, message.twist.linear.y = vx, vy
        publisher.publish(message)
        rclpy.spin_once(live.node, timeout_sec=0.05)
        time.sleep(0.05)

    if mode_service:
        _cli("services", "call", mode_service, '{"data": false}')
    try:
        end = time.monotonic() + seconds
        while points and time.monotonic() < end:
            x, y, yaw = live.heading()
            dx, dy = points[0][0] - x, points[0][1] - y
            gap = math.hypot(dx, dy)
            if gap < 0.08:
                points.pop(0)
                continue
            send(speed * (math.cos(yaw) * dx + math.sin(yaw) * dy) / gap, speed * (math.cos(yaw) * dy - math.sin(yaw) * dx) / gap)
    finally:
        with uninterruptible():
            for _ in range(5):
                send()
            if mode_service:
                _cli("services", "call", mode_service, '{"data": true}')
        live.node.destroy_publisher(publisher)
        del live.trail[-12:]   # the way into the dead end is driven ground still, bar its tip
    return round(math.dist(begin, live.pose(live.frames[0])), 2)


def _inside_fence(goals):
    return [g for g in goals if not geofence_goal_blocker([(g["x"], g["y"])])]


def clear_costmaps():
    for name in ("global", "local"):
        _cli("services", "call", f"/{name}_costmap/clear_entirely_{name}_costmap", "{}")


def return_home(home, mode_service, timeout=180.0, get_out=None):
    """Drive back to the start pose ``(x, y, yaw)`` with Nav2, retrying with cleared costmaps."""
    if mode_service:
        _cli("services", "call", mode_service, '{"data": true}')
    try:
        for attempt in range(1, 11):
            sent = _cli("nav2", "go", f"{home[0]:.3f}", f"{home[1]:.3f}", "--yaw", f"{math.degrees(home[2]):.1f}",
                        "--timeout", str(timeout))
            if sent.get("success") or sent.get("blocked") or attempt == 10:
                return {"success": bool(sent.get("success")), "error": sent.get("error"), "odometry": sent.get("odometry")}
            if get_out:
                get_out()
            clear_costmaps()
            time.sleep(3.0)   # a late transform needs a moment, not an immediate resend
    finally:
        if mode_service:
            _cli("services", "call", mode_service, '{"data": false}')


def drive(live, args, radius, report, get_out=None):
    """Goal after goal until nothing reachable is left: the next one is sent before the current one is reached."""
    from ros2skill.core.preflight import motion_battery_blocker
    skipped, failed_once, visited, failures, deadline = [], set(), [], 0, time.monotonic() + args.duration
    goal = handle = result = None
    checked, lost, retries, legs = 0.0, 0, 0, 0
    anchor, area_then = None, -1.0

    def next_goal(moving):
        nonlocal area_then
        found = look(moving)
        if found is not None and not moving and abs(turn_to(found)) > _AHEAD_RAD:
            # before turning round, take even a small edge of new ground ahead
            found = look(True, min_cells=10) or found
        for _ in range(3):   # stale marks or a busy planner: clear the costmaps and look again before believing it
            if found is not None or moving or not report.get("unreachable"):
                break
            clear_costmaps()
            live.refresh(3.0)
            found = look(moving)
        if found is None and not moving:   # nothing sizeable left: ragged edges come in small pieces
            found = look(moving, min_cells=10)
        area = free_area(*live.grid()[:2]) if found is None and not moving else 0.0
        again = [v for v in visited if v in skipped]
        if area > area_then + 0.5 and again:   # last: try the skipped areas again, as long as that still grows the map
            area_then = area
            for spot in again:
                visited.remove(spot)
            skipped.clear()
            return next_goal(moving)
        return found

    def turn_to(g):
        """How far the way to *g* (the start of the planner's path) turns off the robot's heading."""
        x, y, yaw = live.heading()
        way = live.starts.get((g["x"], g["y"]), math.atan2(g["y"] - y, g["x"] - x))
        return math.remainder(way - yaw, math.tau)

    def look(moving, min_cells=20):
        grid, resolution, origin = live.grid()
        robot = live.pose(live.frames[0])
        found, unreachable = rank_by_path(_inside_fence(pick_goals(grid, resolution, origin, robot, visited, radius, min_cells)),
                                          live.path_length, turn_to=turn_to, ahead_only=moving,
                                          back=lambda g: retraces(live.routes.get((g["x"], g["y"])), live.trail))
        report["unreachable"] = unreachable
        return found[0] if found else None

    def start(new):
        nonlocal goal, handle, result, lost, retries, legs
        visited.append((new["x"], new["y"]))
        handle = live.send(new["x"], new["y"])
        result = handle.get_result_async() if handle else None
        nonlocal anchor
        lost = retries = legs = 0
        anchor = live.pose(live.frames[0]), time.monotonic()
        goal = dict(new, sent=time.monotonic(), map0=live.pose(live.frames[0]), odom0=live.pose(live.frames[1]))

    def vanished():
        """The planner twice found no path to the current goal: move on before Nav2 starts its recoveries."""
        nonlocal checked, lost
        if time.monotonic() - checked > 2.0 and live.path_length:
            checked = time.monotonic()
            length = live.path_length(goal["x"], goal["y"])
            lost = lost + 1 if length is None else 0
            # Nav2 re-routed the way back where the robot came from
            goal["turned_back"] = (length is not None and length > args.switch_at and time.monotonic() - goal["sent"] > 3.0
                                   and abs(turn_to(goal)) > _BACK_RAD)
        return lost >= 2

    def finish(how):
        """Record the current goal: reached, switched (next one sent early), failed or timeout."""
        nonlocal failures
        grid, resolution, _ = live.grid()
        moved = math.dist(goal["map0"], live.pose(live.frames[0]))
        entry = {k: goal[k] for k in ("x", "y", "cells", "path_m")}
        entry.update(outcome=how, seconds=round(time.monotonic() - goal["sent"], 1), slam_moved_m=round(moved, 2),
                     odom_moved_m=round(math.dist(goal["odom0"], live.pose(live.frames[1])), 2),
                     free_area_m2=free_area(grid, resolution))
        report["goals"].append(entry)
        spot = goal["x"], goal["y"]
        if how != "reached" and how != "switched":
            skipped.append(spot)
        if how in ("failed", "unreachable") and spot not in failed_once and spot in visited:   # one failure is not proof: allow one more go
            failed_once.add(spot)
            visited.remove(spot)
        print(json.dumps(entry), file=sys.stderr, flush=True)
        failures = failures + 1 if how in ("failed", "timeout", "unreachable", "stuck") and moved <= 0.1 else 0   # unreachable goals are just skipped

    try:
        while True:
            live.refresh(0.5)
            gf = active_geofence()
            if gf and gf.get("on_violation", "reject") == "reject" and geofence_excess(*live.pose(live.frames[0])[:2], gf) > 0:
                report.update(ok=False, blocked=True, ended_by="the robot left the geofence")
                return
            if goal is not None:
                done = result is None or result.done()
                late = time.monotonic() - goal["sent"] > args.goal_timeout
                near = (math.dist(live.pose(live.frames[0]), (goal["x"], goal["y"])) < args.switch_at
                        or not still_frontier(*live.grid(), goal))
                if done and retries < 2 and server_timed_out(result):   # Nav2 was slow, the goal is fine: send it again
                    retries += 1
                    handle = live.send(goal["x"], goal["y"])
                    result = handle.get_result_async() if handle else None
                    continue
                here = live.pose(live.frames[0])
                if math.dist(here, anchor[0]) > _STUCK_M:
                    anchor = here, time.monotonic()
                stuck = get_out and time.monotonic() - anchor[1] > _STUCK_S
                if stuck:
                    handle.cancel_goal_async()
                    finish("stuck")
                    visited.extend((goal["x"] + dx, goal["y"] + dy) for dx in (-0.4, 0.0, 0.4) for dy in (-0.4, 0.0, 0.4))
                    skipped.extend((goal["x"] + dx, goal["y"] + dy) for dx in (-0.4, 0.0, 0.4) for dy in (-0.4, 0.0, 0.4))
                    goal = None
                    report["goals"][-1]["escaped_m"] = get_out()
                    print(json.dumps({"escaped_m": report["goals"][-1]["escaped_m"]}), file=sys.stderr, flush=True)
                    clear_costmaps()
                    live.refresh(2.0)
                elif (done and result is not None and result.result().status == 4 and (goal["x"], goal["y"]) in live.vias
                        and math.dist(here, (goal["x"], goal["y"])) > 0.35 and legs < 12):   # next leg of the wide way
                    legs += 1
                    handle = live.send(goal["x"], goal["y"])
                    result = handle.get_result_async() if handle else None
                    continue
                elif done:
                    finish("reached" if result is not None and result.result().status == 4 else "failed")
                    goal = None
                elif late or vanished():
                    finish("timeout" if late else "unreachable")
                    handle.cancel_goal_async()
                    goal = None
                elif not (near or goal.get("turned_back")):
                    continue
            if failures >= 5:
                report.update(ok=False, ended_by="five goals in a row failed without moving")
                return
            allowed = len(report["goals"]) + (goal is not None) < args.max_goals and time.monotonic() < deadline
            new = next_goal(goal is not None) if allowed else None
            if new is None:
                if goal is not None:
                    continue   # nothing to queue yet: let the current goal finish
                report["ended_by"] = "no reachable frontier left" if allowed else "goal or time limit"
                return
            blocked = motion_battery_blocker(live.node)
            if blocked:
                report.update(ok=False, blocked=True, ended_by=blocked.get("error"))
                return
            if goal is not None:
                finish("switched")
            start(new)
    finally:
        with uninterruptible():   # never leave a goal running
            _cancel_goal_and_halt(live.node, handle)


def _cli(*argv):
    run = subprocess.run([sys.executable, str(CLI_PATH), *argv], capture_output=True, text=True)
    try:
        return json.loads(run.stdout[run.stdout.index("{"):])
    except ValueError:
        return {"error": (run.stdout or run.stderr)[-300:]}


def cmd_explore(args):
    from ros2skill.core.preflight import motion_battery_blocker
    from ros2skill.profile.profile import load_profile_summary

    summary = load_profile_summary(readonly=True) or {}
    frames = summary.get("tf_frames") or {}
    footprint = float((summary.get("obstacle_sensing") or {}).get("footprint_radius_m") or 0.0)
    min_gap = 2 * footprint * args.min_gap_percent / 100.0   # 0 (no check) without a footprint radius
    radius = (footprint or 0.2) + 0.08
    mode_service = (summary.get("velocity_chain") or {}).get("mode_service")

    report = {"ok": True, "executed": bool(args.run), "goals": [], "min_gap_m": round(min_gap, 2)}
    if args.run and args.drive == "teleop" and active_geofence():
        return output({"error": "explore on the teleop input cannot hold the geofence: use Nav2 (--drive auto)", "blocked": True})
    try:
        with ros2_context():
            wiring = (ROS2CLI("skill_explore"), frames.get("map_frame") or "map", frames.get("odom_frame") or "odom",
                      frames.get("base_frame") or "base_footprint")
            live = _Live(*wiring)
            live.min_gap = min_gap

            def teleop_driver():
                monitor = ((summary.get("obstacle_sensing") or {}).get("collision_monitor") or {})
                if monitor and inactive_nodes(wiring[0], ["collision_monitor"]):
                    raise RuntimeError("collision_monitor is not active: teleop commands would not reach the base")
                limits = (summary.get("safety_limits") or {}).get("binding") or {}
                driver = _Teleop(*wiring, topic=summary["cmd_vel_topic"], speed=float(limits.get("linear_x") or 0.2),
                                 turn=float(limits.get("angular_z") or 0.8), clearance=args.clearance,
                                 own_planner=bool(inactive_nodes(wiring[0], ["planner_server"])), radius=radius)
                driver.min_gap = min_gap
                report["planner"] = "own A* on /map" if driver.own_planner else "Nav2"
                return driver

            down = inactive_nodes(wiring[0], ["bt_navigator", "planner_server"]) if args.drive == "auto" else []
            teleop = args.drive == "teleop" or bool(down)
            if args.run and teleop and active_geofence():
                return output({"error": f"Nav2 is down ({', '.join(down)}) and the teleop fallback cannot hold the geofence",
                               "blocked": True})
            if down:
                report["fallback"] = f"teleop: {', '.join(down)} not active"
            live.refresh(3.0)
            if live.map is None:
                return output({"error": "no /map received: start the stack in mapping mode"})
            grid, resolution, origin = live.grid()
            robot = live.pose(live.frames[0])
            report["free_area_m2"] = free_area(grid, resolution)
            report["drive"] = "teleop" if teleop else "nav2"
            if args.run and teleop:
                live = teleop_driver()
                live.refresh(2.0)
            elif teleop:
                live.path_length = None
            if not args.run:
                found, unreachable = pick_goals(grid, resolution, origin, robot, [], radius), None
                try:
                    if live.path_length:
                        found, unreachable = rank_by_path(found, live.path_length)
                except RuntimeError as e:
                    report["warning"] = f"{e} Candidates are not checked for a path."
                return output(dict(report, robot=[round(v, 2) for v in robot], candidates=found[:5], candidate_count=len(found), unreachable=unreachable,
                                   note="Nothing was sent. --run drives to these: only with the robot on the floor."))
            home = live.heading()
            report["start_pose"] = [round(v, 2) for v in home]

            def run(teleop):
                """One exploration with one way of driving, including the trip home."""
                mode = lambda nav2: _cli("services", "call", mode_service, json.dumps({"data": nav2})) if mode_service else {}
                # the teleop stream takes the motion lock itself
                with nullcontext() if teleop else motion_lock("explore --run"):
                    switched = mode(not teleop)
                    if switched.get("error"):
                        raise RuntimeError(f"could not switch the velocity input: {switched['error']}")
                    try:
                        blocked = motion_battery_blocker(live.node) if teleop else _motion_blocker(live.node)
                        if blocked:
                            report.update(ok=False, blocked=True, ended_by=blocked.get("error"))
                            return
                        drive(live, args, radius, report,
                              None if teleop else lambda: escape(live, summary["cmd_vel_topic"], mode_service))
                    finally:
                        if teleop and not args.return_home:
                            live.close()
                        if not teleop:
                            mode(False)

            run(teleop)
            if not teleop and report.get("ok") is False and not report.get("blocked") and args.drive == "auto" \
                    and not active_geofence():
                report.update(ok=True, fallback=f"teleop: Nav2 stopped working ({report.pop('ended_by', '')})", drive="teleop")
                teleop, live = True, teleop_driver()
                live.refresh(2.0)
                run(teleop)
            # not reached after `stop`, Ctrl-C or an error: those leave the robot where it is
            if args.return_home and not report.get("blocked"):
                report["returned_home"] = live.go_home(home) if teleop else return_home(
                    home, mode_service, get_out=lambda: escape(live, summary["cmd_vel_topic"], mode_service))
                live.refresh(1.0)
                report["returned_home"]["distance_from_start_m"] = round(math.dist(live.pose(live.frames[0]), home[:2]), 2)
            if teleop:
                live.close()
            grid, resolution, origin = live.grid()
            report["free_area_m2"] = free_area(grid, resolution)
        if args.save:
            report["saved"] = _cli("nav2", "map", "save", "--name", args.save)
        output(report)
    except KeyboardInterrupt:   # `stop`, Ctrl-C or SIGTERM: drive() has cancelled the goal and zeroed the base
        output(dict(report, ok=False, cancelled=True))
    except Exception as e:
        output(dict(report, ok=False, error=str(e)))

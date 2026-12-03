#!/usr/bin/env python3
"""The publishing half of a continuous velocity command, shared by ``publish-stream``, ``follow``/``track`` and the daemon.

A controller calls ``set(vx, vy, wz)`` whenever it has a new command; ``tick`` (called at a steady rate, or from
``run`` in a thread) publishes the latest one with everything a one-shot publish has: clamping, the safety
validator and the obstacle stop (linear motion is cut while blocked, turning goes on, driving resumes when the way
clears). A command older than ``idle_timeout`` counts as zero, so a controller that stops writing stops the robot.
No ROS imports here: the caller supplies ``publish``, ``zero`` and ``payload``.
"""

import math
import threading
import time

from ros2skill.motion.core import _clamp_velocity


def tick_period(rate, idle_timeout, guarded):
    """Seconds between ticks. A tick evaluates the idle timeout and the obstacle guard, so a slow publish rate must not
    stretch it: it is never longer than half the idle timeout, or the guard's own look interval when guarded."""
    limit = 0.1 if guarded else float("inf")   # obstacle.MAX_PUBLISH_INTERVAL_S: a guarded move looks at least this often
    return min(1.0 / float(rate), float(idle_timeout) / 2.0, limit)


class VelocityStream:
    REARM_AFTER_S = 0.5      # while blocked, look again no more often than this (arming may wait for sensors)
    MOVED_LINEAR, MOVED_ANGULAR = 0.03, 0.15   # a command this different from the armed one is evaluated again

    def __init__(self, publish, zero, payload, max_vel, max_ang, guard=None, validate=None, on_event=None,
                 idle_timeout=0.4, rate=20.0):
        self._publish, self._zero, self._payload = publish, zero, payload
        self.max_vel, self.max_ang = max_vel, max_ang
        self.guard, self._validate, self._event = guard, validate, on_event or (lambda **fields: None)
        self.idle_timeout, self.period = float(idle_timeout), 1.0 / float(rate or 20.0)
        self.command, self.last_command_at = (0.0, 0.0, 0.0), time.time()
        self.armed = self.blocked = self._blocked_for = None
        self.last_arm = 0.0
        self.last_sent = payload(0.0, 0.0, 0.0)
        self.ticks = self.blocked_ticks = 0
        self.stop_event = threading.Event()
        self._thread = None

    def set(self, vx, vy, wz):
        self.command, self.last_command_at = (float(vx), float(vy), float(wz)), time.time()

    def tick(self, now=None):
        """Publish one command. Returns the data published."""
        now = time.time() if now is None else now
        command = (0.0, 0.0, 0.0) if now - self.last_command_at > self.idle_timeout else self.command
        data, _notes = _clamp_velocity(self._payload(*command), self.max_vel, self.max_ang)
        if self._validate is not None:
            ok, action, modified, _detail = self._validate(data)
            if not ok:
                data = self._payload(0.0, 0.0, 0.0)
            elif action == "cap" and isinstance(modified, dict):
                data = modified
        body = data.get("twist", data)
        vx, vy, wz = body["linear"]["x"], body["linear"]["y"], body["angular"]["z"]
        guard = self.guard
        if guard is not None and guard.active and math.hypot(vx, vy) >= 1e-3:
            armed = self.armed
            if self.blocked:   # tripped: look again when the command changed or after a pause, never on every tick
                ref = self._blocked_for
                changed = max(abs(vx - ref[0]), abs(vy - ref[1])) > self.MOVED_LINEAR or abs(wz - ref[2]) > self.MOVED_ANGULAR \
                    or vx * ref[0] + vy * ref[1] < 0
                rearm = changed or now - self.last_arm > self.REARM_AFTER_S
            else:
                rearm = armed is None or max(abs(vx - armed[0]), abs(vy - armed[1])) > self.MOVED_LINEAR \
                    or abs(wz - armed[2]) > self.MOVED_ANGULAR \
                    or vx * armed[0] + vy * armed[1] < 0   # a reversal is a new direction, however small the numbers
            if rearm:
                self.last_arm = now
                if armed is not None and vx * armed[0] + vy * armed[1] < 0:   # reversing: withdraw the old command while arm() waits
                    self._publish(self._payload(0.0, 0.0, 0.0))
            trip = guard.arm(data, threading.Event()) if rearm else guard.poll()
            if rearm and time.time() - self.last_command_at > self.idle_timeout:
                # arming can wait seconds for sensor coverage: a command that expired meanwhile is zero, not stale motion
                for axes in (body["linear"], body["angular"]):
                    for axis in axes:
                        axes[axis] = 0.0
                vx = vy = wz = 0.0
            if trip:
                if not self.blocked:
                    self._event(event="blocked", stopped_by=trip["stopped_by"], obstacle=trip["obstacle"])
                self.blocked, self.armed, self._blocked_for = trip, None, (vx, vy, wz)
                body["linear"]["x"] = body["linear"]["y"] = 0.0   # turning goes on, driving does not
            else:
                if self.blocked:
                    self._event(event="clear")
                self.blocked = None
                if rearm:
                    self.armed = (vx, vy, wz)   # what the guard evaluated: a slow ramp must not drag it along
        elif guard is not None and guard.active and self.armed is not None:
            guard.pause()
            self.armed = self.blocked = None
        self.blocked_ticks += 1 if self.blocked else 0
        self.last_sent = data
        self._publish(data)
        self.ticks += 1
        return data

    def run(self, stop_event=None):
        """Tick at the stream's rate until *stop_event* (default: this stream's own) is set."""
        stop_event = stop_event or self.stop_event
        while not stop_event.is_set():
            started = time.time()
            self.tick(started)
            stop_event.wait(max(0.0, self.period - (time.time() - started)))

    def start(self):
        """Run in a background thread; ``finish`` ends it."""
        self._thread = threading.Thread(target=self.run, daemon=True)
        self._thread.start()
        return self

    def finish(self):
        """End the thread (if any) and zero the robot. Safe to call twice."""
        self.stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._zero(self.last_sent)

    def stats(self):
        return {"published_count": self.ticks, "blocked_ticks": self.blocked_ticks}

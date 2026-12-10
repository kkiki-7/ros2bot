"""Bounded obstacle retry and encoder-based stall suspicion; no collision claim."""
import math
from collections import deque


OBSTACLE_REASONS = frozenset(("obstacle_in_front_envelope", "obstacle_in_turn_envelope"))


class ObstaclePersistence:
    def __init__(self):
        self.reset()

    def reset(self):
        self.since = None
        self.last = None

    def update(self, now, status):
        blocked = (status.get("enabled") is True and not status.get("health_reason")
                   and status.get("stop_reason") in OBSTACLE_REASONS)
        if not blocked:
            self.reset()
        else:
            if self.last is None or now - self.last > 1.8:
                self.since = now
            self.last = now

    def ready(self, now, seconds):
        return (self.since is not None and now - self.last <= 1.8
                and now - self.since >= seconds)


def prefer_other_direction(candidates, position, previous):
    """Prefer another bearing, but leave reachability to the existing planner."""
    if not previous:
        return candidates
    old = math.atan2(previous["y"] - position[1], previous["x"] - position[0])

    def different(goal):
        heading = math.atan2(goal["y"] - position[1], goal["x"] - position[0])
        return abs(math.atan2(math.sin(heading-old), math.cos(heading-old))) >= math.pi/4

    return sorted(candidates, key=lambda goal: not different(goal))


class _ProgressWindow:
    """One continuously commanded axis, retaining a rolling four-second window."""
    def __init__(self, minimum_command, required_command, minimum_progress, angular=False):
        self.minimum_command = minimum_command
        self.required_command = required_command
        self.minimum_progress = minimum_progress
        self.angular = angular
        self.reset()

    def reset(self):
        self.samples = deque()
        self.commanded = self.previous_command = 0.0

    def update(self, now, pose, command):
        if abs(command) < self.minimum_command:
            self.reset()
            return False
        if self.samples:
            # The previous output was active during the elapsed interval.
            self.commanded += abs(self.previous_command) * (now - self.samples[-1][0])
        self.previous_command = command
        self.samples.append((now, self.commanded, pose))
        cutoff = now - 4.0
        # Keep one sample at/before the boundary, so the observation period
        # never becomes shorter than four seconds between odometry samples.
        while len(self.samples) > 1 and self.samples[1][0] <= cutoff:
            self.samples.popleft()
        started, origin_commanded, origin = self.samples[0]
        if now - started < 4.0:
            return False
        if self.angular:
            progress = max(abs(math.atan2(math.sin(p[2] - origin[2]),
                                          math.cos(p[2] - origin[2])))
                           for _, _, p in self.samples)
        else:
            progress = max(math.hypot(p[0] - origin[0], p[1] - origin[1])
                           for _, _, p in self.samples)
        return (self.commanded - origin_commanded >= self.required_command
                and progress < self.minimum_progress)


class MotionWatchdog:
    """Suspect encoder no-progress using independent linear/angular windows.

    Encoder slip can report motion during real contact. This does not detect
    all contacts and never authorizes reverse travel or clears a fault.
    """
    def __init__(self):
        self.linear = _ProgressWindow(0.03, 0.08, 0.015)
        self.angular = _ProgressWindow(0.08, 0.25, 0.035, angular=True)
        self.reset()

    def reset(self):
        self.last = None
        self.linear.reset()
        self.angular.reset()

    def update(self, now, pose, vx, wz):
        if pose is None or not all(math.isfinite(v) for v in (now, *pose, vx, wz)):
            self.reset()
            return ""
        if self.last is not None and not 0 < now - self.last <= 0.25:
            self.reset()
            return ""
        self.last = now
        linear_stalled = self.linear.update(now, pose, vx)
        angular_stalled = self.angular.update(now, pose, wz)
        if linear_stalled or angular_stalled:
            self.reset()
            return "motion_stall_suspected"
        return ""

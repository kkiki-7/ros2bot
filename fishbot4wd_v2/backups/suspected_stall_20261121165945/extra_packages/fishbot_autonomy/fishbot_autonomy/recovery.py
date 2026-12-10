"""Bounded obstacle retry and encoder-based stall suspicion; no collision claim."""
import math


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


class MotionWatchdog:
    """Latch suspicion only when commanded travel has no encoder pose progress.

    Encoder slip can report motion during real contact. This does not detect
    all contacts and never authorizes reverse travel or clears a fault.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.started = self.last = None
        self.origin = None
        self.distance_commanded = self.angle_commanded = 0.0
        self.distance_observed = self.angle_observed = 0.0

    def update(self, now, pose, vx, wz):
        if pose is None or not all(math.isfinite(v) for v in (*pose, vx, wz)):
            self.reset()
            return ""
        if abs(vx) < 0.03 and abs(wz) < 0.08:
            self.reset()
            return ""
        if self.started is None:
            self.started = self.last = now
            self.origin = pose
            return ""
        dt = now - self.last
        if not 0 < dt <= 0.25:
            self.reset()
            return ""
        self.last = now
        self.distance_commanded += abs(vx)*dt
        self.angle_commanded += abs(wz)*dt
        self.distance_observed = max(self.distance_observed,
                                     math.hypot(pose[0]-self.origin[0], pose[1]-self.origin[1]))
        delta = pose[2]-self.origin[2]
        self.angle_observed = max(self.angle_observed, abs(math.atan2(math.sin(delta), math.cos(delta))))
        if now-self.started < 4.0:
            return ""
        stalled = ((self.distance_commanded >= 0.08 and self.distance_observed < 0.015)
                   or (self.angle_commanded >= 0.25 and self.angle_observed < 0.035))
        self.reset()
        return "motion_stall_suspected" if stalled else ""

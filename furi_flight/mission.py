"""One-shot mission sequencing, independent of ROS transport."""

from dataclasses import dataclass
from enum import Enum, auto
from math import hypot, isfinite
from typing import Optional


class Phase(Enum):
    IDLE = auto()
    GUIDED = auto()
    ARM = auto()
    TAKEOFF = auto()
    TRACK = auto()
    LAND = auto()
    ABORT = auto()
    COMPLETE = auto()
    FAILED = auto()


@dataclass(frozen=True)
class Config:
    takeoff_m: float
    waypoints: tuple
    radius_m: float
    ceiling_m: float
    xy_tolerance_m: float
    z_tolerance_m: float
    dwell_s: float
    command_s: float
    climb_s: float
    waypoint_s: float
    land_s: float

    def __post_init__(self):
        scalars = (
            self.takeoff_m, self.radius_m, self.ceiling_m, self.xy_tolerance_m,
            self.z_tolerance_m, self.dwell_s, self.command_s, self.climb_s,
            self.waypoint_s, self.land_s,
        )
        if any(not isfinite(value) or value <= 0 for value in scalars):
            raise ValueError("Mission limits, tolerances and timeouts must be finite and positive")
        if not self.z_tolerance_m < self.takeoff_m < self.ceiling_m - self.z_tolerance_m:
            raise ValueError("Takeoff height must clear the tolerance and stay below the ceiling")
        if self.dwell_s >= min(self.climb_s, self.waypoint_s):
            raise ValueError("Dwell must be shorter than the climb and waypoint timeouts")
        if self.land_s <= 2 * self.command_s:
            raise ValueError("LAND timeout must exceed twice the command timeout")
        if len(self.waypoints) % 3:
            raise ValueError("waypoints_enu_m must contain complete east, north, up triples")
        if self.xy_tolerance_m >= self.radius_m:
            raise ValueError("Horizontal tolerance must be smaller than the flight radius")
        for east, north, up in self.points:
            if not all(map(isfinite, (east, north, up))):
                raise ValueError("Waypoint offsets must be finite")
            if hypot(east, north) > self.radius_m - self.xy_tolerance_m:
                raise ValueError("Waypoint leaves insufficient room inside the flight radius")
            if not self.z_tolerance_m < up <= self.ceiling_m - self.z_tolerance_m:
                raise ValueError("Waypoint height leaves insufficient room inside the flight envelope")

    @property
    def points(self):
        return tuple(zip(self.waypoints[::3], self.waypoints[1::3], self.waypoints[2::3]))


@dataclass(frozen=True)
class Telemetry:
    link: bool
    mode: str
    armed: bool
    ground: Optional[bool]
    position: Optional[tuple]
    critical: bool = False


class Mission:
    def __init__(self, config):
        self.config = config
        self.phase = Phase.IDLE
        self.reason = ""
        self.home = None
        self.points = config.points or ((0.0, 0.0, config.takeoff_m),)
        self.index = 0
        self.due = 0.0
        self.sent = False
        self.ack = None
        self.inside_since = None
        self.arm_requested = False
        self.arm_deadline = 0.0
        self.land_seen = False
        self.land_mode_due = 0.0

    def enter(self, phase, now, duration=0.0, reason=""):
        self.phase, self.reason, self.due = phase, reason, now + duration
        self.sent, self.ack, self.inside_since = False, None, None

    def start(self, now, obs):
        if self.phase != Phase.IDLE:
            return "Restart the node to run another mission"
        if not obs.link or obs.critical or obs.armed or obs.ground is not True or obs.position is None:
            return "Need fresh connected, healthy, disarmed, on-ground telemetry and a valid local pose"
        self.enter(Phase.GUIDED, now, self.config.command_s)
        return None

    def abort(self, now, reason):
        if self.phase in (Phase.GUIDED, Phase.ARM, Phase.TAKEOFF, Phase.TRACK):
            self.enter(Phase.ABORT, now, self.config.land_s, reason)
            return True
        return False

    def fail(self, now, reason):
        self.enter(Phase.FAILED, now, reason=reason)

    def command(self, name):
        if not self.sent:
            self.sent = True
            return (name, None)
        return None

    def target(self, offset):
        return tuple(origin + delta for origin, delta in zip(self.home, offset))

    def settled(self, now, position, target):
        de, dn, du = (actual - desired for actual, desired in zip(position, target))
        if hypot(de, dn) > self.config.xy_tolerance_m or abs(du) > self.config.z_tolerance_m:
            self.inside_since = None
            return False
        if self.inside_since is None:
            self.inside_since = now
        return now - self.inside_since >= self.config.dwell_s

    def step(self, now, obs):
        phase = self.phase
        cfg = self.config
        if phase in (Phase.IDLE, Phase.COMPLETE, Phase.FAILED):
            return None
        if not obs.link:
            self.fail(now, "Heartbeat unavailable. Check flight-controller failsafe or take control.")
            return None
        if phase in (Phase.LAND, Phase.ABORT):
            return self.landing(now, obs)
        if obs.critical:
            self.fail(now, "Autopilot reports a critical state. Flight controller retains authority.")
            return None
        if phase in (Phase.ARM, Phase.TAKEOFF, Phase.TRACK) and obs.mode != "GUIDED":
            self.fail(now, f"Mode changed to {obs.mode}. Flight controller retains authority.")
            return None
        if phase in (Phase.TAKEOFF, Phase.TRACK) and not obs.armed:
            self.fail(now, "Unexpected disarm")
            return None
        if obs.position is None:
            self.abort(now, "Local pose missing, stale, invalid or in a changed frame")
            return None
        if phase in (Phase.GUIDED, Phase.ARM):
            return self.preflight(now, obs)
        if obs.ground is None:
            self.abort(now, "Landed-state telemetry missing or stale")
            return None
        de, dn, du = (actual - origin for actual, origin in zip(obs.position, self.home))
        if hypot(de, dn) > cfg.radius_m or not -cfg.z_tolerance_m <= du <= cfg.ceiling_m:
            self.abort(now, "Vehicle left the configured local flight envelope")
            return None
        if self.ack is False or now >= self.due:
            self.abort(now, f"{phase.name} rejected or timed out")
            return None
        if phase == Phase.TAKEOFF:
            if self.ack is True and obs.ground is False:
                if self.settled(now, obs.position, self.target((0.0, 0.0, cfg.takeoff_m))):
                    self.enter(Phase.TRACK, now, cfg.waypoint_s)
                    return None
            else:
                self.inside_since = None
            return self.command("takeoff")
        if obs.ground:
            self.abort(now, "Unexpected ground contact during waypoint tracking")
            return None
        target = self.target(self.points[self.index])
        if self.settled(now, obs.position, target):
            self.index += 1
            if self.index == len(self.points):
                self.enter(Phase.LAND, now, cfg.land_s)
                return None
            self.enter(Phase.TRACK, now, cfg.waypoint_s)
            target = self.target(self.points[self.index])
        return ("setpoint", target)

    def preflight(self, now, obs):
        if obs.ground is not True:
            self.abort(now, "Ground state could not be confirmed before takeoff")
            return None
        if self.phase == Phase.GUIDED:
            if obs.armed:
                self.fail(now, "Vehicle armed outside this mission")
            elif now >= self.due or self.ack is False:
                self.fail(now, "GUIDED rejected or timed out")
            elif obs.mode == "GUIDED":
                self.enter(Phase.ARM, now, self.config.command_s)
            else:
                return self.command("guided")
            return None
        if obs.armed and not self.arm_requested:
            self.fail(now, "Vehicle armed outside this mission")
        elif now >= self.due or self.ack is False:
            self.abort(now, "Arming rejected or timed out")
        elif obs.armed and self.ack is True:
            self.enter(Phase.TAKEOFF, now, self.config.climb_s)
        elif not self.sent:
            self.home = obs.position
            self.arm_requested = True
            self.arm_deadline = self.due + self.config.command_s
            return self.command("arm")
        return None

    def landing(self, now, obs):
        aborting = self.phase == Phase.ABORT
        if obs.mode == "LAND":
            self.land_seen = True
        if obs.critical:
            self.fail(now, "Autopilot reports a critical state. Flight controller retains authority.")
        elif not self.arm_requested:
            self.fail(now, self.reason)
        elif not obs.armed and obs.ground is True:
            if not aborting and self.land_seen:
                self.enter(Phase.COMPLETE, now, reason="LAND, touchdown and disarm confirmed")
            elif not aborting:
                self.fail(now, "Vehicle disarmed before LAND was confirmed")
            elif now >= self.arm_deadline or self.land_seen:
                self.fail(now, f"{self.reason}. Ground and disarm confirmed.")
        elif obs.mode != "LAND":
            if obs.mode != "GUIDED" or self.land_seen:
                self.fail(now, f"Mode changed to {obs.mode}. Flight controller retains authority.")
            elif self.ack is False or (self.sent and now >= self.land_mode_due):
                self.fail(now, "LAND mode was rejected or unconfirmed. Take control.")
            elif obs.armed and not self.sent and now < self.due:
                self.land_mode_due = now + self.config.command_s
                return self.command("land")
        if self.phase in (Phase.LAND, Phase.ABORT) and now >= self.due:
            self.fail(now, "LAND, touchdown and disarm could not be confirmed. Check aircraft.")
        return None

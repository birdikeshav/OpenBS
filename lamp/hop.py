"""Hopping: cam geometry, a timed hop plan, and the loop that runs it.

One hop = one revolution of the cam(s), from rest (lobe up) back to rest.
Halfway round, the lobe points down, presses on the table and lifts the base.
The arm is timed against that: it crouches before the cams start, then
extends hard so it finishes just as the lobe peaks, and the head whips past
its launch pitch and settles.

    plan = plan_hop(kin, start_pose, "forward")     # or "left" / "right"
    Hopper(cam_bus, send_pose).run(plan)

Turning uses one cam: the left cam alone turns the lamp right, so "left"
spins only the right cam.

Everything is in seconds and radians. The plan is pure maths (no I/O), so it
is tested and drawn in the viewer exactly as it runs on the robot.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from lamp.config import CamProfileConfig, HopConfig
from lamp.kinematics import LampKinematics, UnreachableError
from lamp.motion import smoothstep

TWO_PI = 2 * math.pi
KINDS = ("forward", "left", "right")


class HopError(RuntimeError):
    """A hop could not be planned or did not finish cleanly (cams are stopped)."""


# ---------------------------------------------------------------- cam geometry

class CamProfile:
    """Single-lobe cam: a round hub with a cosine-shaped lobe.

    Cam angle phi is measured from rest (lobe straight up) in the turning
    direction, so the lobe points at the table when phi = pi."""

    def __init__(self, c: CamProfileConfig, samples: int = 721):
        self.c = c
        beta = np.linspace(-math.pi, math.pi, samples)            # angle from the lobe centre
        half = c.lift_arc / 2
        bump = np.where(np.abs(beta) < half, 0.5 * (1 + np.cos(math.pi * beta / half)), 0.0)
        self._beta = beta
        self._r = c.hub_radius + (c.lift_radius - c.hub_radius) * bump

    def radius(self, beta: float) -> float:
        return float(np.interp(beta, self._beta, self._r))

    def reach(self, phi: float) -> float:
        """How far the cam reaches below its shaft at angle phi."""
        # Profile point at beta points at angle (phi + beta) from up; its
        # downward reach is r * cos(angle from straight down).
        return float(np.max(self._r * np.cos(phi + self._beta - math.pi)))

    def lift(self, phi: float) -> float:
        """Static lift of the base at cam angle phi (m). 0 = feet on the table."""
        return max(0.0, self.reach(phi) - self.c.shaft_height)

    @property
    def max_lift(self) -> float:
        return max(0.0, self.c.lift_radius - self.c.shaft_height)

    def contact_window(self, step: float = math.radians(0.5)) -> tuple[float, float]:
        """(phi_on, phi_off): where the lobe touches the table. Raises if it never does."""
        phis = np.arange(0.0, TWO_PI, step)
        touching = [p for p in phis if self.lift(p) > 0]
        if not touching:
            raise HopError("cam never reaches the table: lift_radius <= shaft_height")
        return touching[0], touching[-1]


# ---------------------------------------------------------------- plan

@dataclass
class HopPlan:
    kind: str
    keyframes: list[tuple[float, np.ndarray]]   # (t, motor pose) eased between
    cams: tuple[str, ...]
    cam_start: float                             # s
    cam_speed: int                               # steps/s, positive = hopping way
    rev_time: float                              # s per cam revolution at cam_speed
    contact: tuple[float, float]                 # s, lobe on the table
    peak: float                                  # s, lobe straight down
    duration: float
    profile: CamProfile = field(repr=False)

    @property
    def end_pose(self) -> np.ndarray:
        return self.keyframes[-1][1]

    def pose(self, t: float) -> np.ndarray:
        kf = self.keyframes
        if t <= kf[0][0]:
            return kf[0][1].copy()
        for (t0, q0), (t1, q1) in zip(kf, kf[1:]):
            if t <= t1:
                s = float(smoothstep((t - t0) / (t1 - t0))) if t1 > t0 else 1.0
                return q0 + s * (q1 - q0)
        return kf[-1][1].copy()

    def cam_angle(self, t: float) -> float:
        """Ideal cam angle (from rest) at time t, ignoring the stop."""
        return float(np.clip((t - self.cam_start) / self.rev_time, 0.0, 1.0)) * TWO_PI

    def base_lift(self, t: float) -> float:
        return self.profile.lift(self.cam_angle(t))

    def sample(self, dt: float = 0.02):
        """(times, poses, lifts) for drawing or a trajectory player."""
        ts = np.arange(0.0, self.duration + dt / 2, dt)
        return ts, np.array([self.pose(t) for t in ts]), np.array([self.base_lift(t) for t in ts])


def cams_for(kind: str, cams) -> tuple[str, ...]:
    names = tuple(cams)
    if kind not in KINDS:
        raise HopError(f"unknown hop {kind!r}: use one of {', '.join(KINDS)}")
    if kind == "forward" or len(names) == 1:
        return names
    # The left cam alone turns the lamp right, so turning left uses the right cam.
    want = "cam_right" if kind == "left" else "cam_left"
    if want not in names:
        raise HopError(f"a {kind} turn needs {want}, which is not configured")
    return (want,)


def plan_hop(kin: LampKinematics, start, kind: str = "forward", hop: HopConfig | None = None) -> HopPlan:
    """Time the arm and head against the cam revolution. Every pose along the
    way is checked against the linkage; the hop returns to `start`."""
    hop = hop or kin.config.hop
    if hop is None:
        raise HopError("robot.yaml has no hop section")
    start = np.asarray(start, dtype=float)
    if not kin.is_safe(start):
        raise HopError("start pose is outside the safe range")
    tm = hop.timing
    yaw = start[0]

    def pose(arm, pitch):
        try:
            return np.array([yaw, arm, kin.head_for_pitch(arm, pitch)])
        except UnreachableError as e:
            raise HopError(f"hop pose arm {math.degrees(arm):.0f} deg, pitch {math.degrees(pitch):.0f} deg: {e}") from e

    crouch = pose(*hop.crouch)
    launch = pose(*hop.launch)
    overshoot = pose(hop.launch[0], hop.overshoot_pitch)

    profile = CamProfile(hop.cam)
    omega = hop.speed * TWO_PI / hop.bus.ticks_per_rev            # rad/s
    if omega <= 0:
        raise HopError("hop speed must be positive")
    rev_time = TWO_PI / omega
    cam_start = tm["crouch"]
    peak = cam_start + math.pi / omega
    on, off = profile.contact_window()
    contact = (cam_start + on / omega, cam_start + off / omega)
    extend_from = max(cam_start, peak - tm["extend"])

    keyframes = [
        (0.0, start),
        (cam_start, crouch),
        (extend_from, crouch),
        (peak, launch),
        (peak + tm["overshoot"], overshoot),
        (peak + tm["overshoot"] + tm["settle"], start.copy()),
    ]
    duration = max(keyframes[-1][0], cam_start + rev_time)
    plan = HopPlan(kind, keyframes, cams_for(kind, hop.cams), cam_start, hop.speed, rev_time,
                   contact, peak, duration, profile)
    for t in np.linspace(0.0, duration, 120):
        if not kin.is_safe(plan.pose(t)):
            raise HopError(f"hop passes through an unsafe pose at t = {t:.2f} s")
    return plan


# ---------------------------------------------------------------- execution

@dataclass
class HopResult:
    kind: str
    duration: float
    rest_error: dict[str, float]     # rad, final angle minus one full revolution (+ = past rest)
    cam_log: list[tuple[float, dict[str, float]]] = field(repr=False, default_factory=list)


class Hopper:
    """Runs a HopPlan: streams motor poses and stops each cam back at rest.

    send_pose(q) gets every motor pose (guarded by the caller's servo bus).
    Cams are cut to creep speed `stop_lead` before rest and stopped once they
    arrive, so they finish slightly early rather than late: wheel mode only
    turns forward, and overshooting rest can't be undone without another hop."""

    def __init__(self, cam_bus, send_pose: Callable[[np.ndarray], None], hop: HopConfig | None = None,
                 clock=time.monotonic, sleep=time.sleep, rate_hz: float = 100.0):
        self.bus = cam_bus
        self.send_pose = send_pose
        self.hop = hop or cam_bus.hop
        self.clock, self.sleep = clock, sleep
        self.period = 1.0 / rate_hz

    # ---- helpers

    def _rest_offsets(self, names) -> dict[str, float]:
        """Signed distance from rest, -pi..pi (+ = past rest)."""
        ang = self.bus.read_angles(names)
        return {n: (a + math.pi) % TWO_PI - math.pi for n, a in ang.items()}

    def at_rest(self, names=None) -> bool:
        names = list(names or self.bus.cams)
        return all(abs(e) <= self.hop.rest_tolerance for e in self._rest_offsets(names).values())

    def home(self, names=None, timeout: float = 20.0) -> dict[str, float]:
        """Creep cams forward to rest. A cam that is past halfway may brush the
        table on the way (at creep speed, so the base only rises slowly)."""
        names = [n for n in (names or self.bus.cams) if n in self.bus.cams]
        tol = self.hop.rest_tolerance
        moving = {n for n, e in self._rest_offsets(names).items() if abs(e) > tol}
        t0 = self.clock()
        try:
            if moving:
                self.bus.set_speeds({n: self.hop.creep_speed for n in moving})
            while moving:
                if self.clock() - t0 > timeout:
                    raise HopError(f"homing timed out for {', '.join(sorted(moving))}")
                ang = self.bus.read_angles(sorted(moving))
                done = {n for n, a in ang.items() if TWO_PI - a <= tol / 2 or a <= tol / 2}
                if done:
                    self.bus.set_speeds({n: 0 for n in done})
                    moving -= done
                self.sleep(self.period)
        finally:
            if moving:
                self.bus.stop()
        return self._rest_offsets(names)

    # ---- the hop

    def run(self, plan: HopPlan) -> HopResult:
        missing = [c for c in plan.cams if c not in self.bus.cams]
        if missing:
            raise HopError(f"cam(s) {', '.join(missing)} not on the cam bus")
        if not self.at_rest(plan.cams):
            raise HopError("cams are not at rest: home them first")

        hop, cams = self.hop, plan.cams
        omega = plan.cam_speed * TWO_PI / hop.bus.ticks_per_rev
        creep_step = hop.creep_speed * TWO_PI / hop.bus.ticks_per_rev * self.period
        last = self.bus.read_angles(cams)
        travelled = {c: 0.0 for c in cams}
        state = {c: "waiting" for c in cams}      # waiting -> spinning -> creeping -> stopped
        log: list[tuple[float, dict[str, float]]] = []
        timeout = plan.cam_start + 2 * plan.rev_time + 2.0
        t0 = self.clock()
        try:
            while True:
                t = self.clock() - t0
                self.send_pose(plan.pose(t))

                if t >= plan.cam_start and state[cams[0]] == "waiting":
                    self.bus.set_speeds({c: plan.cam_speed for c in cams})     # one packet
                    state = {c: "spinning" for c in cams}

                if state[cams[0]] != "waiting":
                    now = self.bus.read_angles(cams)
                    changes = {}
                    for c in cams:
                        step = (now[c] - last[c]) % TWO_PI
                        if step > math.pi:          # a small backwards jitter, not a near-full turn
                            step -= TWO_PI
                        travelled[c] += step
                        remaining = TWO_PI - travelled[c]
                        if state[c] == "spinning" and remaining <= hop.stop_lead:
                            changes[c], state[c] = hop.creep_speed, "creeping"
                        if state[c] == "creeping" and remaining <= creep_step:
                            changes[c], state[c] = 0, "stopped"
                    last = now
                    log.append((t, dict(travelled)))
                    if changes:
                        self.bus.set_speeds(changes)

                if t >= plan.duration and all(s == "stopped" for s in state.values()):
                    break
                if t > timeout:
                    raise HopError("cams did not get back to rest in time: "
                                   + ", ".join(f"{c} {math.degrees(travelled[c]):.0f} deg" for c in cams))
                self.sleep(self.period)
        finally:
            if any(s != "stopped" for s in state.values()):
                self.bus.stop()
        self.send_pose(plan.end_pose)
        self.sleep(0.05)
        final = self.bus.read_angles(cams)
        for c in cams:      # count the coast after the stop command
            step = (final[c] - last[c]) % TWO_PI
            travelled[c] += step - TWO_PI if step > math.pi else step
        return HopResult(plan.kind, self.clock() - t0, {c: travelled[c] - TWO_PI for c in cams}, log)

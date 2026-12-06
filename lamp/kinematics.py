"""Lamp kinematics: turntable + side-plate linkage, in 3D.

Base frame: origin on the table directly below the turntable axis,
x forward, y left, z up (REP-103). Radians and metres throughout.

A pose is a length-3 array of MOTOR angles in lamp.config.MOTORS order,
measured from the CAD reference pose:
    q = [turntable, arm, head]
The linkage turns arm/head motor angles into the head's position and pitch;
the turntable rotates the whole side-plate plane about z.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

from lamp.config import MOTORS, RobotConfig
from lamp.linkage import Linkage, LinkageError, LinkageState


class UnreachableError(ValueError):
    """Target is outside what the motors' limits and the linkage allow."""


@dataclass(frozen=True)
class LampState:
    points: dict[str, np.ndarray]   # 3D base-frame positions of every pivot, "H" neck, "M" mouth
    head_rotation: Rotation         # head frame: +x = where the lamp looks
    linkage: LinkageState

    @property
    def head(self) -> np.ndarray:
        """Centre of the shade mouth."""
        return self.points["M"]

    @property
    def look_direction(self) -> np.ndarray:
        return self.head_rotation.apply([1.0, 0.0, 0.0])

    @property
    def head_pitch(self) -> float:
        return self.linkage.head_pitch


class LampKinematics:
    def __init__(self, config: RobotConfig):
        self.config = config
        self.linkage = Linkage(config.linkage)
        self.limits = [config.motor(n) for n in MOTORS]
        self.h0 = config.linkage.strut_foot_height

    # ------------------------------------------------------------------ limits

    def within_limits(self, q) -> bool:
        return all(m.within(a) for m, a in zip(self.limits, q))

    def clamp(self, q) -> np.ndarray:
        return np.array([m.clamp(a) for m, a in zip(self.limits, q)])

    def is_safe(self, q) -> bool:
        """Inside the software limits AND the linkage closes."""
        return self.within_limits(q) and self.linkage.closes(q[1], q[2])

    # ------------------------------------------------------------- forward

    def forward(self, q) -> LampState:
        yaw, arm, head = q
        s = self.linkage.solve(arm, head)          # raises LinkageError
        c, si = math.cos(yaw), math.sin(yaw)
        pts = {k: np.array([v[0] * c, v[0] * si, self.h0 + v[1]]) for k, v in s.points.items()}
        rot = Rotation.from_euler("ZY", [yaw, -s.head_pitch])   # pitching up = negative about +y
        return LampState(pts, rot, s)

    # ------------------------------------------------------------- inverse

    def _head_range(self):
        m = self.config.motor("head")
        return m.min, m.max

    def head_for_pitch(self, arm: float, pitch: float) -> float:
        """Head motor angle giving an absolute head pitch at a fixed arm angle."""
        lo, hi = self._head_range()

        def err(h):
            try:
                return (self.linkage.solve(arm, h).head_pitch - pitch) ** 2
            except LinkageError:
                return 10.0

        h = self._search(err, lo, hi)
        if err(h) > math.radians(1.0) ** 2:
            raise UnreachableError(f"head pitch {math.degrees(pitch):.1f} deg not reachable "
                                   f"with arm at {math.degrees(arm):.1f} deg")
        return h

    def look_at(self, target_xyz, current=None) -> np.ndarray:
        """Turn towards a point and aim the shade at it, keeping the arm motor where it is.

        The turntable faces the target; the head motor is searched so the shade axis
        passes through the target (aimed from the shade neck)."""
        current = np.asarray(self.config.neutral_pose if current is None else current, dtype=float)
        tx, ty, tz = target_xyz
        yaw = self.config.motor("turntable").clamp(math.atan2(ty, tx))   # pinned turntable: fixed heading
        arm = current[1]
        lo, hi = self._head_range()

        def err(h):
            try:
                st = self.forward([yaw, arm, h])
            except LinkageError:
                return 10.0
            v = np.asarray(target_xyz) - st.points["H"]
            v /= np.linalg.norm(v)
            return float(1.0 - v @ st.look_direction)

        h = self._search(err, lo, hi)
        q = np.array([yaw, arm, h])
        if not self.within_limits(q) or err(h) > 1 - math.cos(math.radians(2.0)):
            raise UnreachableError(f"can't aim at {tuple(np.round(target_xyz, 3))} with arm at "
                                   f"{math.degrees(arm):.1f} deg")
        return q

    @staticmethod
    def _search(err, lo: float, hi: float) -> float:
        """Global-ish 1D minimum: coarse grid, then bounded refinement."""
        grid = np.linspace(lo, hi, 141)
        vals = [err(h) for h in grid]
        i = int(np.argmin(vals))
        a, b = grid[max(0, i - 1)], grid[min(len(grid) - 1, i + 1)]
        res = minimize_scalar(err, bounds=(a, b), method="bounded", options={"xatol": 1e-6})
        return float(res.x) if res.fun <= vals[i] else float(grid[i])

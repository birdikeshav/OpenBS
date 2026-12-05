"""Forward and inverse kinematics: turntable + 2-link arm + head pitch.

Base frame: origin on the table directly below the turntable axis,
x forward, y left, z up (REP-103). Radians and metres throughout.

A pose is a length-4 array in lamp.config.ARM_JOINTS order:
    q = [turntable, shoulder, elbow, head_pitch]

The turntable sets a vertical plane; the arm works in that plane with
coordinates (r, z): r = horizontal distance from the axis, z = height.
    shoulder  = upper-arm elevation above horizontal
    elbow     = forearm angle relative to upper arm   (absolute = q1 + q2)
    head      = head angle relative to forearm        (absolute = q1 + q2 + q3)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from lamp.config import ARM_JOINTS, RobotConfig


class UnreachableError(ValueError):
    """Target is outside the workspace or the joint limits."""


@dataclass(frozen=True)
class LampState:
    """Result of forward kinematics. Points are xyz arrays in the base frame."""

    shoulder: np.ndarray
    elbow: np.ndarray
    wrist: np.ndarray          # head pivot
    head: np.ndarray           # camera / lamp face
    head_rotation: Rotation    # head frame: +x = where the lamp looks

    @property
    def look_direction(self) -> np.ndarray:
        return self.head_rotation.apply([1.0, 0.0, 0.0])

    @property
    def points(self) -> np.ndarray:
        """(4, 3) array: shoulder, elbow, wrist, head. Handy for plotting."""
        return np.vstack([self.shoulder, self.elbow, self.wrist, self.head])


class LampKinematics:
    def __init__(self, config: RobotConfig):
        self.config = config
        g = config.geometry
        self.h0 = g.shoulder_height
        self.l1 = g.upper_arm
        self.l2 = g.forearm
        self.l3 = g.head_length
        self.limits = [config.joint(n) for n in ARM_JOINTS]

    # ------------------------------------------------------------------ limits

    def within_limits(self, q) -> bool:
        return all(j.within(a) for j, a in zip(self.limits, q))

    def clamp(self, q) -> np.ndarray:
        return np.array([j.clamp(a) for j, a in zip(self.limits, q)])

    # ------------------------------------------------------------- forward

    def forward(self, q) -> LampState:
        yaw, q1, q2, q3 = q
        a1, a2, a3 = q1, q1 + q2, q1 + q2 + q3
        c, s = math.cos(yaw), math.sin(yaw)

        def to3d(r: float, z: float) -> np.ndarray:
            return np.array([r * c, r * s, z])

        r_e, z_e = self.l1 * math.cos(a1), self.h0 + self.l1 * math.sin(a1)
        r_w, z_w = r_e + self.l2 * math.cos(a2), z_e + self.l2 * math.sin(a2)
        r_h, z_h = r_w + self.l3 * math.cos(a3), z_w + self.l3 * math.sin(a3)

        # Intrinsic Z then Y. Pitching up is a negative rotation about +y.
        rot = Rotation.from_euler("ZY", [yaw, -a3])

        return LampState(
            shoulder=to3d(0.0, self.h0),
            elbow=to3d(r_e, z_e),
            wrist=to3d(r_w, z_w),
            head=to3d(r_h, z_h),
            head_rotation=rot,
        )

    # ------------------------------------------------------------- inverse

    def arm_solutions(self, wrist_xyz) -> list[tuple[float, float, float]]:
        """All (turntable, shoulder, elbow) placing the wrist at wrist_xyz,
        ignoring joint limits. Up to 4: two turntable headings x two elbows."""
        x, y, z = wrist_xyz
        r = math.hypot(x, y)
        h = z - self.h0
        yaw = math.atan2(y, x) if r > 1e-12 else 0.0

        cos_q2 = (r * r + h * h - self.l1**2 - self.l2**2) / (2 * self.l1 * self.l2)
        if not -1 - 1e-9 <= cos_q2 <= 1 + 1e-9:
            raise UnreachableError(f"wrist {tuple(wrist_xyz)} is outside the arm's reach")
        cos_q2 = max(-1.0, min(1.0, cos_q2))

        # Facing the point directly, or turned 180 deg and leaning back over the axis.
        flipped_yaw = yaw - math.pi if yaw > 0 else yaw + math.pi
        out = []
        for heading, rr in ((yaw, r), (flipped_yaw, -r)):
            for sign in (-1.0, 1.0):
                q2 = sign * math.acos(cos_q2)
                q1 = math.atan2(h, rr) - math.atan2(
                    self.l2 * math.sin(q2), self.l1 + self.l2 * math.cos(q2)
                )
                out.append((heading, q1, q2))
        return out

    def solve_wrist(self, wrist_xyz, head_pitch_abs: float, current=None) -> np.ndarray:
        """Pose that puts the head pivot at wrist_xyz with the head at an
        absolute pitch (rad above horizontal). Picks the in-limit solution
        closest to `current` (defaults to the neutral pose)."""
        current = np.asarray(self.config.neutral_pose if current is None else current)
        candidates = []
        for yaw, q1, q2 in self.arm_solutions(wrist_xyz):
            q = np.array([yaw, q1, q2, head_pitch_abs - q1 - q2])
            if self.within_limits(q):
                candidates.append(q)
        if not candidates:
            raise UnreachableError(f"wrist {tuple(wrist_xyz)} is unreachable within joint limits")
        # Raw angle difference on purpose: the turntable must not wrap (cable).
        return min(candidates, key=lambda q: float(np.abs(q - current).sum()))

    def look_at(self, target_xyz, current=None, reach: float | None = None,
                wrist_height: float | None = None) -> np.ndarray:
        """Turn towards a point and aim the head at it.

        The wrist is placed `reach` metres out from the axis at `wrist_height`,
        on the line towards the target. Both default to the neutral pose's
        wrist, so the arm keeps its shape and only the turntable and head move.
        """
        tx, ty, tz = target_xyz
        if reach is None or wrist_height is None:
            w = self.forward(self.config.neutral_pose).wrist
            reach = math.hypot(w[0], w[1]) if reach is None else reach
            wrist_height = w[2] if wrist_height is None else wrist_height

        heading = math.atan2(ty, tx)
        wrist = np.array([reach * math.cos(heading), reach * math.sin(heading), wrist_height])
        horizontal = math.hypot(tx, ty) - reach
        pitch = math.atan2(tz - wrist_height, horizontal)
        return self.solve_wrist(wrist, pitch, current)

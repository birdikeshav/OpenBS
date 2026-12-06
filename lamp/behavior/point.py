"""Hand pointing -> lamp pose.

Keep the turntable and arm motor where they are and drive the head motor so
the shade points the same way the finger points in the camera image. Angles
outside the head's reachable window are clamped to the nearest edge.
"""

from __future__ import annotations

import math

import numpy as np

from lamp.kinematics import LampKinematics, UnreachableError


def pose_from_finger(angle: float, kin: LampKinematics, current=None) -> np.ndarray:
    q = np.array(kin.config.neutral_pose if current is None else current, dtype=float)
    # Fold "pointing left" (near +/-180 deg in the image) onto the same pitch as pointing right.
    pitch = math.atan2(math.sin(angle), abs(math.cos(angle)))
    try:
        q[2] = kin.head_for_pitch(q[1], pitch)
    except UnreachableError:
        lo, hi = kin.config.motor("head").min, kin.config.motor("head").max
        ends = [(abs(kin.linkage.solve(q[1], h).head_pitch - pitch), h) for h in (lo, hi)
                if kin.linkage.closes(q[1], h)]
        if ends:
            q[2] = min(ends)[1]
    return q

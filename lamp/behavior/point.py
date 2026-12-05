"""Hand pointing -> lamp pose.

Current behaviour (same idea as the original prototype): keep the arm in its
neutral shape and tilt the head so it points the same way the finger points
in the camera image.
"""

from __future__ import annotations

import numpy as np

from lamp.kinematics import LampKinematics


def pose_from_finger(angle: float, kin: LampKinematics) -> np.ndarray:
    """Neutral pose with the head's absolute pitch set to the finger angle
    (clamped to the head joint's limits)."""
    q = np.array(kin.config.neutral_pose, dtype=float)
    q[3] = angle - q[1] - q[2]
    return kin.clamp(q)

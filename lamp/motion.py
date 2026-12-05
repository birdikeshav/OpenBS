"""Joint-space trajectories with eased starts and stops."""

from __future__ import annotations

import numpy as np


def smoothstep(t):
    """3t^2 - 2t^3: zero velocity at both ends."""
    t = np.clip(t, 0.0, 1.0)
    return 3 * t**2 - 2 * t**3


def minimum_jerk(t):
    """10t^3 - 15t^4 + 6t^5: zero velocity and acceleration at both ends."""
    t = np.clip(t, 0.0, 1.0)
    return 10 * t**3 - 15 * t**4 + 6 * t**5


def joint_trajectory(start, goal, steps: int = 100, ease=smoothstep) -> np.ndarray:
    """(steps + 1, n) array of poses from start to goal, interpolated in
    joint space. The end effector does NOT move in a straight line."""
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    s = ease(np.linspace(0.0, 1.0, steps + 1))[:, None]
    return start + s * (goal - start)


def sequential_trajectory(start, goal, first: list[int], steps: int = 100,
                          ease=smoothstep) -> np.ndarray:
    """Move the joints in `first` (e.g. [0] for the turntable) to the goal,
    then the rest. Implements "turntable first, then settle the arm"."""
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    mid = start.copy()
    mid[first] = goal[first]
    a = joint_trajectory(start, mid, steps // 2, ease)
    b = joint_trajectory(mid, goal, steps - steps // 2, ease)
    return np.vstack([a, b[1:]])

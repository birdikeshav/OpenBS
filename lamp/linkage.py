"""2D solver for the side-plate linkage (same maths as the web linkage viewer).

Two chained four-bars, solved in the side-plate plane (f forward, u up, metres,
origin at the foot of the fixed strut). Motor angles are radians measured from
the CAD reference pose.

    lower: M1 (arm motor) -> crank -> P -> rod -> R -> disc plate turning about E
    head:  E2 (head motor, on the plate) -> black link -> C -> bracket -> D -> grey bar -> E1

Each loop is closed on the same assembly branch as the CAD pose.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from lamp.config import LinkageGeometry


class LinkageError(ValueError):
    """A four-bar cannot close for these motor angles."""

    def __init__(self, loop: str, arm: float, head: float):
        super().__init__(f"{loop} four-bar can't close at arm {math.degrees(arm):.1f} deg, "
                         f"head {math.degrees(head):.1f} deg")
        self.loop = loop


def _rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _ang(v) -> float:
    return math.atan2(v[1], v[0])


def _cross(a, b) -> float:
    return float(a[0] * b[1] - a[1] * b[0])


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def close_loop(a, b, a0, b0, x0):
    """Where the free joint of a four-bar lands: |x-a| and |x-b| keep their reference
    lengths, on the same side of a->b as x0 was of a0->b0. None if it can't close."""
    r1, r2 = np.linalg.norm(x0 - a0), np.linalg.norm(x0 - b0)
    dv = b - a
    d = float(np.linalg.norm(dv))
    if d < 1e-12 or d > r1 + r2 or d < abs(r1 - r2):
        return None
    k = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h = math.sqrt(max(0.0, r1 * r1 - k * k))
    m = a + dv * (k / d)
    perp = np.array([-dv[1], dv[0]]) / d
    p1, p2 = m + perp * h, m - perp * h
    mode = math.copysign(1.0, _cross(b0 - a0, x0 - a0))
    return p1 if math.copysign(1.0, _cross(dv, p1 - a)) == mode else p2


@dataclass(frozen=True)
class LinkageState:
    points: dict[str, np.ndarray]   # every pivot plus "H" (shade neck) and "M" (shade mouth centre)
    plate_angle: float              # disc plate rotation from CAD pose, rad
    head_pitch: float               # shade axis above horizontal, rad (negative = looking down)

    def __getitem__(self, name: str) -> np.ndarray:
        return self.points[name]

    @property
    def head_direction(self) -> np.ndarray:
        return np.array([math.cos(self.head_pitch), math.sin(self.head_pitch)])


class Linkage:
    def __init__(self, geometry: LinkageGeometry):
        self.g = geometry
        c, d = geometry["C"], geometry["D"]
        v = (c - d) / np.linalg.norm(c - d)
        self._head_dir0 = np.array([v[1], -v[0]])   # perpendicular to the bracket, away from the plate

    def solve(self, arm: float, head: float) -> LinkageState:
        """Positions for motor angles (rad from CAD pose). Raises LinkageError."""
        g = self.g
        M1, P, E, R, E1, E2, C, D = (g[k] for k in ("M1", "P", "E", "R", "E1", "E2", "C", "D"))

        p = M1 + _rot(P - M1, arm)
        r = close_loop(p, E, P, E, R)
        if r is None:
            raise LinkageError("lower", arm, head)
        a_plate = _ang(r - E) - _ang(R - E)
        e1 = E + _rot(E1 - E, a_plate)
        e2 = E + _rot(E2 - E, a_plate)
        c = e2 + _rot(C - E2, a_plate + head)
        d = close_loop(e1, c, E1, C, D)
        if d is None:
            raise LinkageError("head", arm, head)
        a_coup = _ang(c - d) - _ang(C - D)

        hd = _rot(self._head_dir0, a_coup)
        neck = (c + d) / 2 + hd * g.stem_length
        mouth = neck + hd * g.shade_length
        pts = {"O": np.zeros(2), "M1": M1.copy(), "P": p, "E": E.copy(), "R": r,
               "E1": e1, "E2": e2, "C": c, "D": d, "H": neck, "M": mouth}
        return LinkageState(pts, _wrap(a_plate), _ang(hd))

    def closes(self, arm: float, head: float) -> bool:
        try:
            self.solve(arm, head)
            return True
        except LinkageError:
            return False

    def toggle_angles(self, lo: float = -math.pi / 2, hi: float = math.pi / 2,
                      step: float = math.radians(0.5)) -> list[float]:
        """Arm angles where crank and rod line up (the lower four-bar's toggle)."""
        out, prev = [], None
        for a in np.arange(lo, hi + step / 2, step):
            try:
                s = self.solve(float(a), 0.0)
            except LinkageError:
                prev = None
                continue
            x = _cross(s["P"] - s["M1"], s["R"] - s["P"])
            if prev is not None and math.copysign(1, x) != math.copysign(1, prev):
                out.append(float(a) - step / 2)
            prev = x
        return out

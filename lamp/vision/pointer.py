"""Pointing input: the interface, the pure maths, and a fake source.

A PointerSource yields one PointerReading per frame (or None when no hand is
seen). The MediaPipe implementation lives in hand_tracker.py so this module
imports without OpenCV or MediaPipe.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterator, Protocol


@dataclass(frozen=True)
class PointerReading:
    angle: float                 # rad, finger direction in the image, 0 = right, +pi/2 = up
    base: tuple[float, float]    # normalised image coords (0..1, y down)
    tip: tuple[float, float]


def finger_angle(base: tuple[float, float], tip: tuple[float, float]) -> float:
    """Angle of base->tip in the image plane, counter-clockwise from +x.
    Image y points down, so it is negated."""
    return math.atan2(-(tip[1] - base[1]), tip[0] - base[0])


class PointerSource(Protocol):
    def readings(self) -> Iterator[PointerReading | None]: ...
    def close(self) -> None: ...


class FakePointer:
    """Finger sweeping between two angles, for running without a camera."""

    def __init__(self, start: float = -math.pi / 4, end: float = math.pi / 4, frames: int = 120):
        self.start, self.end, self.frames = start, end, frames

    def readings(self):
        for i in range(self.frames):
            t = i / max(1, self.frames - 1)
            a = self.start + (self.end - self.start) * (0.5 - 0.5 * math.cos(2 * math.pi * t))
            base = (0.5, 0.5)
            yield PointerReading(a, base, (base[0] + 0.1 * math.cos(a), base[1] - 0.1 * math.sin(a)))

    def close(self):
        pass

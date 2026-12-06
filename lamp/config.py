"""Load config/robot.yaml into typed objects (metres and radians internally)."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "config" / "robot.yaml"
# OPENBS_CONFIG overrides it, e.g. when lamp is installed by colcon away from the repo.

# Order used whenever motor angles travel as a tuple/array.
MOTORS = ("turntable", "arm", "head")
PIVOTS = ("M1", "P", "E", "R", "E1", "E2", "C", "D")
MM = 1e-3


@dataclass(frozen=True)
class LinkageGeometry:
    """Pivot positions (m) in the side-plate plane at the CAD pose; origin = strut foot."""
    pivots: dict[str, np.ndarray]
    strut_foot_height: float
    stem_length: float
    shade_length: float

    def __getitem__(self, name: str) -> np.ndarray:
        return self.pivots[name]


@dataclass(frozen=True)
class MotorConfig:
    name: str
    id: int | None              # None: no servo fitted, the joint stays at min (== max)
    min: float = -math.pi       # rad from CAD pose
    max: float = math.pi
    direction: int = 1
    cad_tick: int = 2048

    @property
    def fitted(self) -> bool:
        return self.id is not None

    def clamp(self, angle: float) -> float:
        return min(self.max, max(self.min, angle))

    def within(self, angle: float, tol: float = 1e-9) -> bool:
        return self.min - tol <= angle <= self.max + tol


@dataclass(frozen=True)
class ServoBusConfig:
    port: str
    baudrate: int
    ticks_per_rev: int
    speed: int = 0
    acc: int = 0


@dataclass(frozen=True)
class SafetyConfig:
    max_temperature_c: float
    min_cell_voltage: float
    cells: int

    @property
    def min_pack_voltage(self) -> float:
        return self.min_cell_voltage * self.cells


@dataclass(frozen=True)
class CamConfig:
    name: str
    id: int
    direction: int = 1
    rest_tick: int = 2048


@dataclass(frozen=True)
class CamProfileConfig:
    shaft_height: float         # m
    hub_radius: float
    lift_radius: float
    lift_arc: float             # rad


@dataclass(frozen=True)
class HopConfig:
    bus: ServoBusConfig
    cams: dict[str, CamConfig]
    cam: CamProfileConfig
    track: float                # m
    speed: int                  # steps/s
    acc: int
    creep_speed: int
    stop_lead: float            # rad
    rest_tolerance: float       # rad
    crouch: tuple[float, float]     # (arm, pitch) rad
    launch: tuple[float, float]
    overshoot_pitch: float
    timing: dict[str, float]


@dataclass(frozen=True)
class RobotConfig:
    linkage: LinkageGeometry
    servo: ServoBusConfig
    motors: dict[str, MotorConfig]
    hop: HopConfig | None
    neutral_pose: tuple[float, ...]
    safety: SafetyConfig
    source: Path | None = field(default=None, compare=False)

    def motor(self, name: str) -> MotorConfig:
        return self.motors[name]

    @property
    def fitted_motors(self) -> dict[str, MotorConfig]:
        """Motors with a servo on the bus (a joint without one is held fixed)."""
        return {n: m for n, m in self.motors.items() if m.fitted}


def load_config(path: str | Path | None = None) -> RobotConfig:
    path = Path(path or os.environ.get("OPENBS_CONFIG") or DEFAULT_PATH)
    raw = yaml.safe_load(path.read_text())

    lk = raw["linkage"]
    missing = [p for p in PIVOTS if p not in lk]
    if missing:
        raise ValueError(f"{path}: linkage is missing pivots {missing}")
    linkage = LinkageGeometry(
        pivots={p: np.array(lk[p], dtype=float) * MM for p in PIVOTS},
        strut_foot_height=lk["strut_foot_height"] * MM,
        stem_length=lk["stem_length"] * MM,
        shade_length=lk["shade_length"] * MM,
    )

    motors = {}
    for name in MOTORS:
        m = raw["motors"][name] or {}
        if m.get("id") is None:          # no servo fitted: pin the joint
            fixed = math.radians(m.get("fixed_deg", 0))
            motors[name] = MotorConfig(name=name, id=None, min=fixed, max=fixed)
            continue
        motors[name] = MotorConfig(
            name=name, id=int(m["id"]),
            min=math.radians(m.get("min_deg", -180)), max=math.radians(m.get("max_deg", 180)),
            direction=int(m.get("direction", 1)), cad_tick=int(m.get("cad_tick", 2048)),
        )

    return RobotConfig(
        linkage=linkage,
        servo=ServoBusConfig(**raw["servo"]),
        motors=motors,
        hop=_load_hop(raw["hop"], raw["servo"]["ticks_per_rev"]) if "hop" in raw else None,
        neutral_pose=tuple(math.radians(raw["neutral_pose_deg"][n]) for n in MOTORS),
        safety=SafetyConfig(**raw["safety"]),
        source=path,
    )


def _load_hop(h: dict, ticks_per_rev: int) -> HopConfig:
    d = math.radians
    pose = lambda p: (d(p["arm"]), d(p["pitch"]))
    return HopConfig(
        bus=ServoBusConfig(ticks_per_rev=ticks_per_rev, **h["bus"]),
        cams={n: CamConfig(name=n, id=int(c["id"]), direction=int(c.get("direction", 1)),
                           rest_tick=int(c.get("rest_tick", 2048))) for n, c in h["cams"].items()},
        cam=CamProfileConfig(h["cam"]["shaft_height"] * MM, h["cam"]["hub_radius"] * MM,
                             h["cam"]["lift_radius"] * MM, d(h["cam"]["lift_arc_deg"])),
        track=h["track"] * MM,
        speed=int(h["speed"]), acc=int(h.get("acc", 0)), creep_speed=int(h["creep_speed"]),
        stop_lead=d(h["stop_lead_deg"]), rest_tolerance=d(h["rest_tolerance_deg"]),
        crouch=pose(h["crouch"]), launch=pose(h["launch"]), overshoot_pitch=d(h["overshoot_pitch"]),
        timing={k: float(v) for k, v in h["timing"].items()},
    )

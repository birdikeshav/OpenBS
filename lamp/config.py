"""Load config/robot.yaml into typed objects (radians internally)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "config" / "robot.yaml"

# Order used whenever joint angles travel as a tuple/array.
ARM_JOINTS = ("turntable", "shoulder", "elbow", "head_pitch")


@dataclass(frozen=True)
class Geometry:
    shoulder_height: float
    upper_arm: float
    forearm: float
    head_length: float


@dataclass(frozen=True)
class JointConfig:
    name: str
    id: int
    mode: str
    min: float = -math.pi       # rad
    max: float = math.pi        # rad
    direction: int = 1
    offset: float = 0.0         # rad

    def clamp(self, angle: float) -> float:
        return min(self.max, max(self.min, angle))

    def within(self, angle: float, tol: float = 1e-9) -> bool:
        return self.min - tol <= angle <= self.max + tol


@dataclass(frozen=True)
class ServoBusConfig:
    port: str
    baudrate: int
    ticks_per_rev: int
    centre_tick: int


@dataclass(frozen=True)
class SafetyConfig:
    max_temperature_c: float
    min_cell_voltage: float
    cells: int

    @property
    def min_pack_voltage(self) -> float:
        return self.min_cell_voltage * self.cells


@dataclass(frozen=True)
class RobotConfig:
    geometry: Geometry
    servo: ServoBusConfig
    joints: dict[str, JointConfig]
    cams: dict[str, JointConfig]
    neutral_pose: tuple[float, ...]
    safety: SafetyConfig
    source: Path | None = field(default=None, compare=False)

    def joint(self, name: str) -> JointConfig:
        return self.joints[name]


def _joint(name: str, raw: dict) -> JointConfig:
    return JointConfig(
        name=name,
        id=int(raw["id"]),
        mode=raw.get("mode", "position"),
        min=math.radians(raw.get("min_deg", -180)),
        max=math.radians(raw.get("max_deg", 180)),
        direction=int(raw.get("direction", 1)),
        offset=math.radians(raw.get("offset_deg", 0)),
    )


def load_config(path: str | Path | None = None) -> RobotConfig:
    path = Path(path) if path else DEFAULT_PATH
    raw = yaml.safe_load(path.read_text())

    joints = {name: _joint(name, j) for name, j in raw["joints"].items()}
    missing = set(ARM_JOINTS) - joints.keys()
    if missing:
        raise ValueError(f"{path}: missing joints {sorted(missing)}")

    neutral = tuple(math.radians(raw["neutral_pose_deg"][n]) for n in ARM_JOINTS)

    return RobotConfig(
        geometry=Geometry(**raw["geometry"]),
        servo=ServoBusConfig(**raw["servo"]),
        joints=joints,
        cams={name: _joint(name, c) for name, c in raw.get("cams", {}).items()},
        neutral_pose=neutral,
        safety=SafetyConfig(**raw["safety"]),
        source=path,
    )

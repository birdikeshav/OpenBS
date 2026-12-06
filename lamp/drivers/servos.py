"""Servo buses: motors (turntable/arm/head; the turntable may be absent) and hop cams, each with a fake.

The motors and the cams sit on two separate Waveshare adapters (two serial
ports), so polling the cams during a hop never delays the arm's commands.

Everything above this module speaks radians and names. Ticks and bus IDs exist
only here. Motor angles are measured from the CAD pose; cam angles from the
rest position (lobe up), positive in the hopping direction.

Two safety layers live in the motor base class, so no backend can skip them:
  1. each motor is clamped to its software limits;
  2. an optional guard (normally LampKinematics.is_safe) rejects motor
     combinations where the linkage would jam.

The real bus uses Feetech's FTServo_Python SDK (`scservo_sdk`, vendored in
lamp/_vendor/), the upstream of the SDK Waveshare ships with its bus servo
adapter. Only its basic calls are used: PortHandler, sms_sts, ping, ReadPos,
SyncWritePosEx + groupSyncWrite, WheelMode, WriteSpec, read/write1ByteTxRx,
read2ByteTxRx.
"""

from __future__ import annotations

import math
import time
import warnings
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Callable

from lamp.config import MOTORS, HopConfig, MotorConfig, RobotConfig, SafetyConfig

# ST3215 memory table (same addresses in Feetech's sms_sts.py and Waveshare's sts.py)
ADDR_MODE = 33              # 0 = position, 1 = wheel (continuous)
ADDR_TORQUE_ENABLE = 40
ADDR_PRESENT_LOAD = 60      # sign in bit 10, 0.1 % units
ADDR_PRESENT_VOLTAGE = 62   # 0.1 V
ADDR_PRESENT_TEMPERATURE = 63
ADDR_PRESENT_CURRENT = 69   # about 6.5 mA per unit
MAX_TICK = 4095
SPEED_SIGN = 0x8000          # wheel speed: bit 15 = reverse


class UnsafeCommand(ValueError):
    """The guard refused a command (e.g. the linkage would jam)."""


@dataclass(frozen=True)
class ServoStatus:
    voltage: float          # V
    temperature: float      # deg C
    load: float             # signed fraction of max
    current: float          # A


def angle_to_ticks(angle: float, m: MotorConfig, ticks_per_rev: int) -> int:
    t = int(round(m.cad_tick + m.direction * angle * ticks_per_rev / (2 * math.pi)))
    if not 0 <= t <= MAX_TICK:
        raise ValueError(f"{m.name}: {math.degrees(angle):.1f} deg -> tick {t}, outside 0..{MAX_TICK}. "
                         "Check cad_tick calibration (tools/calibrate.py).")
    return t


def ticks_to_angle(ticks: int, m: MotorConfig, ticks_per_rev: int) -> float:
    return (ticks - m.cad_tick) * 2 * math.pi / ticks_per_rev / m.direction


def encode_speed(speed: int) -> int:
    """Signed steps/s -> the servo's sign-magnitude speed word."""
    return min(abs(int(speed)), 0x7FFF) | (SPEED_SIGN if speed < 0 else 0)


def safety_faults(status: dict[str, ServoStatus], s: SafetyConfig) -> list[str]:
    faults = []
    for name, st in status.items():
        if st.temperature > s.max_temperature_c:
            faults.append(f"{name}: {st.temperature:.0f} C > {s.max_temperature_c} C")
        if st.voltage < s.min_pack_voltage:
            faults.append(f"{name}: {st.voltage:.2f} V < {s.min_pack_voltage:.2f} V")
    return faults


class ServoBus(ABC):
    """The position-controlled motors. A joint without a servo (config id: null)
    is held at its fixed angle: it reads as that angle and is never sent."""

    def __init__(self, config: RobotConfig, guard: Callable[[list[float]], bool] | None = None):
        self.config = config
        self.motors = dict(config.motors)
        self.fitted = config.fitted_motors
        self.guard = guard
        self._commanded: dict[str, float] | None = None

    # ---- public API (radians from CAD pose, motor names) ----------------

    def write_positions(self, targets: dict[str, float], speed: int | None = None,
                        acc: int | None = None) -> dict[str, float]:
        """Command motors in one sync write. Angles outside the software limits are
        clamped; a pose the guard rejects raises UnsafeCommand and sends nothing.
        speed/acc 0 mean the servo's maximum. Returns the angles actually commanded."""
        clamped = {n: self.motors[n].clamp(a) for n, a in targets.items()}
        if self.guard is not None:
            if self._commanded is None:
                self._commanded = self.read_positions()
            pose = {**self._commanded, **clamped}
            if not self.guard([pose[n] for n in MOTORS]):
                raise UnsafeCommand("refused: " + ", ".join(f"{n} {math.degrees(pose[n]):.1f} deg" for n in MOTORS))
        tpr = self.config.servo.ticks_per_rev
        ticks = {self.motors[n].id: angle_to_ticks(a, self.motors[n], tpr)
                 for n, a in clamped.items() if n in self.fitted}
        s = self.config.servo
        if ticks:
            self._write_ticks(ticks, s.speed if speed is None else speed, s.acc if acc is None else acc)
        if self._commanded is not None:
            self._commanded.update(clamped)
        return clamped

    def read_positions(self, names=None) -> dict[str, float]:
        names = list(names or self.motors)
        fitted = [n for n in names if n in self.fitted]
        ticks = self._read_ticks([self.motors[n].id for n in fitted]) if fitted else {}
        tpr = self.config.servo.ticks_per_rev
        return {n: ticks_to_angle(ticks[self.motors[n].id], self.motors[n], tpr) if n in self.fitted
                else self.motors[n].min for n in names}

    def read_ticks(self, names=None) -> dict[str, int]:
        """Raw ticks of the fitted motors (a joint without a servo has none)."""
        names = [n for n in (names or self.motors) if n in self.fitted]
        raw = self._read_ticks([self.motors[n].id for n in names])
        return {n: raw[self.motors[n].id] for n in names}

    def read_status(self) -> dict[str, ServoStatus]:
        raw = self._read_status([m.id for m in self.fitted.values()])
        return {n: raw[m.id] for n, m in self.fitted.items()}

    def safety_faults(self) -> list[str]:
        return safety_faults(self.read_status(), self.config.safety)

    @abstractmethod
    def set_torque(self, enabled: bool) -> None: ...

    def close(self) -> None:
        pass

    # ---- backend hooks (IDs and ticks) ------------------------------------

    @abstractmethod
    def _write_ticks(self, ticks_by_id: dict[int, int], speed: int, acc: int) -> None: ...

    @abstractmethod
    def _read_ticks(self, ids: list[int]) -> dict[int, int]: ...

    @abstractmethod
    def _read_status(self, ids: list[int]) -> dict[int, ServoStatus]: ...


class CamBus(ABC):
    """The hop cams, in wheel (continuous rotation) mode on their own adapter."""

    def __init__(self, hop: HopConfig, safety: SafetyConfig | None = None):
        self.hop = hop
        self.cams = dict(hop.cams)
        self.safety = safety
        self.tpr = hop.bus.ticks_per_rev

    def set_speeds(self, speeds: dict[str, int]) -> None:
        """Steps/s, positive = the hopping direction, 0 stops. All cams in one
        sync write, so both start (or stop) on the same packet."""
        if speeds:
            self._write_speeds({self.cams[n].id: int(v) * self.cams[n].direction for n, v in speeds.items()},
                               self.hop.acc)

    def stop(self) -> None:
        self.set_speeds({n: 0 for n in self.cams})

    def read_angles(self, names=None) -> dict[str, float]:
        """Shaft angle from rest (lobe up), in the hopping direction, 0..2pi."""
        names = list(names or self.cams)
        raw = self._read_ticks([self.cams[n].id for n in names])
        out = {}
        for n in names:
            c = self.cams[n]
            out[n] = ((raw[c.id] - c.rest_tick) * c.direction % self.tpr) * 2 * math.pi / self.tpr
        return out

    def read_ticks(self, names=None) -> dict[str, int]:
        names = list(names or self.cams)
        raw = self._read_ticks([self.cams[n].id for n in names])
        return {n: raw[self.cams[n].id] for n in names}

    def read_status(self) -> dict[str, ServoStatus]:
        raw = self._read_status([c.id for c in self.cams.values()])
        return {n: raw[c.id] for n, c in self.cams.items()}

    def safety_faults(self) -> list[str]:
        return safety_faults(self.read_status(), self.safety) if self.safety else []

    @abstractmethod
    def set_torque(self, enabled: bool) -> None: ...

    def close(self) -> None:
        pass

    @abstractmethod
    def _write_speeds(self, speed_by_id: dict[int, int], acc: int) -> None: ...

    @abstractmethod
    def _read_ticks(self, ids: list[int]) -> dict[int, int]: ...

    @abstractmethod
    def _read_status(self, ids: list[int]) -> dict[int, ServoStatus]: ...


# ---------------------------------------------------------------- fakes

class FakeServoBus(ServoBus):
    """In-memory motors. They reach their target instantly."""

    def __init__(self, config: RobotConfig, guard=None, voltage: float = 8.0, temperature: float = 30.0):
        super().__init__(config, guard)
        tpr = config.servo.ticks_per_rev
        self.ticks = {m.id: angle_to_ticks(config.neutral_pose[i], m, tpr)
                      for i, m in enumerate(config.motors[n] for n in MOTORS) if m.fitted}
        self.torque = False
        self.status = ServoStatus(voltage, temperature, 0.0, 0.0)
        self.writes = 0
        self.history: list[tuple[int, int, dict[int, int]]] = []   # (speed, acc, ticks) per write

    def set_torque(self, enabled: bool) -> None:
        self.torque = enabled

    def _write_ticks(self, ticks_by_id, speed, acc):
        self.ticks.update(ticks_by_id)
        self.writes += 1
        self.history.append((speed, acc, dict(ticks_by_id)))

    def _read_ticks(self, ids):
        return {i: self.ticks[i] for i in ids}

    def _read_status(self, ids):
        return {i: self.status for i in ids}


class FakeCamBus(CamBus):
    """Cams that turn at the commanded speed, integrated against `clock`.

    `latency` delays every speed change (a crude stand-in for the bus round
    trip and the servo's acceleration), so stop logic is tested against
    overshoot, not a perfect motor. `stuck` names cams that never move."""

    def __init__(self, hop: HopConfig, clock=time.monotonic, latency: float = 0.0,
                 stuck=(), start_ticks: dict[str, int] | None = None, safety=None):
        super().__init__(hop, safety)
        self.clock = clock
        self.latency = latency
        self.stuck = {self.cams[n].id for n in stuck}
        start_ticks = start_ticks or {}
        self.pos = {c.id: float(start_ticks.get(n, c.rest_tick)) for n, c in self.cams.items()}
        self.speed = {c.id: 0.0 for c in self.cams.values()}
        self.pending: list[tuple[float, int, float]] = []          # (apply_at, id, speed)
        self.speed_writes: list[dict[int, int]] = []
        self.torque = False
        self._t = clock()
        self.status = ServoStatus(8.0, 30.0, 0.0, 0.0)

    def _integrate(self, t):
        dt = t - self._t
        if dt > 0:
            for i in self.pos:
                if i not in self.stuck:
                    self.pos[i] += self.speed[i] * dt
            self._t = t

    def _advance(self):
        now = self.clock()
        due = sorted(p for p in self.pending if p[0] <= now)
        self.pending = [p for p in self.pending if p[0] > now]
        for at, sid, v in due:
            self._integrate(at)
            self.speed[sid] = v
        self._integrate(now)

    def set_torque(self, enabled: bool) -> None:
        self.torque = enabled

    def _write_speeds(self, speed_by_id, acc):
        self._advance()
        self.speed_writes.append(dict(speed_by_id))
        for sid, v in speed_by_id.items():
            self.pending.append((self.clock() + self.latency, sid, float(v)))
        self._advance()

    def _read_ticks(self, ids):
        self._advance()
        return {i: int(round(self.pos[i])) % self.tpr for i in ids}

    def _read_status(self, ids):
        return {i: self.status for i in ids}


# ---------------------------------------------------------------- real hardware

def load_sdk():
    """Return the servo SDK module, with a `packet(port)` factory added.

    Default: Feetech's FTServo_Python SDK, vendored as lamp._vendor.scservo_sdk.
    It is the upstream of Waveshare's STservo_sdk: same calls, but the packet
    class is `sms_sts` instead of `sts`. Waveshare's copy is used as a fallback.
    """
    try:
        from lamp._vendor import scservo_sdk as sdk
        sdk.packet = sdk.sms_sts
        return sdk
    except ImportError as e:   # pyserial missing, most likely
        error = e
    try:
        import STservo_sdk as sdk
        sdk.packet = sdk.sts
        return sdk
    except ImportError:
        raise ImportError(f"servo SDK unavailable: {error} (pip install pyserial)") from error


class _SdkLink:
    """One Waveshare adapter: port, packet handler and checked SDK calls."""

    def __init__(self, sdk, port: str, baudrate: int):
        self.sdk = sdk or load_sdk()
        self.port = self.sdk.PortHandler(port)
        if not self.port.openPort():
            raise IOError(f"cannot open {self.port.getPortName()}")
        if not self.port.setBaudRate(baudrate):
            self.port.closePort()
            raise IOError(f"cannot set baud rate {baudrate} on {port}")
        self.pkt = self.sdk.packet(self.port)

    def check(self, result, what: str):
        """SDK calls return (comm, err) or (value, comm, err)."""
        comm, err = result[-2], result[-1]
        if comm != self.sdk.COMM_SUCCESS:
            raise IOError(f"{what}: {self.pkt.getTxRxResult(comm)}")
        if err:
            raise IOError(f"{what}: {self.pkt.getRxPacketError(err)}")
        return result[0] if len(result) == 3 else None

    def ping(self, sid: int) -> int | None:
        model, comm, _ = self.pkt.ping(sid)
        return model if comm == self.sdk.COMM_SUCCESS else None

    def set_torque(self, ids, enabled: bool) -> None:
        for sid in ids:
            self.check(self.pkt.write1ByteTxRx(sid, ADDR_TORQUE_ENABLE, int(enabled)), f"torque id {sid}")

    def sync_write(self, params: dict[int, tuple[int, int, int]]) -> None:
        """{id: (position, speed word, acc)} in one packet (SyncWritePosEx)."""
        g = self.pkt.groupSyncWrite
        try:
            for sid, (pos, speed, acc) in params.items():
                if not self.pkt.SyncWritePosEx(sid, pos, speed, acc):
                    raise IOError(f"sync write: could not add id {sid}")
            comm = g.txPacket()
            if comm != self.sdk.COMM_SUCCESS:
                raise IOError(f"sync write: {self.pkt.getTxRxResult(comm)}")
        finally:
            g.clearParam()

    def read_ticks(self, ids):
        return {i: self.check(self.pkt.ReadPos(i), f"read position id {i}") for i in ids}

    def read_status(self, ids):
        out = {}
        for i in ids:
            v = self.check(self.pkt.read1ByteTxRx(i, ADDR_PRESENT_VOLTAGE), f"voltage id {i}")
            t = self.check(self.pkt.read1ByteTxRx(i, ADDR_PRESENT_TEMPERATURE), f"temperature id {i}")
            ld = self.check(self.pkt.read2ByteTxRx(i, ADDR_PRESENT_LOAD), f"load id {i}")
            cu = self.check(self.pkt.read2ByteTxRx(i, ADDR_PRESENT_CURRENT), f"current id {i}")
            load = (-(ld & 0x3FF) if ld & 0x400 else ld) / 1000.0
            out[i] = ServoStatus(v / 10.0, float(t), load, (cu & 0x7FFF) * 0.0065)
        return out

    def close(self) -> None:
        self.port.closePort()


class STS3215Bus(ServoBus):
    """The motors, through the first Waveshare adapter (config `servo`).

    Not yet run against hardware: check tools/servo_scan.py first, then
    tools/jog.py with small moves."""

    def __init__(self, config: RobotConfig, guard=None, sdk=None, port=None):
        super().__init__(config, guard)
        self.link = _SdkLink(sdk, port or config.servo.port, config.servo.baudrate)
        self.sdk, self.port, self.pkt = self.link.sdk, self.link.port, self.link.pkt

    def ping(self, sid: int) -> int | None:
        return self.link.ping(sid)

    def set_torque(self, enabled: bool) -> None:
        self.link.set_torque([m.id for m in self.fitted.values()], enabled)

    def _write_ticks(self, ticks_by_id, speed, acc):
        self.link.sync_write({sid: (tick, speed, acc) for sid, tick in ticks_by_id.items()})

    def _read_ticks(self, ids):
        return self.link.read_ticks(ids)

    def _read_status(self, ids):
        return self.link.read_status(ids)

    def close(self) -> None:
        self.link.close()


class STS3215CamBus(CamBus):
    """The hop cams, through the second Waveshare adapter (config `hop.bus`).

    Cams that don't answer are dropped with a warning, so the rest of the lamp
    can be brought up before the base is wired."""

    def __init__(self, hop: HopConfig, safety: SafetyConfig | None = None, sdk=None, port=None):
        super().__init__(hop, safety)
        self.link = _SdkLink(sdk, port or hop.bus.port, hop.bus.baudrate)
        self.sdk, self.port, self.pkt = self.link.sdk, self.link.port, self.link.pkt
        for name, cam in list(self.cams.items()):
            if self.link.ping(cam.id) is None:
                warnings.warn(f"cam {name} (id {cam.id}) not found on {hop.bus.port}; it is disabled")
                del self.cams[name]
            else:
                self.link.check(self.pkt.WheelMode(cam.id), f"wheel mode {name} (id {cam.id})")

    def set_torque(self, enabled: bool) -> None:
        self.link.set_torque([c.id for c in self.cams.values()], enabled)

    def _write_speeds(self, speed_by_id, acc):
        # In wheel mode the position field is ignored and the speed field sets
        # the rotation speed, so SyncWritePosEx starts every cam in one packet.
        self.link.sync_write({sid: (0, encode_speed(v), acc) for sid, v in speed_by_id.items()})

    def _read_ticks(self, ids):
        return self.link.read_ticks(ids)

    def _read_status(self, ids):
        return self.link.read_status(ids)

    def close(self) -> None:
        self.link.close()

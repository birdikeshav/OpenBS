"""Servo bus: one interface, a fake for --sim, and the real STS3215 bus.

Everything above this module speaks radians and joint names. Ticks and bus
IDs exist only here. Joint limits are enforced here, in the base class, so
no caller (real or fake) can bypass them.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

from lamp.config import JointConfig, RobotConfig


@dataclass(frozen=True)
class ServoStatus:
    voltage: float          # V
    temperature: float      # deg C
    load: float             # signed, fraction of max
    current: float          # A


def angle_to_ticks(angle: float, joint: JointConfig, ticks_per_rev: int, centre: int) -> int:
    raw = joint.direction * angle + joint.offset
    return int(round(centre + raw * ticks_per_rev / (2 * math.pi)))


def ticks_to_angle(ticks: int, joint: JointConfig, ticks_per_rev: int, centre: int) -> float:
    raw = (ticks - centre) * 2 * math.pi / ticks_per_rev
    return (raw - joint.offset) / joint.direction


class ServoBus(ABC):
    def __init__(self, config: RobotConfig):
        self.config = config
        self.joints = dict(config.joints)
        self.cams = dict(config.cams)

    # ---- conversions -----------------------------------------------------

    def _to_ticks(self, name: str, angle: float) -> int:
        s = self.config.servo
        return angle_to_ticks(angle, self.joints[name], s.ticks_per_rev, s.centre_tick)

    def _to_angle(self, name: str, ticks: int) -> float:
        s = self.config.servo
        return ticks_to_angle(ticks, self.joints[name], s.ticks_per_rev, s.centre_tick)

    # ---- public API (radians, names) ------------------------------------

    def write_positions(self, targets: dict[str, float], speed: int = 0, acc: int = 0) -> dict[str, float]:
        """Command joints in one sync write. Angles outside the joint limits are
        clamped. Returns the angles actually commanded."""
        clamped = {n: self.joints[n].clamp(a) for n, a in targets.items()}
        self._write_ticks({self.joints[n].id: self._to_ticks(n, a) for n, a in clamped.items()},
                          speed, acc)
        return clamped

    def read_positions(self, names=None) -> dict[str, float]:
        names = list(names or self.joints)
        ticks = self._read_ticks([self.joints[n].id for n in names])
        return {n: self._to_angle(n, ticks[self.joints[n].id]) for n in names}

    def set_cam_speeds(self, speeds: dict[str, int]) -> None:
        """Motor (wheel) mode speed in servo units; 0 stops. One sync write."""
        self._write_speeds({self.cams[n].id: s for n, s in speeds.items()})

    def read_cam_ticks(self, name: str) -> int:
        """Raw 0..4095 shaft position of a cam, for stopping it lobe-up."""
        return self._read_ticks([self.cams[name].id])[self.cams[name].id]

    def read_status(self) -> dict[str, ServoStatus]:
        everyone = {**self.joints, **self.cams}
        raw = self._read_status([j.id for j in everyone.values()])
        return {n: raw[j.id] for n, j in everyone.items()}

    def safety_faults(self) -> list[str]:
        s = self.config.safety
        faults = []
        for name, st in self.read_status().items():
            if st.temperature > s.max_temperature_c:
                faults.append(f"{name}: {st.temperature:.0f} C > {s.max_temperature_c} C")
            if st.voltage < s.min_pack_voltage:
                faults.append(f"{name}: {st.voltage:.2f} V < {s.min_pack_voltage:.2f} V")
        return faults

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
    def _write_speeds(self, speed_by_id: dict[int, int]) -> None: ...

    @abstractmethod
    def _read_status(self, ids: list[int]) -> dict[int, ServoStatus]: ...


class FakeServoBus(ServoBus):
    """In-memory bus. Joints reach their target instantly; cams don't move."""

    def __init__(self, config: RobotConfig, voltage: float = 8.0, temperature: float = 30.0):
        super().__init__(config)
        centre = config.servo.centre_tick
        self.ticks = {j.id: centre for j in {**self.joints, **self.cams}.values()}
        self.speeds: dict[int, int] = {}
        self.torque = False
        self.status = ServoStatus(voltage, temperature, 0.0, 0.0)
        self.writes = 0

    def set_torque(self, enabled: bool) -> None:
        self.torque = enabled

    def _write_ticks(self, ticks_by_id, speed, acc):
        self.ticks.update(ticks_by_id)
        self.writes += 1

    def _read_ticks(self, ids):
        return {i: self.ticks[i] for i in ids}

    def _write_speeds(self, speed_by_id):
        self.speeds.update(speed_by_id)

    def _read_status(self, ids):
        return {i: self.status for i in ids}


class STS3215Bus(ServoBus):
    """Feetech STS3215 over a USB bus adapter (pip install feetech-servo-sdk).

    NOT YET TESTED ON HARDWARE. Register addresses are from the STS memory
    table; check them against your servo firmware before trusting status.
    """

    ADDR_TORQUE_ENABLE = 40
    ADDR_PRESENT_LOAD = 60
    ADDR_PRESENT_VOLTAGE = 62       # 0.1 V units
    ADDR_PRESENT_TEMPERATURE = 63   # deg C
    ADDR_PRESENT_CURRENT = 69       # 6.5 mA units

    def __init__(self, config: RobotConfig):
        super().__init__(config)
        import scservo_sdk as sdk  # imported here so --sim needs no SDK

        self._sdk = sdk
        self.port = sdk.PortHandler(config.servo.port)
        if not self.port.openPort():
            raise IOError(f"cannot open {config.servo.port}")
        if not self.port.setBaudRate(config.servo.baudrate):
            raise IOError(f"cannot set baud rate {config.servo.baudrate}")
        self.pkt = sdk.sms_sts(self.port)
        for cam in self.cams.values():
            self._check(self.pkt.WheelMode(cam.id), f"wheel mode id {cam.id}")

    def _check(self, result, what: str):
        comm, err = result[-2], result[-1]
        if comm != self._sdk.COMM_SUCCESS:
            raise IOError(f"{what}: {self.pkt.getTxRxResult(comm)}")
        if err:
            raise IOError(f"{what}: {self.pkt.getRxPacketError(err)}")
        return result[0] if len(result) == 3 else None

    def set_torque(self, enabled: bool) -> None:
        for j in {**self.joints, **self.cams}.values():
            self._check(self.pkt.write1ByteTxRx(j.id, self.ADDR_TORQUE_ENABLE, int(enabled)),
                        f"torque id {j.id}")

    def _write_ticks(self, ticks_by_id, speed, acc):
        for sid, tick in ticks_by_id.items():
            self.pkt.SyncWritePosEx(sid, tick, speed, acc)
        self.pkt.groupSyncWrite.txPacket()
        self.pkt.groupSyncWrite.clearParam()

    def _read_ticks(self, ids):
        return {i: self._check(self.pkt.ReadPos(i), f"read pos id {i}") for i in ids}

    def _write_speeds(self, speed_by_id):
        for sid, speed in speed_by_id.items():
            self._check(self.pkt.WriteSpec(sid, speed, 0), f"wheel speed id {sid}")

    def _read_status(self, ids):
        out = {}
        for i in ids:
            v = self._check(self.pkt.read1ByteTxRx(i, self.ADDR_PRESENT_VOLTAGE), f"voltage id {i}")
            t = self._check(self.pkt.read1ByteTxRx(i, self.ADDR_PRESENT_TEMPERATURE), f"temp id {i}")
            ld = self._check(self.pkt.read2ByteTxRx(i, self.ADDR_PRESENT_LOAD), f"load id {i}")
            cu = self._check(self.pkt.read2ByteTxRx(i, self.ADDR_PRESENT_CURRENT), f"current id {i}")
            load = self.pkt.scs_tohost(ld, 10) / 1000.0
            out[i] = ServoStatus(v / 10.0, float(t), load, cu * 0.0065)
        return out

    def close(self) -> None:
        self.port.closePort()

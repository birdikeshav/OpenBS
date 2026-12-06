import math

import pytest

from lamp.config import load_config
from lamp.drivers.servos import (FakeCamBus, FakeServoBus, STS3215Bus, STS3215CamBus, UnsafeCommand,
                                 angle_to_ticks, encode_speed, ticks_to_angle)
from lamp.kinematics import LampKinematics
from tests import fake_stservo as sdk

D = math.radians


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture
def bus(cfg):
    sdk.BUS.clear()
    for m in cfg.motors.values():
        sdk.BUS[m.id] = sdk.Servo(m.cad_tick)
    kin = LampKinematics(cfg)
    b = STS3215Bus(cfg, guard=kin.is_safe, sdk=sdk, port="TEST")
    yield b
    b.close()


# ---------------------------------------------------------------- conversions

def test_ticks_round_trip(cfg):
    m, tpr = cfg.motor("arm"), cfg.servo.ticks_per_rev
    assert angle_to_ticks(0, m, tpr) == m.cad_tick
    assert angle_to_ticks(D(90), m, tpr) == m.cad_tick + 1024
    for a in (D(5), D(33.3), D(59)):
        assert ticks_to_angle(angle_to_ticks(a, m, tpr), m, tpr) == pytest.approx(a, abs=2 * math.pi / 4096)


def test_tick_outside_servo_range_is_an_error(cfg):
    m = cfg.motor("turntable")
    with pytest.raises(ValueError, match="cad_tick"):
        angle_to_ticks(D(190), m, 4096)


# ---------------------------------------------------------------- real bus over the fake SDK

def test_opens_motor_port(cfg, bus):
    assert bus.port.is_open and bus.port.baudrate == cfg.servo.baudrate
    assert bus.port.port_name == "TEST"


def test_sync_write_sends_one_packet_and_servos_follow(cfg, bus):
    sent = bus.write_positions({"arm": D(30), "head": D(-20)})
    pkts = bus.pkt.groupSyncWrite.packets
    assert len(pkts) == 1 and set(pkts[0]) == {cfg.motor("arm").id, cfg.motor("head").id}
    got = bus.read_positions(["arm", "head"])
    assert got["arm"] == pytest.approx(sent["arm"], abs=1e-3)
    assert got["head"] == pytest.approx(sent["head"], abs=1e-3)
    assert bus.pkt.groupSyncWrite.data == {}   # params cleared for the next write


def test_limits_are_clamped(cfg, bus):
    sent = bus.write_positions({"turntable": D(200), "arm": D(-20)})
    assert sent["turntable"] == pytest.approx(D(170))
    assert sent["arm"] == pytest.approx(cfg.motor("arm").min)


def test_guard_blocks_linkage_jam(cfg):
    sdk.BUS.clear()
    for m in cfg.motors.values():
        sdk.BUS[m.id] = sdk.Servo(m.cad_tick)
    b = STS3215Bus(cfg, guard=lambda q: False, sdk=sdk, port="TEST")
    before = dict(sdk.BUS[cfg.motor("arm").id].mem)
    with pytest.raises(UnsafeCommand):
        b.write_positions({"arm": D(30)})
    assert sdk.BUS[cfg.motor("arm").id].mem == before   # nothing sent


def test_missing_servo_raises_with_sdk_message(cfg, bus):
    del sdk.BUS[cfg.motor("head").id]
    with pytest.raises(IOError, match="no status packet"):
        bus.read_positions(["head"])


def test_torque_and_status(cfg, bus):
    bus.set_torque(True)
    assert all(sdk.BUS[m.id].mem[40] == 1 for m in cfg.motors.values())
    st = bus.read_status()["arm"]
    assert st.voltage == pytest.approx(8.1) and st.temperature == 31
    assert bus.safety_faults() == []


# ---------------------------------------------------------------- cam bus (second adapter)

@pytest.fixture
def cam_bus(cfg):
    sdk.BUS.clear()
    for c in cfg.hop.cams.values():
        sdk.BUS[c.id] = sdk.Servo(c.rest_tick)
    b = STS3215CamBus(cfg.hop, cfg.safety, sdk=sdk, port="CAMS")
    yield b
    b.close()


def test_cam_bus_uses_its_own_port_and_wheel_mode(cfg, cam_bus):
    assert cam_bus.port.port_name == "CAMS" and cam_bus.port.baudrate == cfg.hop.bus.baudrate
    assert all(sdk.BUS[c.id].mem[33] == 1 for c in cfg.hop.cams.values())


def test_speed_word_sign_bit():
    assert encode_speed(800) == 800
    assert encode_speed(-800) == 0x8000 | 800
    assert encode_speed(0) == 0


def test_both_cams_start_in_one_packet_with_their_directions(cfg, cam_bus):
    cam_bus.set_speeds({"cam_left": 3000, "cam_right": 3000})
    pkts = cam_bus.pkt.groupSyncWrite.packets
    assert len(pkts) == 1
    for c in cfg.hop.cams.values():
        assert sdk.BUS[c.id].speed == 3000 * c.direction    # mirrored cam spins the other way
    cam_bus.stop()
    assert all(sdk.BUS[c.id].speed == 0 for c in cfg.hop.cams.values())


def test_cam_angles_measured_from_rest_in_hop_direction(cfg, cam_bus):
    left, right = cfg.hop.cams["cam_left"], cfg.hop.cams["cam_right"]
    sdk.BUS[left.id].mem[56] = (left.rest_tick + 1024 * left.direction) % 4096
    sdk.BUS[right.id].mem[56] = (right.rest_tick + 1024 * right.direction) % 4096
    ang = cam_bus.read_angles()
    assert ang["cam_left"] == pytest.approx(math.pi / 2)
    assert ang["cam_right"] == pytest.approx(math.pi / 2)


def test_missing_cam_warns_and_is_dropped(cfg):
    sdk.BUS.clear()
    sdk.BUS[cfg.hop.cams["cam_left"].id] = sdk.Servo()
    with pytest.warns(UserWarning, match="cam_right"):
        b = STS3215CamBus(cfg.hop, sdk=sdk, port="CAMS")
    assert list(b.cams) == ["cam_left"]


def test_fake_cam_bus_turns_with_time(cfg):
    t = [0.0]
    b = FakeCamBus(cfg.hop, clock=lambda: t[0])
    b.set_speeds({"cam_left": 1024})          # a quarter turn per second
    t[0] = 1.0
    assert b.read_angles(["cam_left"])["cam_left"] == pytest.approx(math.pi / 2, abs=0.01)


# ---------------------------------------------------------------- fake bus

def test_fake_bus_starts_at_neutral_and_guards(cfg):
    kin = LampKinematics(cfg)
    b = FakeServoBus(cfg, guard=kin.is_safe)
    pos = b.read_positions()
    assert pos["arm"] == pytest.approx(cfg.neutral_pose[1], abs=1e-3)
    b.write_positions({"head": D(10)})
    assert b.writes == 1


def test_safety_faults(cfg):
    assert any("V <" in f for f in FakeServoBus(cfg, voltage=6.5).safety_faults())
    assert any("C >" in f for f in FakeServoBus(cfg, temperature=80).safety_faults())


# ---------------------------------------------------------------- real (vendored) SDK

def test_vendored_sdk_has_every_call_the_driver_uses():
    """The fake mirrors the SDK; this checks the SDK still matches the fake."""
    pytest.importorskip("serial")
    from lamp.drivers.servos import load_sdk
    real = load_sdk()
    assert real.__name__ == "lamp._vendor.scservo_sdk"
    assert real.packet is real.sms_sts and real.COMM_SUCCESS == sdk.COMM_SUCCESS
    for name in ("ping", "ReadPos", "SyncWritePosEx", "WheelMode", "WriteSpec", "write1ByteTxRx",
                 "read1ByteTxRx", "read2ByteTxRx", "getTxRxResult", "getRxPacketError"):
        assert callable(getattr(real.sms_sts, name)), name
    pkt = real.sms_sts(real.PortHandler("unused"))          # no I/O until a packet is sent
    assert pkt.SyncWritePosEx(2, 3000, 1500, 50)
    assert pkt.groupSyncWrite.data_dict[2] == [50, 3000 & 0xFF, 3000 >> 8, 0, 0, 1500 & 0xFF, 1500 >> 8]


# ---------------------------------------------------------------- tools

def test_calibrate_updates_motor_and_cam_ticks(cfg, tmp_path):
    from tools.calibrate import update_yaml
    p = tmp_path / "robot.yaml"
    p.write_text(cfg.source.read_text())
    update_yaml(p, "cad_tick", {"arm": 1234})
    update_yaml(p, "rest_tick", {"cam_right": 777})
    new = load_config(p)
    assert new.motor("arm").cad_tick == 1234 and new.motor("head").cad_tick == cfg.motor("head").cad_tick
    assert new.hop.cams["cam_right"].rest_tick == 777


# ---------------------------------------------------------------- build without a turntable

@pytest.fixture
def pinned():
    from lamp.config import DEFAULT_PATH
    c = load_config(DEFAULT_PATH)               # the real file: turntable id: null
    assert not c.motor("turntable").fitted
    return c


def test_missing_turntable_is_pinned_and_never_sent(pinned):
    kin = LampKinematics(pinned)
    sdk.BUS.clear()
    for m in pinned.fitted_motors.values():
        sdk.BUS[m.id] = sdk.Servo(m.cad_tick)
    b = STS3215Bus(pinned, guard=kin.is_safe, sdk=sdk, port="TEST")
    try:
        assert set(b.read_positions()) == {"turntable", "arm", "head"}
        assert b.read_positions()["turntable"] == 0.0
        sent = b.write_positions({"turntable": D(45), "arm": D(20), "head": 0.0})
        assert sent["turntable"] == 0.0                         # clamped to the fixed angle
        assert set(b.read_ticks()) == {"arm", "head"} == set(b.read_status())
        b.set_torque(True)
        assert set(sdk.BUS) == {m.id for m in pinned.fitted_motors.values()}
    finally:
        b.close()


def test_look_at_without_turntable_keeps_heading(pinned):
    from lamp.kinematics import UnreachableError
    kin = LampKinematics(pinned)
    q = kin.look_at([0.35, 0.0, 0.0])                            # straight ahead: fine
    assert q[0] == 0.0
    with pytest.raises(UnreachableError):
        kin.look_at([0.0, 0.35, 0.0])                            # to the side: needs the turntable

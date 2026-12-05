import math

import numpy as np
import pytest

from lamp.behavior.point import pose_from_finger
from lamp.config import ARM_JOINTS, load_config
from lamp.drivers.servos import FakeServoBus, angle_to_ticks, ticks_to_angle
from lamp.kinematics import LampKinematics
from lamp.motion import joint_trajectory, minimum_jerk, sequential_trajectory, smoothstep
from lamp.vision.pointer import FakePointer, finger_angle


@pytest.fixture(scope="module")
def config():
    return load_config()


# ---------------------------------------------------------------- motion

@pytest.mark.parametrize("ease", [smoothstep, minimum_jerk])
def test_ease_endpoints_and_monotonic(ease):
    t = np.linspace(0, 1, 101)
    s = ease(t)
    assert s[0] == 0 and s[-1] == 1
    assert np.all(np.diff(s) >= 0)
    assert np.diff(s)[0] < 1e-3 and np.diff(s)[-1] < 1e-3  # eased start and stop


def test_joint_trajectory_endpoints():
    a, b = np.zeros(4), np.array([1.0, -0.5, 0.2, 0.3])
    traj = joint_trajectory(a, b, steps=50)
    assert traj.shape == (51, 4)
    np.testing.assert_allclose(traj[0], a)
    np.testing.assert_allclose(traj[-1], b)


def test_sequential_moves_turntable_first():
    a, b = np.zeros(4), np.array([1.0, 0.5, -0.5, 0.2])
    traj = sequential_trajectory(a, b, first=[0], steps=40)
    half = len(traj) // 2
    np.testing.assert_allclose(traj[:half, 1:], 0)          # arm still while turning
    np.testing.assert_allclose(traj[half:, 0], 1.0)         # turntable done
    np.testing.assert_allclose(traj[-1], b)


# ---------------------------------------------------------------- servos

def test_ticks_round_trip(config):
    j = config.joint("shoulder")
    s = config.servo
    assert angle_to_ticks(0, j, s.ticks_per_rev, s.centre_tick) == s.centre_tick
    assert angle_to_ticks(math.pi / 2, j, s.ticks_per_rev, s.centre_tick) == s.centre_tick + 1024
    for a in (-1.0, 0.3, 1.5):
        t = angle_to_ticks(a, j, s.ticks_per_rev, s.centre_tick)
        assert ticks_to_angle(t, j, s.ticks_per_rev, s.centre_tick) == pytest.approx(a, abs=2 * math.pi / 4096)


def test_bus_clamps_to_limits(config):
    bus = FakeServoBus(config)
    sent = bus.write_positions({"turntable": math.radians(200), "shoulder": 0.5})
    assert sent["turntable"] == pytest.approx(math.radians(170))
    got = bus.read_positions(["turntable", "shoulder"])
    assert got["turntable"] == pytest.approx(math.radians(170), abs=1e-3)
    assert got["shoulder"] == pytest.approx(0.5, abs=1e-3)
    assert bus.writes == 1  # one sync write for both joints


def test_safety_faults(config):
    assert FakeServoBus(config).safety_faults() == []
    low = FakeServoBus(config, voltage=6.5)
    assert any("V <" in f for f in low.safety_faults())
    hot = FakeServoBus(config, temperature=80)
    assert any("C >" in f for f in hot.safety_faults())


# ---------------------------------------------------------------- pointing

def test_finger_angle_image_convention():
    assert finger_angle((0.5, 0.5), (0.6, 0.5)) == pytest.approx(0)            # right
    assert finger_angle((0.5, 0.5), (0.5, 0.4)) == pytest.approx(math.pi / 2)  # up (y down)


def test_pose_from_finger_sets_head_pitch(config):
    kin = LampKinematics(config)
    q = pose_from_finger(math.radians(-20), kin)
    assert kin.within_limits(q)
    st = kin.forward(q)
    assert math.degrees(math.asin(st.look_direction[2])) == pytest.approx(-20)
    np.testing.assert_allclose(q[:3], config.neutral_pose[:3])


def test_fake_pointer_drives_fake_bus(config):
    kin = LampKinematics(config)
    bus = FakeServoBus(config)
    n = 0
    for r in FakePointer(frames=30).readings():
        bus.write_positions(dict(zip(ARM_JOINTS, pose_from_finger(r.angle, kin))))
        n += 1
    assert n == 30 and bus.writes == 30

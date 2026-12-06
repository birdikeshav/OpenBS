import math

import numpy as np
import pytest

from lamp.behavior.point import pose_from_finger
from lamp.config import MOTORS, load_config
from lamp.drivers.servos import FakeServoBus
from lamp.kinematics import LampKinematics
from lamp.motion import joint_trajectory, minimum_jerk, sequential_trajectory, smoothstep
from lamp.vision.pointer import FakePointer, finger_angle


@pytest.fixture(scope="module")
def config():
    return load_config()


@pytest.fixture(scope="module")
def kin(config):
    return LampKinematics(config)


# ---------------------------------------------------------------- motion

@pytest.mark.parametrize("ease", [smoothstep, minimum_jerk])
def test_ease_endpoints_and_monotonic(ease):
    s = ease(np.linspace(0, 1, 101))
    assert s[0] == 0 and s[-1] == 1
    assert np.all(np.diff(s) >= 0)
    assert np.diff(s)[0] < 1e-3 and np.diff(s)[-1] < 1e-3


def test_joint_trajectory_endpoints():
    a, b = np.zeros(3), np.array([1.0, 0.5, -0.2])
    traj = joint_trajectory(a, b, steps=50)
    assert traj.shape == (51, 3)
    np.testing.assert_allclose(traj[[0, -1]], [a, b])


def test_sequential_moves_turntable_first():
    a, b = np.zeros(3), np.array([1.0, 0.5, -0.5])
    traj = sequential_trajectory(a, b, first=[0], steps=40)
    half = len(traj) // 2
    np.testing.assert_allclose(traj[:half, 1:], 0)
    np.testing.assert_allclose(traj[half:, 0], 1.0)
    np.testing.assert_allclose(traj[-1], b)


def test_trajectories_inside_limits_stay_safe(kin, config):
    a = np.array(config.neutral_pose)
    b = np.array([math.radians(-90), config.motor("arm").max, config.motor("head").min])
    assert all(kin.is_safe(q) for q in joint_trajectory(a, b, 60))


# ---------------------------------------------------------------- pointing

def test_finger_angle_image_convention():
    assert finger_angle((0.5, 0.5), (0.6, 0.5)) == pytest.approx(0)
    assert finger_angle((0.5, 0.5), (0.5, 0.4)) == pytest.approx(math.pi / 2)


def test_pose_from_finger_sets_head_pitch(kin, config):
    q = pose_from_finger(math.radians(-20), kin)
    assert kin.is_safe(q)
    assert math.degrees(kin.forward(q).head_pitch) == pytest.approx(-20, abs=0.01)
    np.testing.assert_allclose(q[:2], config.neutral_pose[:2])


def test_pointing_left_mirrors_pointing_right(kin):
    right = pose_from_finger(math.radians(-15), kin)
    left = pose_from_finger(math.radians(-165), kin)
    np.testing.assert_allclose(left, right, atol=1e-6)


def test_out_of_window_finger_clamps_to_edge(kin):
    q = pose_from_finger(math.radians(89), kin)
    assert kin.is_safe(q)
    assert q[2] == pytest.approx(kin.config.motor("head").max)


def test_fake_pointer_drives_guarded_bus(config, kin):
    bus = FakeServoBus(config, guard=kin.is_safe)
    q = np.array(config.neutral_pose)
    for r in FakePointer(frames=30).readings():
        q = pose_from_finger(r.angle, kin, q)
        bus.write_positions(dict(zip(MOTORS, q)))
    assert bus.writes == 30

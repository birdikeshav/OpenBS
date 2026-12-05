import math

import numpy as np
import pytest

from lamp.config import load_config
from lamp.kinematics import LampKinematics, UnreachableError


@pytest.fixture(scope="module")
def kin():
    return LampKinematics(load_config())


def test_zero_pose_is_straight_out_along_x(kin):
    g = kin.config.geometry
    st = kin.forward([0, 0, 0, 0])
    np.testing.assert_allclose(st.shoulder, [0, 0, g.shoulder_height])
    np.testing.assert_allclose(st.head, [g.upper_arm + g.forearm + g.head_length, 0, g.shoulder_height])
    np.testing.assert_allclose(st.look_direction, [1, 0, 0], atol=1e-12)


def test_turntable_positive_turns_left(kin):
    st = kin.forward([math.pi / 2, 0, 0, 0])
    assert st.head[1] > 0 and abs(st.head[0]) < 1e-12
    np.testing.assert_allclose(st.look_direction, [0, 1, 0], atol=1e-12)


def test_positive_pitch_looks_up(kin):
    st = kin.forward([0, 0, 0, math.pi / 2])
    np.testing.assert_allclose(st.look_direction, [0, 0, 1], atol=1e-12)
    st = kin.forward([0, 0, 0, -math.pi / 4])
    assert st.look_direction[2] < 0


def test_link_lengths_preserved(kin):
    g = kin.config.geometry
    st = kin.forward([0.3, 0.7, -1.2, 0.4])
    assert np.linalg.norm(st.elbow - st.shoulder) == pytest.approx(g.upper_arm)
    assert np.linalg.norm(st.wrist - st.elbow) == pytest.approx(g.forearm)
    assert np.linalg.norm(st.head - st.wrist) == pytest.approx(g.head_length)


@pytest.mark.parametrize("q", [
    [0.0, 1.0, -1.5, -0.2],
    [0.8, 0.6, -0.9, 0.3],
    [-2.5, 1.2, -2.0, -0.8],
    [2.9, 1.5, -0.4, 0.5],
])
def test_ik_round_trip(kin, q):
    st = kin.forward(q)
    pitch = q[1] + q[2] + q[3]  # absolute head pitch (asin of look dir fails past 90 deg)
    q_ik = kin.solve_wrist(st.wrist, pitch, current=q)
    np.testing.assert_allclose(q_ik, q, atol=1e-9)
    np.testing.assert_allclose(kin.forward(q_ik).head, st.head, atol=1e-9)


def test_every_arm_solution_reaches_the_wrist(kin):
    wrist = np.array([0.15, -0.1, 0.25])
    sols = kin.arm_solutions(wrist)
    assert len(sols) == 4
    for yaw, q1, q2 in sols:
        np.testing.assert_allclose(kin.forward([yaw, q1, q2, 0]).wrist, wrist, atol=1e-9)


def test_out_of_reach_raises(kin):
    with pytest.raises(UnreachableError):
        kin.solve_wrist([2.0, 0, 0.1], 0.0)


def test_turntable_limit_respected(kin):
    # 160 deg is inside the +/-170 limit: reachable by turning.
    a = math.radians(160)
    w = [0.25 * math.cos(a), 0.25 * math.sin(a), 0.2]
    q = kin.solve_wrist(w, 0.0)
    assert q[0] == pytest.approx(a)
    np.testing.assert_allclose(kin.forward(q).wrist, w, atol=1e-9)
    # 178 deg needs the turntable past its limit, and leaning back over the axis
    # needs the shoulder past 110 deg, so it must be refused, not clamped.
    a = math.radians(178)
    with pytest.raises(UnreachableError):
        kin.solve_wrist([0.25 * math.cos(a), 0.25 * math.sin(a), 0.2], 0.0)


@pytest.mark.parametrize("target", [(0.35, 0.15, 0.0), (0.3, -0.3, 0.0), (0.45, 0.0, 0.25)])
def test_look_at_points_head_at_target(kin, target):
    q = kin.look_at(target)
    assert kin.within_limits(q)
    st = kin.forward(q)
    to_target = np.asarray(target) - st.wrist
    to_target /= np.linalg.norm(to_target)
    np.testing.assert_allclose(st.look_direction, to_target, atol=1e-9)


def test_clamp(kin):
    q = kin.clamp([4.0, 0.0, 0.0, -4.0])
    assert q[0] == pytest.approx(math.radians(170))
    assert q[3] == pytest.approx(kin.config.joint("head_pitch").min)


def test_look_at_target_inside_reach_is_refused(kin):
    # Between the axis and the head: the head would have to bend back on itself.
    with pytest.raises(UnreachableError):
        kin.look_at((0.1, 0.0, 0.0))

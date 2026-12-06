"""The Python linkage must agree with the web viewer and with the CAD pose."""

import math

import numpy as np
import pytest

from lamp.config import PIVOTS, load_config
from lamp.kinematics import LampKinematics, UnreachableError
from lamp.linkage import Linkage, LinkageError

D = math.radians


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture(scope="module")
def lk(cfg):
    return Linkage(cfg.linkage)


@pytest.fixture(scope="module")
def kin(cfg):
    return LampKinematics(cfg)


def test_cad_pose_reproduces_every_pivot(cfg, lk):
    s = lk.solve(0.0, 0.0)
    for p in PIVOTS:
        np.testing.assert_allclose(s[p], cfg.linkage[p], atol=1e-12)
    assert s.plate_angle == pytest.approx(0, abs=1e-12)


@pytest.mark.parametrize("arm,head", [(D(20), D(-30)), (D(45), D(40)), (D(5), D(10)), (D(60), D(-60))])
def test_link_lengths_are_rigid(cfg, lk, arm, head):
    g, s = cfg.linkage, lk.solve(arm, head)
    for a, b in [("M1", "P"), ("P", "R"), ("E", "R"), ("E", "E2"), ("R", "E2"), ("E", "E1"),
                 ("E1", "E2"), ("E2", "C"), ("C", "D"), ("D", "E1")]:
        assert np.linalg.norm(s[a] - s[b]) == pytest.approx(np.linalg.norm(g[a] - g[b]), abs=1e-12)


def test_head_motor_rotates_black_link_relative_to_plate(cfg, lk):
    s = lk.solve(D(30), D(25))
    g = cfg.linkage
    ref = math.atan2(*(g["C"] - g["E2"])[::-1])
    now = math.atan2(*(s["C"] - s["E2"])[::-1])
    assert math.remainder(now - ref - s.plate_angle, 2 * math.pi) == pytest.approx(D(25), abs=1e-9)


def test_toggle_near_minus_seven_degrees(lk):
    # The viewer reports the crank/rod toggle at about -7 deg for these dimensions.
    t = lk.toggle_angles()
    assert len(t) == 1 and math.degrees(t[0]) == pytest.approx(-7, abs=1.0)


def test_arm_raises_plate_monotonically_above_toggle(lk):
    plates = [lk.solve(D(a), 0).plate_angle for a in range(0, 61, 5)]
    assert all(b > a for a, b in zip(plates, plates[1:]))


def test_lower_loop_failure_is_reported(lk):
    with pytest.raises(LinkageError) as e:
        lk.solve(D(120), 0)
    assert e.value.loop == "lower"


def test_config_limits_stay_inside_closing_range(cfg, lk):
    a, h = cfg.motor("arm"), cfg.motor("head")
    for arm in np.linspace(a.min, a.max, 13):
        for head in np.linspace(h.min, h.max, 15):
            assert lk.closes(arm, head), (math.degrees(arm), math.degrees(head))


# ------------------------------------------------------------- 3D kinematics

def test_cad_pose_head_pitch_matches_viewer(kin):
    # Viewer shows -33.3 deg head pitch at the CAD pose.
    assert math.degrees(kin.forward([0, 0, 0]).head_pitch) == pytest.approx(-33.3, abs=0.2)


def test_turntable_turns_left(kin):
    st = kin.forward([D(90), D(20), 0])
    assert st.head[1] > 0 and abs(st.head[0]) < 1e-9
    assert st.look_direction[1] > 0


def test_head_for_pitch_round_trip(kin):
    # The head motor covers a ~78 deg pitch window; the arm motor slides that window.
    for arm, pitches in ((D(10), (-60, -30, -5)), (D(40), (-30, 0, 30))):
        for pitch in map(D, pitches):
            h = kin.head_for_pitch(arm, pitch)
            assert kin.linkage.solve(arm, h).head_pitch == pytest.approx(pitch, abs=1e-4)


def test_head_pitch_outside_window_is_refused(kin):
    with pytest.raises(UnreachableError):
        kin.head_for_pitch(D(10), D(30))


@pytest.mark.parametrize("target", [(0.35, 0.10, 0.0), (0.30, -0.25, 0.0), (0.40, 0.0, 0.10)])
def test_look_at_aims_the_shade(kin, target):
    q = kin.look_at(target)
    assert kin.is_safe(q)
    st = kin.forward(q)
    v = np.asarray(target) - st.points["H"]
    v /= np.linalg.norm(v)
    assert math.degrees(math.acos(min(1, v @ st.look_direction))) < 0.5


def test_look_at_straight_up_is_refused(kin):
    with pytest.raises(UnreachableError):
        kin.look_at((0.05, 0.0, 2.0))

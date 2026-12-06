import dataclasses
import math

import numpy as np
import pytest

from lamp.config import load_config
from lamp.drivers.servos import FakeCamBus
from lamp.hop import CamProfile, HopError, Hopper, cams_for, plan_hop
from lamp.kinematics import LampKinematics

D = math.radians


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture(scope="module")
def kin(cfg):
    return LampKinematics(cfg)


class SimClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


def hopper(cfg, clock, **fake):
    bus = FakeCamBus(cfg.hop, clock=clock, **fake)
    poses = []
    return Hopper(bus, poses.append, clock=clock, sleep=clock.sleep), bus, poses


# ---------------------------------------------------------------- cam geometry

def test_cam_lifts_only_around_lobe_down(cfg):
    p = CamProfile(cfg.hop.cam)
    assert p.lift(0.0) == 0.0                                      # rest: lobe up
    assert p.lift(math.pi) == pytest.approx(p.max_lift, abs=1e-4)  # lobe straight down
    assert p.max_lift == pytest.approx(0.005)
    on, off = p.contact_window()
    assert on < math.pi < off
    assert (on + off) / 2 == pytest.approx(math.pi, abs=D(1))       # symmetric lobe
    assert off - on < cfg.hop.cam.lift_arc + D(20)


def test_cam_that_cannot_reach_the_table_is_reported(cfg):
    short = dataclasses.replace(cfg.hop.cam, lift_radius=0.018)
    with pytest.raises(HopError, match="never reaches"):
        CamProfile(short).contact_window()


# ---------------------------------------------------------------- plan

def test_plan_is_timed_against_the_cam(cfg, kin):
    start = np.array(cfg.neutral_pose)
    p = plan_hop(kin, start)
    assert np.allclose(p.pose(0), start) and np.allclose(p.pose(p.duration), start)
    crouch_arm, launch_arm = cfg.hop.crouch[0], cfg.hop.launch[0]
    assert p.pose(p.cam_start)[1] == pytest.approx(crouch_arm)       # crouched before the cams start
    assert p.pose(p.peak)[1] == pytest.approx(launch_arm)            # fully extended at the lobe peak
    assert p.contact[0] < p.peak < p.contact[1]
    assert p.pose(p.contact[0])[1] < launch_arm                      # still extending on contact
    assert kin.forward(p.pose(p.peak)).head_pitch == pytest.approx(cfg.hop.launch[1], abs=D(1))
    assert p.duration >= p.cam_start + p.rev_time


def test_every_planned_pose_is_safe_and_keeps_heading(cfg, kin):
    start = np.array([D(40), D(25), D(10)])
    p = plan_hop(kin, start)
    ts, poses, lifts = p.sample(0.01)
    assert all(kin.is_safe(q) for q in poses)
    assert np.allclose(poses[:, 0], D(40))                           # hop doesn't turn the turntable
    assert lifts.max() == pytest.approx(p.profile.max_lift, abs=2e-4)
    assert lifts[0] == 0 and lifts[-1] == 0


def test_turns_use_one_cam(cfg):
    assert cams_for("forward", cfg.hop.cams) == ("cam_left", "cam_right")
    assert cams_for("left", cfg.hop.cams) == ("cam_right",)          # left cam alone turns right
    assert cams_for("right", cfg.hop.cams) == ("cam_left",)
    with pytest.raises(HopError):
        cams_for("backflip", cfg.hop.cams)


def test_unreachable_hop_pose_is_refused(cfg, kin):
    bad = dataclasses.replace(cfg.hop, crouch=(D(3), D(30)))         # can't look up while crouched
    with pytest.raises(HopError, match="pitch 30"):
        plan_hop(kin, cfg.neutral_pose, hop=bad)


# ---------------------------------------------------------------- execution

@pytest.mark.parametrize("latency", [0.0, 0.02, 0.05])
def test_hop_does_one_revolution_and_stops_at_rest(cfg, kin, latency):
    clock = SimClock()
    h, bus, poses = hopper(cfg, clock, latency=latency)
    plan = plan_hop(kin, cfg.neutral_pose)
    result = h.run(plan)
    for c, err in result.rest_error.items():
        assert abs(err) <= cfg.hop.rest_tolerance, (c, math.degrees(err))
    assert h.at_rest()
    assert bus.speed_writes[0] == {c.id: plan.cam_speed * c.direction for c in cfg.hop.cams.values()}
    assert all(v == 0 for v in bus.speed.values())
    assert all(kin.is_safe(q) for q in poses)
    assert np.allclose(poses[-1], cfg.neutral_pose)


def test_turn_hop_leaves_the_other_cam_alone(cfg, kin):
    clock = SimClock()
    h, bus, _ = hopper(cfg, clock)
    h.run(plan_hop(kin, cfg.neutral_pose, "left"))
    left_id = cfg.hop.cams["cam_left"].id
    assert all(left_id not in w for w in bus.speed_writes)


def test_stuck_cam_times_out_and_everything_stops(cfg, kin):
    clock = SimClock()
    h, bus, _ = hopper(cfg, clock, stuck=["cam_right"])
    with pytest.raises(HopError, match="cam_right"):
        h.run(plan_hop(kin, cfg.neutral_pose))
    assert all(v == 0 for v in bus.speed.values())


def test_refuses_to_hop_unless_cams_are_at_rest(cfg, kin):
    clock = SimClock()
    h, bus, _ = hopper(cfg, clock, start_ticks={"cam_left": cfg.hop.cams["cam_left"].rest_tick + 500})
    with pytest.raises(HopError, match="home"):
        h.run(plan_hop(kin, cfg.neutral_pose))
    assert bus.speed_writes == []
    offsets = h.home()
    assert all(abs(e) <= cfg.hop.rest_tolerance for e in offsets.values())
    h.run(plan_hop(kin, cfg.neutral_pose))

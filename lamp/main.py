"""OpenBS entry point.

    python -m lamp.main --sim                     look-at demo in the 3D viewer
    python -m lamp.main --sim --target 0.35 0.1 0
    python -m lamp.main --sim --point fake        pointing demo, synthetic finger
    python -m lamp.main --sim --point videos/video_up.mp4
    python -m lamp.main --sim --point webcam
    python -m lamp.main --sim --hop forward       hop (also: left, right; --hops 3)
    python -m lamp.main --target 0.35 0.1 0       same, on the real servos (Waveshare adapter)
    python -m lamp.main --hop forward             real hop: motors on adapter 1, cams on adapter 2
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np

from lamp.config import MOTORS, load_config
from lamp.kinematics import LampKinematics
from lamp.motion import sequential_trajectory

CONTROL_HZ = 50


def make_bus(config, kin, sim: bool, port=None):
    from lamp.drivers.servos import FakeServoBus, STS3215Bus
    if sim:
        return FakeServoBus(config, guard=kin.is_safe)
    return STS3215Bus(config, guard=kin.is_safe, port=port)


def make_cam_bus(config, sim: bool, port=None, clock=None):
    from lamp.drivers.servos import FakeCamBus, STS3215CamBus
    if config.hop is None:
        raise SystemExit("robot.yaml has no hop section")
    if sim:
        return FakeCamBus(config.hop, clock=clock, safety=config.safety)
    return STS3215CamBus(config.hop, config.safety, port=port)


class SimClock:
    """Stands in for time.monotonic/time.sleep so a sim hop runs instantly."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


def make_pointer(spec: str):
    if spec == "fake":
        from lamp.vision.pointer import FakePointer
        return FakePointer()
    from lamp.vision.hand_tracker import HandPointer
    return HandPointer(0 if spec == "webcam" else spec)


def current_pose(bus) -> np.ndarray:
    pos = bus.read_positions()
    return np.array([pos[n] for n in MOTORS])


def play(bus, trajectory, sim: bool):
    """Send a trajectory to the bus at CONTROL_HZ (instantly in sim)."""
    for q in trajectory:
        bus.write_positions(dict(zip(MOTORS, q)))
        if not sim:
            time.sleep(1.0 / CONTROL_HZ)


def run_look_at(kin, bus, target, sim: bool):
    start = current_pose(bus)
    goal = kin.look_at(target, current=start)
    traj = sequential_trajectory(start, goal, first=[0], steps=100)   # turntable first
    path = [kin.forward(q).head for q in traj]
    print("goal (deg from CAD pose):", ", ".join(f"{n} {math.degrees(a):+.1f}" for n, a in zip(MOTORS, goal)))
    play(bus, traj, sim)
    return traj, path


def run_hops(kin, bus, cam_bus, kind: str, count: int, clock=None, sleep=None):
    """Hop `count` times. Returns (trajectory, base lift per pose, sample period)."""
    import time

    from lamp.hop import Hopper, plan_hop

    clock, sleep = clock or time.monotonic, sleep or time.sleep
    traj, lifts = [], []
    t_hop = [0.0]

    def send(q):   # full servo speed: the launch needs everything the arm has
        bus.write_positions(dict(zip(MOTORS, q)), speed=0, acc=0)
        traj.append(np.array(q))
        lifts.append(plan.base_lift(clock() - t_hop[0]))

    hopper = Hopper(cam_bus, send, clock=clock, sleep=sleep)
    if not hopper.at_rest():
        print("homing cams:", {n: f"{math.degrees(e):+.1f} deg" for n, e in hopper.home().items()})
    for i in range(count):
        plan = plan_hop(kin, current_pose(bus), kind)
        t_hop[0] = clock()
        result = hopper.run(plan)
        print(f"hop {i + 1}/{count} ({kind}): {result.duration:.2f} s, rest error "
              + ", ".join(f"{c} {math.degrees(e):+.1f} deg" for c, e in result.rest_error.items()))
    return np.array(traj), np.array(lifts), hopper.period


def run_pointing(kin, bus, pointer):
    from lamp.behavior.point import pose_from_finger

    q, traj = current_pose(bus), []
    try:
        for reading in pointer.readings():
            if reading is None:
                continue
            q = pose_from_finger(reading.angle, kin, q)
            bus.write_positions(dict(zip(MOTORS, q)))
            traj.append(q)
    finally:
        pointer.close()
    print(f"recorded {len(traj)} poses")
    return np.array(traj)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="fake servos and the 3D viewer instead of hardware")
    ap.add_argument("--config", help="path to robot.yaml (default config/robot.yaml)")
    ap.add_argument("--port", help="serial port of the Waveshare adapter (default from robot.yaml)")
    ap.add_argument("--target", nargs=3, type=float, metavar=("X", "Y", "Z"),
                    help="point to look at, metres in the base frame (default 0.35 0.1 0)")
    ap.add_argument("--point", metavar="SOURCE", help="follow a pointing finger: 'fake', 'webcam' or a video path")
    ap.add_argument("--hop", choices=("forward", "left", "right"), help="hop instead of looking")
    ap.add_argument("--hops", type=int, default=1, help="number of hops (default 1)")
    ap.add_argument("--cam-port", help="serial port of the cam adapter (default hop.bus.port in robot.yaml)")
    ap.add_argument("--no-viewer", action="store_true", help="in --sim, skip the matplotlib window")
    args = ap.parse_args(argv)

    config = load_config(args.config)
    kin = LampKinematics(config)
    bus = make_bus(config, kin, args.sim, args.port)
    cam_bus = None
    target, lifts, interval = None, None, 40
    try:
        if not kin.is_safe(current_pose(bus)):
            raise SystemExit("Lamp is outside its safe range; run tools/jog.py or tools/calibrate.py first.")
        bus.set_torque(True)
        if args.hop:
            clock = SimClock() if args.sim else None
            cam_bus = make_cam_bus(config, args.sim, args.cam_port, clock)
            cam_bus.set_torque(True)
            traj, lifts, period = run_hops(kin, bus, cam_bus, args.hop, args.hops,
                                           clock, clock.sleep if clock else None)
            # Draw every 4th control step (40 ms) so the replay runs in real time.
            traj, lifts, path, interval = traj[::4], lifts[::4], None, int(period * 4000)
        elif args.point:
            traj, path = run_pointing(kin, bus, make_pointer(args.point)), None
        else:
            target = tuple(args.target) if args.target else (0.35, 0.10, 0.0)
            traj, path = run_look_at(kin, bus, target, args.sim)
        if not args.sim:
            for f in bus.safety_faults() + (cam_bus.safety_faults() if cam_bus else []):
                print("SAFETY:", f)
    finally:
        if cam_bus is not None:
            cam_bus.stop()
            if not args.sim:
                cam_bus.set_torque(False)
            cam_bus.close()
        if not args.sim:
            bus.set_torque(False)
        bus.close()

    if args.sim and not args.no_viewer:
        from lamp.sim.viewer import show
        show(kin, pose=traj[0] if len(traj) else None, target=target, path=path, trajectory=traj,
             lifts=lifts, interval_ms=interval)


if __name__ == "__main__":
    main()

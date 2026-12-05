"""OpenBS entry point.

    python -m lamp.main --sim                     look-at demo in the 3D viewer
    python -m lamp.main --sim --target 0.35 0.15 0
    python -m lamp.main --sim --point fake        pointing demo, synthetic finger
    python -m lamp.main --sim --point videos/video_up.mp4
    python -m lamp.main --sim --point webcam
    python -m lamp.main --target 0.35 0.15 0      same, on the real servos
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from lamp.config import ARM_JOINTS, load_config
from lamp.kinematics import LampKinematics
from lamp.motion import sequential_trajectory

CONTROL_HZ = 50


def make_bus(config, sim: bool):
    if sim:
        from lamp.drivers.servos import FakeServoBus
        return FakeServoBus(config)
    from lamp.drivers.servos import STS3215Bus
    return STS3215Bus(config)


def make_pointer(spec: str):
    if spec == "fake":
        from lamp.vision.pointer import FakePointer
        return FakePointer()
    from lamp.vision.hand_tracker import HandPointer
    return HandPointer(0 if spec == "webcam" else spec)


def play(bus, trajectory, sim: bool):
    """Send a trajectory to the bus at CONTROL_HZ (instantly in sim)."""
    for q in trajectory:
        bus.write_positions(dict(zip(ARM_JOINTS, q)))
        if not sim:
            time.sleep(1.0 / CONTROL_HZ)


def run_look_at(kin, bus, target, sim: bool):
    start = np.asarray(kin.config.neutral_pose)
    goal = kin.look_at(target, current=start)
    traj = sequential_trajectory(start, goal, first=[0], steps=100)  # turntable first
    path = [kin.forward(q).head for q in traj]
    print("goal pose (deg):", dict(zip(ARM_JOINTS, np.round(np.degrees(goal), 1))))
    play(bus, traj, sim)
    return traj, path


def run_pointing(kin, bus, pointer, sim: bool):
    from lamp.behavior.point import pose_from_finger

    traj = []
    try:
        for reading in pointer.readings():
            if reading is None:
                continue
            q = pose_from_finger(reading.angle, kin)
            bus.write_positions(dict(zip(ARM_JOINTS, q)))
            traj.append(q)
    finally:
        pointer.close()
    print(f"recorded {len(traj)} poses")
    return np.array(traj)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="fake servos and the 3D viewer instead of hardware")
    ap.add_argument("--config", help="path to robot.yaml (default config/robot.yaml)")
    ap.add_argument("--target", nargs=3, type=float, metavar=("X", "Y", "Z"),
                    help="point to look at, metres in the base frame (default 0.35 0.15 0)")
    ap.add_argument("--point", metavar="SOURCE",
                    help="follow a pointing finger: 'fake', 'webcam' or a video path")
    ap.add_argument("--no-viewer", action="store_true", help="in --sim, skip the matplotlib window")
    args = ap.parse_args(argv)

    config = load_config(args.config)
    kin = LampKinematics(config)
    bus = make_bus(config, args.sim)
    bus.set_torque(True)
    try:
        if args.point:
            traj, path, target = run_pointing(kin, bus, make_pointer(args.point), args.sim), None, None
        else:
            target = tuple(args.target) if args.target else (0.35, 0.15, 0.0)
            traj, path = run_look_at(kin, bus, target, args.sim)
        if not args.sim:
            faults = bus.safety_faults()
            if faults:
                print("SAFETY:", *faults, sep="\n  ")
    finally:
        if not args.sim:
            bus.set_torque(False)
        bus.close()

    if args.sim and not args.no_viewer:
        from lamp.sim.viewer import show
        show(kin, pose=traj[0] if len(traj) else None, target=target, path=path, trajectory=traj)


if __name__ == "__main__":
    main()

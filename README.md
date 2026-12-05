# OpenBS

A 3D-printed desk-lamp robot that turns, nods and hops on cams in its base.

## Quick start (laptop, no hardware)

```bash
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python -m pytest
python -m lamp.main --sim                                # look at a point on the table
python -m lamp.main --sim --target 0.3 -0.3 0
python -m lamp.main --sim --point videos/video_up.mp4    # follow a pointing finger in a video
python -m lamp.main --sim --point webcam
python -m lamp.main --sim --point fake                   # synthetic finger, no camera
```

`--sim` swaps the servos for an in-memory fake and opens a 3D viewer with joint sliders.
Without `--sim` the same code drives the real STS3215 servos.

## Layout

```
config/robot.yaml          every physical constant: link lengths, servo IDs, limits, calibration
lamp/config.py             loads robot.yaml (degrees in the file, radians in code)
lamp/kinematics.py         forward kinematics + IK for turntable, 2-link arm, head pitch
lamp/motion.py             eased joint-space trajectories, "turntable first" sequencing
lamp/drivers/servos.py     ServoBus interface, FakeServoBus, STS3215Bus (limits enforced here)
lamp/vision/pointer.py     pointing interface, finger-angle maths, FakePointer
lamp/vision/hand_tracker.py  MediaPipe implementation
lamp/behavior/point.py     finger angle -> lamp pose
lamp/sim/viewer.py         matplotlib 3D viewer
lamp/main.py               entry point
tools/servo_scan.py        ping the bus and list servo IDs
tests/                     maths and behaviour tests, no hardware needed
```

## Conventions

- Base frame: origin on the table under the turntable axis, x forward, y left, z up.
- Metres and radians in code. Ticks and bus IDs appear only in `lamp/drivers/servos.py`.
- Nothing physical is hard-coded: change `config/robot.yaml`.
- Every driver has a fake, so new logic gets a test that runs on a laptop.

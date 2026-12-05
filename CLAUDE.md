# OpenBS: lamp robot

A 3D-printed desk-lamp robot in the spirit of the Pixar lamp. It hops forward on cams in its base, turns on a turntable, and aims its head at what the user points or looks at.

Items marked **TBD** are not settled. Update this file when they are.

## Commands

- `python -m pytest`: all tests, no hardware needed
- `python -m lamp.main --sim [--target X Y Z | --point fake|webcam|VIDEO]`: run against fakes plus the 3D viewer
- `python -m lamp.main ...`: the same on real hardware
- `python -m tools.servo_scan`: list servo IDs on the bus

## Rules for code

- **Frames:** base frame origin on the table under the turntable axis. x forward, y left, z up (REP-103).
- **Units:** metres and radians everywhere. Degrees appear only in `config/robot.yaml` (keys end in `_deg`) and in UI sliders. Ticks and bus IDs appear only in `lamp/drivers/servos.py`.
- **Rotations:** use `scipy.spatial.transform.Rotation`. Never hand-roll quaternions; scipy order is [x, y, z, w].
- **Constants:** link lengths, servo IDs, limits, calibration and the neutral pose live in `config/robot.yaml`, never in code.
- **Poses:** a pose is a length-4 array in `lamp.config.ARM_JOINTS` order: `[turntable, shoulder, elbow, head_pitch]`. Shoulder is elevation above horizontal. Elbow and head are each relative to the previous link.
- **Safety:** joint limits are enforced in `ServoBus.write_positions` (base class), so every backend gets them. The turntable is limited to ±170° so the cable can't wind up. IK refuses an unreachable target (`UnreachableError`) rather than clamping.
- **Fakes:** every driver has a fake implementation. New logic gets a test that runs on a laptop.

## Open decisions

- **Input:** what the lamp should look at.
  - Built: hand pointing via MediaPipe. The finger angle in the 2D image becomes head pitch.
  - Proposed: head direction from an OpenEarable 2.0 earbud IMU over BLE (`bleak`), corrected by a RealSense. Needs BLE UUIDs and the packet format from OpenEarable's firmware repo. The official Python package only parses recordings and does not stream live.
  - Cheaper middle ground: RealSense depth plus MediaPipe to make the pointing ray 3D.
- **4th servo (head pitch):** the code assumes it. Without it the camera always points along the forearm.
- **Hardware TBD:** STS3215 variant (7.4 V or 12 V), battery (2S or 3S), servo IDs (confirm with `servo_scan`), real link lengths, RealSense model.

## Hardware notes

- **Compute:** Raspberry Pi 5 with Active Cooler, on the turntable. Use a 64-bit OS and Python 3.11.
- **Servos:** Feetech STS3215 on a USB bus adapter, not the Pi UART (the bus is half-duplex). 4096 ticks per revolution. Position mode for joints, motor mode for cams. `STS3215Bus` is untested on hardware.
- **RealSense:** use a blue USB 3 port (`lsusb -t` must show 5000M). On Arm, build librealsense from source with the RSUSB backend. USB 3 noise can disrupt BLE.
- **Power:** Pi on a 5.1 V, 5 A buck into the header. Set `usb_max_current_enable=1` and `PSU_MAX_CURRENT=5000`. Servos get their own regulator with a shared ground. Each servo stalls at about 2.5 A. Stop at about 3.5 V per cell.
- **MediaPipe:** pinned to 0.10.21, the newest tested release with the legacy `mp.solutions` API. Check that an aarch64 wheel exists before installing on the Pi.

## Hop mechanism (not yet in code)

- One single-lobe cam per side, spinning one way. Starting dimensions: shaft 20 mm up, hub radius 15 mm, lift radius 25 mm, lift arc about 70°.
- Feet: PTFE or ball caster at the front, rubber at the back.
- Cycle: crouch, start the cams with one sync write while extending the arm, overshoot the head and settle, then stop each cam lobe-up using `ServoBus.read_cam_ticks`.
- Turning: hop with one cam. The left cam alone turns the lamp right.

## Known issues

- Pointing that is near horizontal-left reads close to ±180°. The head clamps to its limit, so the head can jump between its two limits. It needs mapping or filtering.
- `look_at` keeps the wrist at the neutral reach. A target closer to the axis than that is refused.

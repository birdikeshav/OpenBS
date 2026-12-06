# OpenBS: lamp robot

A 3D-printed desk-lamp robot in the spirit of the Pixar lamp. It hops forward on cams in its base, turns on a turntable, and aims its head at what the user points or looks at.

Items marked **TBD** are not settled. Update this file when they are.

## Commands

- `python -m pytest`: all tests, no hardware needed
- `python -m lamp.main --sim [--target X Y Z | --point fake|webcam|VIDEO | --hop forward|left|right]`: run against fakes plus the 3D viewer
- `python -m lamp.main ...`: the same on real hardware
- `python -m tools.servo_scan [--bus cams] [--port COM3]`: list servo IDs on the motor (or cam) adapter
- `python -m tools.calibrate [--cams] [--write]`: record each motor's `cad_tick` (lamp in the CAD pose), or each cam's `rest_tick` (lobe up)
- `python -m tools.jog [--sim]`: move motors from the terminal, guarded by the linkage
- `python -m tools.motor [--port P]`: raw per-servo control by ID on both adapters (nudge, go, spin, hold/free). No linkage check: bring-up only
- `python -m tools.panel [--sim]`: the same as a web page on 127.0.0.1:8080 (reach it with `ssh -L 8080:localhost:8080`). Deadman: no browser poll for `gui.deadman_s` stops everything. Off switch: `gui.enabled: false` in `robot.yaml`. Stdlib only (http.server), no extra packages. Its camera section (`lamp/vision/gesture.py`, `gui.camera`) toggles MediaPipe gesture detection on the RealSense ROS topic or a camera device; run the panel with `~/.venvs/openbs-vision/bin/python` and ROS sourced for it. Display only: gestures don't drive motors yet
- On the Pi: `ros2 launch realsense2_camera rs_launch.py` (keep running), then in `~/openbs_ws` only: `colcon build --packages-select openbs_lamp && source install/setup.bash && ros2 launch openbs_lamp pointing.launch.py`

## Rules for code

- **Frames:** base frame origin on the table under the turntable axis. x forward, y left, z up (REP-103).
- **Units:** metres and radians everywhere. Millimetres and degrees appear only in `config/robot.yaml` and in UI sliders / the jog tool. Ticks and bus IDs appear only in `lamp/drivers/servos.py`.
- **Rotations:** use `scipy.spatial.transform.Rotation`. Never hand-roll quaternions; scipy order is [x, y, z, w].
- **Constants:** linkage pivots, servo IDs, limits, calibration and the neutral pose live in `config/robot.yaml`, never in code.
- **Missing joints:** a motor with `id: null` in `robot.yaml` has no servo: it is pinned at `fixed_deg` (min = max), reads as that angle and is never sent. The current build has no turntable. Poses stay length 3. Tests load a copy of `robot.yaml` with the turntable fitted (`tests/conftest.py`); the pinned case is tested against the real file.
- **Poses:** a pose is a length-3 array in `lamp.config.MOTORS` order: `[turntable, arm, head]`, motor angles measured from the CAD pose. The arm and head motors each drive the crank of a four-bar (`lamp/linkage.py`); head pitch is an output of the linkage, not a joint. Use `LampKinematics.head_for_pitch` / `look_at` to go from pitch or a target to motor angles.
- **Safety:** `ServoBus.write_positions` (base class) clamps to motor limits and then calls the guard (`LampKinematics.is_safe`: limits plus both loops close); an unsafe command raises `UnsafeCommand` and nothing is sent. The turntable is limited to ±170° so the cable can't wind up. The arm stays ≥ 0° because the lower four-bar toggles at about −7°. IK refuses an unreachable target (`UnreachableError`) rather than clamping.
- **Fakes:** every driver has a fake implementation. New logic gets a test that runs on a laptop.
- **ROS 2:** logic lives in `lamp/` (plain Python, testable without ROS). Nodes in `ros/openbs_lamp/` stay thin: parameters, topics, message conversion. ROS topics use radians.

## Open decisions

- **Input:** what the lamp should look at.
  - Built: hand pointing via MediaPipe. The finger angle in the 2D image becomes head pitch.
  - Proposed: head direction from an OpenEarable 2.0 earbud IMU over BLE (`bleak`), corrected by a RealSense. Needs BLE UUIDs and the packet format from OpenEarable's firmware repo. The official Python package only parses recordings and does not stream live.
  - Cheaper middle ground: RealSense depth plus MediaPipe to make the pointing ray 3D.
- **Hardware TBD:** STS3215 variant (7.4 V or 12 V), battery (2S or 3S), servo IDs (confirm with `servo_scan`), `cad_tick` and `direction` per motor (placeholders until `calibrate` runs), `strut_foot_height` (height of the strut foot above the table, guessed 70 mm), RealSense model.
- **Geometry:** pivots were read off CAD screenshots, so lengths are good to about 5%. E–E1 is only 9.9 mm apart; it may really be one pivot. Replace with exact CAD numbers when available.

## Hardware notes

- **Compute:** Raspberry Pi 5 with Active Cooler, on the turntable. Use a 64-bit OS and Python 3.11.
- **Servos:** Feetech STS3215 on a bus servo adapter over USB, not the Pi UART (the bus is half-duplex). On the Pi the adapter (CH343, `1a86:55d3`) is `/dev/ttyACM0`; `robot.yaml` uses its `/dev/serial/by-id/` path. 1 Mbaud, 4096 ticks per revolution. Position mode for motors, wheel mode for cams. The driver uses Feetech's FTServo_Python SDK, vendored unmodified as `lamp._vendor.scservo_sdk` (`PortHandler`, `sms_sts`, `SyncWritePosEx`, `ReadPos`, `WheelMode`, `WriteSpec`); Waveshare's `STservo_sdk` is the same code with `sts` for `sms_sts`. PyPI's `feetech-servo-sdk` is also called `scservo_sdk` but has a different API, and it is installed on the Pi: never import a bare `scservo_sdk` in our code. `tests/fake_stservo.py` mimics the SDK; a test checks the vendored SDK still matches it. `STS3215Bus` is untested on hardware.
- **Pi software:** Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, `ros-jazzy-realsense2-camera` 4.59. Colour images on `/camera/camera/color/image_raw`. Only `colcon build` from `~/openbs_ws` and source `install/setup.bash` after every build. Other packages in that workspace belong to teammates (`lamp_control`, `keshav`, `openbs`); don't touch them.
- **RealSense:** D435, driven by the ROS package (`ros-jazzy-librealsense2`), not pyrealsense2. Use a blue USB 3 port (`lsusb -t` must show 5000M; it was on 480M on 2026-12-06). USB 3 noise can disrupt BLE.
- **Current wiring (2026-12-06):** two Waveshare adapters, two servos each, no turntable. Articulation adapter `…5C93208095` (ttyACM0, `servo.port`): arm = ID 2 (lower), head = ID 1 (upper, not yet renumbered; `robot.yaml` expects 3). Feet adapter `…5C93208131` (ttyACM1, `hop.bus.port`): IDs 1 and 3 (not yet renumbered; `robot.yaml` expects cams 4 and 5). Until the IDs match, use `tools/motor.py` or `tools/panel.py`, which work by raw ID. Servo supply measured 4.9 V, below the STS3215's 6–7.4 V. Fast foot spins browned out the Pi on 2026-12-06 (an adapter dropped off USB, then the Pi rebooted); its 5 V rail reads ~4.8 V and `vcgencmd get_throttled` reports under-voltage. The D435 enumerates on a USB 2 port (480M, ~12 fps).
- **Power:** Pi on a 5.1 V, 5 A buck into the header. Set `usb_max_current_enable=1` and `PSU_MAX_CURRENT=5000`. Servos get their own regulator with a shared ground. Each servo stalls at about 2.5 A. Stop at about 3.5 V per cell.
- **MediaPipe:** legacy `mp.solutions` API. 0.10.21 on laptops; on the Pi 0.10.18, the newest with an aarch64 cp312 wheel installed in the venv `~/.venvs/openbs-vision` (`--system-site-packages`), not with `--user`: it pulls scipy 1.17, OpenCV 4.11 and protobuf 4.25, which would shadow the system packages for everyone on the shared `openbs` account. `pointing.launch.py` runs `hand_tracker` with that venv's Python via `prefix`.

## Hop mechanism

- One single-lobe cam per side, spinning one way only (wheel mode), on a **second Waveshare adapter** (`hop.bus`), separate from the motors. Cam IDs (4, 5) stay unique across both adapters. Starting dimensions: shaft 20 mm up, hub radius 15 mm, lift radius 25 mm (5 mm lift), lift arc 70°. All TBD in `robot.yaml` `hop:`.
- Feet: PTFE or ball caster at the front, rubber at the back.
- Code: `lamp/hop.py`. `plan_hop` times motor keyframes against the cam (crouch before the cams start, full extension at lobe-down, head overshoot, settle back to the start pose) and checks every pose with `is_safe`. Hop poses are given as (arm, shade pitch). `Hopper.run` streams poses, starts the cams in one sync write, tracks each cam's travel and stops it one revolution later: creep speed from `stop_lead_deg` before rest, so cams finish early rather than late (overshooting rest can't be undone without another hop). It refuses to start unless the cams are at rest (`Hopper.home` creeps them there). Hops drive the motors at speed 0 / acc 0 (servo maximum).
- Turning: hop with one cam. The left cam alone turns the lamp right, so a `left` hop spins `cam_right`.
- Cam angles in code are from rest, positive in the hopping direction; `CamBus` applies each cam's `direction` and `rest_tick`. Wheel speed is sign-magnitude (bit 15), see `encode_speed`.
- Untested on hardware: real hop dynamics (the 5 mm static lift may not leave the table), `stop_lead_deg`, cam directions and the second adapter's port.

## Known issues

- `/lamp/motor_commands` has no servo driver yet. The team's existing drivers (`lamp_driver`: `/lamp/joint_commands`, tick 2048 = 0; `servo_driver`: `/joint_commands`, start-up position = 0) don't know the linkage. A driver node wrapping `STS3215Bus` with the `is_safe` guard should replace them, once the team agrees.

- Pointing that is near horizontal-left reads close to ±180°. The head clamps to its limit, so the head can jump between its two limits. It needs mapping or filtering.
- `look_at` keeps the current arm angle and only searches the head; a target outside the head's pitch window at that arm angle is refused. Moving the arm too would widen what it can reach.

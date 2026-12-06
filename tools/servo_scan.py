"""Ping every bus ID through a Waveshare adapter and show which servos answer.

    python -m tools.servo_scan [--port COM3] [--max-id 20]   motor adapter (servo.port)
    python -m tools.servo_scan --bus cams [--port COM4]      cam adapter (hop.bus.port)
"""

import argparse

from lamp.config import load_config
from lamp.drivers.servos import load_sdk


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bus", choices=("motors", "cams"), default="motors")
    ap.add_argument("--port", help="default: servo.port or hop.bus.port from robot.yaml")
    ap.add_argument("--baud", type=int)
    ap.add_argument("--max-id", type=int, default=20)
    args = ap.parse_args(argv)

    bus_cfg = cfg.servo if args.bus == "motors" else cfg.hop.bus
    port_name, baud = args.port or bus_cfg.port, args.baud or bus_cfg.baudrate
    expected = ({m.id: n for n, m in cfg.fitted_motors.items()} if args.bus == "motors"
                else {c.id: n for n, c in cfg.hop.cams.items()})
    elsewhere = ({c.id: n for n, c in cfg.hop.cams.items()} if args.bus == "motors" and cfg.hop
                 else {m.id: n for n, m in cfg.fitted_motors.items()})

    sdk = load_sdk()
    port = sdk.PortHandler(port_name)
    if not port.openPort() or not port.setBaudRate(baud):
        raise SystemExit(f"cannot open {port_name} at {baud} baud")
    pkt = sdk.packet(port)

    found = []
    try:
        for sid in range(args.max_id + 1):
            model, comm, _ = pkt.ping(sid)
            if comm != sdk.COMM_SUCCESS:
                continue
            pos, _, _ = pkt.ReadPos(sid)
            found.append(sid)
            note = expected.get(sid) or (f"{elsewhere[sid]}?? belongs on the other adapter" if sid in elsewhere else "-")
            print(f"id {sid:3d}  model {model:5d}  position {pos:4d}  config: {note}")
    finally:
        port.closePort()

    if not found:
        print("No servos answered. Check servo power, the adapter's jumper/mode, port and baud rate.")
    missing = sorted(set(expected) - set(found))
    if missing:
        print(f"expected on the {args.bus} adapter but not found:", ", ".join(f"{i} ({expected[i]})" for i in missing))


if __name__ == "__main__":
    main()

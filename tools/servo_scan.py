"""Ping every bus ID and print which servos answer.

    python -m tools.servo_scan [--port /dev/ttyUSB0] [--max-id 20]
"""

import argparse

from lamp.config import load_config


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=cfg.servo.port)
    ap.add_argument("--baud", type=int, default=cfg.servo.baudrate)
    ap.add_argument("--max-id", type=int, default=20)
    args = ap.parse_args()

    import scservo_sdk as sdk

    port = sdk.PortHandler(args.port)
    if not port.openPort() or not port.setBaudRate(args.baud):
        raise SystemExit(f"cannot open {args.port} at {args.baud}")
    pkt = sdk.sms_sts(port)

    expected = {j.id: n for n, j in {**cfg.joints, **cfg.cams}.items()}
    found = []
    for sid in range(args.max_id + 1):
        model, comm, err = pkt.ping(sid)
        if comm == sdk.COMM_SUCCESS:
            pos, _, _ = pkt.ReadPos(sid)
            found.append(sid)
            print(f"id {sid:3d}  model {model}  pos {pos:4d}  config: {expected.get(sid, '-')}")
    port.closePort()

    missing = sorted(set(expected) - set(found))
    if missing:
        print("not found:", ", ".join(f"{i} ({expected[i]})" for i in missing))


if __name__ == "__main__":
    main()

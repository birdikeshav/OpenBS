"""Change a servo's bus ID (stored in the servo's EEPROM, survives power-off).

    python -m tools.set_id --to 2                    the only servo on the bus -> ID 2
    python -m tools.set_id --from 1 --to 2           a specific servo
    python -m tools.set_id --to 4 --bus cams         on the cam adapter
    python -m tools.set_id --to head                 ID from robot.yaml by name (motor or cam)

Connect ONE new servo at a time: every ST3215 ships as ID 1, so two new ones
on the bus answer together and can't be told apart. Without --from the tool
refuses unless exactly one servo answers. It also refuses if --to is already
taken, so two servos can never end up sharing an ID.
"""

import argparse
import sys

from lamp.config import load_config
from lamp.drivers.servos import ADDR_TORQUE_ENABLE, load_sdk

ADDR_ID = 5
ADDR_LOCK = 55          # 0 = EEPROM writable, 1 = locked


def scan(pkt, sdk, ids):
    return [i for i in ids if pkt.ping(i)[1] == sdk.COMM_SUCCESS]


def set_id(pkt, sdk, old: int, new: int, scan_ids=range(254)) -> None:
    def ok(result, what):
        comm, err = result[-2], result[-1]
        if comm != sdk.COMM_SUCCESS or err:
            raise SystemExit(f"{what} failed: {pkt.getTxRxResult(comm) if comm != sdk.COMM_SUCCESS else pkt.getRxPacketError(err)}")

    if not 0 <= new <= 253:
        raise SystemExit("IDs go from 0 to 253")
    if pkt.ping(old)[1] != sdk.COMM_SUCCESS:
        raise SystemExit(f"no servo answers at ID {old}")
    if old == new:
        print(f"servo is already ID {new}")
        return
    if pkt.ping(new)[1] == sdk.COMM_SUCCESS:
        raise SystemExit(f"ID {new} is already taken on this bus; disconnect that servo or pick another ID")
    ok(pkt.write1ByteTxRx(old, ADDR_TORQUE_ENABLE, 0), "torque off")
    ok(pkt.write1ByteTxRx(old, ADDR_LOCK, 0), "EEPROM unlock")
    ok(pkt.write1ByteTxRx(old, ADDR_ID, new), "ID write")
    ok(pkt.write1ByteTxRx(new, ADDR_LOCK, 1), "EEPROM lock")          # the servo answers at the new ID now
    if pkt.ping(new)[1] != sdk.COMM_SUCCESS or pkt.ping(old)[1] == sdk.COMM_SUCCESS:
        raise SystemExit("ID written, but the check failed: run tools.servo_scan")
    print(f"ID {old} -> {new}: done")


def resolve(cfg, target: str) -> int:
    if target.isdigit():
        return int(target)
    names = {n: m.id for n, m in cfg.fitted_motors.items()}
    if cfg.hop:
        names |= {n: c.id for n, c in cfg.hop.cams.items()}
    if target not in names:
        raise SystemExit(f"unknown name {target!r}: use a number or one of {', '.join(names)}")
    return names[target]


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--to", required=True, help="new ID, or a motor/cam name from robot.yaml")
    ap.add_argument("--from", dest="old", type=int, help="current ID (default: the only servo on the bus)")
    ap.add_argument("--bus", choices=("motors", "cams"), default="motors")
    ap.add_argument("--port", help="default: servo.port or hop.bus.port from robot.yaml")
    ap.add_argument("--baud", type=int)
    args = ap.parse_args(argv)

    bus_cfg = cfg.servo if args.bus == "motors" else cfg.hop.bus
    new = resolve(cfg, args.to)
    sdk = load_sdk()
    port = sdk.PortHandler(args.port or bus_cfg.port)
    if not port.openPort() or not port.setBaudRate(args.baud or bus_cfg.baudrate):
        raise SystemExit(f"cannot open {args.port or bus_cfg.port}")
    pkt = sdk.packet(port)
    try:
        old = args.old
        if old is None:
            found = scan(pkt, sdk, range(254))
            if len(found) != 1:
                raise SystemExit(f"expected exactly one servo on the bus, found {found or 'none'}; "
                                 "connect one at a time or pass --from")
            old = found[0]
        set_id(pkt, sdk, old, new)
    finally:
        port.closePort()


if __name__ == "__main__":
    sys.exit(main())

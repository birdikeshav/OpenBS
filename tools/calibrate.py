"""Record calibration ticks with torque off, so you can pose the lamp by hand.

    python -m tools.calibrate [--port COM3] [--write]          motors: cad_tick
    python -m tools.calibrate --cams [--port COM4] [--write]   cams: rest_tick

Motors: pose the lamp exactly like the CAD reference (the pose the linkage
viewer shows at 0/0), centre the turntable, press Enter.
Cams: turn each cam so its lobe points straight up, press Enter.
Without --write it only prints the YAML values.
"""

import argparse
import re

from lamp.config import MOTORS, load_config
from lamp.drivers.servos import STS3215Bus, STS3215CamBus


def update_yaml(path, key: str, ticks: dict[str, int]) -> None:
    text = path.read_text()
    for name, t in ticks.items():
        text, n = re.subn(rf"(^\s*{name}:\s*\{{[^}}]*{key}:\s*)\d+", rf"\g<1>{t}", text, flags=re.M)
        if n != 1:
            raise SystemExit(f"could not find {key} for {name} in {path}")
    path.write_text(text)


def calibrate_motors(cfg, port):
    bus = STS3215Bus(cfg, port=port)
    try:
        bus.set_torque(False)
        input("Torque off. Put the lamp in the CAD pose, then press Enter...")
        ticks = bus.read_ticks()          # fitted motors only
    finally:
        bus.close()
    for n in ticks:
        print(f"  {n}: cad_tick: {ticks[n]}")
        m = cfg.motor(n)
        for lim in (m.min, m.max):   # warn if the limits would leave the servo's 0..4095 range
            t = ticks[n] + m.direction * lim * cfg.servo.ticks_per_rev / (2 * 3.141592653589793)
            if not 0 <= t <= 4095:
                print(f"    warning: {n} limit {lim * 57.2958:.0f} deg maps to tick {t:.0f}, outside 0..4095. "
                      "Re-seat the horn or change the servo's offset.")
    return "cad_tick", ticks


def calibrate_cams(cfg, port):
    bus = STS3215CamBus(cfg.hop, port=port)
    try:
        bus.set_torque(False)
        input("Torque off. Turn each cam lobe-up (straight away from the table), then press Enter...")
        ticks = bus.read_ticks()
    finally:
        bus.close()
    for n, t in ticks.items():
        print(f"  {n}: rest_tick: {t}")
    return "rest_tick", ticks


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cams", action="store_true", help="calibrate the hop cams (second adapter)")
    ap.add_argument("--port", help="default: servo.port, or hop.bus.port with --cams")
    ap.add_argument("--write", action="store_true", help="write the values into config/robot.yaml")
    args = ap.parse_args(argv)

    if args.cams:
        key, ticks = calibrate_cams(cfg, args.port or cfg.hop.bus.port)
    else:
        key, ticks = calibrate_motors(cfg, args.port or cfg.servo.port)
    if args.write:
        update_yaml(cfg.source, key, ticks)
        print(f"written to {cfg.source}")
    else:
        print("Run again with --write to save these to config/robot.yaml.")


if __name__ == "__main__":
    main()

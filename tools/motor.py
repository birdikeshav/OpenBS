"""Move single servos by hand, by bus ID, on either Waveshare adapter.

    python -m tools.motor                     both adapters from robot.yaml
    python -m tools.motor --port /dev/ttyACM1 just one adapter

Raw control for bring-up: NO linkage check, no calibration needed. Keep moves
small on servos that sit in the linkage; use tools/jog.py once IDs and
cad_tick are set.

Commands:
    list            scan the adapters: id, position, mode, torque, voltage, temperature
    2  m2  c1  arm  select a servo: bare ID (if only one adapter has it), adapter
                    letter + ID (m = motors, c = cams), or a name from robot.yaml
    m1 m2   c1,c3   select several: every command below then applies to each
    all             select every servo found
    feet / joints   select every servo on the feet (c) / articulation (m) adapter
    +10  -5         nudge the selection by degrees (at most 45 per command)
    go 2048         move to an absolute position, 0..4095 ticks (2048 = middle)
    spin 400        spin continuously, steps/s (negative = backwards; 4096 = 1 rev/s)
    stop            stop spinning, hold where it stopped
    speed 300       move speed for + / - / go, steps/s (default 400)
    hold / free     torque on / off for the selected servo
    info            selected servo's state
    q               quit: stop spins, back to position mode, torque off
"""

from __future__ import annotations

import argparse
import math
import sys

from lamp.config import load_config
from lamp.drivers.servos import load_sdk

TICKS = 4096
MAX_NUDGE_DEG = 45
MAX_SPIN = 3000
ADDR_MODE, ADDR_TORQUE, ADDR_VOLTAGE, ADDR_TEMP = 33, 40, 62, 63
MODES = {0: "position", 1: "wheel", 2: "pwm", 3: "step"}


class MotorTool:
    def __init__(self, sdk, ports: dict[str, str], baud: int = 1_000_000, names: dict[str, tuple[str, int]] | None = None,
                 max_id: int = 20):
        """ports: adapter letter -> serial port. names: config name -> (letter, id)."""
        self.sdk, self.names, self.max_id = sdk, names or {}, max_id
        self.pkts, self.handles = {}, []
        for letter, port in ports.items():
            ph = sdk.PortHandler(port)
            if not ph.openPort() or not ph.setBaudRate(baud):
                print(f"cannot open {port}, skipping adapter {letter}")
                continue
            self.handles.append(ph)
            self.pkts[letter] = sdk.sms_sts(ph) if hasattr(sdk, "sms_sts") else sdk.packet(ph)
        self.sel: list[tuple[str, int]] = []
        self.speed = 400
        self.touched: set[tuple[str, int]] = set()

    # ---- bus helpers
    def _call(self, fn, *args):
        """Run one SDK call; a vanished adapter (pyserial/OS error) becomes RuntimeError."""
        try:
            return fn(*args)
        except (OSError, ValueError) as e:      # serial.SerialException is an OSError
            raise RuntimeError(f"adapter error: {e}") from e

    def _ok(self, result, what):
        comm, err = result[-2], result[-1]
        if comm != self.sdk.COMM_SUCCESS:
            raise RuntimeError(f"{what}: no reply")
        return result[0] if len(result) == 3 else None

    def _read(self, key, addr):
        letter, sid = key
        return self._ok(self._call(self.pkts[letter].read1ByteTxRx, sid, addr), f"read {letter}{sid}")

    def _write(self, key, addr, value):
        letter, sid = key
        self._ok(self._call(self.pkts[letter].write1ByteTxRx, sid, addr, value), f"write {letter}{sid}")
        self.touched.add(key)

    def pos(self, key) -> int:
        letter, sid = key
        for _ in range(3):
            v, comm, _ = self._call(self.pkts[letter].ReadPos, sid)
            if comm == self.sdk.COMM_SUCCESS:
                return v
        raise RuntimeError(f"read position {letter}{sid}: no reply")

    def scan(self) -> list[tuple[str, int]]:
        return [(l, i) for l, p in self.pkts.items() for i in range(self.max_id + 1)
                if p.ping(i)[1] == self.sdk.COMM_SUCCESS]

    def read_state(self, key) -> dict:
        """One servo's state as plain data (also what the web panel shows)."""
        p = self.pos(key)
        mode = self._read(key, ADDR_MODE)
        return {"key": f"{key[0]}{key[1]}", "adapter": key[0], "id": key[1],
                "name": next((n for n, k in self.names.items() if k == key), ""),
                "pos": p, "deg": round((p - 2048) * 360 / TICKS, 1),
                "mode": MODES.get(mode, str(mode)), "torque": bool(self._read(key, ADDR_TORQUE)),
                "voltage": self._read(key, ADDR_VOLTAGE) / 10, "temperature": self._read(key, ADDR_TEMP)}

    def describe(self, key) -> str:
        s = self.read_state(key)
        return (f"{s['key']:<4} {s['name']:10s} pos {s['pos']:4d} ({s['deg']:+6.1f} deg from middle)  "
                f"{s['mode']}, torque {'on' if s['torque'] else 'off'}, {s['voltage']:.1f} V, {s['temperature']} C")

    def select(self, words: list[str]) -> list[tuple[str, int]]:
        groups = {"all": None, "feet": "c", "joints": "m"}
        if len(words) == 1 and words[0] in groups:
            keys = [k for k in self.scan() if groups[words[0]] in (None, k[0])]
            if not keys:
                raise ValueError(f"no servos answer for {words[0]}")
        else:
            keys = []
            for w in words:
                k = self._key(w)
                if k not in keys:
                    keys.append(k)
        self.sel = keys
        return keys

    def _key(self, word: str) -> tuple[str, int]:
        if word in self.names:
            key = self.names[word]
        elif word[:1] in self.pkts and word[1:].isdigit():
            key = (word[0], int(word[1:]))
        elif word.isdigit():
            hits = [k for k in self.scan() if k[1] == int(word)]
            if len(hits) != 1:
                raise ValueError(f"ID {word} is on {len(hits)} adapters: use " +
                                 (" or ".join(f"{l}{i}" for l, i in hits) if hits else "list to see what's there"))
            key = hits[0]
        else:
            raise ValueError("?  type help")
        if self.pkts[key[0]].ping(key[1])[1] != self.sdk.COMM_SUCCESS:
            raise ValueError(f"nothing answers at {key[0]}{key[1]}")
        return key

    def _position_mode(self, key):
        if self._read(key, ADDR_MODE) != 0:
            self.pkts[key[0]].WriteSpec(key[1], 0, 50)
            self._write(key, ADDR_MODE, 0)

    def move_to(self, key, tick: int):
        if not 0 <= tick < TICKS:
            raise ValueError(f"position {tick} is outside 0..4095 (one turn); use spin to go further")
        here = self.pos(key)
        self._position_mode(key)
        self.pkts[key[0]].WritePosEx(key[1], here, self.speed, 50)   # goal = here before torque on: no jump
        self._write(key, ADDR_TORQUE, 1)
        self._ok(self.pkts[key[0]].WritePosEx(key[1], tick, self.speed, 50), "move")

    def stop(self, key):
        self.pkts[key[0]].WriteSpec(key[1], 0, 50)
        here = self.pos(key)
        self.pkts[key[0]].WritePosEx(key[1], here, self.speed, 50)
        self._write(key, ADDR_MODE, 0)

    # ---- commands
    def handle(self, line: str) -> str:
        parts = line.split()
        cmd, args = parts[0].lower(), parts[1:]
        if cmd == "list":
            found = self.scan()
            return "\n".join(self.describe(k) for k in found) if found else "no servos answer"
        if cmd == "speed" and len(args) == 1:
            self.speed = max(1, min(MAX_SPIN, int(args[0])))
            return f"move speed {self.speed} steps/s"
        if cmd not in ("info", "go", "spin", "stop", "hold", "free") and not cmd[0] in "+-":
            keys = self.select(line.replace(",", " ").split())
            return "selected:\n" + "\n".join(self.describe(k) for k in keys)
        if not self.sel:
            raise ValueError("select a servo first (list, then e.g. m2, or m1 m2)")
        if cmd[0] in "+-" and len(cmd) > 1:
            deg = float(cmd)
            if abs(deg) > MAX_NUDGE_DEG:
                raise ValueError(f"at most {MAX_NUDGE_DEG} deg per nudge")
            targets = {k: self.pos(k) + round(deg * TICKS / 360) for k in self.sel}
            for k, tick in targets.items():                 # check all before moving any
                if not 0 <= tick < TICKS:
                    raise ValueError(f"{k[0]}{k[1]} would go to {tick}, outside 0..4095; nothing moved")
            for k, tick in targets.items():
                self.move_to(k, tick)
        elif cmd == "go" and len(args) == 1:
            tick = int(args[0])
            if not 0 <= tick < TICKS:
                raise ValueError(f"position {tick} is outside 0..4095 (one turn); use spin to go further")
            for k in self.sel:
                self.move_to(k, tick)
        elif cmd == "spin" and len(args) == 1:
            v = int(args[0])
            if abs(v) > MAX_SPIN:
                raise ValueError(f"at most {MAX_SPIN} steps/s")
            for k in self.sel:
                self.pkts[k[0]].WriteSpec(k[1], 0, 50)
                self._write(k, ADDR_MODE, 1)
                self._write(k, ADDR_TORQUE, 1)
            for k in self.sel:                               # start them back to back
                self._ok(self.pkts[k[0]].WriteSpec(k[1], v, 50), "spin")
            return (", ".join(f"{k[0]}{k[1]}" for k in self.sel)
                    + f" spinning at {v} steps/s ({v * 60 / TICKS:+.0f} rpm); stop to stop")
        elif cmd == "stop":
            for k in self.sel:
                self.stop(k)
        elif cmd in ("hold", "free"):
            for k in self.sel:
                if cmd == "hold":
                    self._position_mode(k)
                    self.pkts[k[0]].WritePosEx(k[1], self.pos(k), self.speed, 50)
                self._write(k, ADDR_TORQUE, 1 if cmd == "hold" else 0)
        elif cmd != "info":
            raise ValueError("?  type help")
        return "\n".join(self.describe(k) for k in self.sel)

    def stop_all(self) -> list[str]:
        """Stop spins, back to position mode, torque off, for every servo touched.
        Returns the problems (servos that didn't answer)."""
        problems = []
        for key in sorted(self.touched):
            try:
                if self._read(key, ADDR_MODE) != 0:
                    self.stop(key)
                self._write(key, ADDR_TORQUE, 0)
            except RuntimeError as e:
                problems.append(str(e))
        return problems

    def close(self):
        for problem in self.stop_all():
            print("on exit:", problem)
        for ph in self.handles:
            ph.closePort()


def main(argv=None):
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="one adapter only (default: both from robot.yaml)")
    ap.add_argument("--baud", type=int, default=cfg.servo.baudrate)
    args = ap.parse_args(argv)

    if args.port:
        ports = {"m": args.port}
        names = {}
    else:
        ports = {"m": cfg.servo.port} | ({"c": cfg.hop.bus.port} if cfg.hop else {})
        names = {n: ("m", m.id) for n, m in cfg.fitted_motors.items()}
        if cfg.hop:
            names |= {n: ("c", c.id) for n, c in cfg.hop.cams.items()}
    tool = MotorTool(load_sdk(), ports, args.baud, names)
    if not tool.pkts:
        return "no adapter could be opened"
    print("Raw servo control: no linkage check. Keep moves small on servos in the lamp.")
    print("adapters: " + ", ".join(f"{l} = {p}" for l, p in ports.items() if l in tool.pkts))
    try:
        print(tool.handle("list"))
        while True:
            try:
                sel = " ".join(f"{l}{i}" for l, i in tool.sel)
                line = input(f"motor[{sel}]> " if sel else "motor> ").strip()
            except EOFError:
                break
            if not line:
                continue
            if line in ("q", "quit", "exit"):
                break
            if line in ("help", "?"):
                print(__doc__)
                continue
            try:
                print(tool.handle(line))
            except (ValueError, RuntimeError) as e:
                print("  ", e)
    except KeyboardInterrupt:
        print()
    finally:
        tool.close()
        print("stopped, torque off")


if __name__ == "__main__":
    sys.exit(main())

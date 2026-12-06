"""Web control panel for the servos: tools/motor.py with buttons, in a browser.

    python -m tools.panel --sim        try it without hardware, open http://localhost:8080

On the Pi, from the laptop (the panel only listens on the Pi itself; the ssh
tunnel brings it to your browser, and closing ssh stops the panel):

    ssh -L 8080:localhost:8080 openbs@100.76.1.39 "cd /tmp/openbs_tools && python3 -m tools.panel"
    then open http://localhost:8080

For gesture detection (camera section of the page) run it with the MediaPipe
venv and ROS sourced:

    ssh -L 8080:localhost:8080 openbs@100.76.1.39 "source /opt/ros/jazzy/setup.bash && cd /tmp/openbs_tools && ~/.venvs/openbs-vision/bin/python -m tools.panel"

Raw control by bus ID on both adapters: NO linkage check, bring-up only.
If the browser stops polling for gui.deadman_s (tab closed, laptop asleep,
network gone), every servo the panel moved is stopped and its torque turned off.

To disable: set gui.enabled: false in config/robot.yaml (gui.camera.enabled:
false drops just the camera). Nothing starts the panel automatically (no
service), so it only runs while you run it.
"""

from __future__ import annotations

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

from lamp.config import load_config
from tools.motor import MAX_NUDGE_DEG, MAX_SPIN, TICKS, MotorTool

PAGE = Path(__file__).with_name("panel.html")
GUI_DEFAULTS = {"enabled": False, "host": "127.0.0.1", "port": 8080, "deadman_s": 2.0}
CAMERA_DEFAULTS = {"enabled": False, "source": "ros", "topic": "/camera/camera/color/image_raw",
                   "mirror": False, "max_fps": 15}
COMMANDS = ("go", "spin", "stop", "hold", "free", "speed", "info")
ADAPTER_NAMES = {"m": "Articulation", "c": "Feet"}


def gui_settings(cfg) -> dict:
    raw = yaml.safe_load(Path(cfg.source).read_text(encoding="utf-8")) if cfg.source else {}
    gui = GUI_DEFAULTS | (raw.get("gui") or {})
    gui["camera"] = CAMERA_DEFAULTS | (gui.get("camera") or {})
    return gui


def make_camera(cam: dict, sim: bool):
    """GestureWorker for the camera settings, or None if the camera is disabled."""
    from lamp.vision import gesture as g
    if not cam["enabled"]:
        return None
    if sim:
        return g.GestureWorker(g.FakeSource, g.FakeDetector, max_fps=cam["max_fps"], describe="simulated camera")
    src = str(cam["source"])
    make_source = (lambda: g.RosImageSource(cam["topic"])) if src == "ros" else (lambda: g.CvSource(src))
    return g.GestureWorker(make_source, g.mediapipe_detector, mirror=cam["mirror"], max_fps=cam["max_fps"],
                           describe=cam["topic"] if src == "ros" else f"camera {src}")


class Panel:
    """Thread-safe wrapper around MotorTool for the HTTP handler, plus the deadman."""

    def __init__(self, tool: MotorTool, deadman_s: float = 2.0, sim: bool = False, clock=time.monotonic,
                 camera=None):
        self.tool, self.deadman_s, self.sim, self.clock = tool, deadman_s, sim, clock
        self.camera = camera            # GestureWorker or None
        self.lock = threading.Lock()
        self.keys = tool.scan()
        self.last_seen = clock()
        self.tripped = False
        self.notice = ""
        self._sim_t = clock()

    # ---- called by the HTTP handler
    def state(self) -> dict:
        with self.lock:
            self._contact()
            if self.sim:
                self._sim_advance()
            servos = []
            for key in self.keys:
                try:
                    servos.append(self.tool.read_state(key))
                except RuntimeError as e:
                    servos.append({"key": f"{key[0]}{key[1]}", "adapter": key[0], "id": key[1], "error": str(e)})
            return {"sim": self.sim, "servos": servos, "selected": [f"{l}{i}" for l, i in self.tool.sel],
                    "speed": self.tool.speed, "adapters": {l: ADAPTER_NAMES.get(l, l) for l in self.tool.pkts},
                    "limits": {"nudge_deg": MAX_NUDGE_DEG, "spin": MAX_SPIN, "ticks": TICKS},
                    "notice": self.notice,
                    "camera": self.camera.status() if self.camera else None}

    def set_camera(self, on: bool) -> str:
        if self.camera is None:
            raise ValueError("the camera is disabled (gui.camera.enabled in robot.yaml)")
        self._contact()
        if on:
            from lamp.vision.gesture import GestureError
            try:
                self.camera.start()
            except GestureError as e:
                raise RuntimeError(str(e)) from e
            return "gesture detection on"
        self.camera.stop()
        return "gesture detection off"

    def command(self, selected: list[str], cmd: str) -> str:
        words = cmd.split()
        if not words:
            raise ValueError("empty command")
        if words[0] not in COMMANDS and words[0][0] not in "+-":
            raise ValueError(f"unknown command {words[0]!r}")
        with self.lock:
            self._contact()
            self.notice = ""                # a new command clears the deadman banner
            if words[0] != "speed":
                if not selected:
                    raise ValueError("select a servo first")
                self.tool.select(selected)
            return self.tool.handle(cmd)

    def stop_all(self) -> str:
        with self.lock:
            self._contact()
            problems = self.tool.stop_all()
        return "stopped, torque off" + (": " + "; ".join(problems) if problems else "")

    def rescan(self) -> str:
        with self.lock:
            self._contact()
            self.keys = self.tool.scan()
        return f"found {len(self.keys)} servos"

    # ---- deadman
    def _contact(self):
        self.last_seen = self.clock()
        if self.tripped:
            self.tripped = False

    def check_deadman(self) -> bool:
        """Stop everything once if the browser has gone quiet. True if it fired."""
        with self.lock:
            if self.tripped or not self.tool.touched or self.clock() - self.last_seen < self.deadman_s:
                return False
            problems = self.tool.stop_all()
            if self.camera is not None:
                self.camera.stop()
            self.tripped = True
            self.notice = (f"browser was silent for over {self.deadman_s:g} s: stopped everything, torque off"
                           + (f" ({'; '.join(problems)})" if problems else ""))
            print(self.notice)
            return True

    def _sim_advance(self):
        """In --sim, spinning fake servos actually turn."""
        now = self.clock()
        dt, self._sim_t = now - self._sim_t, now
        from tests import fake_stservo as fake
        for bus in fake.PORT_BUSES.values():
            for s in bus.values():
                if s.mem[33] == 1 and s.mem[40] == 1 and s.speed:
                    s.mem[56] = int(s.mem[56] + s.speed * dt) % TICKS

    def close(self):
        if self.camera is not None:
            self.camera.stop()
        with self.lock:
            self.tool.close()


def make_handler(panel: Panel):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):          # quiet: the page polls several times a second
            pass

        def _send(self, code: int, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code: int, obj):
            self._send(code, json.dumps(obj).encode(), "application/json")

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")   # fresh: page edits need no restart
            elif self.path == "/api/state":
                self._json(200, panel.state())
            elif self.path.startswith("/api/camera.jpg"):
                img = panel.camera.jpeg() if panel.camera else None
                if img is None:
                    self._json(404, {"error": "no camera frame"})
                else:
                    self._send(200, img, "image/jpeg")
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/api/cmd":
                    msg = panel.command(list(body.get("selected", [])), str(body.get("cmd", "")))
                elif self.path == "/api/stop_all":
                    msg = panel.stop_all()
                elif self.path == "/api/rescan":
                    msg = panel.rescan()
                elif self.path == "/api/camera":
                    msg = panel.set_camera(bool(body.get("on")))
                else:
                    return self._json(404, {"error": "not found"})
                self._json(200, {"ok": True, "message": msg})
            except (ValueError, RuntimeError, json.JSONDecodeError) as e:
                self._json(400, {"ok": False, "error": str(e)})

    return Handler


def sim_tool(names) -> MotorTool:
    """Fake adapters shaped like the real build: m1/m2 articulation, c1/c3 feet."""
    from tests import fake_stservo as fake
    fake.PORT_BUSES.clear()
    fake.PORT_BUSES["SIM-M"] = {1: fake.Servo(792), 2: fake.Servo(1760)}
    fake.PORT_BUSES["SIM-C"] = {1: fake.Servo(693), 3: fake.Servo(2764)}
    return MotorTool(fake, {"m": "SIM-M", "c": "SIM-C"}, names=names)


def main(argv=None):
    cfg = load_config()
    gui = gui_settings(cfg)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="fake servos, no hardware")
    ap.add_argument("--host", default=gui["host"])
    ap.add_argument("--port", type=int, default=gui["port"])
    args = ap.parse_args(argv)
    if not gui["enabled"]:
        return f"the control panel is disabled (gui.enabled: false in {cfg.source})"

    names = {n: ("m", m.id) for n, m in cfg.fitted_motors.items()}
    if cfg.hop:
        names |= {n: ("c", c.id) for n, c in cfg.hop.cams.items()}
    if args.sim:
        tool = sim_tool(names)
    else:
        from lamp.drivers.servos import load_sdk
        ports = {"m": cfg.servo.port} | ({"c": cfg.hop.bus.port} if cfg.hop else {})
        tool = MotorTool(load_sdk(), ports, cfg.servo.baudrate, names)
        if not tool.pkts:
            return "no adapter could be opened"
    panel = Panel(tool, gui["deadman_s"], sim=args.sim, camera=make_camera(gui["camera"], args.sim))
    server = ThreadingHTTPServer((args.host, args.port), make_handler(panel))
    stop = threading.Event()

    def deadman():
        while not stop.wait(0.25):
            panel.check_deadman()

    threading.Thread(target=deadman, daemon=True).start()
    print(f"{'SIMULATED ' if args.sim else ''}servo panel on http://{args.host}:{args.port}  "
          f"({len(panel.keys)} servos: {', '.join(f'{l}{i}' for l, i in panel.keys)}).  Ctrl-C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        panel.close()
        print("panel stopped, torque off")


if __name__ == "__main__":
    raise SystemExit(main())

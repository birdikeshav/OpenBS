import json
import threading
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from tests import fake_stservo as sdk
from tools import panel as panel_mod
from tools.panel import Panel, make_handler, sim_tool


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


@pytest.fixture
def setup():
    clock = Clock()
    tool = sim_tool({"arm": ("m", 2)})
    p = Panel(tool, deadman_s=2.0, clock=clock)
    yield p, clock
    p.close()
    sdk.PORT_BUSES.clear()


def test_state_lists_both_adapters(setup):
    p, _ = setup
    s = p.state()
    assert {x["key"] for x in s["servos"]} == {"m1", "m2", "c1", "c3"}
    assert s["adapters"] == {"m": "Articulation", "c": "Feet"}
    assert next(x for x in s["servos"] if x["key"] == "m2")["name"] == "arm"


def test_commands_apply_to_the_selection(setup):
    p, _ = setup
    p.command(["c1", "c3"], "spin 400")
    feet = sdk.PORT_BUSES["SIM-C"]
    assert feet[1].mem[33] == 1 and feet[3].mem[33] == 1
    assert sdk.PORT_BUSES["SIM-M"][1].mem[33] == 0            # m1 shares the ID, other adapter: untouched
    p.command(["c1", "c3"], "stop")
    assert feet[1].mem[33] == 0
    p.command(["m2"], "+10")
    assert sdk.PORT_BUSES["SIM-M"][2].mem[56] == 1760 + 114


def test_rejects_selection_words_and_empty_selection(setup):
    p, _ = setup
    with pytest.raises(ValueError, match="unknown"):
        p.command(["m2"], "list")
    with pytest.raises(ValueError, match="select"):
        p.command([], "+5")


def test_deadman_stops_everything_once(setup):
    p, clock = setup
    p.command(["c1"], "spin 400")
    clock.t = 1.0
    assert not p.check_deadman()
    clock.t = 3.5
    assert p.check_deadman()
    c1 = sdk.PORT_BUSES["SIM-C"][1]
    assert c1.mem[33] == 0 and c1.mem[40] == 0
    assert not p.check_deadman()                                # only once until the browser is back
    assert "silent" in p.state()["notice"]


def test_disabled_panel_refuses_to_start(tmp_path, monkeypatch):
    from lamp.config import DEFAULT_PATH
    cfg = tmp_path / "robot.yaml"
    cfg.write_text(DEFAULT_PATH.read_text(encoding="utf-8").replace("  enabled: true", "  enabled: false"),
                   encoding="utf-8")
    monkeypatch.setenv("OPENBS_CONFIG", str(cfg))
    assert "disabled" in panel_mod.main(["--sim"])


def test_http_round_trip(setup):
    p, _ = setup
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(p))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        assert b"servo panel" in urllib.request.urlopen(base + "/").read()
        state = json.loads(urllib.request.urlopen(base + "/api/state").read())
        assert len(state["servos"]) == 4
        req = urllib.request.Request(base + "/api/cmd", json.dumps({"selected": ["c3"], "cmd": "hold"}).encode(),
                                     {"Content-Type": "application/json"})
        assert json.loads(urllib.request.urlopen(req).read())["ok"]
        assert sdk.PORT_BUSES["SIM-C"][3].mem[40] == 1
    finally:
        server.shutdown()
        server.server_close()


def test_camera_toggle_and_frames():
    pytest.importorskip("cv2")
    from lamp.vision.gesture import FakeDetector, FakeSource, GestureWorker
    tool = sim_tool({})
    p = Panel(tool, camera=GestureWorker(FakeSource, FakeDetector, max_fps=30, describe="sim"))
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(p))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        assert p.state()["camera"]["on"] is False
        req = urllib.request.Request(base + "/api/camera", json.dumps({"on": True}).encode(),
                                     {"Content-Type": "application/json"})
        assert json.loads(urllib.request.urlopen(req).read())["ok"]
        import time
        for _ in range(100):
            if p.state()["camera"]["has_frame"]:
                break
            time.sleep(0.05)
        assert urllib.request.urlopen(base + "/api/camera.jpg").read()[:2] == b"\xff\xd8"
        p.set_camera(False)
        assert p.state()["camera"]["on"] is False
    finally:
        server.shutdown()
        server.server_close()
        p.close()
        sdk.PORT_BUSES.clear()


def test_camera_disabled_in_config(setup):
    p, _ = setup
    assert p.state()["camera"] is None
    with pytest.raises(ValueError, match="disabled"):
        p.set_camera(True)

import pytest

from tests import fake_stservo as sdk
from tools.set_id import resolve, scan, set_id
from lamp.config import load_config


@pytest.fixture
def pkt():
    sdk.BUS.clear()
    return sdk.packet(sdk.PortHandler("TEST"))


def test_changes_id_and_relocks(pkt):
    sdk.BUS[1] = sdk.Servo()
    set_id(pkt, sdk, 1, 3)
    assert scan(pkt, sdk, range(10)) == [3]
    assert sdk.BUS[3].mem[55] == 1 and sdk.BUS[3].mem[40] == 0


def test_refuses_an_id_that_is_taken(pkt):
    sdk.BUS[1] = sdk.Servo()
    sdk.BUS[2] = sdk.Servo()
    with pytest.raises(SystemExit, match="already taken"):
        set_id(pkt, sdk, 1, 2)
    assert scan(pkt, sdk, range(10)) == [1, 2]


def test_missing_servo_and_bad_id(pkt):
    with pytest.raises(SystemExit, match="no servo"):
        set_id(pkt, sdk, 7, 2)
    sdk.BUS[1] = sdk.Servo()
    with pytest.raises(SystemExit, match="0 to 253"):
        set_id(pkt, sdk, 1, 300)


def test_names_resolve_from_config():
    cfg = load_config()
    assert resolve(cfg, "arm") == cfg.motor("arm").id
    assert resolve(cfg, "cam_left") == cfg.hop.cams["cam_left"].id
    assert resolve(cfg, "9") == 9
    with pytest.raises(SystemExit):
        resolve(cfg, "elbow")

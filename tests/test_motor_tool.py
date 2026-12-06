import pytest

from tests import fake_stservo as sdk
from tools.motor import MotorTool


@pytest.fixture
def tool():
    sdk.BUS.clear()
    sdk.BUS[2] = sdk.Servo(2000)
    sdk.BUS[3] = sdk.Servo(2048)
    t = MotorTool(sdk, {"m": "TEST"}, names={"arm": ("m", 2)})
    yield t
    t.close()


def test_list_and_select(tool):
    out = tool.handle("list")
    assert "m2" in out and "m3" in out
    tool.handle("arm")
    assert tool.sel == [("m", 2)]
    tool.handle("3")
    assert tool.sel == [("m", 3)]
    with pytest.raises(ValueError, match="nothing answers"):
        tool.handle("m9")


def test_nudge_and_go(tool):
    tool.handle("m2")
    tool.handle("+45")
    assert sdk.BUS[2].mem[56] == 2000 + 512 and sdk.BUS[2].mem[40] == 1
    tool.handle("-45")
    assert sdk.BUS[2].mem[56] == 2000
    tool.handle("go 1024")
    assert sdk.BUS[2].mem[56] == 1024
    with pytest.raises(ValueError, match="at most"):
        tool.handle("+90")
    with pytest.raises(ValueError, match="outside"):
        tool.handle("go 5000")


def test_spin_stop_and_exit_restore(tool):
    tool.handle("m3")
    tool.handle("spin 500")
    assert sdk.BUS[3].mem[33] == 1
    tool.handle("stop")
    assert sdk.BUS[3].mem[33] == 0
    tool.handle("spin -300")
    tool.close()
    assert sdk.BUS[3].mem[33] == 0 and sdk.BUS[3].mem[40] == 0       # back to position mode, torque off


def test_bare_id_on_two_adapters_is_ambiguous():
    sdk.BUS.clear()
    sdk.BUS[1] = sdk.Servo()
    t = MotorTool(sdk, {"m": "A", "c": "B"})        # the fake bus answers on both "adapters"
    with pytest.raises(ValueError, match="m1 or c1"):
        t.handle("1")
    t.handle("c1")
    assert t.sel == [("c", 1)]
    t.handle("feet")
    assert t.sel == [("c", 1)]
    t.handle("joints")
    assert t.sel == [("m", 1)]


def test_multi_select_moves_and_spins_each(tool):
    tool.handle("m2, m3")
    assert tool.sel == [("m", 2), ("m", 3)]
    tool.handle("+10")
    assert sdk.BUS[2].mem[56] == 2000 + 114 and sdk.BUS[3].mem[56] == 2048 + 114
    tool.handle("spin 300")
    assert sdk.BUS[2].mem[33] == 1 and sdk.BUS[3].mem[33] == 1
    tool.handle("stop")
    assert sdk.BUS[2].mem[33] == 0 and sdk.BUS[3].mem[33] == 0
    tool.handle("all")
    assert tool.sel == [("m", 2), ("m", 3)]


def test_multi_nudge_out_of_range_moves_nothing(tool):
    sdk.BUS[3].mem[56] = 4000
    tool.handle("m2 m3")
    with pytest.raises(ValueError, match="nothing moved"):
        tool.handle("+10")
    assert sdk.BUS[2].mem[56] == 2000


def test_vanished_adapter_is_a_runtime_error(tool, monkeypatch):
    def gone(*a):
        raise OSError("device reports readiness to read but returned no data")
    monkeypatch.setattr(tool.pkts["m"], "ReadPos", gone)
    with pytest.raises(RuntimeError, match="adapter error"):
        tool.read_state(("m", 2))

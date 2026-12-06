"""Most tests exercise the full mechanism, turntable included, so they load a copy
of robot.yaml with a turntable servo fitted (via OPENBS_CONFIG). Tests of the
current build, which has no turntable, load lamp.config.DEFAULT_PATH explicitly."""

import os
import re
import tempfile
from pathlib import Path

from lamp.config import DEFAULT_PATH

FITTED_TURNTABLE = "turntable: {id: 1, min_deg: -170, max_deg: 170, direction: 1, cad_tick: 2048}"

_text, _n = re.subn(r"^(\s*)turntable:.*$", lambda m: m.group(1) + FITTED_TURNTABLE,
                    DEFAULT_PATH.read_text(encoding="utf-8"), count=1, flags=re.M)
assert _n == 1, "no turntable entry in robot.yaml"
_tmp = Path(tempfile.mkdtemp(prefix="openbs_test_")) / "robot.yaml"
_tmp.write_text(_text, encoding="utf-8")
os.environ["OPENBS_CONFIG"] = str(_tmp)

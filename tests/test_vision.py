import math

import numpy as np
import pytest

from lamp.config import load_config


def test_hand_detector_on_empty_frame():
    pytest.importorskip("mediapipe")
    from lamp.vision.hand_tracker import HandDetector
    det = HandDetector()
    frame = np.zeros((240, 320, 3), np.uint8)
    try:
        reading = det.detect(frame)
        assert reading is None
        assert det.annotate(frame, reading) is frame
    finally:
        det.close()


def test_annotate_draws_reading():
    pytest.importorskip("mediapipe")
    from lamp.vision.hand_tracker import HandDetector
    from lamp.vision.pointer import PointerReading
    det = HandDetector()
    frame = np.zeros((240, 320, 3), np.uint8)
    try:
        det.annotate(frame, PointerReading(math.pi / 2, (0.5, 0.6), (0.5, 0.4)))
        assert frame.any()
    finally:
        det.close()


def test_config_path_from_environment(tmp_path, monkeypatch):
    from lamp.config import DEFAULT_PATH
    text = DEFAULT_PATH.read_text().replace("shade_length: 96", "shade_length: 50")
    (tmp_path / "robot.yaml").write_text(text)
    monkeypatch.setenv("OPENBS_CONFIG", str(tmp_path / "robot.yaml"))
    assert load_config().linkage.shade_length == pytest.approx(0.050)

import time
from types import SimpleNamespace

import numpy as np
import pytest

from lamp.vision.gesture import FakeDetector, FakeSource, GestureError, GestureWorker, image_msg_to_bgr


def test_ros_image_conversion_handles_padding_and_rgb():
    w, h, pad = 3, 2, 2
    rgb = np.arange(h * w * 3, dtype=np.uint8).reshape(h, w, 3)
    data = np.concatenate([rgb.reshape(h, -1), np.zeros((h, pad), np.uint8)], axis=1).tobytes()
    msg = SimpleNamespace(encoding="rgb8", width=w, height=h, step=w * 3 + pad, data=data)
    assert np.array_equal(image_msg_to_bgr(msg), rgb[:, :, ::-1])
    with pytest.raises(GestureError, match="encoding"):
        image_msg_to_bgr(SimpleNamespace(encoding="16UC1", width=w, height=h, step=w * 2, data=b""))


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_worker_produces_frames_and_readings():
    pytest.importorskip("cv2")
    w = GestureWorker(FakeSource, FakeDetector, max_fps=30)
    w.start()
    try:
        assert wait_for(lambda: w.status()["has_frame"] and w.status()["hand"])
        assert w.jpeg()[:2] == b"\xff\xd8"                    # a JPEG
        assert -46 <= w.status()["angle_deg"] <= 46
    finally:
        w.stop()
    assert not w.status()["on"]


def test_worker_reports_a_source_that_fails():
    pytest.importorskip("cv2")

    def broken():
        raise GestureError("could not open camera 7")

    w = GestureWorker(broken, FakeDetector)
    with pytest.raises(GestureError, match="camera 7"):
        w.start()
    assert not w.status()["on"] and "camera 7" in w.status()["error"]

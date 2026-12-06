"""Gesture detection you can switch on and off at run time (used by the web panel).

GestureWorker runs a frame source through a detector in a background thread and
keeps the latest annotated JPEG and finger reading. Frame sources:

    RosImageSource   a sensor_msgs/Image topic (the RealSense ROS driver)
    CvSource         an OpenCV device index or path (webcam, video file)
    FakeSource       synthetic frames, with FakeDetector, for --sim and tests

Heavy imports (cv2, mediapipe, rclpy) happen only when the worker starts, so
code that imports this module runs anywhere.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Callable

import numpy as np

from lamp.vision.pointer import FakePointer, PointerReading


class GestureError(RuntimeError):
    pass


# ---------------------------------------------------------------- frame sources

class CvSource:
    def __init__(self, device):
        import cv2
        self.cap = cv2.VideoCapture(int(device) if str(device).isdigit() else device)
        if not self.cap.isOpened():
            raise GestureError(f"could not open camera {device!r}")

    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        self.cap.release()


def image_msg_to_bgr(msg) -> np.ndarray:
    """sensor_msgs/Image -> BGR array without cv_bridge (its numpy may not match the venv's)."""
    channels = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(msg.encoding)
    if channels is None:
        raise GestureError(f"unsupported image encoding {msg.encoding!r}")
    rows = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    img = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding == "rgb8":
        return img[:, :, ::-1].copy()
    if msg.encoding == "mono8":
        return np.repeat(img, 3, axis=2)
    return img.copy()


class RosImageSource:
    """Newest frame from an image topic. Needs ROS sourced in the shell."""

    def __init__(self, topic: str, timeout: float = 3.0):
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
        except ImportError as e:
            raise GestureError(f"ROS not available ({e}): source /opt/ros/jazzy/setup.bash first") from e
        if not rclpy.ok():
            rclpy.init()
        self.topic, self.timeout = topic, timeout
        self.node = rclpy.create_node("openbs_panel_camera")
        self.frame, self.stamp = None, 0.0
        self.cond = threading.Condition()
        self.node.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_image(self, msg):
        with self.cond:
            self.frame, self.stamp = msg, time.monotonic()
            self.cond.notify_all()

    def read(self):
        with self.cond:
            last = self.stamp
            if not self.cond.wait_for(lambda: self.stamp != last, timeout=self.timeout):
                raise GestureError(f"no images on {self.topic}: is the camera plugged in and rs_launch.py running?")
            msg = self.frame
        return image_msg_to_bgr(msg)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()


class FakeSource:
    """Grey frames at ~30 fps; FakeDetector draws the sweeping finger on them."""

    def __init__(self, width=640, height=480, fps=30.0):
        self.shape, self.period, self.next = (height, width, 3), 1 / fps, time.monotonic()

    def read(self):
        self.next += self.period
        time.sleep(max(0.0, self.next - time.monotonic()))
        frame = np.full(self.shape, 60, np.uint8)
        frame[::40, :] = 80
        frame[:, ::40] = 80
        return frame

    def close(self):
        pass


# ---------------------------------------------------------------- detectors

def mediapipe_detector(min_confidence: float = 0.7):
    try:
        from lamp.vision.hand_tracker import HandDetector
    except ImportError as e:
        raise GestureError(f"MediaPipe not available ({e}). On the Pi, run the panel with "
                           "~/.venvs/openbs-vision/bin/python") from e
    return HandDetector(min_confidence)


class FakeDetector:
    """Same interface as HandDetector, replaying FakePointer forever."""

    def __init__(self):
        self.it = None

    def detect(self, frame):
        while True:
            if self.it is None:
                self.it = FakePointer(frames=150).readings()
            try:
                return next(self.it)
            except StopIteration:
                self.it = None

    def annotate(self, frame, reading: PointerReading | None):
        if reading is not None:
            import cv2
            h, w = frame.shape[:2]
            p1 = (int(reading.base[0] * w), int(reading.base[1] * h))
            p2 = (int(p1[0] + 150 * math.cos(reading.angle)), int(p1[1] - 150 * math.sin(reading.angle)))
            cv2.arrowedLine(frame, p1, p2, (0, 255, 0), 4, tipLength=0.25)
            cv2.putText(frame, "SIMULATED", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)
        return frame

    def close(self):
        pass


# ---------------------------------------------------------------- worker

class GestureWorker:
    """Start/stop gesture detection; read the latest status and annotated JPEG."""

    def __init__(self, make_source: Callable[[], object], make_detector: Callable[[], object],
                 mirror: bool = False, max_fps: float = 15.0, describe: str = ""):
        self.make_source, self.make_detector = make_source, make_detector
        self.mirror, self.min_period, self.describe = mirror, 1.0 / max_fps, describe
        self.lock = threading.Lock()
        self.thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self._reset()
        self.error = ""

    def _reset(self):
        self.jpeg_bytes: bytes | None = None
        self.reading: PointerReading | None = None
        self.fps = 0.0
        self.last_hand = 0.0

    @property
    def running(self) -> bool:
        return self.thread is not None and self.thread.is_alive()

    def start(self):
        if self.running:
            return
        self.stop_event.clear()
        with self.lock:
            self._reset()
            self.error = ""
        ready = threading.Event()
        self.thread = threading.Thread(target=self._run, args=(ready,), daemon=True)
        self.thread.start()
        ready.wait(10)                      # source + detector opened (or failed)
        if self.error:
            self.thread.join(5)
            raise GestureError(self.error)

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(5)
        self.thread = None

    def status(self) -> dict:
        with self.lock:
            r = self.reading
            return {"on": self.running, "source": self.describe, "error": self.error,
                    "fps": round(self.fps, 1), "hand": r is not None,
                    "angle_deg": round(math.degrees(r.angle), 1) if r else None,
                    "has_frame": self.jpeg_bytes is not None}

    def jpeg(self) -> bytes | None:
        with self.lock:
            return self.jpeg_bytes

    def _run(self, ready: threading.Event):
        source = detector = None
        try:
            import cv2
            detector = self.make_detector()
            source = self.make_source()
            ready.set()
            last = time.monotonic()
            while not self.stop_event.is_set():
                frame = source.read()
                if frame is None:
                    raise GestureError("camera stopped sending frames")
                if self.mirror:
                    frame = cv2.flip(frame, 1)
                reading = detector.detect(frame)
                ok, buf = cv2.imencode(".jpg", detector.annotate(frame, reading), [cv2.IMWRITE_JPEG_QUALITY, 70])
                now = time.monotonic()
                with self.lock:
                    self.reading = reading
                    if ok:
                        self.jpeg_bytes = buf.tobytes()
                    dt = max(now - last, 1e-3)
                    self.fps = 0.8 * self.fps + 0.2 / dt if self.fps else 1 / dt
                last = now
                self.stop_event.wait(max(0.0, self.min_period - (time.monotonic() - now)))
        except Exception as e:              # report anything (missing camera, ROS, MediaPipe) to the page
            with self.lock:
                self.error = str(e) or type(e).__name__
        finally:
            ready.set()
            for thing in (source, detector):
                if thing is not None:
                    try:
                        thing.close()
                    except Exception:
                        pass

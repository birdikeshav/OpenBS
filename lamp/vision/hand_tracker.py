"""MediaPipe hand tracking -> PointerReading (index finger direction).

HandDetector works on one BGR frame at a time, so any frame source can use it:
HandPointer (webcam / video file, below) or the ROS 2 node that subscribes to
the RealSense colour topic (ros/openbs_lamp).

Uses the legacy mp.solutions.hands API, which newer MediaPipe releases may
drop; requirements.txt pins a version that has it.
"""

from __future__ import annotations

import math

import cv2
import mediapipe as mp

from lamp.vision.pointer import PointerReading, finger_angle

INDEX_MCP, INDEX_TIP = 5, 8


class HandDetector:
    """Finds one hand in a BGR frame and returns the index-finger reading."""

    def __init__(self, min_confidence: float = 0.7):
        self._hands = mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=min_confidence,
            min_tracking_confidence=min_confidence,
        )
        self._landmarks = None

    def detect(self, frame_bgr) -> PointerReading | None:
        result = self._hands.process(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
        self._landmarks = result.multi_hand_landmarks[0] if result.multi_hand_landmarks else None
        if self._landmarks is None:
            return None
        lm = self._landmarks.landmark
        base = (lm[INDEX_MCP].x, lm[INDEX_MCP].y)
        tip = (lm[INDEX_TIP].x, lm[INDEX_TIP].y)
        return PointerReading(finger_angle(base, tip), base, tip)

    def annotate(self, frame_bgr, reading: PointerReading | None):
        """Draw the last detected hand and the finger arrow onto frame_bgr (in place)."""
        if self._landmarks is not None:
            mp.solutions.drawing_utils.draw_landmarks(
                frame_bgr, self._landmarks, mp.solutions.hands.HAND_CONNECTIONS)
        if reading is not None:
            h, w = frame_bgr.shape[:2]
            p1 = (int(reading.base[0] * w), int(reading.base[1] * h))
            p2 = (int(reading.tip[0] * w), int(reading.tip[1] * h))
            cv2.arrowedLine(frame_bgr, p1, p2, (0, 255, 0), 4, tipLength=0.25)
            cv2.putText(frame_bgr, f"Finger angle: {math.degrees(reading.angle):.1f} deg",
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
        return frame_bgr

    def close(self):
        self._hands.close()


class HandPointer:
    """PointerSource reading a webcam (int) or a video file (path)."""

    def __init__(self, source=0, mirror: bool = True, show: bool = True,
                 min_confidence: float = 0.7):
        self.camera = cv2.VideoCapture(source)
        if not self.camera.isOpened():
            raise IOError(f"could not open video source {source!r}")
        self.mirror = mirror
        self.show = show
        self.detector = HandDetector(min_confidence)

    def readings(self):
        """Yield a PointerReading (or None) per frame. Press q in the preview to stop."""
        while True:
            ok, frame = self.camera.read()
            if not ok:
                return
            if self.mirror:
                frame = cv2.flip(frame, 1)
            reading = self.detector.detect(frame)
            if self.show:
                cv2.imshow("OpenBS - hand pointer", self.detector.annotate(frame, reading))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    return
            yield reading

    def close(self):
        self.detector.close()
        self.camera.release()
        if self.show:
            cv2.destroyAllWindows()

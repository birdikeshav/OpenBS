"""MediaPipe hand tracking -> PointerReading (index finger direction).

Uses the legacy mp.solutions.hands API, which newer MediaPipe releases may
drop; requirements.txt pins a version that has it.
"""

from __future__ import annotations

import math

import cv2
import mediapipe as mp

from lamp.vision.pointer import PointerReading, finger_angle

INDEX_MCP, INDEX_TIP = 5, 8


class HandPointer:
    """PointerSource reading a webcam (int) or a video file (path)."""

    def __init__(self, source=0, mirror: bool = True, show: bool = True,
                 min_confidence: float = 0.7):
        self.camera = cv2.VideoCapture(source)
        if not self.camera.isOpened():
            raise IOError(f"could not open video source {source!r}")
        self.mirror = mirror
        self.show = show
        self._hands = mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=min_confidence,
            min_tracking_confidence=min_confidence,
        )

    def readings(self):
        """Yield a PointerReading (or None) per frame. Press q in the preview to stop."""
        while True:
            ok, frame = self.camera.read()
            if not ok:
                return
            if self.mirror:
                frame = cv2.flip(frame, 1)

            result = self._hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            reading = None
            if result.multi_hand_landmarks:
                lm = result.multi_hand_landmarks[0]
                base = (lm.landmark[INDEX_MCP].x, lm.landmark[INDEX_MCP].y)
                tip = (lm.landmark[INDEX_TIP].x, lm.landmark[INDEX_TIP].y)
                reading = PointerReading(finger_angle(base, tip), base, tip)
                if self.show:
                    mp.solutions.drawing_utils.draw_landmarks(
                        frame, lm, mp.solutions.hands.HAND_CONNECTIONS)

            if self.show:
                self._draw(frame, reading)
                cv2.imshow("OpenBS - hand pointer", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    return
            yield reading

    @staticmethod
    def _draw(frame, reading):
        if reading is None:
            return
        h, w = frame.shape[:2]
        p1 = (int(reading.base[0] * w), int(reading.base[1] * h))
        p2 = (int(reading.tip[0] * w), int(reading.tip[1] * h))
        cv2.arrowedLine(frame, p1, p2, (0, 255, 0), 4, tipLength=0.25)
        cv2.putText(frame, f"Finger angle: {math.degrees(reading.angle):.1f} deg",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)

    def close(self):
        self._hands.close()
        self.camera.release()
        if self.show:
            cv2.destroyAllWindows()

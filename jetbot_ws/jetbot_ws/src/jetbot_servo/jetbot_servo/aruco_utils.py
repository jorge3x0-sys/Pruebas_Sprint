"""Deteccion ArUco (compatible con OpenCV 4.x antiguo y >= 4.7) y dibujo de la imagen de depuracion."""
import math

import cv2
import numpy as np


class ArucoDetector(object):
    def __init__(self, dict_name='DICT_4X4_100'):
        aruco = cv2.aruco
        dict_id = getattr(aruco, dict_name)
        if hasattr(aruco, 'getPredefinedDictionary'):
            self.dictionary = aruco.getPredefinedDictionary(dict_id)
        else:
            self.dictionary = aruco.Dictionary_get(dict_id)
        if hasattr(aruco, 'ArucoDetector'):                       # OpenCV >= 4.7
            self._det = aruco.ArucoDetector(self.dictionary, aruco.DetectorParameters())
            self._params = None
        else:                                                      # OpenCV 4.x antiguo (JetPack)
            self._det = None
            self._params = aruco.DetectorParameters_create()

    def detect(self, gray):
        """Devuelve [(id, cx, cy, angle, corners4x2)].  angle = atan2 del lado TL->TR en la imagen."""
        if self._det is not None:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self._params)
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2)
            cx, cy = pts.mean(axis=0)
            v = pts[1] - pts[0]
            out.append((int(i), float(cx), float(cy), float(math.atan2(v[1], v[0])), pts))
        return out


def draw_arrow(img, cx, cy, heading, length=80, color=(0, 0, 255), thickness=3):
    tip = (int(cx + length * math.cos(heading)), int(cy + length * math.sin(heading)))
    cv2.arrowedLine(img, (int(cx), int(cy)), tip, color, thickness, tipLength=0.3)


def draw_overlay(img, markers, robot_id, heading_of, target_ids=()):
    """markers: {id: (x, y, theta|None)} ; heading_of(theta)-> rumbo del frente del robot."""
    for mid, (x, y, theta) in markers.items():
        is_robot = (mid == robot_id)
        color = (0, 200, 0) if mid in target_ids else ((255, 128, 0) if is_robot else (0, 255, 255))
        cv2.circle(img, (int(x), int(y)), 8, color, -1)
        cv2.putText(img, 'ID %d' % mid, (int(x) + 12, int(y) - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, color, 2)
        if is_robot and theta is not None:
            draw_arrow(img, x, y, heading_of(theta))
    return img


def blank_canvas(w, h):
    return np.zeros((h, w, 3), dtype=np.uint8)

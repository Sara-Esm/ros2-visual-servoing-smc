"""Colour-target detection. No ROS imports, so it can be tested on plain images."""

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

# HSV ranges (OpenCV hue 0-180). Red wraps around 0, hence two ranges. Its
# saturation floor of 200 is what separates the marker from reddish-brown brick.
COLOR_RANGES = {
    'red': [((0, 200, 70), (10, 255, 255)), ((170, 200, 70), (180, 255, 255))],
    'green': [((40, 150, 70), (80, 255, 255))],
    'blue': [((100, 150, 70), (130, 255, 255))],
    'yellow': [((20, 150, 70), (35, 255, 255))],
}
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


@dataclass
class Detection:
    error: float
    area: float
    circularity: float
    center: tuple
    contour: Optional[np.ndarray] = None


def circularity(contour):
    """4*pi*A/P^2: 1 for a circle, 0.785 for a square, towards 0 when elongated."""
    perimeter = cv2.arcLength(contour, True)
    return 0.0 if perimeter == 0 else 4.0 * math.pi * cv2.contourArea(contour) / perimeter ** 2


def build_mask(bgr, color):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in COLOR_RANGES[color]:
        mask |= cv2.inRange(hsv, lower, upper)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    return cv2.dilate(mask, KERNEL)


def detect(bgr, color='red', min_area=800.0, min_circularity=0.6):
    """Return (largest accepted Detection or None, rejected contours)."""
    h, w = bgr.shape[:2]
    contours, _ = cv2.findContours(build_mask(bgr, color), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best, rejected = None, []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        circ = circularity(c)
        if circ < min_circularity:
            rejected.append(c)
        elif best is None or area > best.area * w * h:
            m = cv2.moments(c)
            cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
            best = Detection((cx - w / 2) / (w / 2), area / (w * h), circ, (cx, cy), c)
    return best, rejected


def draw(bgr, detection, rejected, text=''):
    """Debug overlay: accepted contour in green, rejected candidates in grey."""
    out = bgr.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (200, 200, 200), 1)
    cv2.drawContours(out, rejected, -1, (128, 128, 128), 1)
    if detection is not None:
        cv2.drawContours(out, [detection.contour], -1, (0, 255, 0), 2)
        cv2.circle(out, tuple(int(v) for v in detection.center), 5, (0, 255, 0), -1)
        text += (f' e={detection.error:+.2f} area={detection.area:.4f}'
                 f' circ={detection.circularity:.2f}')
    cv2.putText(out, text.strip(), (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    return out

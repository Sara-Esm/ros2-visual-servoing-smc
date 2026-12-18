"""Detector on labelled Gazebo camera frames (tools/capture_images.py)."""

import csv
from pathlib import Path

import cv2
import pytest

from turtlebot3_color_follower import vision

IMAGES = Path(__file__).parent / 'images'
ROWS = list(csv.DictReader((IMAGES / 'labels.csv').open()))


@pytest.mark.parametrize('row', ROWS, ids=[r['file'] for r in ROWS])
def test_labelled_frame(row):
    found, _ = vision.detect(cv2.imread(str(IMAGES / row['file'])))
    if row['target'] == '1':
        assert found is not None and found.error == pytest.approx(float(row['true_error']), abs=0.02)
    else:
        assert found is None

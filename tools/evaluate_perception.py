#!/usr/bin/env python3
"""Detection results on the labelled image set, with each filter switched off in turn."""

import csv
import os
import sys

import cv2

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'turtlebot3_color_follower')
sys.path.insert(0, ROOT)
from turtlebot3_color_follower import vision  # noqa: E402

IMAGES = os.path.join(ROOT, 'test', 'images')


def evaluate(saturation, min_circularity):
    vision.COLOR_RANGES['red'] = [((0, saturation, 70), (10, 255, 255)),
                                  ((170, saturation, 70), (180, 255, 255))]
    hit = false = positives = negatives = 0
    errors = []
    with open(os.path.join(IMAGES, 'labels.csv')) as f:
        for row in csv.DictReader(f):
            d, _ = vision.detect(cv2.imread(os.path.join(IMAGES, row['file'])), 'red', 800.0, min_circularity)
            if row['target'] == '1':
                positives += 1
                # A detection counts only if it is at the right place.
                ok = d is not None and abs(d.error - float(row['true_error'])) < 0.05
                hit += ok
                if ok:
                    errors.append(abs(d.error - float(row['true_error'])))
            else:
                negatives += 1
                false += d is not None
    return hit, positives, false, negatives, max(errors, default=float('nan'))


if __name__ == '__main__':
    print(f'{"configuration":42s} target found   false detections   max |e - truth|')
    for name, s, c in (('saturation >= 200, circularity >= 0.60', 200, 0.60),
                       ('saturation >= 200, no circularity filter', 200, 0.0),
                       ('saturation >= 100, circularity >= 0.60', 100, 0.60),
                       ('saturation >= 100, no circularity filter', 100, 0.0)):
        h, p, f, n, e = evaluate(s, c)
        print(f'{name:42s} {h:2d}/{p}          {f:2d}/{n}              {e:.3f}')

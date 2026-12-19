"""Detection on synthetic images with known geometry; test_images.py uses camera frames."""

import cv2
import numpy as np
import pytest

from turtlebot3_color_follower import vision

RED = (0, 0, 220)


def scene(color=RED, center=(480, 240), radius=40, background=(170, 170, 170)):
    img = np.full((480, 640, 3), background, np.uint8)
    cv2.circle(img, center, radius, color, -1)
    return img


def test_error_sign_and_scale():
    assert vision.detect(scene(center=(480, 240)))[0].error == pytest.approx(0.5, abs=0.01)
    assert vision.detect(scene(center=(160, 240)))[0].error == pytest.approx(-0.5, abs=0.01)


def test_area_and_circularity():
    d, _ = vision.detect(scene(radius=40))
    assert d.area == pytest.approx(np.pi * 42 ** 2 / (640 * 480), rel=0.05)  # +2 px dilation
    assert d.circularity > 0.8


@pytest.mark.parametrize('hue', [0, 5, 175, 179])
def test_red_hue_wraps_around(hue):
    bgr = cv2.cvtColor(np.uint8([[[hue, 255, 220]]]), cv2.COLOR_HSV2BGR)[0, 0]
    assert vision.detect(scene(tuple(int(v) for v in bgr)))[0] is not None


def test_brick_colour_is_rejected_by_saturation():
    brick = cv2.cvtColor(np.uint8([[[5, 150, 150]]]), cv2.COLOR_HSV2BGR)[0, 0]
    assert vision.detect(scene(background=tuple(int(v) for v in brick), radius=1))[0] is None


def test_elongated_shape_is_rejected():
    img = scene(radius=1)
    cv2.rectangle(img, (100, 200), (500, 230), RED, -1)
    d, rejected = vision.detect(img)
    assert d is None and len(rejected) == 1


def test_small_blob_is_ignored_and_largest_wins():
    assert vision.detect(scene(radius=10))[0] is None
    img = scene(center=(160, 240), radius=30)
    cv2.circle(img, (480, 240), 60, RED, -1)
    assert vision.detect(img)[0].error > 0


def test_other_colours():
    green = scene((0, 220, 0))
    assert vision.detect(green, 'green')[0] is not None
    assert vision.detect(green, 'red')[0] is None

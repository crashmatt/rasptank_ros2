from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import find_objects as fo  # noqa: E402

K = np.array([[604.0, 0, 320], [0, 604, 245], [0, 0, 1]])
D = np.array([0.115, -0.224, 0.0003, -0.0008, 0])
CAMERA = np.array([0.02, -0.012, 0.19])
COLOURS = {'red': [170, 8, 120, 50], 'green': [40, 85, 80, 40], 'blue': [95, 130, 110, 40]}


def looking(tilt):
    """Optical frame to robot, with the lens tilt degrees up."""
    a = np.radians(tilt)
    ahead = np.array([np.cos(a), 0, np.sin(a)])
    right = np.array([0, -1.0, 0])
    return np.column_stack([right, np.cross(ahead, right), ahead])


def pixel(point, r):
    p = r.T @ (np.array(point) - CAMERA)
    return cv2.projectPoints(p.reshape(1, 1, 3), np.zeros(3), np.zeros(3), K, D)[0].ravel()


@pytest.mark.parametrize('tilt', [0, -15, -30])
@pytest.mark.parametrize('spot', [(0.6, 0.0), (0.7, 0.12), (1.2, -0.3)])
def test_floor_point_comes_back(tilt, spot):
    r = looking(tilt)
    x, y = pixel((*spot, 0), r)
    assert np.allclose(fo.on_floor(fo.ray(K, D, x, y), r, CAMERA), (*spot, 0), atol=1e-4)


def test_no_floor_above_the_horizon():
    r = looking(0)
    assert fo.on_floor(fo.ray(K, D, 320, 100), r, CAMERA) is None


def test_colours():
    img = np.full((480, 640, 3), 128, np.uint8)
    img[100:140, 50:90] = (20, 20, 220)
    img[200:230, 300:360] = (20, 180, 20)
    img[300:350, 500:520] = (200, 60, 10)
    img[400:403, 10:13] = (20, 20, 220)  # too small
    got = {b[0]: b[1:] for b in fo.find_blobs(img, COLOURS, 60)}
    assert set(got) == {'red', 'green', 'blue'}
    assert np.allclose(got['red'], (50, 100, 40, 40), atol=2)


def test_place_and_size():
    """A flat red sign, 6 cm wide and 8 cm high, seen by a camera that looks down."""
    r = looking(-10)
    corners = np.float32([pixel(p, r) for p in
                          [(0.8, 0.13, 0), (0.8, 0.07, 0), (0.8, 0.07, 0.08), (0.8, 0.13, 0.08)]])
    img = np.full((480, 640, 3), 128, np.uint8)
    cv2.fillConvexPoly(img, np.round(corners).astype(np.int32), (20, 20, 220))
    (blob,) = fo.find_blobs(img, COLOURS, 60)
    spot, width, height = fo.locate(blob, img.shape, K, D, r, CAMERA, 2.0)
    assert np.allclose(spot[:2], (0.8, 0.10), atol=0.01)
    assert width == pytest.approx(0.06, abs=0.006) and height == pytest.approx(0.08, abs=0.006)


def test_unknown_place():
    r = looking(0)
    assert fo.locate(('red', 300, 440, 40, 40), (480, 640, 3), K, D, r, CAMERA, 2.0) is None  # foot not visible
    assert fo.locate(('red', 300, 100, 40, 40), (480, 640, 3), K, D, r, CAMERA, 2.0) is None  # in the air
    assert fo.locate(('red', 300, 240, 40, 40), (480, 640, 3), K, D, r, CAMERA, 2.0) is None  # too far away


def room(noise, far=None):
    """A camera picture of a wooden floor with a rug on the left, a shadow, and two things that stand there."""
    r = looking(0)
    img = np.full((480, 640, 3), (60, 90, 110), np.uint8)  # the wall

    def bgr(lab):  # colours as measured in a real picture
        return cv2.cvtColor(np.uint8([[[lab[0], lab[1] + 128, lab[2] + 128]]]), cv2.COLOR_LAB2BGR)[0, 0].tolist()

    def paint(points, lab):
        cv2.fillConvexPoly(img, np.round(np.float32([pixel(p, r) for p in points])).astype(np.int32), bgr(lab))
    y, x = np.mgrid[0:480, 0:640].astype(float)
    rays = cv2.undistortPoints(np.dstack([x, y]).reshape(-1, 1, 2), K, D).reshape(480, 640, 2)
    rays = np.dstack([rays, np.ones((480, 640))]) @ r.T
    with np.errstate(divide='ignore', invalid='ignore'):
        away = np.where(rays[..., 2] < 0, -CAMERA[2] / rays[..., 2], np.inf)
    ahead, left = CAMERA[0] + away * rays[..., 0], CAMERA[1] + away * rays[..., 1]

    def flat(x0, x1, y0, y1, lab):
        img[(ahead > x0) & (ahead < x1) & (left > y0) & (left < y1)] = bgr(lab)

    def upright(x, y0, y1, h, colour):
        paint([(x, y0, 0), (x, y1, 0), (x, y1, h), (x, y0, h)], colour)
    flat(0.2, 3.0, -2, 2, (177, 4, 50))
    flat(0.2, 3.0, 0.12, 2, (42, -3, 7))  # rug
    if far:
        flat(0.85, 3.0, -2, 2, far)
    flat(0.60, 0.70, -0.26, -0.18, (87, 6, 33))  # shadow towards the camera
    upright(0.70, -0.25, -0.19, 0.2, (11, 0, 5))  # a black bottle
    upright(0.75, 0.02, 0.10, 0.1, (114, -5, 36))  # a pale green mug
    img = img + np.random.default_rng(1).normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8), r


def standing(img, r):
    return fo.FindObjects.standing(SimpleNamespace(floor_reach=1.4, min_height=0.04), img, K, D, r, CAMERA)


@pytest.mark.parametrize('noise', [1, 8])
def test_things_on_the_floor(noise):
    """Finds the bottle and the mug, and not the rug's edge or the shadow."""
    found = standing(*room(noise))
    assert len(found) == 2
    (mug, mug_width, _), (bottle, bottle_width, _) = found
    assert np.allclose(mug[:2], (0.75, 0.06), atol=0.025)
    assert np.allclose(bottle[:2], (0.70, -0.22), atol=0.025)
    assert mug_width == pytest.approx(0.08, abs=0.025) and bottle_width == pytest.approx(0.06, abs=0.025)


def test_other_light_farther_away():
    """Where a lamp's light ends, the floor becomes a little darker and redder, as measured in a real picture."""
    found = standing(*room(3, far=(148, 18, 53)))
    assert len(found) == 2
    assert np.allclose(found[0][0][:2], (0.75, 0.06), atol=0.025)


def test_empty_floor():
    assert standing(np.full((480, 640, 3), (75, 165, 205), np.uint8), looking(0)) == []


def test_only_steady_things():
    here, gone = np.array([0.7, 0.1]), np.array([1.2, -0.4])
    past = [[here + 0.01], [here - 0.02, gone], []]
    assert fo.steady([(here, 0.7), (gone, 1.26)], past) == [True, False]
    assert fo.steady([(here, 0.7)], []) == [False]


def test_the_leaning_sides_of_a_tall_thing_are_not_its_width():
    foot = [(x, 380) for x in range(100, 160, 4)]
    side = [(160 + 4 * i, 380 - 30 * i) for i in range(1, 7)]
    assert fo.without_sides([(x, y) for x, y in foot + side]) == foot
    slanted = [(x, 300 + x // 2) for x in range(0, 200, 4)]  # a wall that goes away from the camera
    assert fo.without_sides(slanted) == slanted


def narrow(img, r):
    return [place for _, place in fo.FindObjects.narrow(SimpleNamespace(floor_reach=1.4), img, K, D, r, CAMERA)]


def upright(img, r, spot, width, height, colour):
    """Draw an upright thing with its foot at spot, as the camera sees it."""
    (x, y0), (_, y1) = pixel((*spot, 0), r), pixel((*spot, height), r)
    half = width / 2 / np.linalg.norm(np.subtract((*spot, 0), CAMERA)) * K[1, 1]
    cv2.rectangle(img, (round(x - half), round(y1)), (round(x + half) - 1, round(y0)), colour, -1)


@pytest.mark.parametrize('tilt', [0, -15, -25])
def test_narrow_thing(tilt):
    r = looking(tilt)
    img = np.full((480, 640, 3), (75, 165, 205), np.uint8)
    img[:, 400:] = (40, 90, 112)  # a shadow over the right part of the floor
    upright(img, r, (0.62, 0.05), 0.027, 0.09, (110, 60, 90))
    img = np.clip(img + np.random.default_rng(1).normal(0, 6, img.shape), 0, 255).astype(np.uint8)
    found = narrow(img, r)
    assert len(found) == 1
    spot, width, height = found[0]
    assert np.allclose(spot[:2], (0.62, 0.05), atol=0.02)
    assert width == pytest.approx(0.027, abs=0.006) and height == pytest.approx(0.09, abs=0.012)


def test_no_narrow_thing_in_a_patch_of_light():
    y, x = np.mgrid[0:480, 0:640]
    glow = 70 * np.exp(-((x - 320) / 22.0) ** 2 - ((y - 330) / 60.0) ** 2)
    img = np.clip(np.full((480, 640, 3), (75, 130, 160), float) + glow[..., None], 0, 255).astype(np.uint8)
    assert narrow(img, looking(0)) == []


def test_narrow_thing_that_leans_and_has_two_colours():
    """Like a worn sponge: dark with a pale side, and slanted in the picture. A shadow touches it."""
    img = np.full((480, 640, 3), (75, 165, 205), np.uint8)
    cv2.fillPoly(img, [np.int32([(180, 262), (276, 235), (276, 252)])], (40, 90, 112))
    cv2.fillPoly(img, [np.int32([(258, 160), (290, 158), (316, 300), (282, 302)])], (110, 40, 50))
    cv2.fillPoly(img, [np.int32([(290, 158), (300, 162), (322, 298), (312, 300)])], (190, 185, 190))
    img = cv2.GaussianBlur(np.clip(img + np.random.default_rng(1).normal(0, 6, img.shape), 0, 255).astype(np.uint8),
                           (0, 0), 1)
    r = looking(-22)
    (spot, width, height), = narrow(img, r)
    assert np.allclose(pixel(spot, r), (300, 301), atol=8)
    assert np.allclose(pixel((*spot[:2], height), r)[1], 159, atol=5)
    assert 0.015 < width < 0.036


def test_narrow_thing_whose_foot_is_not_in_the_picture():
    r = looking(0)
    img = np.full((480, 640, 3), (75, 165, 205), np.uint8)
    cv2.rectangle(img, (300, 380), (325, 479), (110, 60, 90), -1)
    assert narrow(img, r) == []


def test_what_could_be_held():
    assert fo.could_be_held(0.027, 0.09) and fo.could_be_held(0.022, 0.05)
    assert not fo.could_be_held(0.03, 0.02) and not fo.could_be_held(0.20, 0.10) and not fo.could_be_held(0.04, 0.4)


def test_the_shadow_before_the_foot_is_not_part_of_a_narrow_thing():
    r = looking(0)
    img = np.full((480, 640, 3), (150, 150, 150), np.uint8)
    upright(img, r, (0.58, 0.05), 0.022, 0.03, (95, 95, 95))
    upright(img, r, (0.61, 0.05), 0.022, 0.05, (30, 78, 19))
    (spot, _, height), = narrow(img, r)
    assert spot[0] == pytest.approx(0.61, abs=0.012) and height == pytest.approx(0.05, abs=0.01)


def test_the_start_option_wins_over_the_settings_file():
    """Settings under the node's own name would win over find_method:=."""
    file = Path(__file__).parents[1] / 'config' / 'find_objects.yaml'
    assert list(yaml.safe_load(file.read_text())) == ['/**']


def test_narrow_thing_before_a_background_like_itself():
    """Its upper half stands out less, because something of nearly the same colour is behind it on one side."""
    r = looking(0)
    img = np.full((480, 640, 3), (125, 150, 165), np.uint8)
    img[:330, :318] = (95, 105, 110)
    upright(img, r, (0.95, 0.05), 0.035, 0.11, (95, 98, 105))
    found = narrow(img, r)
    assert len(found) == 1 and np.allclose(found[0][0][:2], (0.95, 0.05), atol=0.03)


def test_anything_of_one_colour():
    """Lying flat and partly in the shade, which the other searches leave out."""
    img = np.full((480, 640, 3), (75, 165, 205), np.uint8)
    blue, bgr = (150, 70, 20), np.array([150, 70, 20])
    cv2.rectangle(img, (250, 300), (400, 330), blue, -1)
    img[:, 330:] = img[:, 330:] * 0.6
    img = np.clip(img + np.random.default_rng(1).normal(0, 6, img.shape), 0, 255).astype(np.uint8)
    (_, x, y, w, h), = fo.find_alike(img, bgr, top=100)
    assert x == pytest.approx(250, abs=6) and w > 70
    assert y == pytest.approx(300, abs=6) and h == pytest.approx(31, abs=6)
    assert fo.find_alike(img[:290], bgr, top=100) == []  # only floor and shadow
    assert fo.find_alike(img, np.array([80, 160, 200]), top=100) is None  # like the floor


def test_the_colour_of_a_blob():
    img = np.full((480, 640, 3), (75, 165, 205), np.uint8)
    cv2.rectangle(img, (300, 200), (330, 300), (150, 70, 20), -1)
    assert np.allclose(fo.colour_of(img, ('narrow', 300, 200, 31, 101)), (150, 70, 20))


def test_up_close_the_floor_beside_it_looks_different():
    # As the real robot saw a box from 18 cm: the floor just right of it had another tint, without a clear edge.
    floor = np.full((480, 640, 3), (30, 90, 140), np.float32)
    fade = np.clip((468 - np.arange(640)) / 60, 0, 1) * (np.arange(640) > 400)
    floor += fade[None, :, None] * np.float32([-20, -50, -56])
    floor[150:425, 350:408] = (140, 80, 20)
    im = np.clip(cv2.GaussianBlur(floor, (0, 0), 1.2), 0, 255).astype(np.uint8)
    found = fo.find_narrow(im, np.linspace(0.55, 0.24, 480), 604)
    assert len(found) == 1
    _, x, y, w, h = found[0]
    assert abs(x - 350) <= 4 and abs(w - 58) <= 6 and abs(y + h - 425) <= 4

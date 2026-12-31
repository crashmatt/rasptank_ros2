import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import face_object as fo  # noqa: E402


def test_the_nearest_thing_that_stays():
    there = [(1.0, 0.2), (0.6, -0.3)]
    pictures = [there, there, there + [(0.5, 0.1)], there]
    assert fo.lasting(pictures, 1.4, 4) == (0.6, -0.3)
    assert fo.lasting(pictures[:3], 1.4, 4) is None  # not enough pictures yet
    assert fo.lasting([[(0.5, 0.1 * i)] for i in range(5)], 1.4, 4) is None  # noise that jumps about
    assert fo.lasting([[(1.5, 0)]] * 5, 1.4, 4) is None  # too far
    assert fo.lasting([], 1.4, 4) is None


def test_same_place():
    assert fo.same_place((0.7, 0), [(0.9, 0.3), (0.72, 0.03)]) == (0.72, 0.03)
    assert fo.same_place((0.7, 0), [(0.9, 0.3)]) is None
    assert fo.same_place((0.7, 0), []) is None


def test_the_log_says_what_was_seen_instead():
    assert fo.seen_instead((0.349, 0), {(0.489, 0.02)}) == (
        'expected 26 cm ahead, +0 cm to the left, seen 40 cm ahead, +2 cm to the left')
    assert fo.seen_instead((0.349, 0), set()).endswith('seen nothing')


def test_turned():
    """After turning towards something on the left, it is straight ahead."""
    x, y = fo.turned((0.6, 0.6), math.pi / 4)
    assert x == pytest.approx(math.hypot(0.6, 0.6)) and y == pytest.approx(0)


def test_pan_points_the_arm():
    """The arm's line, 6 mm right of the axis, goes through the place."""
    for place in [(0.6, 0.0), (0.7, 0.4), (0.5, -0.5)]:
        a = fo.pan_to(place)
        x, y = place[0] - fo.PAN_X, place[1]
        assert -x * math.sin(a) + y * math.cos(a) == pytest.approx(fo.ARM_Y)
        assert x * math.cos(a) + y * math.sin(a) > 0
    assert fo.pan_to((0.3, 0.6)) > fo.PAN_LIMIT  # out of reach


def test_coast_is_learned():
    assert fo.learned_coast(0.1, 0.3, 1.0) == pytest.approx(0.2)
    assert fo.learned_coast(0.1, 5, 1.0) == 0.5  # not more than half a second
    assert fo.learned_coast(0.1, 0.3, 0.05) == 0.1  # it hardly turned: nothing to learn

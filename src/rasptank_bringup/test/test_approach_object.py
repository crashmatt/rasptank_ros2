import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import approach_object as ao  # noqa: E402


def test_camera_looks_down_as_it_comes_closer():
    assert ao.tilt_for((2.0, 0)) == 0
    assert math.degrees(ao.tilt_for((0.40, 0))) == pytest.approx(-17, abs=2)
    assert math.degrees(ao.tilt_for((0.10, 0))) == pytest.approx(-26)  # its limit


def test_stages_stop_short_even_with_fast_tracks():
    for ahead in (0.3, 0.5, 0.9, 1.4):
        assert 0 <= 1.4 * ao.stage(ahead) <= max(ahead - 0.33, 0) + 1e-9


def test_a_narrow_thing_slips_out_of_the_ultrasonic_beam():
    assert ao.in_beam((0.089 + 0.3, 0.03))
    assert not ao.in_beam((0.089 + 0.1, 0.03))


def test_a_soft_tall_thing_is_not_taken_for_a_low_one():
    assert ao.is_it_low(True, None) and ao.is_it_low(True, 0.05)
    assert not ao.is_it_low(True, 0.09) and not ao.is_it_low(False, 0.05)
    assert not ao.is_it_low(True, None, soft=True)


def test_one_odd_push_counts_for_little():
    assert ao.usual([0.45, 0.30, 0.31, 0.08, 0.29, 0.32]) == pytest.approx(0.30)
    assert ao.usual([0.45, 0.25]) == pytest.approx(0.35)
    assert ao.usual([0.0]) == 0.1


def test_pushes_learn_what_they_do():
    """With what the real robot does, the steering gets stronger until it turns as it should."""
    turn = ao.PUSH_TURN
    for _ in range(6):
        rate = ao.push_rate(0.05, 0.0, turn)
        turn = ao.learned(turn, 0.1 * rate / rate, 0.1, 0.6)
    assert 0.1 * ao.push_rate(0.05, 0.0, turn) == pytest.approx(0.05, rel=0.15)
    assert abs(ao.push_rate(1.0, -0.06, 0.45)) < 0.14  # never strong at first: it could jump
    assert ao.push_rate(0.02, 0.02, 0.45) == 0  # it turns there by itself


def test_pushes_are_longer_far_away_and_after_one_that_did_nothing():
    assert ao.push_seconds(0.30, 0.45) == pytest.approx(0.30)
    assert ao.push_seconds(0.02, 0.45) < ao.push_seconds(0.10, 0.45) < 0.15
    assert ao.push_seconds(0.02, 0.45, 2.0) == pytest.approx(2 * ao.push_seconds(0.02, 0.45), abs=0.04)
    assert ao.push_seconds(0.02, 0.45, 100) <= ao.PUSH_TIME


def test_lines_up_again_before_the_last_pushes():
    assert ao.is_askew((ao.FRONT + 0.18, 0.039)) and ao.is_askew((ao.FRONT + 0.17, -0.03))
    assert not ao.is_askew((ao.FRONT + 0.18, 0.015))
    assert not ao.is_askew((ao.FRONT + 0.25, 0.06))  # the camera still helps from there


def test_a_push_can_go_further_than_the_last_ones():
    assert ao.is_it(0.225, 0.367, 0.307, 0.30)  # as on the real robot
    assert ao.is_it(0.30, 0.367, 0.307, 0.30) and ao.is_it(0.37, 0.367, 0.307, 0.30)  # it can also stay where it is
    assert not ao.is_it(0.12, 0.367, 0.307, 0.30)  # something nearer
    assert not ao.is_it(0.45, 0.367, 0.307, 0.30)  # it looks past the object


def test_no_push_skips_the_close_look():
    # On the robot a single push went 12 cm, from 26 to 14 cm, and the width was never measured.
    assert ao.LAST_LOOK[1] - ao.LAST_LOOK[0] > 0.14


def test_the_width_from_afar_counts_until_there_is_a_nearer_one():
    from types import SimpleNamespace
    far, near = (0.50, -0.01), (0.30, -0.01)
    o = SimpleNamespace(widths={far: 0.023}, heights={}, colours={}, width=None, height=0.1, colour=None)
    ao.ApproachObject.measure(o, far)
    assert (o.width, o.height) == (0.023, 0.1)
    o.widths[near] = 0.021
    ao.ApproachObject.measure(o, near)
    assert o.width == 0.021
    ao.ApproachObject.measure(o, (0.2, 0.1))  # not seen there
    assert o.width == 0.021


def test_still_when_heading_and_distance_stay():
    assert ao.is_still([0.1] * 6, [0.9, 0.300, 0.303, 0.301])
    assert not ao.is_still([0.1, 0.11, 0.12, 0.13, 0.14], [0.3] * 3)  # turning
    assert not ao.is_still([0.1] * 6, [0.33, 0.32, 0.31])  # rolling
    assert not ao.is_still([0.1] * 6, [0.3, 0.3])  # too early
    assert not ao.is_still([0.1] * 6, [math.inf] * 3)  # can't tell


def test_rests_as_long_as_the_obstacle_stop_wants():
    import yaml
    config = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'obstacle_stop.yaml').read_text())
    assert ao.REST > config['obstacle_stop']['ros__parameters']['push_rest']
    assert ao.PUSH_TIME <= config['obstacle_stop']['ros__parameters']['push_time']


def test_place_after_a_drive():
    # Turned 0.1 rad to the left at once, then drove 0.5 m: it is straight ahead now.
    far = (1.0 * math.cos(0.1), 1.0 * math.sin(0.1))
    for yaw in (0.0, 2.0):  # whatever the heading was
        end = (0.4 * math.cos(yaw + 0.1) + 3, 0.4 * math.sin(yaw + 0.1))  # the odometry is short
        assert ao.after_drive(far, yaw, (3, 0), end, 0.5, 0.1) == pytest.approx((0.5, 0.0), abs=1e-6)

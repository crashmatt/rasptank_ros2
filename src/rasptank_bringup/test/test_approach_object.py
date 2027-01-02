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


def test_a_stronger_push_does_not_go_far_past():
    # On the real floor three pushes hardly moved it, and the next one of 0.30 s went 6.6 cm with 4.4 cm to go.
    assert ao.push_seconds(0.044, 0.1, 1.5) * ao.REAL_TRAVEL <= 0.044 + 0.0101
    assert ao.push_seconds(0.044, 0.1, 4.0) == ao.PUSH_TIME  # but it mustn't stay stuck


def test_side_by_its_colour():
    place = (ao.FRONT + 0.10, 0.01)  # really 2 cm to the right
    far = 2.0  # its foot is below the picture: the lowest row that shows it meets the floor twice as far away
    spot = (ao.LENS_X + far * (place[0] - ao.LENS_X), ao.LENS_Y + far * (-0.02 - ao.LENS_Y), far * 0.024)
    strip = (0.9, 0.0, 0.8)  # something wide of a similar colour behind it
    assert ao.side_at([strip, spot], place, 0.024) == pytest.approx(-0.02)
    assert ao.side_at([strip], place, 0.024) is None
    x, y = ao.lens_at(0.2)  # the camera moves to the left with the arm's base
    turned = (x + far * (place[0] - x), y + far * (-0.02 - y), far * 0.024)
    assert y > ao.LENS_Y + 0.008 and ao.side_at([turned], place, 0.024, 0.2) == pytest.approx(-0.02)
    assert ao.side_at([spot], (place[0], 0.05), 0.024) is None  # something else


def test_pushes_long_enough_to_get_going():
    # The real floor: 18.5 and 12.2 cm in front with 9 cm wanted, where pushes of 0.11 to 0.21 s did nothing.
    for left in (0.095, 0.032):
        assert ao.USEFUL_PUSH <= ao.push_seconds(left, 0.45, 1.0, ao.SPARE) <= ao.PUSH_TIME
    for left in (0.016, 0.03, 0.05, 0.1):  # never nearer than the arm can work, if it goes as far as usual
        assert left - ao.REAL_TRAVEL * ao.push_seconds(left, 0.1, 2.0, ao.SPARE) >= -ao.SPARE - 1e-9
    assert ao.push_seconds(0.032, 0.45) < 0.15  # exact where there is nothing to spare


def test_what_stands_behind_a_soft_thing_does_not_confirm_it():
    for camera, sensor in ((0.52, 0.52), (0.63, 0.65), (0.62, 0.65), (0.18, 0.185), (0.30, 0.28)):
        assert ao.confirms(sensor, camera)  # as measured, most of them on the robot
    for camera, sensor in ((0.52, 0.58), (0.19, 0.25), (0.52, 1.86), (0.52, 0.30)):
        assert not ao.confirms(sensor, camera)


def test_notices_when_a_track_does_not_follow():
    r = math.radians
    assert ao.off_course(r(25), r(-4)) and ao.off_course(r(-16), r(4))  # the right track of the robot stood still once
    assert ao.off_course(r(-12.1), r(-6.6)) and ao.off_course(r(-20.6), r(13))  # blocked in the simulation
    assert not ao.off_course(r(-13), r(-13)) and not ao.off_course(r(4.8), r(0))  # setting off askew, and usual errors

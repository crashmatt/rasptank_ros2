import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import pick_up as pu  # noqa: E402


def test_the_gripper_matches_what_was_measured():
    assert pu.gap(0) == pytest.approx(0.025, abs=0.001)
    assert pu.gap(40) == pytest.approx(0.039, abs=0.001)
    assert pu.gap(-36) == 0


def test_closing_squeezes_by_the_same_amount():
    for width in (0.015, 0.022, 0.030):
        assert pu.gap(pu.close_for(width)) == pytest.approx(max(width - 0.018, 0.0), abs=0.001)


def test_reach_is_the_reverse_of_hand():
    length = pu.tool_length(pu.OPEN)
    for shoulder, wrist in ((-45, 10), (-20, 0), (25, 35), (-85, 30), (-55, 30)):
        assert pu.reach(*pu.hand(shoulder, wrist, length), length) == pytest.approx((shoulder, wrist))


def test_out_of_reach():
    assert pu.reach(0.5, 0.07, 0.134) is None
    assert pu.plan(0.25, 0.02) is None


CASES = [(ahead, low) for low, some in ((False, (0.075, 0.09, 0.105)), (True, (0.04, 0.055, 0.07))) for ahead in some]


@pytest.mark.parametrize('ahead,low', CASES)
def test_the_plan_goes_straight_at_the_object(ahead, low):
    length = pu.tool_length(pu.OPEN)
    near = ahead + pu.FRONT - pu.PAN_X
    down, way = pu.plan(near, 0.022, low)
    tips = [pu.hand(*pose, length) for pose in way]
    assert tips[0][0] == pytest.approx(near - (0.02 if low else 0.025)) and tips[-1][0] == pytest.approx(near + 0.019)
    assert max(z for _, z in tips) - min(z for _, z in tips) < 1e-6
    assert tips[0][1] < (0.03 if low else 0.075)
    assert all(-91 <= s <= 29 and -17 <= w <= 38 for s, w in down + way)


@pytest.mark.parametrize('ahead,low', CASES)
def test_nothing_touches_the_object_or_the_tracks_on_the_way(ahead, low):
    near = ahead + pu.FRONT - pu.PAN_X
    high = 0.06 if low else 0.12
    down, way = pu.plan(near, 0.022, low)
    path = [(pu.SHOULDER[1], down[0][1])] + down + way
    for a, b in zip(path, path[1:]):
        for i in range(21):
            pose = [p + (q - p) * i / 20 for p, q in zip(a, b)]
            # The back of the gripper, always. The fingers go around it once they move forward.
            r, z = pu.hand(*pose, pu.PALM + 0.017)
            assert r <= near + 1e-3 or z > high, (pose, r, z)
            tip = pu.hand(*pose, pu.tool_length(pu.OPEN))
            assert b in way or tip[0] < near or tip[1] > high, (pose, tip)
            assert tip[0] > pu.FRONT - pu.PAN_X + 0.005 and tip[1] > 0.015, (pose, tip)


def test_a_lying_thing_looks_less_high():
    assert pu.has_fallen(0.055, 0.12) and not pu.has_fallen(0.11, 0.12)
    assert not pu.has_fallen(None, 0.12) and not pu.has_fallen(0.05, None)


def test_backs_up_when_too_close():
    from types import SimpleNamespace as Fake
    moves = []

    def back_off(metres, place):
        moves.append(metres)
        return place[0] + metres, place[1]
    robot = Fake(width=0.024, is_low=False, unseen=False, back_off=back_off, range_now=lambda: None,
                 check_side=lambda place: place, swing=lambda angle: True,
                 get_logger=lambda: Fake(info=lambda text: None))
    place, way = pu.PickUp.plan_from(robot, (pu.FRONT + 0.045, 0.0))
    assert way and moves == [0.02]
    moves.clear()
    assert pu.PickUp.plan_from(robot, (pu.FRONT + 0.07, 0.0))[1] and not moves
    assert pu.PickUp.plan_from(robot, (pu.FRONT + 0.20, 0.0))[1] is None and not moves  # too far: that wouldn't help

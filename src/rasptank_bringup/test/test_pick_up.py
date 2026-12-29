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
        assert pu.gap(pu.close_for(width)) == pytest.approx(width - 0.008, abs=0.001)


def test_reach_is_the_reverse_of_hand():
    length = pu.tool_length(pu.OPEN)
    for shoulder, wrist in ((-45, 10), (-20, 0), (25, 35), (-85, 30), (-55, 30)):
        assert pu.reach(*pu.hand(shoulder, wrist, length), length) == pytest.approx((shoulder, wrist))


def test_out_of_reach():
    assert pu.reach(0.5, 0.07, 0.134) is None
    assert pu.plan(0.25, 0.02) is None


def test_the_plan_goes_straight_at_the_object():
    length = pu.tool_length(pu.OPEN)
    for ahead in (0.075, 0.09, 0.105):
        near = ahead + pu.FRONT - pu.PAN_X
        way = pu.plan(near, 0.022)
        tips = [pu.hand(*pose, length) for pose in way]
        assert tips[0][0] == pytest.approx(near - 0.02) and tips[-1][0] == pytest.approx(near + 0.019)
        assert max(z for _, z in tips) - min(z for _, z in tips) < 1e-6
        assert all(-60 <= s <= 43 and -17 <= w <= 38 for s, w in way)
        # The palm stays behind the object
        palm = [pu.hand(*pose, pu.PALM + 0.017) for pose in way]
        assert all(r < near or z > 0.12 for r, z in palm)


def test_coming_down_the_palm_stays_behind_the_object():
    for ahead in (0.075, 0.105):
        near = ahead + pu.FRONT - pu.PAN_X
        end = pu.plan(near, 0.022)[0][0]
        for i in range(21):
            r, z = pu.hand(40 + (end - 40) * i / 20, pu.WRIST[0], pu.PALM + 0.017)
            assert r < near or z > 0.16, math.degrees(z)

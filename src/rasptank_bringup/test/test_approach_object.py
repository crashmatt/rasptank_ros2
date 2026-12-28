import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import approach_object as ao  # noqa: E402


def test_camera_looks_down_as_it_comes_closer():
    assert ao.tilt_for((2.0, 0)) == 0
    assert math.degrees(ao.tilt_for((0.40, 0))) == pytest.approx(-17, abs=2)
    assert math.degrees(ao.tilt_for((0.10, 0))) == pytest.approx(-28)  # its limit is -30


def test_stages_stop_short_even_with_fast_tracks():
    for ahead in (0.3, 0.5, 0.9, 1.4):
        assert 0 <= 1.4 * ao.stage(ahead) <= max(ahead - 0.33, 0) + 1e-9

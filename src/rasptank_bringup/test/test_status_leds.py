from pathlib import Path
import sys

from std_msgs.msg import ColorRGBA

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import status_leds as sl  # noqa: E402


def test_states():
    assert sl.side_colours(False, False, 0.0, True) == (sl.BLUE, sl.BLUE)
    assert sl.side_colours(True, False, 0.0, True) == (sl.GREEN, sl.GREEN)
    assert sl.side_colours(True, True, 1.0, True) == (sl.RED, sl.RED)
    assert sl.side_colours(True, True, 1.0, False) == (sl.OFF, sl.OFF)


def test_blinks_on_the_side_it_turns_to():
    assert sl.side_colours(True, False, 1.0, True) == (sl.AMBER, sl.GREEN)
    assert sl.side_colours(True, False, -1.0, True) == (sl.GREEN, sl.AMBER)
    assert sl.side_colours(True, False, -1.0, False) == (sl.GREEN, sl.OFF)


def test_other_programs():
    assert sl.side_colours(True, False, 1.0, True, left=(1, 2, 3)) == ((1, 2, 3), sl.GREEN)
    assert sl.side_colours(True, False, 0.0, True, right=sl.OFF) == (sl.GREEN, sl.OFF)
    assert sl.side_colours(True, True, 0.0, True, left=(1, 2, 3)) == (sl.RED, sl.RED)


def test_levels_are_limited():
    assert sl.level(ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0)) == (128, 64, 0)
    assert sl.level(ColorRGBA(r=9.0, g=-1.0, b=float('nan'), a=2.0)) == (128, 0, 0)

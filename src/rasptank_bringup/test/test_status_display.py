from pathlib import Path
import sys

from PIL import Image

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import status_display as sd  # noqa: E402


def test_picture_format():
    image = Image.new('1', (128, 64))
    image.putpixel((3, 0), 1)
    image.putpixel((127, 63), 1)
    data = sd.to_bytes(image)
    assert len(data) == 1024
    assert data[3] == 0x01 and data[1023] == 0x80 and sum(data) == 0x81


def test_sends_only_changes():
    old = bytes(1024)
    new = bytearray(old)
    new[40] = 1
    assert sd.changed_chunks(old, old) == []
    assert sd.changed_chunks(old, bytes(new)) == [32]
    assert len(sd.changed_chunks(None, old)) == 64


def test_texts():
    assert sd.range_text(0.333, 0.1) == 'Distance: 0.33 m'
    assert sd.range_text(float('inf'), 0.1) == 'Distance: clear'
    assert sd.range_text(0.333, 9.0) == 'Distance: --'
    assert sd.range_text(None, 0.0) == 'Distance: --'
    assert sd.wifi_text('h\nh\n wlan0: 0000   42.  -68.  -256  0') == 'Wi-Fi: fair -68 dBm'
    assert sd.wifi_text('h\nh\n') == 'Wi-Fi: off'
    assert sd.health_text(True, 90) == '! LOW VOLTAGE'
    assert sd.health_text(True, 50, True) == '! LOW VOLTAGE'
    assert sd.health_text(False, 80, True) == '! TRACKS STUCK'
    assert sd.health_text(False, 80) == '! HOT 80 C'


def test_what_stays_on_the_display():
    assert sd.last_words('running\n', '') is None
    assert sd.last_words('', '') is None
    assert sd.last_words('stopping\n', '12 poweroff.target start waiting')[0] == 'SHUTDOWN'
    assert sd.last_words('stopping\n', '12 reboot.target start waiting')[0] == 'RESTART'


def test_last_words_fit():
    for jobs in ('', 'reboot.target'):
        title, lines = sd.last_words('stopping', jobs)
        for text, size in [(title, 20)] + [(line, 12) for line in lines]:
            assert sd.ImageFont.load_default(size).getlength(text) <= sd.WIDTH

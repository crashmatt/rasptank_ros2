#!/usr/bin/env python3
"""Shows the robot's status on its 128x64 SSD1306 display.

Runs as a service from power-up (tools/install_services.sh), so it also works when the robot
software isn't running.

The display shares its I2C bus with the IMU and servos, so it only gets what they leave over: just the
parts of the picture that changed are sent, 16 bytes at a time (under 3 ms), with a pause after each.
"""
import fcntl
import math
import os
from pathlib import Path
import socket
import subprocess
import time

from PIL import Image, ImageDraw, ImageFont
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool

WIDTH, HEIGHT = 128, 64
CHUNK = 16         # bytes per transfer
PAUSE = 0.01       # s between transfers
PERIOD = 1.0       # s between updates
RANGE_MAX_AGE = 1.5  # s
HOT = 75           # deg C. The Pi slows itself down from 80
I2C_SLAVE = 0x0703
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_bytes(image):
    """Convert a picture to the display's format: rows of 8 pixels high, one byte per column."""
    px = image.load()
    return bytes(sum(1 << bit for bit in range(8) if px[x, page * 8 + bit])
                 for page in range(HEIGHT // 8) for x in range(WIDTH))


def changed_chunks(old, new):
    """Offsets of the chunks to send. old is None when the display's content is unknown."""
    return [i for i in range(0, len(new), CHUNK)
            if old is None or old[i:i + CHUNK] != new[i:i + CHUNK]]


class Display:
    # Off, then the usual 128x64 set-up with the internal charge pump
    INIT = (0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,
            0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E)

    def __init__(self, bus=1, address=0x3C):
        self.shown = None
        self.fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
            self.command(*self.INIT)
        except OSError:
            self.close()
            raise

    def command(self, *values):
        os.write(self.fd, bytes((0x00, *values)))

    def show(self, image):
        data = to_bytes(image)
        first = self.shown is None
        for i in changed_chunks(self.shown, data):
            page, x = divmod(i, WIDTH)
            self.command(0x21, x, x + CHUNK - 1, 0x22, page, page)
            os.write(self.fd, b'\x40' + data[i:i + CHUNK])
            time.sleep(PAUSE)
        self.shown = data
        if first:
            self.command(0xAF)  # on, now that the old content is gone

    def off(self):
        self.command(0xAE)

    def close(self):
        os.close(self.fd)


def read(path):
    try:
        return Path(path).read_text()
    except OSError:
        return ''


def address():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(('192.0.2.1', 9))  # sends nothing, only picks the outgoing address
            return s.getsockname()[0]
        except OSError:
            return 'No network'


def wifi_text(proc_net_wireless):
    for line in proc_net_wireless.splitlines()[2:]:
        dbm = int(float(line.split()[3]))
        word = 'good' if dbm >= -60 else 'fair' if dbm >= -72 else 'weak'
        return f'Wi-Fi: {word} {dbm} dBm'
    return 'Wi-Fi: off'


def range_text(distance, age):
    if distance is None or age > RANGE_MAX_AGE:
        return 'Distance: --'
    if math.isinf(distance):
        return 'Distance: clear' if distance > 0 else 'Distance: touching'
    return f'Distance: {distance:.2f} m'


def health_text(low_voltage, celsius, stuck=False):
    if low_voltage:
        return '! LOW VOLTAGE'
    if stuck:
        return '! TRACKS STUCK'
    if celsius is None:
        return ''
    return f'! HOT {celsius} C' if celsius >= HOT else f'CPU: {celsius} C'


def low_voltage():
    return any(read(h / 'name').strip() == 'rpi_volt' and read(h / 'in0_lcrit_alarm').strip() == '1'
               for h in Path('/sys/class/hwmon').glob('hwmon*'))


def cpu_temperature():
    text = read('/sys/class/thermal/thermal_zone0/temp')
    return round(int(text) / 1000) if text else None


def draw(lines, font):
    image = Image.new('1', (WIDTH, HEIGHT))
    canvas = ImageDraw.Draw(image)
    for i, line in enumerate(lines):
        canvas.text((0, i * 13 - 1), line, fill=1, font=font)
    return image


def last_words(state, jobs):
    """(title, lines) to leave on the display when the program ends, or None to switch it off. state is what
    systemctl is-system-running says, jobs what systemctl list-jobs says."""
    if state.strip() != 'stopping':
        return None  # only this program ends
    if 'reboot.target' in jobs or 'kexec.target' in jobs:
        return 'RESTART', ('Please wait',)
    return 'SHUTDOWN', ('Wait 10 s, hold the', 'arm, then power off')


def systemctl(*words):
    try:
        return subprocess.run(['systemctl', *words], capture_output=True, text=True, timeout=2).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def draw_last_words(title, lines):
    image = Image.new('1', (WIDTH, HEIGHT))
    canvas = ImageDraw.Draw(image)
    canvas.text((WIDTH // 2, 4), title, fill=1, font=ImageFont.load_default(20), anchor='mt')
    for i, line in enumerate(lines):
        canvas.text((WIDTH // 2, 33 + i * 15), line, fill=1, font=ImageFont.load_default(12), anchor='mt')
    return image


def main():
    rclpy.init()
    node = rclpy.create_node('status_display')
    log = node.get_logger()
    last = {'range': None, 'time': 0.0, 'stuck': False}

    def on_range(msg):
        last.update(range=msg.range, time=time.monotonic())

    node.create_subscription(Range, '/ultrasonic/range', on_range, qos_profile_sensor_data)
    node.create_subscription(Bool, '/drive/stuck', lambda m: last.update(stuck=m.data), LATCHED)
    font = ImageFont.load_default(12)
    display = None
    failed = False
    try:
        while rclpy.ok():
            until = time.monotonic() + PERIOD
            while (left := until - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)
            running = 'controller_manager' in node.get_node_names()
            lines = (address(), wifi_text(read('/proc/net/wireless')),
                     'Robot: running' if running else 'Robot: stopped',
                     range_text(last['range'], time.monotonic() - last['time']),
                     health_text(low_voltage(), cpu_temperature(), running and last['stuck']))
            try:
                display = display or Display()
                display.show(draw(lines, font))
                failed = False
            except OSError as e:
                if not failed:
                    log.error(f'display not answering, will keep trying: {e}')
                failed = True
                if display:
                    display.close()
                    display = None
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if display:
            try:
                words = last_words(systemctl('is-system-running'), systemctl('list-jobs', '--no-legend'))
                if words:
                    display.show(draw_last_words(*words))  # stays until the power is switched off
                else:
                    display.off()  # rather than leave old information on it
            except OSError:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

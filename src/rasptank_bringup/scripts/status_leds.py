#!/usr/bin/env python3
"""Shows the robot's state on its six RGB LEDs, three on each side.

Dim blue: robot software not running. Dim green: running. Blinking amber: turning to that side.
Blinking red: low supply voltage, hot processor, or tracks stopped because the robot didn't turn.

Programs on the robot can take over a side by sending std_msgs/ColorRGBA to /leds/left or /leds/right
at least twice a second (a is the brightness). Only a warning is shown over it.

Runs as a service (tools/install_services.sh). It starts as root, which the LED driver needs to open the
hardware, then switches to the owner of this file before using ROS.
"""
import os
import pwd
import signal
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, ColorRGBA

from status_display import cpu_temperature, HOT, LATCHED, low_voltage

PIN = 12
LEFT = (0, 1, 2)   # front to back
RIGHT = (5, 4, 3)  # front to back
MAX_LEVEL = 128    # of 255, limits the current to about 0.2 A for all six in white

OFF = (0, 0, 0)
BLUE = (0, 0, 20)
GREEN = (0, 20, 0)
AMBER = (128, 50, 0)
RED = (128, 0, 0)

PERIOD = 0.1       # s between updates
BLINK = 0.4        # s on, then as long off
TURNING = 0.3      # rad/s
MAX_AGE = 0.6      # s, for the turn rate and colours from other programs


def side_colours(running, warning, turn_rate, blink_on, left=None, right=None):
    """Colours (r, g, b) for the left and right side. left and right are set by other programs."""
    if warning:
        colour = RED if blink_on else OFF
        return colour, colour
    base = GREEN if running else BLUE
    amber = AMBER if blink_on else OFF
    return (left or (amber if turn_rate > TURNING else base),
            right or (amber if turn_rate < -TURNING else base))


def level(message):
    """ColorRGBA to LED levels. Out of range values are limited, and invalid ones are off."""
    def limit(v):
        return min(max(v, 0.0), 1.0) if v == v else 0.0
    return tuple(round(limit(v) * limit(message.a) * MAX_LEVEL)
                 for v in (message.r, message.g, message.b))


class Leds:
    def __init__(self):
        from rpi_ws281x import Color, PixelStrip
        self.color = Color
        # PWM channel 0 on DMA channel 10, the driver's default. Never use DMA 5: it can corrupt the SD card.
        self.strip = PixelStrip(len(LEFT + RIGHT), PIN, 800000, 10, False, 255, 0)
        self.strip.begin()
        self.shown = None

    def show(self, left, right):
        if (left, right) == self.shown:
            return
        for side, colour in ((LEFT, left), (RIGHT, right)):
            for i in side:
                self.strip.setPixelColor(i, self.color(*colour))
        self.strip.show()
        self.shown = (left, right)


def drop_root():
    if os.geteuid() != 0:
        return
    user = pwd.getpwuid(os.stat(os.path.realpath(__file__)).st_uid)
    os.initgroups(user.pw_name, user.pw_gid)
    os.setgid(user.pw_gid)
    os.setuid(user.pw_uid)
    os.environ['HOME'] = user.pw_dir  # for ROS's log files


def main():
    leds = Leds()
    drop_root()
    # The driver replaces the signal handlers, which would skip switching the LEDs off
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rclpy.init()
    node = rclpy.create_node('status_leds')
    latest = {}

    def keep(key, convert):
        return lambda msg: latest.update({key: (time.monotonic(), convert(msg))})

    def recent(key):
        stamp, value = latest.get(key, (0.0, None))
        return value if time.monotonic() - stamp < MAX_AGE else None

    # Not /cmd_vel: that can come from another computer, which this node doesn't listen to
    node.create_subscription(
        Odometry, '/diff_drive_controller/odom', keep('turn', lambda m: m.twist.twist.angular.z),
        qos_profile_sensor_data)
    for side in ('left', 'right'):
        node.create_subscription(ColorRGBA, f'/leds/{side}', keep(side, level), qos_profile_sensor_data)

    state = {'checked': 0.0, 'running': False, 'warning': False, 'stuck': False}
    node.create_subscription(Bool, '/drive/stuck', lambda m: state.update(stuck=m.data), LATCHED)

    def update():
        now = time.monotonic()
        if now - state['checked'] >= 1.0:
            state.update(checked=now, running='controller_manager' in node.get_node_names(),
                         warning=low_voltage() or (cpu_temperature() or 0) >= HOT)
        leds.show(*side_colours(state['running'],
                                state['warning'] or (state['running'] and state['stuck']), recent('turn') or 0.0,
                                now % (2 * BLINK) < BLINK, recent('left'), recent('right')))

    node.create_timer(PERIOD, update)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        leds.show(OFF, OFF)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

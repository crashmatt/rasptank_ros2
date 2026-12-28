#!/usr/bin/env python3
"""Drive the running simulation at its wall and check that the robot stops in time.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false`, then run
`ros2 run rasptank_sim check_obstacle.py`. With --no-sensor it checks that the robot stays put
without distance readings (stop the scan_to_range program first).
"""
import math
import sys
import time

import rclpy
from sensor_msgs.msg import Range

from check_sim import Checker

WALL = 1.95    # m, x of the wall's face in arena.sdf
SENSOR = 0.089  # m, from the robot's centre


def main():
    rclpy.init()
    n = Checker()
    n.create_subscription(Range, '/ultrasonic/range', lambda m: n.last.__setitem__('range', m), 10)
    blind = '--no-sensor' in sys.argv
    needed = {'/diff_drive_controller/odom', '/imu/data'} | (set() if blind else {'range'})
    give_up = time.monotonic() + 40
    while not needed <= set(n.last):
        if time.monotonic() > give_up:
            print('FAIL  nothing received on:', *sorted(needed - set(n.last)))
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)

    def gap():
        x, _, _, _, _, yaw = n.true_pose()
        return WALL - x - SENSOR * math.cos(yaw)

    if blind:
        before = gap()
        n.run(3, vx=0.3)
        n.check('no readings, forwards', before - gap(), 0.0, 0.005)
        before = gap()
        n.run(2, vx=-0.3)
        n.run(1.5)
        n.check('no readings, still reverses (m)', gap() - before, 0.55, 0.25)
    else:
        n.run(8)  # let the gyro bias settle
        n.check('sensor vs true distance', n.last['range'].range, gap(), 0.03)
        for speed in (0.4, 0.25):
            n.run(1.8 / speed + 2, vx=speed)
            stopped = gap()
            n.check(f'at {speed} m/s, distance left', stopped, 0.32, 0.08)
            n.run(3, vx=speed)
            n.check('still told to drive, creep', gap() - stopped, 0.0, 0.005)
            before = n.true_pose()[5]
            n.run(1, vx=0.0, wz=0.8)
            n.run(1, vx=0.0)
            n.check('can still turn (rad)', n.true_pose()[5] - before, 0.8, 0.3)
            n.run(1, vx=0.0, wz=-0.8)
            n.run(1, vx=0.0)
            n.run(3, vx=-0.3)
            n.run(1.5)
            n.check('can still reverse (m)', gap() - stopped, 0.9, 0.3)
    print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
    return 1 if n.failures else 0


if __name__ == '__main__':
    sys.exit(main())

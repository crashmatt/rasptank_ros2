#!/usr/bin/env python3
"""Check in the running simulation that face_object.py faces the right object, with the arm or the tracks.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false objects:=true`, then run
`ros2 run rasptank_sim check_face.py`.
"""
import math
import subprocess
import sys
import time

import rclpy
from sensor_msgs.msg import JointState

from check_objects import THERE
from check_sim import Checker, wrap


def main():
    rclpy.init()
    n = Checker()
    pan = {}
    n.create_subscription(JointState, '/joint_states', lambda m: pan.update(zip(m.name, m.position)), 10)
    until = time.monotonic() + 40
    while '/odometry/filtered' not in n.last or '/imu/gyro_bias' not in n.last or not n.cmd.get_subscription_count():
        if time.monotonic() > until:
            print('FAIL  the simulation is not running')
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)
    n.run(3.0)

    def face(what, approach='false'):
        out = subprocess.run(['ros2', 'run', 'rasptank_bringup', 'face_object.py', '--ros-args', '-p',
                              'use_sim_time:=true', '-p', f"what:='{what}'", '-p', f'approach:={approach}'],
                             capture_output=True, text=True, timeout=60)
        print(''.join(f'      {x.split("]: ")[-1]}\n' for x in out.stderr.splitlines()), end='', flush=True)
        return out.returncode

    def bearing(colour, arm=False):
        """Degrees from where the robot, or its arm, points."""
        n.run(0.3)
        x0, y0, _, _, _, yaw = n.true_pose()
        x, y, width, _ = THERE[colour]
        ahead = 0.025 if arm else 0.0
        x0, y0 = x0 + ahead * math.cos(yaw), y0 + ahead * math.sin(yaw)
        return math.degrees(wrap(math.atan2(y - y0, x + width / 2 - x0) - yaw - arm * pan['shoulder_pan_joint']))

    n.run(0.4, vx=0.0, wz=0.6)
    n.run(1.0, vx=0.0)
    start = n.true_pose()
    print(f'turned away: red is {bearing("red"):.0f} degrees to the left')
    n.check('arm, the nearest object: exit code', face(''), 0, 0)
    n.check('arm, the nearest object: red, degrees', bearing('red', True), 0, 4)
    n.check('arm, green: exit code', face('green'), 0, 0)
    n.check('arm, green: degrees', bearing('green', True), 0, 4)
    before = pan['shoulder_pan_joint']
    n.check('a colour that is not there: exit code', face('yellow'), 1, 0)
    n.run(0.3)
    n.check('a colour that is not there: arm moved, degrees', math.degrees(pan['shoulder_pan_joint'] - before), 0, 0.5)
    end = n.true_pose()
    n.check('the robot turned meanwhile, degrees', math.degrees(wrap(end[5] - start[5])), 0, 1)
    n.check('the robot moved meanwhile, m', math.dist(start[:2], end[:2]), 0, 0.01)
    n.check('approach, red: exit code', face('red', 'true'), 0, 0)
    n.check('approach, red: robot, degrees', bearing('red'), 0, 9)
    n.check('approach, red: arm, degrees', bearing('red', True), 0, 4)
    n.check('approach, red: moved from its place, m', math.dist(end[:2], n.true_pose()[:2]), 0, 0.10)
    print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
    return n.failures > 0


if __name__ == '__main__':
    sys.exit(main())

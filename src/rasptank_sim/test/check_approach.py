#!/usr/bin/env python3
"""Check in the running simulation that approach_object.py drives up to an object and stops just before it.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false objects:=true`, then run
`ros2 run rasptank_sim check_approach.py`, with --turned to start from another direction, or
with --low for the red box, which is lower than the ultrasonic sensor. It takes away the boxes beside the green one.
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
    extra = [q for a in sys.argv[1:] if ':=' in a for q in ('-p', a)]  # parameters for the program
    n = Checker()
    pan = {}
    n.create_subscription(JointState, '/joint_states', lambda m: pan.update(zip(m.name, m.position)), 10)
    until = time.monotonic() + 40
    while '/odometry/filtered' not in n.last or '/imu/gyro_bias' not in n.last or not n.cmd.get_subscription_count():
        if time.monotonic() > until:
            print('FAIL  the simulation is not running')
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)
    low = '--low' in sys.argv
    colour = 'red' if low else 'green'
    for box in ('green_box' if low else 'red_box', 'black_box'):
        subprocess.run(['gz', 'service', '-s', '/world/arena/remove', '--reqtype', 'gz.msgs.Entity', '--reptype',
                        'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{box}" type: MODEL'],
                       capture_output=True, timeout=20)
    n.run(3.0)
    if '--turned' in sys.argv:  # start from another direction: about 20 degrees to the right
        n.run(0.5, vx=0.0, wz=-0.6)
        n.run(1.0, vx=0.0)
    out = subprocess.run(['ros2', 'run', 'rasptank_bringup', 'approach_object.py', '--ros-args', '-p',
                          'use_sim_time:=true', *extra, '-p', f'what:={colour}'], capture_output=True, text=True, timeout=75)
    print(''.join(f'      {x.split("]: ")[-1]}\n' for x in out.stderr.splitlines()), end='', flush=True)
    n.check('exit code', out.returncode, int(low), 0)
    n.run(0.3)
    x0, y0, _, _, _, yaw = n.true_pose()
    x, y, width, _ = THERE[colour]
    dx, dy = x + width / 2 - x0, y - y0
    ahead, left = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
    turned = abs(wrap(yaw))
    if low:
        n.check('kept its distance, m', ahead - 0.089 - width / 2, 0.35, 0.15)
        print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
        return n.failures > 0
    n.check('left in front of the sensor, m', ahead - 0.089 - width / 2 * (math.cos(turned) + math.sin(turned)),
            0.09, 0.03)
    n.check('to the side, m', left, 0, 0.06)
    n.check('arm points at it, degrees',
            math.degrees(math.atan2(left, ahead - 0.025) - pan['shoulder_pan_joint']), 0, 8)
    print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
    return n.failures > 0


if __name__ == '__main__':
    sys.exit(main())

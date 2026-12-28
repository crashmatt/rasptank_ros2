#!/usr/bin/env python3
"""Check in the running simulation that objects are found where they stand, by colour and by the floor.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false objects:=true`, then run
`ros2 run rasptank_sim check_objects.py`.
"""
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

from check_sim import Checker

# Colour: x and y of the near side's middle, width, height (m), as placed in sim.launch.py.
THERE = {'red': (0.70, 0.10, 0.05, 0.05), 'green': (0.90, -0.15, 0.06, 0.12), 'blue': (1.30, 0.20, 0.08, 0.08)}
# Only the floor search can find this one.
BLACK = (0.80, -0.02, 0.06, 0.10)


def main():
    rclpy.init()
    n = Checker()
    seen = []
    n.create_subscription(MarkerArray, '/objects', seen.append, 10)
    tilt = n.create_publisher(JointTrajectory, '/camera_tilt_controller/joint_trajectory', 1)
    until = time.monotonic() + 40
    while (not any(m.markers for m in seen) or '/diff_drive_controller/odom' not in n.last
           or not tilt.get_subscription_count()):
        if time.monotonic() > until:
            print('FAIL  no objects received')
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)
    failed = 0

    def check(what, value, want, tolerance):
        nonlocal failed
        ok = abs(value - want) <= tolerance
        failed += not ok
        print(f'{"PASS" if ok else "FAIL"}  {what}: {value:.3f} (want {want:.3f} +/- {tolerance})')

    def look(name):
        n.run(1.0)
        seen.clear()
        n.run(1.5)
        x0, y0, _, _, _, yaw = n.true_pose()
        found = set()
        for colour, (x, y, width, height) in THERE.items():
            got = [m for a in seen for m in a.markers if m.ns == colour]
            dx, dy = x - x0, y - y0
            ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
            left = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if not got:
                if abs(math.degrees(math.atan2(left, ahead))) < 22:  # the picture ends at 28
                    failed_here(f'{name}: {colour} not found')
                continue
            found.add(colour)
            tolerance = round(0.01 + 0.03 * ahead ** 2, 3)
            mean = [sum(v) / len(got) for v in zip(*[(m.pose.position.x, m.pose.position.y, m.scale.x, m.scale.z)
                                                     for m in got])]
            check(f'{name}: {colour} ahead', mean[0], ahead, tolerance)
            check(f'{name}: {colour} left', mean[1], left, 0.02)
            # The boxes are square and stand straight in the world: seen from the side, two faces show.
            side = abs(math.atan2(dy, dx))
            check(f'{name}: {colour} width', mean[2], width * (math.cos(side) + math.sin(side)), 0.015)
            check(f'{name}: {colour} height', mean[3], height, 0.015)
        things = [m for a in seen for m in a.markers if m.ns == 'object']
        for what, (x, y, _, _) in {**THERE, 'black': BLACK}.items():
            dx, dy = x - x0, y - y0
            ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
            left = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if abs(math.degrees(math.atan2(left, ahead))) > 22:
                continue
            # It sees only the nearest thing in each direction: blue stands behind red.
            if what == 'blue':
                continue
            near = [m for m in things if math.hypot(m.pose.position.x - ahead, m.pose.position.y - left) < 0.10]
            if len(near) < 0.7 * len(seen):
                failed_here(f'{name}: {what}, floor search: found in {len(near)} of {len(seen)} pictures')
                continue
            check(f'{name}: {what}, floor search, ahead', sum(m.pose.position.x for m in near) / len(near), ahead,
                  round(0.02 + 0.03 * ahead ** 2, 3))
            check(f'{name}: {what}, floor search, left', sum(m.pose.position.y for m in near) / len(near), left, 0.03)
        if len(found) < 2:
            failed_here(f'{name}: only {len(found)} objects in view')
        extra = {m.ns for a in seen for m in a.markers} - {*THERE, 'object'}
        most = [max(sum((m.ns == 'object') == thing for m in a.markers) for a in seen) for thing in (False, True)]
        if extra or most[0] > len(THERE) or most[1] > len(THERE):
            failed_here(f'{name}: more objects than there are')

    def failed_here(text):
        nonlocal failed
        failed += 1
        print('FAIL ', text)

    look('level')
    p = JointTrajectoryPoint(positions=[math.radians(-10)], time_from_start=Duration(sec=1))
    tilt.publish(JointTrajectory(joint_names=['camera_tilt_joint'], points=[p]))
    n.run(1.5)
    look('10 deg down')
    n.run(0.4, vx=0.0, wz=0.6)
    n.run(0.5, vx=0.0)
    print(f'turned {math.degrees(n.true_pose()[5]):.0f} deg')
    look('after a turn')
    print('ALL PASSED' if not failed else f'{failed} FAILED')
    return failed > 0


if __name__ == '__main__':
    sys.exit(main())

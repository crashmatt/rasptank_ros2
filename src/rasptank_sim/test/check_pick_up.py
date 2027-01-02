#!/usr/bin/env python3
"""Check in the running simulation that pick_up.py grips a loose stick and lifts it.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false objects:=true`, then run
`ros2 run rasptank_sim check_pick_up.py`. It replaces the boxes by a stick of 22 x 22 x 120 mm and 30 g.
With --turned the tank starts from another direction.
With --low the stick is only 50 mm high, so the ultrasonic sensor looks over it.
With --moved somebody moves the stick 8 cm aside while the gripper comes down, so it has to try again. (After 5 cm the
open gripper still knocks it over.)
With --drop the lifted stick is put flat on the floor, and pick_up.py has to notice.
With --soft the ultrasonic sensor doesn't see the stick, as with a sponge. With --block:=0.10 something hard stands that
many metres behind it.
With --wide the stick is 45 mm wide, which pick_up.py has to refuse.
"""
import math
import re
import subprocess
import sys
import time

import rclpy

from check_sim import Checker, turn_right


def gz(what, kind, request):
    subprocess.run(['gz', 'service', '-s', f'/world/arena/{what}', '--reqtype', f'gz.msgs.{kind}', '--reptype',
                    'gz.msgs.Boolean', '--timeout', '3000', '--req', request], capture_output=True, timeout=20)


def stick(x, y, w, h=0.12, mass=0.03, soft=False):
    box = f'<geometry><box><size>{w} {w} {h}</size></box></geometry>'
    side, up = mass * (w * w + h * h) / 12, mass * w * w / 6
    return (f"<sdf version='1.9'><model name='stick'><pose>{x} {y} {h / 2} 0 0 0</pose><link name='link'><inertial>"
            f'<mass>{mass}</mass><inertia><ixx>{side}</ixx><iyy>{side}</iyy><izz>{up}</izz></inertia></inertial>'
            f"<collision name='c'>{box}<surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>"
            f"</collision><visual name='v'>{'<visibility_flags>8</visibility_flags>' if soft else ''}{box}<material><ambient>0.05 0.6 0.1 1</ambient>"
            '<diffuse>0.05 0.6 0.1 1</diffuse></material></visual></link></model></sdf>')


def block(x, y):
    box = '<geometry><box><size>0.05 0.25 0.15</size></box></geometry>'
    return (f"<sdf version='1.9'><model name='block'><static>true</static><pose>{x} {y} 0.075 0 0 0</pose>"
            f"<link name='link'><collision name='c'>{box}</collision><visual name='v'>{box}<material>"
            '<ambient>0.4 0.4 0.4 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual></link></model></sdf>')


def stick_place():
    out = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/world/arena/pose/info'], capture_output=True,
                         text=True, timeout=15).stdout
    at = re.search(r'name: "stick".*?position \{(.*?)\}', out, re.S)
    return [float((re.search(rf'\b{a}: (\S+)', at.group(1)) or [0, 0])[1]) for a in 'xyz'] if at else None


def seen_from(n, at, width):
    """(m in front of the ultrasonic sensor, m to the left) of the stick's near side."""
    x0, y0, _, _, _, yaw = n.true_pose()
    dx, dy = at[0] - x0, at[1] - y0
    return (dx * math.cos(yaw) + dy * math.sin(yaw) - 0.089 - width / 2, dy * math.cos(yaw) - dx * math.sin(yaw))


def main():
    rclpy.init()
    # Parameters for the program. This gripper has no slack: closing as far as on the robot pushes the stick out.
    extra = [q for a in ['squeeze:=0.014'] + sys.argv[1:] if ':=' in a and a[0] != '-' for q in ('-p', a)]
    n = Checker()
    until = time.monotonic() + 40
    while '/odometry/filtered' not in n.last or '/imu/gyro_bias' not in n.last or not n.cmd.get_subscription_count():
        if time.monotonic() > until:
            print('FAIL  the simulation is not running')
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)
    wide = '--wide' in sys.argv
    high = 0.05 if '--low' in sys.argv else 0.12
    for box in ('red_box', 'green_box', 'blue_box', 'black_box'):
        gz('remove', 'Entity', f'name: "{box}" type: MODEL')
    gz('create', 'EntityFactory', f'sdf: "{stick(0.62, -0.06, 0.045 if wide else 0.022, high, soft="--soft" in sys.argv)}"')
    for gap in [float(a.split(':=')[1]) for a in sys.argv if a.startswith('--block:=')]:
        gz('create', 'EntityFactory', f'sdf: "{block(0.62 + 0.011 + gap + 0.025, -0.06)}"')
    n.run(3.0)
    if '--turned' in sys.argv:  # start from another direction: about 20 degrees to the right
        turn_right(n)
    run = subprocess.Popen(['ros2', 'run', 'rasptank_bringup', 'pick_up.py', '--ros-args', '-p', 'use_sim_time:=true',
                            '--log-level', 'pick_up:=debug', *extra], stderr=subprocess.PIPE, text=True)
    move, said = '--moved' in sys.argv, ''
    stands = stick_place()
    for line in run.stderr:
        if 'rcl' in line.split(']: ')[0]:
            continue
        said += line
        print('      ' + line.split(']: ')[-1], end='', flush=True)
        if 'cm to the left, by' in line:  # how well does it know where the stick is?
            n.run(0.1)
            ahead, left = seen_from(n, stands, 0.045 if wide else 0.022)
            print(f'        really {ahead * 100:.1f}, {left * 100:+.1f}', flush=True)
        if 'lowering the gripper' in line:
            ahead, left = seen_from(n, stick_place(), 0.045 if wide else 0.022)
            print(f'      really {ahead * 100:.1f} cm in front, {left * 100:+.1f} cm to the left', flush=True)
        if '--drop' in sys.argv and ': gripping' in line:
            x, y, _ = stick_place()
            time.sleep(6)  # the arm is up again
            gz('set_pose', 'Pose', f'name: "stick" position: {{x: {x + 0.03}, y: {y}, z: 0.012}} '
               'orientation: {x: 0.5, y: 0.5, z: 0.5, w: 0.5}')
        if move and 'lowering the gripper' in line:
            move = False
            x, y, _ = stick_place()
            gz('set_pose', 'Pose', f'name: "stick" position: {{x: {x}, y: {y + 0.08}, z: {high / 2}}}')
    run.wait()
    drop = '--drop' in sys.argv
    n.check('exit code', run.returncode, int(wide or drop), 0)
    if drop:
        n.check('noticed that it lies there', 'it fell over' in said, 1, 0)
    if '--moved' in sys.argv:
        n.check('noticed that it missed', 'trying again' in said, 1, 0)
    if wide:
        n.check('refused for its width', 'too much for the gripper' in said, 1, 0)
    at = stick_place()
    print('      stick at', at)
    if at is None:
        n.failures += 1
    elif drop:
        n.check('lies on the floor, height of its middle, m', at[2], 0.011, 0.01)
    elif wide:
        n.check('still stands, height of its middle, m', at[2], 0.06, 0.005)
    else:
        n.check('lifted, height of its middle, m', at[2], 0.33, 0.12)
    print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
    return n.failures > 0


if __name__ == '__main__':
    sys.exit(main())

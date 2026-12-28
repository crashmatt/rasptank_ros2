#!/usr/bin/env python3
"""Check in the running simulation that pick_up.py grips a loose stick and lifts it.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false objects:=true`, then run
`ros2 run rasptank_sim check_pick_up.py`. It replaces the boxes by a stick of 22 x 22 x 120 mm and 30 g.
With --turned the tank starts from another direction.
With --wide the stick is 45 mm wide, which pick_up.py has to refuse.
"""
import re
import subprocess
import sys
import time

import rclpy

from check_sim import Checker


def gz(what, kind, request):
    subprocess.run(['gz', 'service', '-s', f'/world/arena/{what}', '--reqtype', f'gz.msgs.{kind}', '--reptype',
                    'gz.msgs.Boolean', '--timeout', '3000', '--req', request], capture_output=True, timeout=20)


def stick(x, y, w, h=0.12, mass=0.03):
    box = f'<geometry><box><size>{w} {w} {h}</size></box></geometry>'
    side, up = mass * (w * w + h * h) / 12, mass * w * w / 6
    return (f"<sdf version='1.9'><model name='stick'><pose>{x} {y} {h / 2} 0 0 0</pose><link name='link'><inertial>"
            f'<mass>{mass}</mass><inertia><ixx>{side}</ixx><iyy>{side}</iyy><izz>{up}</izz></inertia></inertial>'
            f"<collision name='c'>{box}<surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>"
            f"</collision><visual name='v'>{box}<material><ambient>0.05 0.6 0.1 1</ambient>"
            '<diffuse>0.05 0.6 0.1 1</diffuse></material></visual></link></model></sdf>')


def stick_place():
    out = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/world/arena/pose/info'], capture_output=True,
                         text=True, timeout=15).stdout
    at = re.search(r'name: "stick".*?position \{(.*?)\}', out, re.S)
    return [float((re.search(rf'\b{a}: (\S+)', at.group(1)) or [0, 0])[1]) for a in 'xyz'] if at else None


def main():
    rclpy.init()
    extra = [q for a in sys.argv[1:] if ':=' in a for q in ('-p', a)]  # parameters for the program
    n = Checker()
    until = time.monotonic() + 40
    while '/odometry/filtered' not in n.last or '/imu/gyro_bias' not in n.last or not n.cmd.get_subscription_count():
        if time.monotonic() > until:
            print('FAIL  the simulation is not running')
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)
    wide = '--wide' in sys.argv
    for box in ('red_box', 'green_box', 'blue_box', 'black_box'):
        gz('remove', 'Entity', f'name: "{box}" type: MODEL')
    gz('create', 'EntityFactory', f'sdf: "{stick(0.62, -0.06, 0.045 if wide else 0.022)}"')
    n.run(3.0)
    if '--turned' in sys.argv:  # start from another direction: about 20 degrees to the right
        n.run(0.5, vx=0.0, wz=-0.6)
        n.run(1.0, vx=0.0)
    out = subprocess.run(['ros2', 'run', 'rasptank_bringup', 'pick_up.py', '--ros-args', '-p', 'use_sim_time:=true', *extra],
                         capture_output=True, text=True, timeout=85)
    print(''.join(f'      {x.split("]: ")[-1]}\n' for x in out.stderr.splitlines()), end='', flush=True)
    n.check('exit code', out.returncode, int(wide), 0)
    if wide:
        n.check('refused for its width', 'too much for the gripper' in out.stderr, 1, 0)
    at = stick_place()
    print('      stick at', at)
    if at is None:
        n.failures += 1
    elif wide:
        n.check('still stands, height of its middle, m', at[2], 0.06, 0.005)
    else:
        n.check('lifted, height of its middle, m', at[2], 0.33, 0.12)
    print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
    return n.failures > 0


if __name__ == '__main__':
    sys.exit(main())

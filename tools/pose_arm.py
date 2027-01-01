#!/usr/bin/env python3
"""Move the arm servos to exact angles and hold them there, for measuring the arm. Run on the Pi.

  python3 tools/pose_arm.py                 all five to 0 deg, one after the other
  python3 tools/pose_arm.py shoulder=20     move one or more joints slowly, the others stay
  python3 tools/pose_arm.py --only camera=5 the same, but servos that are limp stay limp
  python3 tools/pose_arm.py park            the parking position: arm up, out of the camera's way
  python3 tools/pose_arm.py --dry wrist=10  only show the pulses

Limp servos start where they were last, as saved in ~/.ros/rasptank_servos.txt, or else jump to 0 deg.
A limp gripper always opens fully first: dropping something is better than squashing it.
Angles and pulses are as in rasptank.ros2_control.xacro. Not while the robot software is running.
Let go of the arm with tools/release_servos.sh.
"""
import fcntl
import glob
import os
import subprocess
import sys
import time

# joint: channel, lowest and highest angle, direction, range in deg from 800 to 2200 us, offset in us.
# In starting order.
JOINTS = {'camera': (4, -27, 48, 1, 121, -167), 'gripper': (3, -45, 45, 1, 126, 0),
          'wrist': (2, -17, 38, -1, 106, 0), 'pan': (0, -55, 55, 1, 113, -12),
          'shoulder': (1, -91, 29, 1, 121, 359)}
PRESCALE = 121  # 50 Hz
SPEED = 20.0  # deg/s
PARK = {'wrist': 30.0, 'shoulder': 29.0, 'pan': 0.0, 'camera': 0.0}
LIMP_START = {'gripper': 45.0}  # where these start if they are limp
MEMORY = os.path.expanduser('~/.ros/rasptank_servos.txt')  # channel and pulse in us, also used by the servo driver


def ticks(joint, deg):
    _, _, _, direction, span, offset = JOINTS[joint]
    us = 1500 + offset + deg * direction * 1400 / span
    return round(min(max(us, 800), 2200) * 50 * 4096 / 1e6)


def degrees(joint, count):
    _, _, _, direction, span, offset = JOINTS[joint]
    return (count * 1e6 / 50 / 4096 - 1500 - offset) * span / 1400 * direction


def remembered():
    """The joints' last angles as far as they are known."""
    try:
        rows = [line.split() for line in open(MEMORY)]
        pulses = {int(r[0]): float(r[1]) for r in rows if len(r) == 2}
    except (OSError, ValueError):
        return {}
    out = {}
    for j, (channel, lo, hi, *_) in JOINTS.items():
        if 800 <= pulses.get(channel, 0) <= 2200:
            out[j] = min(max(degrees(j, pulses[channel] * 50 * 4096 / 1e6), lo), hi)
    return out


def remember(angles):
    """Save the angles. Joints that aren't in it keep what was saved."""
    known = {**remembered(), **{j: d for j, d in angles.items() if d is not None}}
    os.makedirs(os.path.dirname(MEMORY), exist_ok=True)
    with open(MEMORY + '.new', 'w') as f:
        for j, d in known.items():
            f.write(f'{JOINTS[j][0]} {ticks(j, d) * 1e6 / 50 / 4096:.1f}\n')
        f.flush()
        os.fsync(f.fileno())
    os.replace(MEMORY + '.new', MEMORY)


def low_voltage():
    return any(open(f).read().strip() == '1' for f in glob.glob('/sys/class/hwmon/hwmon*/in0_lcrit_alarm'))


def main():
    args = sys.argv[1:]
    dry, only = '--dry' in args, '--only' in args
    goal = {}
    if 'park' in args:
        args.remove('park')
        goal = dict(PARK)
    for a in [a for a in args if a not in ('--dry', '--only')]:
        joint, _, deg = a.partition('=')
        if joint not in JOINTS or not deg:
            sys.exit(f'Use one of: {", ".join(JOINTS)}, for example shoulder=20')
        goal[joint] = float(deg)
        lo, hi = JOINTS[joint][1:3]
        if not lo <= goal[joint] <= hi:
            sys.exit(f'{joint} only goes from {lo} to {hi} deg')
    if only and not goal:
        sys.exit('--only needs a joint, for example camera=5')
    if dry:
        for j, d in (goal or dict.fromkeys(JOINTS, 0)).items():
            print(f'{j} {d:g} deg: {ticks(j, d)} steps, back to {degrees(j, ticks(j, d)):.1f} deg')
        return
    if subprocess.run(['pgrep', '-f', '[r]os2_control_node'], capture_output=True).returncode == 0:
        sys.exit('The robot software is running. Stop it first.')

    bus = os.open('/dev/i2c-1', os.O_RDWR)
    fcntl.ioctl(bus, 0x0703, 0x40)

    def read(reg):
        os.write(bus, bytes([reg]))
        return os.read(bus, 1)[0]

    def current(joint):
        reg = 0x08 + 4 * JOINTS[joint][0]
        count = read(reg) | read(reg + 1) << 8
        return None if count == 0 or count & 0x1000 else degrees(joint, count)

    def put(joint, deg):
        count = ticks(joint, deg)
        os.write(bus, bytes([0x06 + 4 * JOINTS[joint][0], 0, 0, count & 0xFF, count >> 8]))

    if read(0x00) & 0x10 or read(0xFE) != PRESCALE:  # asleep or another frequency
        os.write(bus, bytes([0x00, 0x30]))  # asleep, register auto-increment
        os.write(bus, bytes([0xFE, PRESCALE]))
        for c in range(16):
            os.write(bus, bytes([0x06 + 4 * c, 0, 0, 0, 0x10]))  # off
        os.write(bus, bytes([0x00, 0x20]))
        time.sleep(0.005)
    else:
        os.write(bus, bytes([0x00, 0x20]))

    # Limp servos start where they were last, one by one. Without that they jump to 0 deg. The gripper opens.
    now, last = {j: current(j) for j in JOINTS}, remembered()
    for j in JOINTS:
        if now[j] is None and (j in goal or not only):
            now[j] = LIMP_START.get(j, last.get(j, 0.0))
            put(j, now[j])
            time.sleep(0.7)
            if low_voltage():
                sys.exit(f'Low voltage after starting {j}, stopped')
    target = {**(goal or dict.fromkeys(JOINTS, 0.0))}
    start = {j: now[j] for j in target}
    duration = max(abs(target[j] - start[j]) for j in target) / SPEED
    begin = time.monotonic()
    try:
        while duration > 0:
            part = min((time.monotonic() - begin) / duration, 1)
            for j in target:
                put(j, start[j] + (target[j] - start[j]) * part)
            if low_voltage():
                sys.exit('Low voltage, stopped')
            if part == 1:
                break
            time.sleep(0.02)
    finally:
        remember({j: current(j) for j in JOINTS})
    held = {j: current(j) for j in JOINTS}
    print('holding ' + ', '.join(f'{j} limp' if d is None else f'{j} {d:.1f}' for j, d in held.items()))


if __name__ == '__main__':
    main()

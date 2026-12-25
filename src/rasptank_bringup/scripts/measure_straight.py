#!/usr/bin/env python3
"""Measure the power each track needs to drive straight, and the real speed, using the wall ahead.

Put the robot on its normal floor, facing a flat wall 1.5 to 2.5 m away, nothing in between:

    ros2 launch rasptank_bringup bringup.launch.py raw_track_duty:=true rviz:=false
    ros2 run rasptank_bringup measure_straight.py

Drives forwards and back at several powers, about 2 s each. The gyro keeps it straight; the
difference in power that this takes is the difference in friction between the tracks. The
ultrasonic sensor measures the speed. It never drives closer to the wall than `closest`, nor back
past where it started. Prints the settings to use; changes nothing. Ctrl+C stops the motors.

Parameters (--ros-args -p name:=value): levels (powers, 0..0.9), run_time (s), closest (m),
trim (first guess of half the difference in power, right minus left), kick (power for the first
moments of each run, to get past the stiction when a level is too low to start with; 0 = off).
"""
import math
from statistics import mean
import sys
import time

from calibrate_tracks import Abort, Calibrator
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Range

KP, KI = 0.3, 0.6      # duty per rad, and per rad*s of heading error
MAX_TRIM = 0.2
KICK_TIME = 0.3        # s
SETTLE = 0.6           # s at the start of a run that don't count, after the kick
MAX_VEER = 0.35        # rad, ends the run
LOST_VEER = 0.7        # rad, ends the test: the sensor no longer faces the wall
RANGE_AGE = 0.4        # s without a distance before giving up
MAX_JUMP = 0.15        # m between two readings: something else is in view


def line_fit(points):
    """Least squares y = slope * x + offset. Returns slope, offset and the RMS error."""
    mx, my = (mean(axis) for axis in zip(*points))
    slope = sum((x - mx) * (y - my) for x, y in points) / sum((x - mx) ** 2 for x, _ in points)
    offset = my - slope * mx
    return slope, offset, math.sqrt(mean((y - slope * x - offset) ** 2 for x, y in points))


class Straight(Calibrator):
    def __init__(self):
        super().__init__()
        self.levels = list(self.declare_parameter('levels', [0.35, 0.4, 0.45, 0.55, 0.65]).value)
        self.run_time = self.declare_parameter('run_time', 2.0).value
        self.closest = self.declare_parameter('closest', 0.7).value  # it coasts 0.2 to 0.4 m
        self.kick = self.declare_parameter('kick', 0.6).value
        trim = self.declare_parameter('trim', 0.05).value
        if (len(self.levels) < 2 or not all(0.1 <= d <= 0.9 for d in self.levels)
                or not 1.0 <= self.run_time <= 4.0 or not self.closest >= 0.3
                or not abs(trim) <= MAX_TRIM or not 0.0 <= self.kick <= 0.9):
            raise Abort('need 2 or more levels in 0.1..0.9, run_time in 1..4 s, closest of at '
                        f'least 0.3 m, trim within {MAX_TRIM} and kick in 0..0.9')
        self.trims = {1: trim, -1: trim}
        self.settle_time = SETTLE + (KICK_TIME if self.kick > 0.0 else 0.0)
        self.yaw = 0.0
        self.range = None
        self.ranges = []       # (stamp, distance) of the current run
        self.range_seen = 0.0  # when the last one arrived
        self.create_subscription(Range, '/ultrasonic/range', self.on_range, 10)

    def on_range(self, msg):
        if math.isfinite(msg.range):
            self.range = msg.range
            self.range_seen = time.monotonic()
            self.ranges.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.range))

    def drive_both(self, left, right):
        left, right = (duty * self.max_velocity[side] * self.radius
                       for side, duty in (('left', left), ('right', right)))
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = (left + right) / 2
        msg.twist.angular.z = (right - left) / self.separation
        self.cmd.publish(msg)

    def run_level(self, direction, level):
        """Drive one run. Returns speed (m/s) and mean trim, or None if it was too short."""
        self.settle()
        self.ranges.clear()
        integral = self.trims[direction]
        used = []
        first = last = None
        why = None
        # After a run that veered, the next one may start off course, but must not get worse.
        veer_limit = max(MAX_VEER, abs(self.yaw) + 0.1)
        while True:
            t, rate = self.sample()
            first = t if first is None else first
            dt = 0.0 if last is None else min(max(t - last, 0.0), 0.1)
            last = t
            self.yaw += rate * dt
            if t - first >= self.run_time:
                break
            if time.monotonic() - self.range_seen > RANGE_AGE:
                raise Abort('no distance from the ultrasonic sensor')
            if abs(self.yaw) > LOST_VEER:
                raise Abort(f'the robot veered {math.degrees(self.yaw):.0f} degrees. Point it at '
                            'the wall and try again, with higher levels or another trim')
            if abs(self.yaw) > veer_limit:
                why = f'veered to {math.degrees(self.yaw):+.0f} degrees'
                break
            if direction > 0 and self.range < self.closest:
                why = 'close to the wall'
                break
            if direction < 0 and self.range > self.home:
                why = 'back at the start'
                break
            # Left turns are positive, so a robot that has turned left needs more on the left.
            # That holds in both directions of travel for the signed duties used here.
            error = -self.yaw
            integral = max(-MAX_TRIM, min(MAX_TRIM, integral + direction * KI * error * dt))
            trim = max(-MAX_TRIM, min(MAX_TRIM, integral + direction * KP * error))
            if t - first >= self.settle_time:
                used.append(trim)
            power = max(level, self.kick) if t - first < KICK_TIME else level
            left, right = (max(0.0, min(1.0, power + s * trim)) for s in (-1, 1))
            self.drive_both(direction * left, direction * right)
        self.stop()
        self.trims[direction] = integral
        begin = first + self.settle_time
        points = [(t, r) for t, r in self.ranges if begin <= t <= last]
        if why and why.startswith('veered') or len(points) < 6 or not used:
            print(f'{"forward " if direction > 0 else "backward"} {level:.0%}: not used, '
                  f'{why or "too few distances"}', flush=True)
            return None
        if any(abs(b[1] - a[1]) > MAX_JUMP for a, b in zip(points, points[1:])):
            print(f'{"forward " if direction > 0 else "backward"} {level:.0%}: not used, '
                  'the distance jumped', flush=True)
            return None
        slope, _, noise = line_fit([(t - begin, r) for t, r in points])
        speed = -direction * slope
        print(f'{"forward " if direction > 0 else "backward"} {level:.0%}: {speed:.3f} m/s, '
              f'left {level - mean(used):.3f}, right {level + mean(used):.3f}, heading '
              f'{math.degrees(self.yaw):+.1f} deg, distance {self.range:.2f} m '
              f'(noise {noise * 1000:.0f} mm)', flush=True)
        return speed, mean(used)

    def run(self):
        self.connect()
        self.wait_for('range', 'distance on /ultrasonic/range')
        self.settle()
        self.home = self.range
        if not self.closest + 0.5 <= self.home <= 3.5:
            raise Abort(f'the wall is {self.home:.2f} m away, need {self.closest + 0.5:.1f} to '
                        '3.5 m')
        print(f'wall at {self.home:.2f} m', flush=True)
        results = {1: [], -1: []}
        for level in self.levels:
            for direction in (1, -1):
                found = self.run_level(direction, level)
                if found:
                    results[direction].append((level, *found))
        return results


def solve(runs, radius):
    """From (level, speed, trim): lowest power and sprocket speed at full power, per track."""
    moving = [r for r in runs if r[1] > 0.02]
    if len(moving) < 2:
        return None
    slope, offset, error = line_fit([(level, speed) for level, speed, _ in moving])
    if slope <= 0.0:
        return None
    friction, trim = -offset / slope, mean(r[2] for r in moving)
    lowest = {'left': friction - trim, 'right': friction + trim}
    return {side: (d, slope * (1 - d) / radius) for side, d in lowest.items()}, error


def report(results, radius):
    solved = {}
    for direction, name in ((1, 'forward'), (-1, 'backward')):
        found = solve(results[direction], radius)
        if found is None:
            print(f'\n{name}: not enough usable runs')
            continue
        solved[direction], error = found
        print(f'\n{name} (speeds fit to {error * 1000:.0f} mm/s):')
        for side, (lowest, fastest) in solved[direction].items():
            print(f'  {side:5}  moves from {lowest:.2f}, {fastest:.1f} rad/s at full power '
                  f'({fastest * radius:.2f} m/s)')
    if len(solved) == 2:
        print('\nAverage, for rasptank.ros2_control.xacro (track_joints):')
        for side in ('left', 'right'):
            lowest, fastest = (mean(solved[d][side][i] for d in (1, -1)) for i in (0, 1))
            print(f'  {side:5}  min_duty="{lowest:.2f}" max_wheel_velocity="{fastest:.1f}"')
        print('lowest_duty: a little above the lowest power, per track, that gave a steady speed '
              '(little noise).')


def main():
    # Keep ROS from shutting down on Ctrl+C before the stop command has been sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Straight()
        report(node.run(), node.radius)
        return 0
    except Abort as e:
        print(f'\nSTOPPED: {e}.', file=sys.stderr)
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        print('\nInterrupted.', file=sys.stderr)
        return 130
    finally:
        if node is not None and rclpy.ok() and hasattr(node, 'separation'):
            node.stop()
            time.sleep(0.2)  # let it go out
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())

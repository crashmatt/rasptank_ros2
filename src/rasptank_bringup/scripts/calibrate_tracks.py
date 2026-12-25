#!/usr/bin/env python3
"""Measure the stiction and running friction of each track, using the IMU to detect movement.

Put the robot on its normal floor with half a metre of free space around it, then:

    ros2 launch rasptank_bringup bringup.launch.py raw_track_duty:=true rviz:=false
    ros2 run rasptank_bringup calibrate_tracks.py

One track is driven at a time, so the robot pivots as soon as that track moves. The duty is raised
slowly until the gyro sees rotation (start), then lowered until the rotation ends (stop). Prints
the settings to use; changes nothing. Ctrl+C stops the motors. If this program dies, the drive
controller's command timeout stops them.

Parameters (--ros-args -p name:=value): repeats, ramp (duty per second), max_duty.
"""
from collections import deque
import math
from statistics import mean, median, pstdev
import sys
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import TwistStamped
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

MOVING = 0.03      # rad/s, rotation that counts as moving
STOPPED = 0.02     # rad/s, rotation that counts as stopped
STILL_STD = 0.02   # rad/s, more gyro noise than this at rest means the robot is being moved
CONFIRM = 0.2      # s, a change must last this long, so a twitch doesn't count
START_MARGIN = 0.04
LOWEST_DUTY = 0.05


class Abort(Exception):
    """Calibration cannot continue. The message says why."""


class Calibrator(Node):
    def __init__(self):
        super().__init__('calibrate_tracks')
        self.repeats = self.declare_parameter('repeats', 3).value
        self.ramp = self.declare_parameter('ramp', 0.05).value
        self.max_duty = self.declare_parameter('max_duty', 0.7).value
        if self.repeats < 1 or not 0 < self.ramp <= 0.2 or not 0.1 <= self.max_duty <= 1.0:
            raise Abort('need repeats >= 1, ramp in 0..0.2 and max_duty in 0.1..1.0')

        self.imu = None
        self.joints = None
        self.model = None
        self.recent = deque(maxlen=5)  # 0.1 s of vertical rotation rate
        self.up = (0.0, 0.0, 1.0)
        self.bias = 0.0
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, 10)
        self.create_subscription(
            JointState, '/joint_states', lambda m: setattr(self, 'joints', m), 10)
        self.create_subscription(
            String, '/robot_description', lambda m: setattr(self, 'model', m.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)

    # ---- inputs ----

    def on_imu(self, msg):
        self.imu = msg

    def wait_for(self, name, what, timeout=10.0):
        end = time.monotonic() + timeout
        while getattr(self, name) is None:
            if time.monotonic() > end:
                raise Abort(f'no {what}, check that bringup is running')
            rclpy.spin_once(self, timeout_sec=0.1)

    def sample(self):
        """Wait for the next IMU message. Returns its time and rotation rate about vertical."""
        self.imu = None
        self.wait_for('imu', 'IMU data on /imu/data_raw', timeout=1.0)
        g = self.imu.angular_velocity
        # Rotation about the measured "up", so it doesn't matter how the IMU is mounted.
        rate = g.x * self.up[0] + g.y * self.up[1] + g.z * self.up[2] - self.bias
        self.recent.append(rate)
        stamp = self.imu.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9, rate

    def connect(self):
        self.wait_for('model', 'robot model on /robot_description')
        self.wait_for('imu', 'IMU data on /imu/data_raw')
        self.wait_for('joints', '/joint_states')

        self.max_velocity = {}
        for joint in ET.fromstring(self.model).iterfind('./ros2_control/joint'):
            for side in ('left', 'right'):
                if joint.get('name') == f'{side}_track_joint':
                    p = {e.get('name'): e.text for e in joint.iterfind('param')}
                    if float(p['min_duty']) != 0.0 or float(p['start_time']) != 0.0:
                        raise Abort('start bringup with raw_track_duty:=true, or the driver '
                                    'hides the friction that this measures')
                    self.max_velocity[side] = float(p['max_wheel_velocity'])
        if len(self.max_velocity) != 2:
            raise Abort('the robot model has no left and right track')

        client = self.create_client(GetParameters, '/diff_drive_controller/get_parameters')
        if not client.wait_for_service(timeout_sec=10.0):
            raise Abort('the drive controller is not running')
        names = ['wheel_radius', 'wheel_separation', 'wheel_separation_multiplier']
        future = client.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None:
            raise Abort('the drive controller did not answer')
        radius, separation, multiplier = [v.double_value for v in future.result().values]
        self.radius, self.separation = radius, separation * multiplier

    # ---- driving ----

    def drive(self, side, duty):
        """Drive one track at a duty of -1..1, with the other one stopped."""
        belt = duty * self.max_velocity[side] * self.radius
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = belt / 2
        msg.twist.angular.z = belt / self.separation * (1 if side == 'right' else -1)
        self.cmd.publish(msg)

    def stop(self):
        self.drive('left', 0.0)

    def applied_duty(self, side):
        """The duty the driver really got, after the controller's limits."""
        i = self.joints.name.index(f'{side}_track_joint')
        return abs(self.joints.velocity[i]) / self.max_velocity[side]

    def settle(self):
        """Stop, wait until the robot is still, then measure gyro bias and which way is up."""
        self.up, self.bias = (0.0, 0.0, 1.0), 0.0
        start = None
        gyro, accel = [], []
        for _ in range(1000):
            self.stop()
            t, _ = self.sample()
            start = t if start is None else start
            g, a = self.imu.angular_velocity, self.imu.linear_acceleration
            gyro.append((g.x, g.y, g.z))
            accel.append((a.x, a.y, a.z))
            if t - start < 0.5 or len(gyro) < 60:
                continue
            gyro, accel = gyro[-40:], accel[-40:]
            if max(pstdev(axis) for axis in zip(*gyro)) < STILL_STD:
                a = [mean(axis) for axis in zip(*accel)]
                size = math.sqrt(sum(v * v for v in a))
                if size < 5.0:
                    raise Abort(f'the accelerometer reads {size:.1f} m/s^2 at rest, not about 9.8')
                self.up = tuple(v / size for v in a)
                self.bias = sum(mean(axis) * u for axis, u in zip(zip(*gyro), self.up))
                self.recent.clear()
                return
        raise Abort('the robot will not keep still')

    def ramp_until(self, side, direction, duty, rising):
        """Change the duty slowly until the robot starts (rising) or stops. Returns that duty."""
        changed = None  # (time, duty) when the change was first seen
        last = None
        while True:
            self.drive(side, direction * duty)
            t, _ = self.sample()
            dt = 0.0 if last is None else min(max(t - last, 0.0), 0.1)
            last = t
            if len(self.recent) < self.recent.maxlen:
                continue
            rate = abs(mean(self.recent))
            if rate > MOVING if rising else rate < STOPPED:
                changed = changed or (t, self.applied_duty(side))
                if t - changed[0] >= CONFIRM:
                    return changed[1]
                if rising:
                    continue  # hold the duty while confirming
            else:
                changed = None
            duty += self.ramp * dt * (1 if rising else -1)
            if rising and duty > self.max_duty:
                raise Abort(f'the {side} track did not move at {self.max_duty:.0%} duty')
            if not rising and duty <= 0.0:
                return 0.0

    def measure(self, side, direction, first_duty):
        self.settle()
        start = self.ramp_until(side, direction, first_duty, rising=True)
        expected = direction * (1 if side == 'right' else -1)
        if mean(self.recent) * expected < 0:
            raise Abort(
                f'driving the {side} track {"forward" if direction > 0 else "backward"} turned the '
                'robot the wrong way. Either that motor is reversed (flip "reversed" for the '
                'joint), or the left and right motors are swapped')
        stop = self.ramp_until(side, direction, start, rising=False)
        self.stop()
        return start, stop

    def run(self):
        self.connect()
        results = {}
        for side in ('left', 'right'):
            for repeat in range(self.repeats):
                for direction in (1, -1):  # alternate, so the robot turns back again
                    runs = results.setdefault((side, direction), [])
                    first = max(LOWEST_DUTY, min(r[0] for r in runs) - 0.1) if runs \
                        else LOWEST_DUTY
                    start, stop = self.measure(side, direction, first)
                    runs.append((start, stop))
                    print(f'{side:5} {"forward " if direction > 0 else "backward"} '
                          f'{repeat + 1}/{self.repeats}: starts at {start:.3f}, '
                          f'stops at {stop:.3f}', flush=True)
        return results


def report(results):
    print('\nFor rasptank_description/urdf/rasptank.ros2_control.xacro (track_joints):')
    friction = {}
    for side in ('left', 'right'):
        both = [results[side, 1], results[side, -1]]
        starts, stops = ([median(r[i] for r in runs) for runs in both] for i in (0, 1))
        friction[side] = mean(starts), mean(stops)
        hardest = max(r[0] for runs in both for r in runs)
        print(f'  {side:5}  start_duty="{min(1.0, hardest + START_MARGIN):.2f}"')
        for name, (forward, backward) in (('start', starts), ('stop', stops)):
            if abs(forward - backward) > 0.05:
                print(f'         note: {name} duty differs by direction, forward {forward:.2f}, '
                      f'backward {backward:.2f}')
        spread = max(max(r[0] for r in runs) - min(r[0] for r in runs) for runs in both)
        if spread > 0.06:
            print(f'         note: start duty varied by {spread:.2f} between repeats')
    print('measure_straight.py gives the other settings: driving straight needs less than this.')
    print('For rasptank_sim/config/track_motors.yaml, turn_load included:')
    for side, (start, stop) in friction.items():
        print(f'  {side:5}  static_duty + turn_load: {start:.2f}  stall_duty + turn_load: {stop:.2f}')


def main():
    # Keep ROS from shutting down on Ctrl+C before the stop command has been sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Calibrator()
        report(node.run())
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

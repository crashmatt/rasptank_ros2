#!/usr/bin/env python3
"""Drive the running simulation and compare Gazebo's true pose with odometry and the IMU.

Start `ros2 launch rasptank_sim sim.launch.py gui:=false`, then run
`ros2 run rasptank_sim check_sim.py`. Exits non-zero on failure. Takes about a minute.
"""
import math
import re
import subprocess
import sys
import time

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = {'shoulder_pan_joint': 0.5, 'shoulder_lift_joint': -0.4, 'wrist_flex_joint': 0.3}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Checker(Node):
    def __init__(self):
        super().__init__('check_sim', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.last = {}
        self.gyro_yaw = 0.0
        self.imu_time = None
        self.failures = 0
        for topic, kind in (('/diff_drive_controller/odom', Odometry), ('/joint_states', JointState),
                            ('/imu/gyro_bias', Vector3Stamped), ('/imu/data_raw', Imu),
                            ('/odometry/filtered', Odometry)):
            self.create_subscription(
                kind, topic, lambda m, t=topic: self.last.__setitem__(t, m), 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 10)
        self.inputs = {s.topic_name for s in self.subscriptions} - {'/clock', '/parameter_events'}
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.imu_time is not None:
            self.gyro_yaw += msg.angular_velocity.z * (t - self.imu_time)
        self.imu_time = t
        self.last['/imu/data'] = msg

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def run(self, seconds, vx=None, wz=0.0):
        end, next_cmd = self.now() + seconds, 0.0
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if vx is not None and self.now() >= next_cmd:
                msg = TwistStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.twist.linear.x, msg.twist.angular.z = vx, wz
                self.cmd.publish(msg)
                next_cmd = self.now() + 0.05

    def true_pose(self):
        out = subprocess.run(['gz', 'model', '-m', 'rasptank', '-p'],
                             capture_output=True, text=True, timeout=20).stdout
        rows = re.findall(r'\[\s*(-?[\d.e-]+)\s+(-?[\d.e-]+)\s+(-?[\d.e-]+)\s*\]', out)
        (x, y, z), (roll, pitch, yaw) = [[float(v) for v in r] for r in rows[:2]]
        # The clock stood still while waiting for gz. Catch up, or the next run() ends too early.
        catch_up = time.monotonic() + 0.2
        while time.monotonic() < catch_up:
            rclpy.spin_once(self, timeout_sec=0.01)
        return x, y, z, roll, pitch, yaw

    def odom(self):
        p = self.last['/diff_drive_controller/odom'].pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def check_position(self, when, start):
        """Compare the filtered odometry with the true pose, both relative to the start."""
        x, y, _, _, _, yaw = self.true_pose()
        p = self.last['/odometry/filtered'].pose.pose
        off = math.hypot(p.position.x - (x - start[0]), p.position.y - (y - start[1]))
        self.check(f'{when}, filtered odometry position error', off, 0.0, 0.1)
        self.check(f'{when}, filtered odometry heading error',
                   wrap(yaw_of(p.orientation) - (yaw - start[5])), 0.0, 0.1)

    def check(self, name, value, target, tolerance):
        ok = abs(value - target) <= tolerance
        self.failures += not ok
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {value:.4f} (want {target:.4f} +/- {tolerance})",
              flush=True)


def turn_right(n, least=0.2, most=0.4):
    """Turn to between these angles (radians) to the right. One push can jump by more than that."""
    for _ in range(10):
        yaw = n.true_pose()[5]
        if least < -yaw < most:
            break
        n.run(0.25, vx=0.0, wz=-0.6 if -yaw < least else 0.6)
        n.run(1.0, vx=0.0)
    print(f'      starts turned by {math.degrees(n.true_pose()[5]):.0f} degrees', flush=True)


def main():
    rclpy.init()
    n = Checker()
    print('waiting for the simulation...', flush=True)
    give_up = time.monotonic() + 40
    while len(n.last) < len(n.inputs) or n.now() == 0.0:
        if time.monotonic() > give_up:
            print('FAIL  nothing received on:', *sorted(n.inputs - set(n.last)))
            return 1
        rclpy.spin_once(n, timeout_sec=0.1)

    holding = 'heading_hold' in n.get_node_names()
    print(f'heading hold is {"on" if holding else "off"}', flush=True)
    n.run(12)  # let the gyro bias settle
    start = n.true_pose()
    x0, y0, z0, roll, pitch, yaw0 = start
    n.check('rests on the ground, z', z0, 0.0, 0.003)
    n.check('level, roll', roll, 0.0, 0.02)
    n.check('level, pitch', pitch, 0.0, 0.02)
    bias, raw = n.last['/imu/gyro_bias'].vector.z, n.last['/imu/data_raw']
    n.check('gyro bias found', bias, raw.angular_velocity.z, 0.01)
    n.check('gravity', raw.linear_acceleration.z, 9.81, 0.2)

    # The odometry only knows what was commanded, so it is expected to be off. The IMU is not.
    ox, oy, _ = n.odom()
    n.gyro_yaw = 0.0
    n.run(4, vx=0.25)
    n.run(1.5)  # no commands: the controller must stop the robot by itself
    x1, y1, _, _, _, yaw1 = n.true_pose()
    ox1, oy1, _ = n.odom()
    odom_distance = math.hypot(ox1 - ox, oy1 - oy)
    veer = wrap(yaw1 - yaw0)
    n.check('straight, odometry distance', odom_distance, 1.0, 0.2)
    n.check('straight, true vs odometry distance',
            math.hypot(x1 - x0, y1 - y0), odom_distance, 0.2 * odom_distance)
    n.check('straight, IMU vs true heading', n.gyro_yaw, veer, 0.06)
    if holding:
        n.check('straight, holds heading', veer, 0.0, 0.05)
    print(f'INFO  straight, veers {math.degrees(veer):.1f} deg (+ left, - right)')
    n.check_position('straight', start)
    n.run(1)
    x2, y2, _, _, _, yaw2 = n.true_pose()
    n.check('stopped after command timeout, creep', math.hypot(x2 - x1, y2 - y1), 0.0, 0.002)

    oyaw, n.gyro_yaw = n.odom()[2], 0.0
    n.run(2, vx=0.0, wz=1.2)
    n.run(1.5, vx=0.0)  # stop at once, so the angle doesn't include the command timeout
    bias_after = n.last['/imu/gyro_bias'].vector.z
    x3, y3, _, _, _, yaw3 = n.true_pose()
    turn, odom_turn = wrap(yaw3 - yaw2), wrap(n.odom()[2] - oyaw)
    n.check('turn, IMU vs true', n.gyro_yaw, turn, 0.08)
    if holding:
        n.check('turn, true vs commanded', turn, 2.4, 0.2)
    else:
        # The tracks are commanded too little power to turn far without the correction.
        n.check('turn, direction', math.copysign(1.0, turn), 1.0, 0.0)
    n.check('gyro bias not disturbed by driving', bias_after, bias, 0.01)
    print(f'INFO  turn, true {math.degrees(turn):.0f} deg, odometry {math.degrees(odom_turn):.0f} '
          f'deg, centre moved {1000 * math.hypot(x3 - x2, y3 - y2):.0f} mm')

    n.check_position('turn', start)
    n.run(4, vx=0.25, wz=0.4)
    n.run(1.5)
    n.check_position('after a curve', start)
    p = n.last['/diff_drive_controller/odom'].pose.pose
    x5, y5, _, _, _, yaw5 = n.true_pose()
    off = math.hypot(p.position.x - (x5 - x0), p.position.y - (y5 - y0))
    print(f'INFO  for comparison, tracks alone are now off by {1000 * off:.0f} mm and '
          f'{math.degrees(wrap(yaw_of(p.orientation) - (yaw5 - yaw0))):.0f} deg', flush=True)

    # Slower than the tracks can go. Last, because in the simulation the odometry doesn't know the
    # speed that the driver makes of it. On the robot it does.
    n.run(3, vx=0.05)
    n.run(1.5)
    x4, y4, _, _, _, yaw4 = n.true_pose()
    print(f'INFO  asked for 0.05 m/s for 3 s: moved {1000 * math.hypot(x4 - x5, y4 - y5):.0f} mm, '
          f'turned {math.degrees(wrap(yaw4 - yaw5)):.0f} deg', flush=True)

    msg = JointTrajectory(joint_names=list(ARM), points=[JointTrajectoryPoint(
        positions=list(ARM.values()), time_from_start=Duration(sec=2))])
    n.arm.publish(msg)
    n.run(4)
    joints = n.last['/joint_states']
    for name, target in ARM.items():
        n.check(name, joints.position[joints.name.index(name)], target, 0.03)

    print('ALL PASSED' if not n.failures else f'{n.failures} FAILED')
    return 1 if n.failures else 0


if __name__ == '__main__':
    sys.exit(main())

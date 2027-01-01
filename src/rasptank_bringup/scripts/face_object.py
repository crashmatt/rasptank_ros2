#!/usr/bin/env python3
"""Face the nearest object that find_objects.py sees, once. THIS SWINGS THE ARM, AND CAN DRIVE THE TRACKS.

    ros2 run rasptank_bringup face_object.py                              # the nearest object
    ros2 run rasptank_bringup face_object.py --ros-args -p what:=green
    ros2 run rasptank_bringup face_object.py --ros-args -p approach:=true    # the tracks too

Normally only the arm's base swings, which carries the camera too. The tracks stay still, so an object more than 55
degrees to the side is out of reach. Only with approach do the tracks turn the robot first, until the object is less
than 8 degrees off. They can't do much better: the push that overcomes their friction already turns the robot by about
10 degrees. The arm's base does the rest. It never drives forwards. Ctrl+C stops it. Exits non-zero if it fails.
"""
import math
import sys
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

PAN = 'shoulder_pan_joint'
PAN_X, ARM_Y = 0.025, -0.006  # m: the arm base's axis in base_footprint, and the arm beside that axis (see the URDF)
PAN_LIMIT = math.radians(55)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def same_place(place, places, reach=0.12):
    """Of these, the one closest to place, unless it is too far off to be the same thing."""
    best = min(places, key=lambda p: math.dist(p, place), default=None)
    return best if best is not None and math.dist(best, place) <= reach else None


def seen_instead(expected, places):
    """For the log, when an expected object isn't found. Distances from the front of the tracks."""
    def text(p):
        return f'{(p[0] - 0.089) * 100:.0f} cm ahead, {p[1] * 100:+.0f} cm to the left'
    return f'expected {text(expected)}, seen ' + ('; '.join(map(text, sorted(places))) or 'nothing')


def lasting(pictures, within, need, reach=0.05):
    """The nearest place that has something in at least need of these pictures, as seen in the newest of them. Things
    that are only there now and then are noise, such as the edge of a shadow."""
    for place in sorted(pictures[-1] if pictures else [], key=lambda p: math.hypot(*p)):
        if math.hypot(*place) <= within and sum(same_place(place, old, reach) is not None for old in pictures) >= need:
            return place
    return None


def turned(place, angle):
    """Where a place is seen after the robot has turned by angle."""
    x, y = place
    return (x * math.cos(angle) + y * math.sin(angle), -x * math.sin(angle) + y * math.cos(angle))


def pan_to(place):
    """The angle of the arm's base that points the arm at a place. Can be more than it reaches."""
    x, y = place[0] - PAN_X, place[1]
    return math.atan2(y, x) - math.asin(max(-1.0, min(1.0, ARM_Y / max(math.hypot(x, y), 0.01))))


def learned_coast(coast, rolled, rate):
    """Seconds that the robot keeps turning after the stop: halfway to what the last turn showed."""
    if rate < 0.2:
        return coast
    return min(max((coast + rolled / rate) / 2, 0.0), 0.5)


class FaceObject(Node):
    def __init__(self, name='face_object', approach=False):
        super().__init__(name)
        def param(name, value): return self.declare_parameter(name, value).value
        self.what = param('what', '')                  # object, red, green or blue. Empty: anything
        self.within = param('within', 1.4)             # m
        self.approach = param('approach', approach)       # turn the tracks too
        self.tolerance = math.radians(param('tolerance', 8.0))          # of the tracks
        self.arm_tolerance = math.radians(param('arm_tolerance', 3.0))
        self.arm_speed = param('arm_speed', 0.5)       # rad/s
        self.speed = param('speed', 0.8)               # rad/s
        self.coast = param('coast', 0.12)              # s that it keeps turning after the stop. Learned from then on
        self.tries = param('tries', 5)
        self.seen, self.odom, self.odom_at = [], None, 0.0
        self.widths, self.heights = {}, {}  # m, of the objects in the newest pictures, by place
        self.colours = {}  # the real ones, as in the markers
        self.create_subscription(MarkerArray, '/objects', self.on_objects, 5)
        self.pan, self.joints = None, {}  # radians
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
        self.cmd = None
        if self.approach:
            self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
            self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 1)

    def on_objects(self, m):
        mine = {(o.pose.position.x, o.pose.position.y): o.scale.x for o in m.markers if self.what in ('', o.ns)}
        self.widths = {**dict(list(self.widths.items())[-50:]), **mine}
        tall = {(o.pose.position.x, o.pose.position.y): o.scale.z for o in m.markers if o.ns != 'object'}
        self.heights = {**dict(list(self.heights.items())[-50:]), **tall}
        real = {(o.pose.position.x, o.pose.position.y): o.color for o in m.markers if o.color.a > 0.99}
        self.colours = {**dict(list(self.colours.items())[-50:]), **real}
        # Its time in s. An empty list has none, but it can't show anything that isn't there any more either.
        taken = m.markers[0].header.stamp if m.markers else None
        self.seen.append((taken.sec + taken.nanosec * 1e-9 if taken else math.inf, list(mine)))

    def on_joints(self, m):
        self.joints.update(zip(m.name, m.position))
        if PAN in m.name:
            self.pan = m.position[m.name.index(PAN)]

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.odom = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom_at = time.monotonic()

    def message(self):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        return m

    def send(self, rate):
        m = self.message()
        m.twist.angular.z = float(rate)
        self.cmd.publish(m)

    def wait(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.02)

    def look(self, expected=None, patience=8.0, reach=0.12):
        """The expected object in a picture taken after now, or the nearest one that is in 4 of 5 pictures."""
        begin = self.get_clock().now().nanoseconds * 1e-9
        self.seen.clear()
        until, pictures = time.monotonic() + patience, []
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.05)
            while self.seen:
                taken, places = self.seen.pop(0)
                if taken < begin:  # from before the stop
                    continue
                pictures = pictures[-4:] + [places]
                got = same_place(expected, places, reach) if expected else lasting(pictures, self.within, 4)
                if got:
                    return got
        if expected:
            self.get_logger().info(seen_instead(expected, {p for places in pictures for p in places}))
        return None

    def swing(self, angle):
        """Swing the arm's base to this angle. Returns whether it got there."""
        seconds = max(abs(angle - self.pan) / self.arm_speed, 0.4)
        point = JointTrajectoryPoint(positions=[float(angle)], time_from_start=Duration(seconds=seconds).to_msg())
        self.arm.publish(JointTrajectory(joint_names=[PAN], points=[point]))
        until = time.monotonic() + 2 * seconds + 3
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.05)
            if abs(self.pan - angle) < math.radians(0.5):
                return True
        self.get_logger().error("the arm's base didn't get there")
        return False

    def turn(self, angle):
        """Turn by angle and wait until it stands still. Returns how far it turned, or None if it didn't get there."""
        side = math.copysign(1, angle)
        begin = time.monotonic()
        history = [(begin, 0.0)]  # time, turned so far
        last, next_command, ok = self.odom, 0.0, False
        try:
            while time.monotonic() < begin + 3.0 + abs(angle) / self.speed * 2:
                rclpy.spin_once(self, timeout_sec=0.005)
                now = time.monotonic()
                if now - self.odom_at > 0.5:
                    self.get_logger().error('no odometry, stopping')
                    return None
                if self.odom != last:
                    history.append((now, history[-1][1] + wrap(self.odom - last)))
                    last = self.odom
                at, done = history[-1]
                before = next((h for h in reversed(history) if h[0] <= at - 0.08), history[0])
                rate = max(side * (done - before[1]) / max(at - before[0], 0.02), 0.0)
                if side * (angle - done) <= rate * self.coast:
                    ok = True
                    break
                if now >= next_command:
                    self.send(side * self.speed)
                    next_command = now + 0.04
        finally:
            for _ in range(5):
                self.send(0.0)
                time.sleep(0.01)
        if not ok:
            self.get_logger().error(f'turned only {math.degrees(done):.0f} of {math.degrees(angle):.0f} degrees')
            return None
        self.wait(0.8)
        rolled = wrap(self.odom - last)
        self.coast = learned_coast(self.coast, side * rolled, rate)
        return done + rolled

    def ready(self):
        if self.approach and (self.odom is None or not self.cmd.get_subscription_count()):
            return False
        return self.pan is not None and self.arm.get_subscription_count() > 0

    def start(self):
        """Wait until everything answers, and return the object's place, or None."""
        log = self.get_logger()
        until = time.monotonic() + 15
        while not self.ready():
            if time.monotonic() > until:
                log.error('the arm' + (', the tracks or the odometry' if self.approach else '')
                          + " doesn't answer: is the robot software running?")
                return None
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.prepare():
            return None
        place = self.look()
        if place is None:
            log.error(f'no {self.what or "object"} within {self.within} m: is find_objects running?')
        return place

    def prepare(self):
        """What has to move before it looks. The arm starts where it was last. Returns whether it worked."""
        return True

    def face(self, place):
        """Returns the object's place in front of the robot, or None if it didn't work."""
        log = self.get_logger()
        for _ in range(self.tries):
            body, arm = math.atan2(place[1], place[0]), pan_to(place)
            log.info(f'{math.hypot(*place) * 100:.0f} cm away, {abs(math.degrees(body)):.0f} degrees '
                     + ('left' if body > 0 else 'right')
                     + f' of the robot, {abs(math.degrees(arm - self.pan)):.0f} from where the arm points')
            if self.approach and abs(body) > self.tolerance:
                done = self.turn(body)
                if done is None:
                    return None
                place = turned(place, done)
                arm = pan_to(place)
            elif abs(arm - self.pan) <= self.arm_tolerance:
                log.info('facing it')
                return place
            if abs(arm) > PAN_LIMIT:
                log.error(f"{abs(math.degrees(arm)):.0f} degrees to the side is out of the arm's reach: "
                          'only turning the robot helps (approach:=true)')
                return None
            if not self.swing(arm):  # the camera follows, so that it can look again
                return None
            place = self.look(place)
            if place is None:
                log.error('lost it')
                return None
        log.error('not within the tolerance')
        return None

    def run(self):
        place = self.start()
        return place is not None and self.face(place) is not None


def main():
    rclpy.init()
    node = FaceObject()
    try:
        return 0 if node.run() else 1
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 1


if __name__ == '__main__':
    sys.exit(main())

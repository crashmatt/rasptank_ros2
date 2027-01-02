#!/usr/bin/env python3
"""Drive up to the nearest object that find_objects.py sees, ready to pick it up. THIS DRIVES THE TRACKS AND THE ARM.

    ros2 run rasptank_bringup approach_object.py                              # the nearest object
    ros2 run rasptank_bringup approach_object.py --ros-args -p what:=green

It raises the arm, roughly faces the object, and drives up to it. If the ultrasonic sensor sees it too, it drives in one
go until the obstacle stop holds it about 20 cm before it. Otherwise it goes in stages and looks again after each.
It steers as it goes. From there it goes on in short pushes by the ultrasonic sensor, which
obstacle_stop only allows while this program asks for them. The sensor has to confirm the object once. After that a
narrow one may slip out of its beam sideways, and the pushes go on by the camera. It gives up if the sensor sees
something other than the object, or never sees it, such as things lower than about 5 cm. With low:=true it goes up to
those too, by the camera alone, and does the last 10 cm by how much nearer
whatever is behind the object comes, or by reckoning. Ctrl+C stops it.
"""
import math
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, ColorRGBA, Float32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

from face_object import FaceObject, PAN_X, pan_to, same_place, turned, wrap

FRONT = 0.089  # m, the ultrasonic sensor ahead of base_footprint
LENS_X, LENS_Y, LENS_Z = 0.072, -0.012, 0.185
# m in front. Any closer, the object's foot is below the picture. Wider than the longest push, as that could skip it.
LAST_LOOK = 0.165, 0.31
START_TILT = math.radians(-15)  # sees the floor from 25 cm in front up to the horizon
LOWEST_TILT = -26  # degrees. The camera's end of travel is at about -28
REST = 0.62  # s of standing still between pushes, a little more than push_rest in obstacle_stop.yaml
PUSH_TIME = 0.30  # s, the longest. The same as in obstacle_stop.yaml
TURN_TIME = 0.15  # s, the push for which PUSH_TURN was measured
# What a push does: at first as in the simulation, then learned from each push. The real robot on a wooden floor
# moved 0.2 m/s times its length instead of 0.45, and turned 0.1 s times the commanded rate instead of 0.45.
PUSH_TRAVEL, PUSH_TURN = 0.45, 0.45
REAL_TRAVEL = 0.22  # m/s, what a push does on the real floor once it gets going
USEFUL_PUSH = 0.25  # s. On the real floor, pushes of 0.2 s or less hardly moved it
SPARE = 0.025  # m. The arm can take a tall thing from 9 cm in front, but also from 6.5 cm


def learned(old, new, low, high):
    """Halfway to what the last push showed, within limits."""
    return min(max((old + new) / 2, low), high)


def usual(values, low=0.1, high=0.6):
    """The middle of the last five, so that a single odd push counts for little."""
    last = sorted(values[-5:])
    n = len(last)
    return min(max((last[(n - 1) // 2] + last[n // 2]) / 2, low), high)


def is_it_low(unseen, height, soft=False):
    """Whether to treat a thing as low. unseen: the ultrasonic sensor doesn't see it, because it is low or because it
    is soft. height is what the camera says, in m, or None: only the search by colour knows it."""
    return unseen and not soft and (height is None or height < 0.065)


def push_rate(aim, twist, turn):
    """rad/s for a push that turns by aim (radians), but at most about 3.4 degrees: stronger ones can jump much further.
    twist is what a push turns by itself, turn how much it turns for each rad/s."""
    return max(min(max(min(aim, 0.06), -0.06) - twist, 0.06), -0.06) / turn


def push_seconds(left, travel, boost=1.0, spare=0.0):
    """How long to push with this much left to go (m). At first at most half of it, as a push can go further than
    expected. boost: more, after pushes that didn't move it. Those say nothing about how far one goes that does get
    going, so it stays short enough not to go past by more than about 1 cm, unless several in a row did nothing.
    spare: how much nearer than wanted (m) is still fine. Then it pushes long enough to get going, if there is room."""
    seconds = left / travel if left < 0.05 else max(left / 2, 0.05) / travel
    if spare and left + spare >= USEFUL_PUSH * REAL_TRAVEL:
        seconds = max(seconds, USEFUL_PUSH)
    most = (left + max(spare, 0.01)) / REAL_TRAVEL * max(boost / 2, 1.0)
    return max(min(PUSH_TIME, seconds * boost, most), 0.06)


def confirms(seen, ahead, agree=0.08):
    """Whether the ultrasonic sensor sees what the camera sees this far ahead (m). If it says clearly more, it sees something
    behind a soft thing. The camera is more exact from near."""
    return -agree - 0.05 * ahead <= seen - ahead <= 0.03 + 0.03 * ahead


def is_it(seen, before, after, seconds):
    """Whether the ultrasonic sensor can be seeing the object after a push of this length. Distances in m from the sensor:
    before the push, and the expected one after it. A push can go much further than the last ones did."""
    return min(after - 0.06, before - 0.55 * seconds - 0.02) < seen < before + 0.02


def is_still(turns, ranges, turn=math.radians(0.25), move=0.008):
    """Whether the robot stands still, from its last headings and distances. Without distances it can't tell."""
    if len(turns) < 5 or len(ranges) < 3 or not all(map(math.isfinite, ranges[-3:])):
        return False
    return max(abs(wrap(a - turns[-1])) for a in turns) < turn and max(ranges[-3:]) - min(ranges[-3:]) < move


def off_course(error, at_first):
    """Whether it points too far from its aim, in radians: then a track isn't following. It may set off askew, but the
    steering should make that smaller."""
    return abs(error) > max(math.radians(10), abs(at_first) + math.radians(3))


def after_drive(place, yaw, begin, end, gone, angle):
    """Where a place is seen after driving from begin to end, as the odometry says, which started with heading yaw. gone is
    the real distance, angle how far the robot turned."""
    way = math.atan2(end[1] - begin[1], end[0] - begin[0]) - yaw
    return turned((place[0] - gone * math.cos(way), place[1] - gone * math.sin(way)), angle)


def in_beam(place, width=0.02, half_angle=6.0):
    """Whether the ultrasonic sensor should see something here: its beam is narrow."""
    return abs(place[1]) < (place[0] - FRONT) * math.tan(math.radians(half_angle)) + width / 2


def lens_at(pan):
    """(x, y) of the lens, which turns with the arm's base."""
    ahead = LENS_X - PAN_X
    return (PAN_X + ahead * math.cos(pan) - LENS_Y * math.sin(pan), ahead * math.sin(pan) + LENS_Y * math.cos(pan))


def side_at(spots, place, width, pan=0.0, most=0.04):
    """How far to the left a thing of known distance and width is, from patches of its colour: [(x, y, width)] on the floor
    behind it, as its foot can be below the picture. None if none of them fits."""
    found, (lens_x, lens_y) = [], lens_at(pan)
    for x, y, wide in spots:
        if x <= lens_x + 0.02:
            continue
        nearer = (place[0] - lens_x) / (x - lens_x)
        side = lens_y + (y - lens_y) * nearer
        if abs(side - place[1]) < most and 0.5 * width - 0.005 < wide * nearer < 1.6 * width + 0.01:
            found.append(side)
    return min(found, key=lambda s: abs(s - place[1]), default=None)


def is_askew(place, limit=5.0):
    """Whether the robot points too far past it for the last pushes, which the camera can't see. Turning there would
    also change the distance behind it, which measures them."""
    return place[0] - FRONT <= LAST_LOOK[0] + 0.03 and abs(math.degrees(math.atan2(place[1], place[0]))) > limit


def tilt_for(place):
    """Camera angle that shows the object's foot a little below the middle. 0 is level, down is negative."""
    down = math.degrees(math.atan2(LENS_Z, max(math.hypot(*place) - LENS_X, 0.01)))
    return math.radians(min(max(12 - down, LOWEST_TILT), 0))


def stage(ahead, last=0.33, faster=1.4):
    """How far to drive before looking again: never past `last` from the front, even if the tracks run fast."""
    return max(min(0.6 * ahead, ahead - last), 0.0) / faster


class ApproachObject(FaceObject):
    def __init__(self, name='approach_object', low=False):
        super().__init__(name, approach=True)
        def param(name, value): return self.declare_parameter(name, value).value
        self.distance = param('distance', 0.09)        # m from the sensor to the object at the end
        self.low = param('low', low)                   # also things that the ultrasonic sensor looks over
        self.low_distance = param('low_distance', 0.055)  # m, for those
        self.soft = param('soft', False)               # the ultrasonic sensor doesn't hear it, but it is tall
        self.unseen = self.is_low = False
        self.tolerance = math.radians(param('rough_tolerance', 14.0))  # it steers while driving
        self.drive_speed = param('drive_speed', 0.25)  # m/s
        self.agree = param('agree', 0.08)              # m between what the camera and the ultrasonic sensor say
        self.pushes = param('pushes', 40)
        self.x, self.ranges, self.turns = None, [], []
        self.halted_at = self.settled_at = 0.0
        self.width = self.height = None  # m, from the last look
        self.colour = None
        self.alike, self.no_side = [], 0  # patches of its colour, and how often they didn't help
        self.twist = 0.0  # radians that a push turns it by itself
        self.push_travel, self.push_turn = PUSH_TRAVEL, PUSH_TURN
        self.travels = [PUSH_TRAVEL]
        self.create_subscription(Range, '/ultrasonic/range', self.on_range, qos_profile_sensor_data)
        self.create_subscription(MarkerArray, '/objects/alike', self.on_alike, 5)
        self.ask_alike = self.create_publisher(ColorRGBA, '/objects/look_for', 1)
        self.astray = False  # the last drive went off course
        self.held = False  # by obstacle_stop
        self.create_subscription(Bool, '/drive/obstacle', self.on_held,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ask = self.create_publisher(Float32, '/drive/approach', 1)
        self.tilt = self.create_publisher(JointTrajectory, '/camera_tilt_controller/joint_trajectory', 1)

    def on_range(self, m):
        self.ranges = self.ranges[-4:] + [m.range]

    def on_alike(self, m):
        taken = Time.from_msg(m.markers[0].header.stamp).nanoseconds * 1e-9 if m.markers else 0.0
        self.alike.append((taken, [(o.pose.position.x, o.pose.position.y, o.scale.x) for o in m.markers]))

    def on_held(self, m):
        self.held = m.data

    def on_odom(self, m):
        super().on_odom(m)
        self.x = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.turns = self.turns[-9:] + [self.odom]  # of the last 0.2 s

    def send_forward(self, speed, rate=0.0):
        m = self.message()
        m.twist.linear.x, m.twist.angular.z = float(speed), float(rate)
        self.cmd.publish(m)

    def travelled(self, metres, seconds):
        self.travels.append(metres / seconds)
        self.push_travel = usual(self.travels)

    def measure(self, place):
        """Note what the last look says about the thing here. The nearest look is the most exact, and comes last."""
        # Another marker for the same thing may know its height and colour.
        self.width = self.widths.get(same_place(place, self.widths, 0.04), self.width)
        self.height = self.heights.get(same_place(place, self.heights, 0.04), self.height)
        self.colour = self.colours.get(same_place(place, self.colours, 0.04), self.colour)

    def halt(self):
        for _ in range(5):
            self.send(0.0)
            time.sleep(0.01)
        self.halted_at = time.monotonic()

    def settle(self, longest=1.0):
        """Wait until the robot has rolled out, as far as the gyro and the ultrasonic sensor can tell."""
        self.wait(0.3)
        self.ranges, self.turns = [], []
        while time.monotonic() < self.halted_at + longest and not is_still(self.turns, self.ranges):
            rclpy.spin_once(self, timeout_sec=0.02)
        self.settled_at = time.monotonic()

    def range_now(self):
        """The middle of 5 readings, or None. After settle() some of them are already there."""
        if time.monotonic() - self.settled_at > 0.05:
            self.ranges = []
        until = time.monotonic() + 2
        while len(self.ranges) < 5 and time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.05)
        middle = sorted(self.ranges)[len(self.ranges) // 2] if len(self.ranges) == 5 else None
        return middle if middle is not None and math.isfinite(middle) else None

    def move(self, publisher, joints, seconds=1.5):
        point = JointTrajectoryPoint(positions=[float(v) for v in joints.values()],
                                     time_from_start=Duration(seconds=seconds).to_msg())
        publisher.publish(JointTrajectory(joint_names=list(joints), points=[point]))
        self.wait(seconds + 0.3)

    def look_at(self, place, patience=8.0, reach=0.15):
        self.aim_camera(tilt_for(place), 0.6)
        return self.look(place, patience, reach)

    def check_side(self, place, patience=1.5):
        """Too close for the camera to see its foot, but by its colour it still sees the direction. Returns the place with
        what two pictures say about its side, or unchanged."""
        if self.colour is None or self.width is None or self.no_side >= 2:
            return place
        self.aim_camera(tilt_for(place), 0.3)
        begin = self.get_clock().now().nanoseconds * 1e-9
        self.alike, sides, until = [], [], time.monotonic() + patience
        while time.monotonic() < until:
            self.ask_alike.publish(self.colour)
            self.wait(0.05)
            while self.alike:
                taken, spots = self.alike.pop(0)
                side = side_at(spots, place, self.width, self.pan) if taken >= begin else None
                if side is not None:
                    sides = sides[-1:] + [side]
            if len(sides) == 2 and abs(sides[0] - sides[1]) < 0.008:
                self.no_side = 0
                self.get_logger().debug(f'by its colour {sum(sides) * 50:+.1f} cm to the left, not {place[1] * 100:+.1f}')
                return place[0], sum(sides) / 2
        self.no_side += 1
        self.get_logger().debug('its colour does not show the side')
        return place

    def aim_camera(self, tilt, seconds):
        if abs(self.joints.get('camera_tilt_joint', math.inf) - tilt) > math.radians(1):
            self.move(self.tilt, {'camera_tilt_joint': tilt}, seconds)

    def drive(self, metres, place):
        """Drive towards a place by the odometry, which can be a third short, or until the obstacle stop holds it.
        Returns where the place should be seen now."""
        begin, at, yaw = time.monotonic(), self.x, self.odom
        aim = yaw + math.atan2(place[1], place[0])
        moved_at, last, self.astray = begin, at, False
        try:
            while time.monotonic() < begin + 2 + 2 * metres / self.drive_speed:
                self.send_forward(self.drive_speed, max(min(2.5 * wrap(aim - self.odom), 0.6), -0.6))
                self.wait(0.04)
                now = time.monotonic()
                self.astray = off_course(wrap(aim - self.odom), wrap(aim - yaw))
                if now - self.odom_at > 0.5 or math.dist(self.x, at) >= metres or self.astray:
                    break
                if math.dist(self.x, last) > 0.005:
                    moved_at, last = now, self.x
                if now - moved_at > 0.7:
                    break
        finally:
            self.halt()
        self.settle()
        gone, angle = 1.2 * math.dist(self.x, at), wrap(self.odom - yaw)
        self.astray = self.astray or off_course(wrap(aim - self.odom), wrap(aim - yaw))  # it turns on while it rolls out
        self.get_logger().debug(f'drove about {gone * 100:.0f} cm, heading {math.degrees(wrap(self.odom - aim)):+.1f} off')
        return turned((place[0] - gone * math.cos(angle / 2), place[1] - gone * math.sin(angle / 2)), angle)

    def drive_close(self, place, seen):
        """Drive up to what the ultrasonic sensor confirmed, until obstacle_stop holds the robot about 20 cm before it.
        Stops if the sensor loses it. seen: the distance now. Returns where the place should be seen afterwards."""
        begin, at, yaw = time.monotonic(), self.x, self.odom
        aim = yaw + math.atan2(place[1], place[0])
        moved_at, last, lost, self.astray = begin, at, False, False
        self.held = False  # what it said before this drive doesn't count
        try:
            while time.monotonic() < begin + 2 + 2 * seen / self.drive_speed:
                self.ask.publish(Float32(data=float(self.distance)))
                self.send_forward(self.drive_speed, max(min(2.5 * wrap(aim - self.odom), 0.6), -0.6))
                self.wait(0.04)
                now, gone = time.monotonic(), math.dist(self.x, at)
                lost = self.ranges and min(self.ranges[-3:]) > seen - 0.7 * gone + 0.1
                self.astray = off_course(wrap(aim - self.odom), wrap(aim - yaw))
                if now - self.odom_at > 0.5 or gone >= seen or lost or self.held or self.astray:
                    break
                if math.dist(self.x, last) > 0.005:
                    moved_at, last = now, self.x
                if now - moved_at > 0.5:
                    break
        finally:
            self.halt()
        self.settle()
        gone, angle = 1.2 * math.dist(self.x, at), wrap(self.odom - yaw)
        self.astray = self.astray or off_course(wrap(aim - self.odom), wrap(aim - yaw))  # it turns on while it rolls out
        left = self.range_now()
        self.get_logger().debug(f'drove {gone * 100:.0f} cm, heading {math.degrees(wrap(self.odom - aim)):+.1f} off, '
                                f'sensor {seen:.2f} to {left}' + (', lost it' if lost else ''))
        if left is not None and left < seen - 0.5 * gone:  # more exact than the odometry
            gone = seen - left
        return after_drive((seen + FRONT, place[1]), yaw, at, self.x, gone, angle)

    def push(self, seconds, aim):
        """One push, at most this long, turning a little towards aim (radians to the left) and against the twist
        that the last pushes had by themselves. Returns how far it turned the robot."""
        self.wait(self.halted_at + REST - time.monotonic())  # or obstacle_stop would cut the push short
        begin, yaw = time.monotonic(), self.odom
        share = seconds / TURN_TIME  # a longer push also turns further
        rate = push_rate(aim, self.twist, self.push_turn * share)
        try:
            while time.monotonic() < begin + seconds:
                self.ask.publish(Float32(data=float(self.low_distance if self.is_low else self.distance)))
                self.send_forward(0.2, rate)
                self.wait(0.02)
        finally:
            self.halt()
        self.settle()
        angle = wrap(self.odom - yaw)
        if abs(rate) * share >= 0.08:  # a long push turns it at a lower rate
            self.push_turn = learned(self.push_turn, (angle - self.twist) / rate / share, 0.1, 0.6)
        self.twist = learned(self.twist, angle - rate * self.push_turn * share, -0.06, 0.06)
        self.get_logger().debug(f'push {seconds:.2f} s at {rate:+.2f} rad/s turned it {math.degrees(angle):+.1f}')
        return angle

    def back_off(self, metres, place):
        """Reverse by about this much. Returns where the place should be seen now."""
        begin, at, yaw = time.monotonic(), self.x, self.odom
        try:
            while time.monotonic() < begin + 2 and math.dist(self.x, at) < metres:
                self.send_forward(-0.2, max(min(2.5 * wrap(yaw - self.odom), 0.6), -0.6))
                self.wait(0.04)
        finally:
            self.halt()
        self.settle()
        return turned((place[0] + 1.2 * math.dist(self.x, at), place[1]), wrap(self.odom - yaw))

    def prepare(self):
        """Raise the arm out of the way, slowly, and look at the floor straight ahead."""
        self.get_logger().info('raising the arm, unless it is up already')
        up = {'shoulder_lift_joint': math.radians(29), 'wrist_flex_joint': math.radians(30)}
        way = max(abs(angle - self.joints.get(j, 0.0)) for j, angle in up.items())
        if way > math.radians(1):
            self.move(self.arm, up, max(way / 0.7, 0.5))
        self.aim_camera(START_TILT, 1.0)
        return abs(self.pan) < 0.02 or self.swing(0.0)

    def in_view(self, place):
        """Whether the tracks point well enough at it to drive on, with the arm and the camera where they are. The arm only
        has to point at it at the end."""
        return (abs(math.atan2(place[1], place[0])) <= self.tolerance
                and abs(pan_to(place) - self.pan) <= math.radians(12))

    def drive_up(self):
        """Returns the object's place in front of the robot at the end, or None if it didn't get there."""
        log = self.get_logger()
        place = self.start()
        if place is None:
            return None
        confirmed, astray = False, 0
        for _ in range(8):
            if self.low and math.hypot(*place) - FRONT < 0.42:
                # Turning during the last pushes would change the distance behind it, which measures them.
                self.tolerance = min(self.tolerance, math.radians(10))
            if not self.in_view(place):
                place = self.face(place)
                if place is None:
                    return None
            ahead, seen = place[0] - FRONT, self.range_now()
            log.info(f'{ahead * 100:.0f} cm in front by the camera, '
                     + ('nothing' if seen is None else f'{seen * 100:.0f} cm') + ' by the ultrasonic sensor')
            if seen is not None and seen < ahead - self.agree - 0.05 * ahead:
                log.error('something else is in the way')
                return None
            if seen is not None and confirms(seen, ahead, self.agree):
                confirmed = True
            else:
                seen = None
            self.measure(place)
            if ahead < (0.36 if seen is not None else 0.42):  # from here on obstacle_stop would hold it
                break
            # Without the sensor only in stages: the tracks can roll a third further or shorter than the odometry says.
            place = self.drive_close(place, seen) if seen is not None else self.drive(stage(ahead) if ahead > 0.45 else (ahead - 0.24) / 1.4, place)
            astray += self.astray
            if self.astray:
                log.info("it went off course: a track didn't follow")
                if astray >= 2:
                    log.error('off course again: is a track blocked?')
                    return None
            expected, near = place, self.range_now() if seen is not None else None
            sure = near is not None and abs(near - (place[0] - FRONT)) < 0.03 and in_beam(place)
            if sure and near < LAST_LOOK[0]:  # its foot is below the picture
                place = None
            else:
                place = self.look_at(place, patience=3.0 if sure else 8.0, reach=0.1 if sure else 0.25)
            if place is None and sure:  # up close the camera can fail, in the robot's own shadow for example
                log.info(f'going on by the ultrasonic sensor: {near * 100:.0f} cm')
                place, seen = self.check_side((near + FRONT, expected[1])), near
                break
            if place is None:
                log.error('lost it')
                return None
        # The sensor sees a low thing from afar and looks over it from near.
        self.unseen = self.low and (self.soft or seen is None and (not confirmed or in_beam(place)))
        self.is_low = is_it_low(self.unseen, self.height, self.soft)
        if seen is None and not self.unseen and (not confirmed or in_beam(place)):
            log.error("the ultrasonic sensor doesn't see it: not going closer")
            return None
        if self.unseen:
            log.info("the ultrasonic sensor doesn't see it: going on by the camera, as for a "
                     + ('low' if self.is_low else 'tall') + ' thing')
        distance = self.low_distance if self.is_low else self.distance
        if seen is not None:  # more exact than the camera, and the pushes are measured with it
            place = (seen + FRONT, place[1])
        blind, moved, again_from_afar, boost = False, [], 2, 1.0
        heard = False  # by the ultrasonic sensor during the pushes, even if not before
        behind = seen if seen is not None else self.range_now()  # what the sensor sees over a low thing
        for _ in range(self.pushes):
            ahead = place[0] - FRONT
            if ahead <= distance + 0.015:
                if not blind or self.unseen and not heard or not again_from_afar:
                    break
                # Only reckoned, and the gripper needs it within a centimetre.
                again_from_afar -= 1
                log.info('not sure of the last push: backing up to look again')
                place = self.look_at(self.back_off(0.12, place), patience=4.0, reach=0.2)
                if place is None:
                    log.error('lost it: stopping here')
                    return None
                behind, moved, blind, boost = self.range_now(), [], False, 1.0
                continue
            # One more look from as near as possible, so that little is left to reckoning.
            goal = LAST_LOOK[0] + 0.01 if self.unseen and ahead > LAST_LOOK[0] + 0.03 else distance
            seconds = push_seconds(ahead - goal, self.push_travel, boost, 0.0 if seen is None or self.unseen else SPARE)
            before_push = place
            angle = self.push(seconds, math.atan2(place[1], place[0]))
            place = turned((place[0] - self.push_travel * seconds, place[1]), angle)  # about
            seen = self.range_now()
            rolled = behind - seen if self.unseen and None not in (behind, seen) else None
            if rolled is not None and not (-0.01 < rolled < 0.12 and abs(angle) < 0.15):
                rolled = None  # it sees something else now
            behind = seen
            if rolled is not None:
                place = turned((before_push[0] - rolled, before_push[1]), angle)
                self.travelled(max(rolled, 0.0), seconds)
            if rolled is not None and not heard:
                seen = None  # it still sees what is behind the thing
            elif seen is not None and is_it(seen, ahead, place[0] - FRONT, seconds):
                place = (seen + FRONT, place[1])
                self.travelled(ahead - seen, seconds)
                heard = heard or not self.is_low  # it looks over low things from near
            elif seen is not None and seen + FRONT < place[0]:
                log.error('something else is in the way')
                return None
            else:
                seen = None
            moved.append(ahead - (place[0] - FRONT))
            boost = min(1.5 * boost, 4.0) if moved[-1] < 0.004 else 1.0  # it didn't get going
            if len(moved) >= 8 and sum(moved[-8:]) < 0.01:
                log.error("the pushes don't move it")
                return None
            before, ahead, again = ahead, place[0] - FRONT, None
            if LAST_LOOK[0] < ahead < LAST_LOOK[1] or (seen is None and ahead > LAST_LOOK[0]):
                again = self.look_at(place, patience=3.0)  # aim again, as the pushes also twist the robot
            if again is not None:
                self.measure(again)
                if seen is None and rolled is None and not blind:
                    self.travelled(before - again[0] + FRONT, seconds)
                place = (again[0] if seen is None else place[0], again[1])
            elif seen is None and (ahead > LAST_LOOK[0] + 0.04 if self.unseen else blind or ahead > LAST_LOOK[0]):
                if not again_from_afar:
                    log.error('lost it: stopping here')
                    return None
                again_from_afar -= 1
                log.info('lost it: backing up to look again')
                place = self.look_at(self.back_off(0.12, place), patience=4.0, reach=0.2)
                if place is None:
                    log.error("it isn't there any more")
                    return None
                behind, moved, blind, boost = self.range_now(), [], False, 1.0
                continue
            if again is None and ahead <= LAST_LOOK[0] + 0.01:
                place = self.check_side(place)
            blind = again is None and seen is None
            log.info(f'{(place[0] - FRONT) * 100:.1f} cm left, {place[1] * 100:+.1f} cm to the left, by '
                     + ('the ultrasonic sensor' if seen is not None else ('the distance behind it' if rolled is not None else 'reckoning') if blind else 'the camera'))
            if self.unseen and again is not None and again_from_afar and is_askew(place):
                again_from_afar -= 1
                log.info('not pointing at it: backing up to line up again')
                place = self.look_at(self.back_off(0.08, place), patience=4.0)
                if place is None:
                    log.error('lost it: stopping here')
                    return None
                behind, moved = self.range_now(), []
        else:
            log.error('not there after the last push')
            return None
        log.info(f'there: {(place[0] - FRONT) * 100:.1f} cm in front, {abs(place[1]) * 100:.1f} cm '
                 + ('left' if place[1] > 0 else 'right'))
        return place if self.swing(max(min(pan_to(place), 0.95), -0.95)) else None

    def run(self):
        return self.drive_up() is not None


def main():
    rclpy.init()
    node = ApproachObject()
    try:
        return 0 if node.run() else 1
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 1


if __name__ == '__main__':
    sys.exit(main())

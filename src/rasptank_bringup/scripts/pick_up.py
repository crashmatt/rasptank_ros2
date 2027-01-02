#!/usr/bin/env python3
"""Drive up to the nearest object, grip it and lift it. THIS DRIVES THE TRACKS AND MOVES THE WHOLE ARM.

    ros2 run rasptank_bringup pick_up.py                              # the nearest object
    ros2 run rasptank_bringup pick_up.py --ros-args -p what:=green

For things up to 3 cm wide and 4 to 12 cm high. It drives up like approach_object.py, with the arm up so that the camera
sees the floor, and lowers the open gripper just in front of the object. It moves it forward around the object, closes
and lifts. Low things are gripped 2 cm above the floor, with the gripper pointing down. Things that the ultrasonic
sensor sees are gripped at 5 cm or higher, so that the back of the gripper stays clear of them.
Then it REVERSES ABOUT 20 CM and checks with the camera that nothing of the object's colour is on the floor there,
standing or lying. If the object still stands, it tries again. If it lies there, it gives up.
Nothing measures the force: it closes 18 mm further than the object's width (squeeze:=0.018), as the gripper has slack:
with 8 mm, a cardboard box slipped out, and with 14 mm it slid a little. Ctrl+C stops it where it is.
"""
import math
import sys
import time

import rclpy
from trajectory_msgs.msg import JointTrajectory

from approach_object import ApproachObject, FRONT, LOWEST_TILT
from face_object import PAN_X, pan_to, same_place

# m, from the URDF. Everything is in the arm's own plane: r ahead of the base's axis, z above the floor.
SHOULDER_Z, UPPER_ARM, RISE = 0.196, 0.120, 0.012
PALM = 0.058                                                  # wrist to the pivots of the gripper's links
CRANK, CRANK_ANGLE, CRANK_Y, PAD = 0.0242, 44, 0.0103, 0.015  # m, degrees, m, m
FINGER = 0.0745
SHOULDER, WRIST = (-91, 29), (-17, 38)                        # degrees
OPEN, SHUT = 40, -45


def tool_length(gripper):
    """Wrist to fingertips. The fingers move back as they open."""
    return PALM + CRANK * math.sin(math.radians(CRANK_ANGLE - gripper)) + FINGER


def gap(gripper):
    """m between the pads."""
    return max(2 * (CRANK_Y + CRANK * math.cos(math.radians(CRANK_ANGLE - gripper)) - PAD), 0.0)


def close_for(width, squeeze=0.018):
    """The gripper's angle for holding something of this width."""
    wanted = max(width - squeeze, 0.0)
    return next((g for g in range(SHUT, OPEN) if gap(g) >= wanted and gap(g) > 0), OPEN)


def hand(shoulder, wrist, length):
    """(r, z) of a point this far along the gripper."""
    arm = math.radians(50 + shoulder)
    down = math.radians(50 + shoulder - 94 + wrist)
    return (UPPER_ARM * math.cos(arm) + length * math.cos(down) - RISE * math.sin(down),
            SHOULDER_Z + UPPER_ARM * math.sin(arm) + length * math.sin(down) + RISE * math.cos(down))


def reach(r, z, length):
    """(shoulder, wrist) in degrees that put the fingertips at r, z, or None if they can't get there."""
    tool, bend = math.hypot(length, RISE), math.atan2(RISE, length)
    z -= SHOULDER_Z
    cos_elbow = (r * r + z * z - UPPER_ARM ** 2 - tool ** 2) / (2 * UPPER_ARM * tool)
    if abs(cos_elbow) > 1:
        return None
    elbow = -math.acos(cos_elbow)  # the gripper always bends down from the upper arm
    arm = math.atan2(z, r) - math.atan2(tool * math.sin(elbow), UPPER_ARM + tool * math.cos(elbow))
    shoulder, wrist = math.degrees(arm) - 50, math.degrees(elbow - bend) + 94
    if not (SHOULDER[0] <= shoulder <= SHOULDER[1] and WRIST[0] <= wrist <= WRIST[1]):
        return None
    return shoulder, wrist


TALL, LOW = (0.05, 0.055, 0.06, 0.065, 0.07, 0.075, 0.08), (0.02, 0.025, 0.03, 0.035)  # m, where to grip


def plan(near, width, low=False, beyond=0.008, steps=6):
    """(down, forward), lists of (shoulder, wrist): the fingertips come straight down just before the object, and then
    move around it. near is r of its near side. None if it is out of reach."""
    length = tool_length(OPEN)
    first, last = near - (0.02 if low else 0.025), near + width / 2 + beyond
    for z in LOW if low else TALL:
        forward = [reach(first + (last - first) * i / steps, z, length) for i in range(steps + 1)]
        # The back of the gripper must not touch the top of a tall thing.
        if all(forward) and not low:
            backs = [hand(*pose, PALM + 0.017) for pose in forward]
            if any(r > near and up < 0.12 for r, up in backs):
                continue
        above = [reach(first, z + 0.01 * i, length) for i in range(1, 11)]
        above = above[:above.index(None)] if None in above else above
        if all(forward) and above:
            return above[::-1], forward
    return None


def has_fallen(height, before):
    """A thing that lies pointing at the camera looks upright, but less high than it stood before. In m, or None."""
    return None not in (height, before) and height < 0.75 * before


class PickUp(ApproachObject):
    def __init__(self):
        super().__init__('pick_up', low=True)
        self.attempts = self.declare_parameter('attempts', 2).value
        self.widest = self.declare_parameter('widest', 0.032).value  # m
        self.squeeze = self.declare_parameter('squeeze', 0.018).value  # m, how much further to close than its width
        self.gripper = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 1)

    def left_behind(self, place, patience=4.0):
        """The nearest thing of the object's colour around place, [] if there is none, None if the camera can't tell."""
        if self.colour is None:
            return None
        self.move(self.tilt, {'camera_tilt_joint': math.radians(LOWEST_TILT)}, 0.6)
        self.wait(0.7)  # pictures from before are still on their way
        self.alike, answers, until = [], [], time.monotonic() + patience
        while time.monotonic() < until and len(answers) < 5:
            self.ask_alike.publish(self.colour)
            self.wait(0.1)
            answers += [[spot[:2] for spot in spots] for _, spots in self.alike]
            self.alike = []
        answers = answers[1:]  # the first may be for an older picture
        near = [min((p for p in a if math.dist(p, place) < 0.3), key=lambda p: math.hypot(*p), default=None)
                for a in answers]
        there = [p for p in near if p]
        if not near:
            return None
        return there[-1] if 2 * len(there) > len(near) else []

    def plan_from(self, place):
        """(place, plan), after backing up a little if it stands too close for the arm. The plan can be None."""
        for tries in range(3):
            near = math.hypot(place[0] - PAN_X, place[1])
            way = plan(near, self.width, self.is_low)
            if way or tries == 2 or not plan(near + 0.03, self.width, self.is_low):
                break
            self.get_logger().info(f'{(place[0] - FRONT) * 100:.1f} cm in front is too close: backing up a little')
            place = self.back_off(0.02, place)
            seen = self.range_now()
            if not self.unseen and seen is not None and abs(seen + FRONT - place[0]) < 0.05:
                place = (seen + FRONT, place[1])
            place = self.check_side(place)
            if not self.swing(max(min(pan_to(place), 0.95), -0.95)):
                return place, None
        return place, way

    def arm_to(self, shoulder, wrist, seconds):
        self.move(self.arm, {'shoulder_lift_joint': math.radians(shoulder), 'wrist_flex_joint': math.radians(wrist)},
                  seconds)

    def grip(self, angle, seconds=1.0):
        self.move(self.gripper, {'gripper_joint': math.radians(angle)}, seconds)

    def carry_up(self):
        self.arm_to(SHOULDER[1], 30, 2.5)

    def run(self):
        for left in reversed(range(self.attempts)):
            done = self.attempt()
            if done is not None:
                return done
            self.grip(OPEN)
            self.get_logger().info('missed it' + (', trying again' if left else ''))
        return False

    def attempt(self):
        """True: lifted it. False: it can't. None: it missed."""
        log = self.get_logger()
        place = self.drive_up()
        if place is None:
            return False
        if self.width is None:
            log.error("the camera didn't see its foot from close by, so its width isn't known")
            return False
        if self.width > self.widest:
            log.error(f'{self.width * 1000:.0f} mm wide is too much for the gripper')
            return False
        place, way = self.plan_from(place)
        if way is None:
            log.error(f'{(place[0] - FRONT) * 100:.1f} cm in front is out of reach')
            return False
        down, forward = way
        log.info(f'{self.width * 1000:.0f} mm wide: lowering the gripper')
        self.grip(OPEN)
        # The wrist first: then the fingertips come down on an arc that ends just before the object.
        self.arm_to(SHOULDER[1], down[0][1], 1.5)
        self.arm_to(*down[0], 2.5)
        for pose in down[1:] + forward:
            self.arm_to(*pose, 0.3)
        log.info('gripping')
        self.grip(close_for(self.width, self.squeeze), 1.5)
        self.arm_to(forward[-1][0] + 25, forward[-1][1], 2.0)
        self.carry_up()
        seen = None if self.unseen else self.range_now()
        pushed = seen is not None and seen < place[0] - FRONT + 0.15  # it stands there, perhaps pushed ahead
        place = self.back_off(0.17, place)
        found = self.look_at(place, patience=3.0)
        height = self.heights.get(same_place(found, self.heights, 0.04)) if found else None
        fallen = has_fallen(height, self.height)
        log.debug(f'found {found}, height {height}, before {self.height}, sensor {seen}')
        if found is not None and not fallen:
            return None
        lies = found if fallen else self.left_behind(place)
        if pushed and not fallen and lies != []:  # otherwise the sensor sees something else that stood behind it
            return None
        if lies:
            log.error(f'it fell over: it lies about {(lies[0] - FRONT) * 100:.0f} cm in front')
            return False
        log.info('lifted it' + (", but the camera can't tell if it lies on the floor" if lies is None
                                else ': the camera sees nothing left on the floor'))
        return True


def main():
    rclpy.init()
    node = PickUp()
    try:
        return 0 if node.run() else 1
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 1


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Drive up to the nearest object, grip it and lift it. THIS DRIVES THE TRACKS AND MOVES THE WHOLE ARM.

    ros2 run rasptank_bringup pick_up.py                              # the nearest object
    ros2 run rasptank_bringup pick_up.py --ros-args -p what:=green

For upright things up to 3 cm wide and 9 to 12 cm high: the gripper opens to 39 mm, and the ultrasonic sensor
looks over anything lower. It drives up like approach_object.py, lowers the open gripper just before the object, moves
it forward around the object, closes and lifts. The ultrasonic sensor then tells whether the object is gone from the
floor. Nothing measures the force: it closes 8 mm further than the object's width. Ctrl+C stops it where it is.
"""
import math
import sys

import rclpy
from trajectory_msgs.msg import JointTrajectory

from approach_object import ApproachObject, FRONT
from face_object import PAN_X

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


def close_for(width, squeeze=0.008):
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


def plan(near, width, heights=(0.065, 0.070, 0.060, 0.075, 0.080), before=0.02, beyond=0.008, steps=6):
    """[(shoulder, wrist)]: first with the fingertips just before the object, then around it. near is r of its near
    side. The real fingertips were measured 8 mm higher than calculated. None if it is out of reach."""
    length = tool_length(OPEN)
    first, last = near - before, near + width / 2 + beyond
    for z in heights:
        way = [reach(first + (last - first) * i / steps, z, length) for i in range(steps + 1)]
        if all(way):
            return way
    return None


class PickUp(ApproachObject):
    def __init__(self):
        super().__init__('pick_up')
        self.widest = self.declare_parameter('widest', 0.032).value  # m
        self.gripper = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 1)

    def arm_to(self, shoulder, wrist, seconds):
        self.move(self.arm, {'shoulder_lift_joint': math.radians(shoulder), 'wrist_flex_joint': math.radians(wrist)},
                  seconds)

    def grip(self, angle, seconds=1.0):
        self.move(self.gripper, {'gripper_joint': math.radians(angle)}, seconds)

    def run(self):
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
        near = math.hypot(place[0] - PAN_X, place[1])
        way = plan(near, self.width)
        if way is None:
            log.error(f'{(near + PAN_X - FRONT) * 100:.1f} cm in front is out of reach')
            return False
        log.info(f'{self.width * 1000:.0f} mm wide: lowering the gripper')
        self.grip(OPEN)
        # Folded first, so that the gripper comes down close to the robot.
        self.arm_to(SHOULDER[1], WRIST[0], 1.5)
        self.arm_to(way[0][0], WRIST[0], 2.5)
        self.arm_to(*way[0], 1.0)
        for pose in way[1:]:
            self.arm_to(*pose, 0.4)
        angle = close_for(self.width)
        log.info('gripping')
        self.grip(angle, 1.5)
        self.arm_to(way[-1][0] + 25, way[-1][1], 2.0)
        self.arm_to(SHOULDER[1], 30, 2.5)
        left = self.range_now()
        if left is not None and left < place[0] - FRONT + 0.08:
            log.error(f'missed it: something is still {left * 100:.0f} cm in front')
            self.grip(OPEN)
            return False
        log.info('lifted it')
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

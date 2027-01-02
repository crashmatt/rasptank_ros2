#!/usr/bin/env python3
"""Find objects with the camera, and where on the floor they stand.

  ros2 run rasptank_bringup find_objects.py --ros-args --params-file FILE   settings: config/find_objects.yaml

Three ways, chosen with the parameter method (floor, narrow, colour, or both for floor and colour):
  floor    learns what the floor looks like from the bottom of the picture, and finds what stands on it
  narrow   finds upright things the gripper could hold, by their difference from what is left and right of them
  colour   looks for the colours in the settings

Publishes /objects (visualization_msgs/MarkerArray), one marker per object, in base_footprint: x ahead, y left.
The position is the point where the object's near side touches the floor. ns is "object", "narrow" or the colour,
scale the size. The floor search doesn't know the height, narrow and colour measure it.
Colours in the markers are the real ones if they aren't see-through.
Asked on /objects/look_for (std_msgs/ColorRGBA, for one second), it publishes on /objects/alike where there is anything
of that colour on the floor, also lying. It stays silent if the floor looks too much like it.
Publishes /objects/image/compressed, the picture with the objects drawn in, when somebody watches it.
It assumes a flat floor. Objects whose foot is outside the picture are not reported.
"""
from collections import deque
from functools import lru_cache
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

FLOOR = 'base_footprint'
DRAW = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 60, 0), 'yellow': (0, 220, 255)}


def find_blobs(bgr, colours, min_area):
    """[(colour, x, y, w, h)] in pixels. A colour is [lowest hue, highest hue, least saturation, least value];
    red goes round the end, for example 170 to 8."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    out = []
    for name, (h0, h1, s, v) in colours.items():
        parts = [(h0, h1)] if h0 <= h1 else [(h0, 179), (0, h1)]
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for a, b in parts:
            mask |= cv2.inRange(hsv, (a, s, v), (b, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        _, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        out += [(name, *(int(q) for q in b[:4])) for b in stats[1:] if b[4] >= min_area]
    return out


def to_lab(bgr):
    """Smoothed Lab colours: lightness 0 to 255, a (green to red) and b (blue to yellow) around 0."""
    lab = cv2.cvtColor(cv2.GaussianBlur(cv2.medianBlur(bgr, 5), (0, 0), 1.2), cv2.COLOR_BGR2LAB).astype(np.float32)
    lab[..., 1:] -= 128
    return lab


@lru_cache(maxsize=2)
def tint_terms(height, width):
    """For a tint that changes smoothly over the picture: 1, x, y, x^2, xy, y^2 for every pixel."""
    y, x = np.mgrid[0:height, 0:width].astype(np.float32)
    x, y = x / width - 0.5, y / height - 0.75
    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], axis=2)


def learn_floor(lab, strip, min_share=0.08):
    """The kinds of floor along the bottom of the picture, such as wood and a rug: [(lightness, a, b)]. These are
    pictures, because the lens and the light change the colour of the same floor gradually from place to place."""
    pixels = lab[-strip:, ::3].reshape(-1, 3)
    cv2.setRNGSeed(1)
    _, label, centre = cv2.kmeans(pixels, 4, None, (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 15, 1.0),
                                  2, cv2.KMEANS_PP_CENTERS)
    share = np.bincount(label.ravel(), minlength=4) / len(pixels)
    # The brightest first: a darker kind may just be the shadow on it.
    order = [i for i in np.argsort(-centre[:, 0]) if share[i] >= min_share]
    height, width = lab.shape[:2]
    # Every third pixel of the lower half is enough to learn from.
    few = (slice(height // 2, None, 3), slice(None, None, 3))
    terms = tint_terms(height, width)
    some, t_some = lab[few], terms[few]
    row = np.arange(height // 2, height, 3)[:, None]
    kinds = []
    for i in order:
        light, a, b = centre[i]
        if kinds and is_floor(centre[i].reshape(1, 1, 3), [[v[-strip:].mean() for v in k] for k in kinds])[0, 0]:
            continue
        first = light
        # From the near floor outwards, so that another light farther away doesn't tint it.
        for reach, top in ((14.0, 0.8), (9.0, 0.7), (6.0, 0.6), (5.0, 0.5), (5.0, 0.5), (5.0, 0.5), (5.0, 0.5)):
            like = ((row >= top * height) & (abs(some[..., 1] - a) < reach)
                    & (abs(some[..., 2] - b) < min(1.6 * reach, 15))
                    & (some[..., 0] > 0.75 * light) & (some[..., 0] < 1.35 * light))
            t = t_some[like]
            keep = np.diag([0, 1, 1, 1, 1, 1]).astype(np.float32) * 0.01 * max(len(t), 1)
            fit = np.linalg.solve(t.T @ t + keep + 1e-3 * np.eye(6), t.T @ some[like]).astype(np.float32)
            light, a, b = np.moveaxis(t_some @ fit, 2, 0)
            light = np.clip(light, 0.6 * first, 2.2 * first)
        light, a, b = np.moveaxis(terms @ fit, 2, 0)
        kinds.append((np.clip(light, 0.6 * first, 2.2 * first), a, b))
    return kinds


def is_floor(lab, kinds, tint=5.0, darkest=0.3, brightest=1.4):
    """Which pixels look like one of these floors, in light or in shadow. A shadow makes the floor darker and paler,
    and a little redder in lamp light, never greener."""
    out = np.zeros(lab.shape[:2], bool)
    for light, a, b in kinds:
        bright = lab[..., 0] / np.maximum(light, 1.0)
        paler = np.clip(bright, 0.05, 1.0) ** 0.7
        off_a, off_b = lab[..., 1] - a, lab[..., 2] - b * paler
        lit = (bright > 0.8) & (lab[..., 0] < np.maximum(brightest * light, light + 30)) & (abs(off_a) < 1.3 * tint) \
            & (abs(off_b) < 2 * tint)
        shadow = ((bright > darkest) & (lab[..., 0] > 20) & (bright <= 0.8) & (off_a > -0.6 * tint)
                  & (off_a < 1.6 * tint) & (off_b > -1.6 * tint) & (lab[..., 2] < np.maximum(b, 0) + tint))
        out |= lit | shadow
    return out


def more_floor(lab, kinds, other, floor_distance, focal, min_width=0.3):
    """Kinds of floor that only begin farther away: an area at least min_width (m) wide with nearly the colour of the
    known floor, such as where other light falls on it."""
    far = np.isfinite(floor_distance)
    mask = (other & far[:, None]).astype(np.uint8)
    count, label, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=4)
    out = []
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if w * floor_distance[y + h - 1] / focal < min_width or area < 0.25 * w * h:
            continue
        here = label == i
        light, a, b = np.median(lab[here], axis=0)
        for known in kinds:
            l0, a0, b0 = (np.median(v[here]) for v in known)
            if 0.6 < light / l0 < 1.3 and abs(a - a0) < 20 and abs(b - b0) < 9:
                out.append(tuple(np.full(other.shape, v, np.float32) for v in (light, a, b)))
                break
    return out


def find_standing(bgr, floor_distance, focal, min_height, strip=40, step=4, shrink=2):
    """Where the floor ends in each column: [(x, y)] in pixels, y is None if nothing stands there. floor_distance
    is the distance of the floor in each row, in m, infinite above the farthest one that counts. Works on a
    smaller picture, which is faster and less noisy."""
    lab = to_lab(cv2.resize(bgr, None, fx=1 / shrink, fy=1 / shrink, interpolation=cv2.INTER_AREA))
    floor_distance, focal = floor_distance[shrink - 1::shrink], focal / shrink
    kinds = learn_floor(lab, strip // shrink)
    other = ~is_floor(lab, kinds)
    more = more_floor(lab, kinds, other, floor_distance, focal)
    if more:
        other &= ~is_floor(lab, more)
    # Specks are noise.
    other = cv2.morphologyEx(other.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    height, width = other.shape
    count = np.vstack([np.zeros((1, width), int), np.cumsum(other, axis=0)])
    rows = np.flatnonzero(np.isfinite(floor_distance))
    # A cable or the edge of a rug is lower than an object: something must go on upwards for min_height.
    need = np.clip((focal * min_height / floor_distance[rows]).astype(int), 4, None)
    top = np.clip(rows + 1 - need, 0, None)
    stands = other[rows] & ((count[rows + 1] - count[top]) >= 0.85 * (rows + 1 - top)[:, None])
    feet = []
    for x in range(step // shrink // 2, width, step // shrink):
        hit = np.flatnonzero(stands[:, max(0, x - 1):x + 2].sum(1) >= 2)
        feet.append((x * shrink, (int(rows[hit[-1]]) + 1) * shrink - 1 if len(hit) else None))
    return feet


def without_sides(group, steep=1.5):
    """Without the ends that go steeply up: close by, the sides of a tall thing lean outwards in the picture."""
    a, b = 0, len(group) - 1
    while a < b and abs(group[a + 1][1] - group[a][1]) > steep * (group[a + 1][0] - group[a][0]):
        a += 1
    while b > a and abs(group[b][1] - group[b - 1][1]) > steep * (group[b][0] - group[b - 1][0]):
        b -= 1
    return group[a:b + 1]


def group_feet(feet, place, jump=0.06, min_width=0.018):
    """Neighbouring columns at the same distance make one object: [(floor point, width, feet)]."""
    groups, last = [], None
    for x, y in feet:
        spot = place(x, y + 0.5) if y is not None else None
        if spot is None:
            last = None
            continue
        far = np.hypot(*spot[:2])
        if last is None or abs(far - last) > max(jump, 0.08 * far):
            groups.append([])
        groups[-1].append((x, y, spot))
        last = far
    out = []

    def far_of(g):
        return np.median([np.hypot(*q[2][:2]) for q in g])

    for g in groups:
        # A handle or another part that hangs over the floor: narrower, farther, and touching a nearer thing.
        beside = [n for n in groups if len(n) > len(g) and far_of(n) < far_of(g)
                  and min(abs(n[0][0] - g[-1][0]), abs(g[0][0] - n[-1][0])) <= 12]
        if beside:
            continue
        g = without_sides(g)
        width = float(np.linalg.norm(g[-1][2] - g[0][2]))
        if len(g) < 3 or width < min_width:
            continue
        y = np.percentile([q[1] for q in g], 50)
        spot = place((g[0][0] + g[-1][0]) / 2, y + 0.5)
        if spot is not None:
            out.append((spot, width, [(q[0], q[1]) for q in g]))
    return out


def steady(spots, past, need=2):
    """Which of these places also had something in at least need of the past results. Noise comes and goes."""
    return [sum(any(np.hypot(*(s - q)) < 0.05 + 0.05 * far for q in old) for old in past) >= need for s, far in spots]


CLEAR = np.float32([30, 9, 13])  # differences in Lab that are clearly visible


SHARP = 1.0  # how clearly a thing differs from the floor just beside it


def differ(a, b):
    """How clearly two colours differ, 1 is clearly visible."""
    return float(abs((a - b) / CLEAR).max())


def colours(lab, rows, first, last):
    """The usual colour in these rows between first and last, just left of that, and just right of it."""
    width = lab.shape[1]
    middle = lab[rows, np.clip((first + last) // 2 + np.array([[-1], [0], [1]]), 0, width - 1)]
    left = lab[rows, np.clip(first - np.array([[3], [4]]), 0, width - 1)]
    right = lab[rows, np.clip(last + np.array([[3], [4]]), 0, width - 1)]
    return [np.median(q.reshape(-1, 3), axis=0) for q in (middle, left, right)]


def has_sharp_sides(lab, rows, first, last):
    """A patch of light fades out slowly: only a small part of its difference from the surroundings happens right at its
    edge. A thing in two colours can have a small part there too, but its edge is still clearly visible. first and last
    are the edges in each of the rows: a thing leans in the picture when the camera looks down at it from the side."""
    width = lab.shape[1]

    def line(x, *offsets):
        across = np.clip(x + np.array(offsets)[:, None], 0, width - 1)
        return np.median(lab[rows, across], axis=(0, 1))
    body = line((first + last) // 2, -1, 0, 1)
    for edge, side in ((first, -1), (last, 1)):
        step = differ(line(edge, 3 * side), line(edge, -3 * side))
        if step < 1.4 and step < 0.6 * max(differ(line(edge, 6 * side, 7 * side, 8 * side), body), 0.5):
            return False
    return True


def without_shadow(lab, part, x, y):
    """How many rows of an upright patch at x, y are the thing itself. The soft shadow just in front of its foot looks
    more like the floor beside it than like the thing."""
    h, w = part.shape
    body = np.median(lab[y:y + h, x:x + w][part], axis=0)
    for n in range(h, 2 * h // 3, -1):
        here = np.flatnonzero(part[n - 1])
        if len(here):
            line = lab[y + n - 1]
            colour = np.median(line[x + here], axis=0)
            beside = np.vstack([line[max(x + here[0] - 7, 0):max(x + here[0] - 3, 1)],
                                line[x + here[-1] + 4:x + here[-1] + 8]])
            floor = np.median(beside, axis=0)
            if np.linalg.norm((colour - body) / CLEAR) <= np.linalg.norm((colour - floor) / CLEAR):
                return n
    return h


def stands_out(bgr, distance, focal, widest=0.09, shrink=2):
    """(clear, lab). clear is how much each pixel differs from what is to its left and to its right within widest (m),
    1 is clearly visible. distance is that of the floor in each row, in m. A shadow or another floor is wider, so it
    doesn't count. lab is the smaller picture that it worked on."""
    small = cv2.resize(bgr, None, fx=1 / shrink, fy=1 / shrink, interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(cv2.GaussianBlur(cv2.medianBlur(small, 3), (0, 0), 0.8), cv2.COLOR_BGR2LAB).astype(np.float32)
    pixels = widest * focal / shrink / distance[shrink - 1::shrink]
    sizes = np.array([7, 11, 17, 25, 37, 55, 81, 121])
    nearest = abs(np.log(pixels[:, None] / sizes)).argmin(axis=1)
    out = np.zeros(lab.shape[:2], np.float32)
    for i in np.unique(nearest):
        rows = np.flatnonzero(nearest == i)
        rows = slice(rows[0], rows[-1] + 1)
        line = np.ones((1, sizes[i]), np.uint8)
        for channel, clear in enumerate(CLEAR):
            q = lab[rows, :, channel]
            brighter = q - cv2.morphologyEx(q, cv2.MORPH_OPEN, line)
            darker = cv2.morphologyEx(q, cv2.MORPH_CLOSE, line) - q
            out[rows] = np.maximum(out[rows], np.maximum(brighter, darker) / clear)
    return out, lab


def find_narrow(bgr, distance, focal, shrink=2):
    """Upright patches that stand out with sharp sides: [('narrow', x, y, w, h)] in pixels. Then again with only what
    stands out more: up close, the floor beside a thing can look a little different and would be taken for a part of it."""
    clear, lab = stands_out(bgr, distance, focal, shrink=shrink)
    out = upright(clear > 1, lab, shrink)
    for blob in upright(clear > 2.5, lab, shrink):
        _, x, _, w, _ = blob
        if all(x >= a + b or a >= x + w for _, a, _, b, _ in out):
            out.append(blob)
    return out


def upright(mask, lab, shrink):
    """The patches of this mask that are upright and have sharp sides."""
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, label, stats, _ = cv2.connectedComponentsWithStats(mask)
    height, width = mask.shape
    out = []
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if area < 15:
            continue
        part = label[y:y + h, x:x + w] == i
        # The widest run of tall columns: a shadow beside the foot is low.
        tall = part.sum(0) >= 0.5 * part.sum(0).max()
        ends = np.flatnonzero(np.diff(np.r_[0, tall.astype(int), 0]))
        a, b = max(zip(ends[::2], ends[1::2]), key=lambda q: q[1] - q[0])
        part, x, w = part[:, a:b], x + a, b - a
        rows = np.flatnonzero(part.sum(1) >= max(1, 0.4 * w))
        if not len(rows):
            continue
        part, y, h = part[rows[0]:rows[-1] + 1], y + rows[0], rows[-1] + 1 - rows[0]
        h = without_shadow(lab, part, x, y)
        part = part[:h]
        # Its foot must be in the picture.
        if y + h >= height - 2 or x <= 1 or x + w >= width - 1 or part.mean() < 0.5:
            continue
        full = np.flatnonzero(part.any(1))
        first, last = x + part[full].argmax(1), x + w - 1 - part[full, ::-1].argmax(1)
        body, *sides = colours(lab, y + full, first, last)
        if min(differ(body, side) for side in sides) < SHARP:
            continue
        lower = (full >= h // 3) & (full < max(h - 1, h // 3 + 1))
        if not lower.any() or not has_sharp_sides(lab, y + full[lower], first[lower], last[lower]):
            continue
        # Its upper part may stand out less from what is behind it: follow its colour upwards.
        left, right = int(np.median(first)), int(np.median(last))
        while y > 0:
            line, *sides = colours(lab, np.arange(max(y - 2, 0), y), left, right)
            if differ(line, body) > 0.8 or max(differ(line, side) for side in sides) < 0.7:
                break
            y, h = max(y - 2, 0), h + min(y, 2)
        # It may lean in the picture: its width is that of a typical row, its place that of its lowest quarter.
        wide = np.median(part[full].sum(1))
        middle = x + np.average(np.arange(w), weights=part[-(h // 4 + 1):].sum(0)) + 0.5
        out.append(('narrow', int(round(shrink * (middle - wide / 2))), int(shrink * y), int(round(shrink * wide)),
                    int(shrink * h)))
    return out


def colour_of(bgr, blob):
    """The usual colour of the middle of a blob."""
    _, x, y, w, h = blob
    part = bgr[y + h // 4:max(y + 3 * h // 4, y + h // 4 + 1), x + w // 3:max(x + 2 * w // 3, x + w // 3 + 1)]
    return np.median(part.reshape(-1, 3), axis=0)


def find_alike(bgr, colour, top=0, shrink=2):
    """Patches of this colour below the row top, standing or lying: [('alike', x, y, w, h)] in pixels. None if the floor
    is too much like it to tell. Brightness counts less, as it changes with the shadows."""
    small = cv2.resize(bgr, None, fx=1 / shrink, fy=1 / shrink, interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(cv2.medianBlur(small, 5), cv2.COLOR_BGR2LAB).astype(np.float32)[top // shrink:]
    wanted = cv2.cvtColor(np.uint8([[colour]]), cv2.COLOR_BGR2LAB).astype(np.float32)[0, 0]
    scale = CLEAR * (2, 1, 1)
    floor = np.median(lab.reshape(-1, 3), axis=0)
    apart = np.linalg.norm((wanted - floor) / scale)
    if apart < 1.5:
        return None
    off = np.linalg.norm((lab - wanted) / scale, axis=2)
    like_it = (off < 0.5 * np.linalg.norm((lab - floor) / scale, axis=2)) & (off < max(1.2, 0.4 * apart))
    mask = cv2.morphologyEx(like_it.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    return [('alike', *(int(shrink * v) for v in (x, y + top // shrink, w, h)))
            for x, y, w, h, area in stats[1:count] if area >= 60]


def could_be_held(width, height):
    """Whether something of this size (m) is worth going to. pick_up.py decides if it fits the gripper."""
    return 0.012 <= width <= 0.085 and 0.035 <= height <= 0.17 and height > 0.7 * width


def ray(k, d, x, y):
    """Direction of a pixel in the camera's optical frame, with length 1 along the lens."""
    p = cv2.undistortPointsIter(np.float64([[[x, y]]]), k, d, None, None,
                                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-7)).ravel()
    return np.array([p[0], p[1], 1.0])


def on_floor(direction, rotation, camera):
    """Where a ray from the camera meets the floor (z = 0), or None if it never does."""
    down = rotation @ direction
    if down[2] > -1e-3:
        return None
    return camera + down * (camera[2] / -down[2])


def floor_distance(shape, k, d, rotation, camera, reach):
    """How far the floor is from the camera in each row, in m, infinite beyond reach."""
    distance = np.full(shape[0], np.inf)
    for y in range(shape[0] - 1, 0, -1):
        spot = on_floor(ray(k, d, shape[1] / 2, y), rotation, camera)
        if spot is None or np.hypot(*spot[:2]) > reach:
            break
        distance[y] = np.linalg.norm(spot - camera)
    return distance


def locate(blob, shape, k, d, rotation, camera, max_distance):
    """(floor point, width, height) of a blob in m, or None if its place can't be known."""
    _, x, y, w, h = blob
    if y + h >= shape[0] - 1:
        return None  # its foot is below the picture
    foot = y + h - 0.5
    spot = on_floor(ray(k, d, x + w / 2 - 0.5, foot), rotation, camera)
    if spot is None or np.hypot(*spot[:2]) > max_distance:
        return None
    left, right = (on_floor(ray(k, d, q, foot), rotation, camera) for q in (x - 0.5, x + w - 0.5))
    # The top is straight above the foot: follow its ray until it is as far away as the foot.
    up = rotation @ ray(k, d, x + w / 2 - 0.5, y - 0.5)
    level = np.hypot(*up[:2])
    height = camera[2] + up[2] * np.hypot(*(spot - camera)[:2]) / level
    return spot, float(np.linalg.norm(left - right)), float(height)


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class FindObjects(Node):
    def __init__(self):
        super().__init__('find_objects')
        names = self.declare_parameter('colours', ['red', 'green', 'blue']).value
        self.colours = {n: list(self.declare_parameter(n, [0, 0, 0, 0]).value) for n in names}
        for n, c in self.colours.items():
            if len(c) != 4 or not any(c):
                raise SystemExit(f'find_objects: colour {n} needs [lowest hue, highest hue, saturation, value]')
        self.method = self.declare_parameter('method', 'floor').value
        if self.method not in ('floor', 'narrow', 'colour', 'both'):
            raise SystemExit('find_objects: method must be floor, narrow, colour or both')
        self.min_height = self.declare_parameter('min_height', 0.04).value
        self.floor_reach = self.declare_parameter('floor_reach', 1.4).value
        self.min_area = self.declare_parameter('min_area', 60).value
        self.max_distance = self.declare_parameter('max_distance', 2.0).value
        self.picture = self.info = None
        self.past = deque(maxlen=3)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.declare_parameter('compressed', True).value:
            self.create_subscription(CompressedImage, 'image/compressed', self.keep, newest)
        else:
            self.create_subscription(Image, 'image', self.keep, newest)
        self.create_subscription(CameraInfo, 'camera_info', self.lens, newest)
        self.out = self.create_publisher(MarkerArray, 'objects', 5)
        # Somebody may ask for anything of one colour, such as pick_up.py: did it drop the object?
        self.wanted, self.wanted_until = None, 0.0
        self.create_subscription(ColorRGBA, 'objects/look_for', self.look_for, 1)
        self.alike = self.create_publisher(MarkerArray, 'objects/alike', 1)
        self.view = self.create_publisher(CompressedImage, 'objects/image/compressed', qos_profile_sensor_data)
        self.period = 1.0 / self.declare_parameter('rate', 5.0).value

    def run(self):
        """Look at the newest picture a few times a second and sleep in between: handling every message in Python would
        cost the Pi more than the search."""
        while rclpy.ok():
            start = time.monotonic()
            while rclpy.ok() and (self.picture is None or time.monotonic() < start + 0.05):
                rclpy.spin_once(self, timeout_sec=0.02)
            self.work()
            time.sleep(max(0.0, start + self.period - time.monotonic()))

    def look_for(self, m):
        self.wanted, self.wanted_until = 255 * np.array([m.b, m.g, m.r]), time.monotonic() + 1.0

    def keep(self, m):
        self.picture = m

    def lens(self, m):
        self.info = m

    def work(self):
        m, info, self.picture = self.picture, self.info, None
        if m is None:
            return
        if info is None or not info.k[0]:
            self.get_logger().warn('the camera is not calibrated', throttle_duration_sec=10)
            return
        try:
            t = self.tf.lookup_transform(FLOOR, m.header.frame_id, Time.from_msg(m.header.stamp)).transform
        except TransformException:
            try:  # the joint's angle often arrives a little later than the picture
                t = self.tf.lookup_transform(FLOOR, m.header.frame_id, Time()).transform
            except TransformException as e:
                self.get_logger().warn(f'camera position unknown: {e}', throttle_duration_sec=10)
                return
        if isinstance(m, CompressedImage):
            bgr = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            bgr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :3 * m.width]
            bgr = bgr.reshape(m.height, m.width, 3)
            if m.encoding == 'rgb8':
                bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
        if bgr is None:
            return
        if bgr.shape[:2] != (info.height, info.width):
            self.get_logger().warn('the calibration is for another picture size', throttle_duration_sec=10)
            return
        k, d = np.reshape(info.k, (3, 3)), np.array(info.d if len(info.d) else [0.0] * 5)
        rotation = rotation_matrix(t.rotation)
        camera = np.array([t.translation.x, t.translation.y, t.translation.z])
        markers, found, standing = MarkerArray(), [], []
        if time.monotonic() < self.wanted_until:
            self.show_alike(m.header.stamp, bgr, k, d, rotation, camera)
        if self.method == 'narrow':
            found = self.narrow(bgr, k, d, rotation, camera)
            here = self.on_map([place[0] for _, place in found])
            keep = steady([(p, np.hypot(*q[1][0][:2])) for p, q in zip(here, found)], self.past)
            self.past.append(here)
            found = [q for q, ok in zip(found, keep) if ok]
            for blob, place in found:
                markers.markers.append(self.marker(m.header.stamp, len(markers.markers), 'narrow', *place,
                                                   colour_of(bgr, blob)))
        elif self.method != 'colour':
            standing = self.standing(bgr, k, d, rotation, camera)
            here = self.on_map([spot for spot, _, _ in standing])
            keep = steady([(p, np.hypot(*q[0][:2])) for p, q in zip(here, standing)], self.past)
            self.past.append(here)
            standing = [q for q, ok in zip(standing, keep) if ok]
            for spot, width, _ in standing:
                markers.markers.append(
                    self.marker(m.header.stamp, len(markers.markers), 'object', spot, width, self.min_height))
        for blob in find_blobs(bgr, self.colours, self.min_area) if self.method in ('colour', 'both') else []:
            place = locate(blob, bgr.shape, k, d, rotation, camera, self.max_distance)
            found.append((blob, place))
            if place:
                markers.markers.append(self.marker(m.header.stamp, len(markers.markers), blob[0], *place,
                                                   colour_of(bgr, blob)))
        self.out.publish(markers)
        if self.view.get_subscription_count():
            self.draw(m, bgr.copy(), found, standing)

    def show_alike(self, stamp, bgr, k, d, rotation, camera):
        """Publish where there is something of the wanted colour. Nothing at all if that can't be told."""
        distance = floor_distance(bgr.shape, k, d, rotation, camera, self.floor_reach)
        if not np.isfinite(distance).any():
            return
        blobs = find_alike(bgr, self.wanted, top=int(np.isfinite(distance).argmax()))
        if blobs is None:
            self.get_logger().warn('the floor has nearly the same colour: can\'t tell', throttle_duration_sec=5)
            return
        out = MarkerArray()
        for blob in blobs:
            _, x, y, w, h = blob
            spot, one, other = (on_floor(ray(k, d, at, min(y + h, bgr.shape[0] - 1) - 0.5), rotation, camera)
                                for at in (x + w / 2 - 0.5, x, x + w - 1))
            if spot is not None and one is not None and other is not None:
                # If its foot is below the picture, this is too far away and too wide, but in the right direction.
                out.markers.append(self.marker(stamp, len(out.markers), 'alike', spot,
                                               float(np.linalg.norm(one - other)), 0.02, self.wanted))
        self.alike.publish(out)

    def on_map(self, spots):
        """The places in the odom frame, which stays put while the robot drives."""
        try:
            t = self.tf.lookup_transform('odom', FLOOR, Time()).transform
        except TransformException:
            return [s[:2] for s in spots]
        m, c = rotation_matrix(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z])
        return [(m @ s + c)[:2] for s in spots]

    def standing(self, bgr, k, d, rotation, camera):
        """Objects on the floor, whatever their colour."""
        height, width = bgr.shape[:2]

        def place(x, y):
            spot = on_floor(ray(k, d, x, y), rotation, camera)
            return spot if spot is not None and np.hypot(*spot[:2]) <= self.floor_reach else None
        distance = floor_distance(bgr.shape, k, d, rotation, camera, self.floor_reach)
        # The lowest rows can't show a foot: the object may go on below the picture.
        feet = [(x, y if y is None or y < height - 5 else None)
                for x, y in find_standing(bgr, distance, k[1, 1], self.min_height)]
        return group_feet(feet, place)

    def narrow(self, bgr, k, d, rotation, camera):
        """[(blob, (floor point, width, height))] of upright things of the right size."""
        distance = floor_distance(bgr.shape, k, d, rotation, camera, self.floor_reach)
        known = np.isfinite(distance)
        if not known.any():
            return []
        distance[~known] = distance[known].max()  # the upper part of things that stand near the end of the reach
        out = []
        for blob in find_narrow(bgr, distance, k[1, 1]):
            place = locate(blob, bgr.shape, k, d, rotation, camera, self.floor_reach)
            if place and could_be_held(*place[1:]):
                out.append((blob, place))
        return out

    def marker(self, stamp, number, colour, spot, width, height, bgr=None):
        """bgr is its real colour, if known: then the marker isn't see-through."""
        o = Marker(ns=colour, id=number, type=Marker.CYLINDER, action=Marker.ADD)
        o.header.frame_id, o.header.stamp = FLOOR, stamp
        o.pose.position.x, o.pose.position.y, o.pose.position.z = float(spot[0]), float(spot[1]), height / 2
        o.pose.orientation.w = 1.0
        o.scale.x = o.scale.y = max(width, 0.005)
        o.scale.z = max(height, 0.005)
        b, g, r = DRAW.get(colour, (200, 200, 200)) if bgr is None else bgr
        o.color.r, o.color.g, o.color.b = float(r / 255), float(g / 255), float(b / 255)
        o.color.a = 0.8 if bgr is None else 1.0
        o.lifetime.nanosec = 700_000_000
        return o

    def draw(self, m, bgr, found, standing):
        for spot, _, feet in standing:
            cv2.polylines(bgr, [np.int32(feet)], False, (255, 0, 255), 3)
            self.write(bgr, feet[0][0], feet[0][1] + 18, spot)
        for (colour, x, y, w, h), place in found:
            c = DRAW.get(colour, (200, 200, 200))
            cv2.rectangle(bgr, (x, y), (x + w, y + h), c, 2)
            self.write(bgr, x, max(y - 5, 12), place[0] if place else None)
        out = CompressedImage(header=m.header, format='jpeg')
        out.data = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
        self.view.publish(out)

    @staticmethod
    def write(bgr, x, y, spot):
        text = '?' if spot is None else f'{spot[0] * 100:.0f} cm, {spot[1] * 100:+.0f}'
        for colour, thick in (((0, 0, 0), 3), ((255, 255, 255), 1)):
            cv2.putText(bgr, text, (x, min(y, bgr.shape[0] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, thick)


def main():
    rclpy.init()
    try:
        FindObjects().run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

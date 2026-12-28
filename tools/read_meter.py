#!/usr/bin/env python3
"""Read the bench supply's LED digits with a camera: volts above, amps below.

  read_meter.py --seconds 60 out.csv                                      laptop camera
  read_meter.py --source http://PHONE:8080/video --seconds 60 out.csv     phone app "IP Webcam"

Writes unix time, volts, amps, margin (how clearly the digits were read, 0 to 1). It finds the display
by itself. Saves only the numbers and one picture of the display area. If the app wants a login, run
phone_login.py once. --summary out.csv shows the averages of an earlier recording.
"""
import argparse
import collections
import csv
import time

import cv2
import numpy as np

from phone_video import PhoneVideo

# Segments a to g, then the holes above and below g, which are never lit
POINTS = np.array([(0, 1), (1, .5), (1, -.5), (0, -1), (-1, -.5), (-1, .5), (0, 0), (0, .5), (0, -.5)])
DIGITS = {'abcdef': 0, 'bc': 1, 'abdeg': 2, 'abcdg': 3, 'bcfg': 4, 'acdfg': 5, 'acdefg': 6, 'abc': 7,
          'abcdefg': 8, 'abcdfg': 9, 'cdefg': 6, 'abcfg': 9, 'abcf': 7}
# The display seen squarely, in units of one digit pitch, origin in the middle
ROWS, HALF_W, HALF_H = 2.13, 0.248, 0.46
BOX = np.array([3 + 2 * HALF_W + 0.35, ROWS + 2 * HALF_H + 0.15])  # around the lit digits
DISPLAY = np.array([[[(d - 1.5 + x * HALF_W, (r - .5) * ROWS - y * HALF_H) for x, y in POINTS]
                     for d in range(4)] for r in range(2)])


def place(p):
    """p: centre x and y, pitch across, pitch down, rotation, slant. Returns the points to look at."""
    cx, cy, sx, sy, turn, slant = p
    x, y = DISPLAY[..., 0] * sx, DISPLAY[..., 1] * sy
    up = np.tile(-POINTS[:, 1] * HALF_H, (2, 4, 1)) * sy
    x = x - up * slant  # each digit leans by itself
    c, s = np.cos(turn), np.sin(turn)
    return np.stack([cx + c * x - s * y, cy + s * x + c * y], -1)


def levels(gray, pts):
    m = pts.reshape(1, -1, 2).astype(np.float32)
    return cv2.remap(gray, m[..., 0], m[..., 1], cv2.INTER_LINEAR).reshape(2, 4, 9)


def decode(lv):
    """Returns the two numbers and the margin: gap between lit and dark places, 0 to 1.

    The supply lights its digits in turn, so they differ in brightness. Each is judged by itself.
    """
    out, margin = [], 1.0
    for row, div in zip(lv, (100, 1000)):
        n = 0
        for digit in row:
            top = np.sort(digit[:7])[-2]  # at least two segments of any digit are lit
            if top < 25:
                return None, None, 0.0
            lit = digit[:7] > 0.5 * top
            key = ''.join(k for k, x in zip('abcdefg', lit) if x)
            if key not in DIGITS:
                return None, None, 0.0
            dark = max(digit[7:].max(), digit[:7][~lit].max() if (~lit).any() else 0.0)
            margin = min(margin, (digit[:7][lit].min() - dark) / top)
            n = n * 10 + DIGITS[key]
        out.append(n / div)
    return (out[0], out[1], margin) if margin > 0 else (None, None, 0.0)


def candidates(frame):
    """Glowing red areas shaped like the display: x, y, width, height."""
    b, g, red = [frame[..., i].astype(int) for i in range(3)]
    mask = ((red > 45) & (red - np.maximum(g, b) > np.maximum(35, 0.25 * red))).astype(np.uint8)
    seen = []
    for k in (9, 15, 23, 35, 51, 71):
        closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
        _, _, stats, _ = cv2.connectedComponentsWithStats(closed)
        for x, y, w, h, area in stats[1:]:
            if w > 40 and h > 35 and 0.7 < w / h < 1.9 and area > 0.3 * w * h:
                if all(abs(np.subtract(o, (x, y, w, h))).max() > 4 for o in seen):
                    seen.append((x, y, w, h))
    seen = sorted(seen, key=lambda o: -o[2] * o[3])[:4]
    # Without the indicator lights to the right of the digits
    return seen + [(x, y, 1.12 * h, h) for x, y, w, h in seen if w > 1.2 * h]


PATTERNS = np.array([[k in key for k in 'abcdefg'] + [False, False] for key in DIGITS])


def closeness(gray, fits):
    """How well the picture matches some digit in each of the 8 places. Gradual, for the search."""
    pts = np.stack([place(p) for p in fits]).astype(np.float32)
    lv = np.empty(pts.shape[:-1], np.float32)
    for i in range(0, len(fits), 400):  # cv2.remap takes at most 32767 points in a row
        m = pts[i:i + 400].reshape(-1, 72, 2)
        lv[i:i + 400] = cv2.remap(gray, m[..., 0], m[..., 1], cv2.INTER_LINEAR).reshape(-1, 2, 4, 9)
    top = np.sort(lv[..., :7])[..., -2:-1].clip(25)
    lv = (lv / top)[..., None, :]
    lit = np.where(PATTERNS, lv, 9).min(-1).clip(max=1)
    dark = np.where(PATTERNS, 0, lv).max(-1)
    each = (lit - dark).max(-1).reshape(len(fits), 8)
    return each.mean(1) + each.min(1)


def align(frame, channel, tries=1200, rounds=9):
    gray, best, rng = prepare(frame, channel), (0.0, None), np.random.default_rng(0)
    for x, y, w, h in candidates(frame):
        mean = np.array([x + w / 2, y + h / 2, w / BOX[0], h / BOX[1], 0, 0.14])
        spread = np.array([.06 * w, .06 * h, .08 * mean[2], .1 * mean[3], .07, .06])
        for _ in range(rounds):  # draw fits, keep the best 40, draw closer to those
            fits = mean + spread * rng.normal(size=(tries, 6))
            good = fits[np.argsort(-closeness(gray, fits))[:40]]
            mean, spread = good.mean(0), good.std(0) + 1e-4
        _, _, m = decode(levels(gray, place(mean)))
        if m > best[0]:
            best = (m, mean)
    if best[1] is None:
        return 0.0, None
    pts = place(best[1])
    return best[0], (pts, best[1], *decode(levels(gray, pts))[:2])


def prepare(frame, channel):
    g = frame.min(axis=2) if channel == 'white' else frame[..., 2]
    return cv2.GaussianBlur(g, (3, 3), 0).astype(np.float32)


def find(frame):
    """The better of two ways to look: overexposed digits are white inside, dim ones only red."""
    fits = [(*align(frame, ch), ch) for ch in ('white', 'red')]
    return max(fits, key=lambda f: f[0])


def load(path):
    """Readings that stayed the same for a few pictures: while the display changes, two numbers blend."""
    with open(path) as f:
        rows = [tuple(float(x[k]) for k in ('t', 'volts', 'amps')) for x in csv.DictReader(f)]
    if len(rows) < 2:
        return []
    need = 6 if len(rows) / max(rows[-1][0] - rows[0][0], 1) > 25 else 2
    out, i = [], 0
    while i < len(rows):
        j = i
        while j < len(rows) and rows[j][1:] == rows[i][1:] and rows[j][0] - rows[i][0] < .6:
            j += 1
        if j - i >= need:
            out += rows[i:j]
        i = j
    return out


def summary(path):
    rows = load(path)
    if not rows:
        print('no usable readings')
        return
    amps = np.array([r[2] for r in rows])
    print(f'{len(rows)} good readings, {amps.mean():.3f} A on average, {amps.min():.3f} to {amps.max():.3f} A')
    part = ((np.array([r[0] for r in rows]) - rows[0][0]) // 10).astype(int)
    print('every 10 s:', *(f'{amps[part == k].mean():.3f}' for k in np.unique(part)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--source', help="address of a phone's video, instead of the laptop camera")
    p.add_argument('--exposure', type=int, default=300,
                   help='laptop camera, in 0.1 ms. Not below 300: the digits are lit in turn')
    p.add_argument('--merge', type=int, help='combine this many pictures against flicker (phone: 4)')
    p.add_argument('--expect', type=float, default=8.0, help='set voltage. Readings 0.5 V away are wrong')
    p.add_argument('--summary', action='store_true', help='only show the averages of a recording')
    a = p.parse_args()
    if a.summary:
        return summary(a.out)
    a.merge = a.merge or (4 if a.source else 1)
    c = PhoneVideo(a.source) if a.source else cv2.VideoCapture(0, cv2.CAP_V4L2)
    if not c.isOpened():
        raise SystemExit(f"no picture from the camera: {getattr(c, 'error', '')}")
    if not a.source:
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        c.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        c.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        c.set(cv2.CAP_PROP_EXPOSURE, a.exposure)
    recent = collections.deque(maxlen=a.merge)

    def picture(part=None):
        ok, f = c.read()
        if not ok or f is None:
            return None
        recent.append(f if part is None else f[part])
        return np.maximum.reduce(list(recent)) if len(recent) > 1 else recent[0]

    try:
        for _ in range(30 if not a.source else 8):
            f = picture()
        if f is None:
            raise SystemExit('the video stopped')
        for attempt in range(8):
            m, best, ch = find(f)
            if best is not None and m >= 0.35 and abs(best[2] - a.expect) <= 0.5:
                break
            for _ in range(5):
                f = picture()
            if f is None or attempt == 7:
                raise SystemExit('digits not found')
        pts, fit, volts, amps = best
        lo = np.maximum(pts.min(axis=(0, 1, 2)).astype(int) - 30, 0)
        hi = pts.max(axis=(0, 1, 2)).astype(int) + 30
        part = np.s_[lo[1]:hi[1], lo[0]:hi[0]]
        cv2.imwrite(a.out + '.first.png', f[part])  # only the display
        print(f'aligned: {ch}, margin {m:.2f}, reads {volts:.2f} V {amps:.3f} A', flush=True)
        pts = pts - lo
        recent.clear()
        n = bad = 0
        end = time.time() + a.seconds
        with open(a.out, 'w') as o:
            o.write('t,volts,amps,margin\n')
            while time.time() < end:
                f, t = picture(part), time.time()
                if f is None:
                    time.sleep(.05)
                    continue
                v, i, m = decode(levels(prepare(f, ch), pts))
                n += 1
                if v is None or m < 0.2 or abs(v - a.expect) > 0.5:
                    bad += 1
                    continue
                o.write(f'{t:.3f},{v:.2f},{i:.3f},{m:.2f}\n')
        print(f'{n} pictures, {bad} unreadable')
        summary(a.out)
    finally:
        if not a.source:
            c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)
        c.release()


if __name__ == '__main__':
    main()

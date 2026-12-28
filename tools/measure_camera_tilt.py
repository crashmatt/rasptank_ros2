#!/usr/bin/env python3
"""Measure how far the camera's tilt servo really turns, with the board of calibrate_camera.py on this PC's screen.

  python3 tools/measure_camera_tilt.py --tank ADDRESS --out tilt.json
  python3 tools/measure_camera_tilt.py --from tilt.json --screen 15 --body 1

MOVES THE CAMERA'S SERVO. The other servos stay as they are. On the robot, only tools/camera_only.sh may be running.
The camera first goes to 0 degrees. A guide beside the board then says how to move the PC, and the steps start
by themselves once the PC has stood still in the right place for 10 seconds. Esc stops.
The second form also gives the direction at 0 degrees, from two readings with a level:
  --screen   how far the screen leans back from upright, in degrees
  --body     how far the robot's nose points up, in degrees
"""
import argparse
import json
import pathlib
import re
import shlex
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
from scipy.optimize import least_squares

import calibrate_camera as board

STEPS = [0, 8, 15, 8, 0, -8, -15, -8, 0]


def read_lens(path):
    numbers, key = {}, None
    for line in path.read_text().splitlines():
        if line and not line.startswith(' '):
            key = line.split(':')[0]
        elif 'data:' in line:
            numbers[key] = [float(v) for v in line.split('[')[1].rstrip(' ]').split(',')]
    return np.reshape(numbers['camera_matrix'], (3, 3)), np.array(numbers['distortion_coefficients'])


class Measuring(threading.Thread):
    """Moves the servo from step to step and collects the board's corners at each."""

    def __init__(self, a):
        super().__init__(daemon=True)
        self.a, self.message, self.error, self.stop, self.finished = a, 'Waiting for the camera', None, False, False
        self.positions, self.square_mm, self.lens = [], 30.0, read_lens(a.lens)

    def move(self, deg):
        p = subprocess.run(shlex.split(self.a.move.format(tank=self.a.tank, deg=deg)), capture_output=True,
                           text=True, timeout=25, stdin=subprocess.DEVNULL)
        if p.returncode:
            raise RuntimeError(f'the servo did not move: {(p.stderr or p.stdout).strip()[-200:]}')

    def aim(self, video):
        """Helps to put the PC in the right place, and waits until it stands still there."""
        since, before, seen, until = None, None, time.monotonic(), time.monotonic() + 600
        while not self.stop:
            ok, f = video.read()
            if not ok:
                raise RuntimeError('no pictures arrive from the camera')
            now = time.monotonic()
            if now > until:
                raise RuntimeError('the board was not in the right place within 10 minutes')
            found = board.detect(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
            if found is None:
                if now - seen > 1:
                    since, self.message = None, 'Board not\nseen'
                continue
            seen = now
            ids, pts = found
            _, r, t = cv2.solvePnP(board.CORNERS[ids], pts.reshape(-1, 1, 2), *self.lens)
            middle = cv2.Rodrigues(r)[0] @ [board.SQUARES[0] / 2, board.SQUARES[1] / 2, 0] + t.ravel()
            right, down, ahead = middle * self.square_mm / 10  # cm
            todo = []
            if not 50 < ahead < 80:
                todo.append(f'{"Away" if ahead < 50 else "Closer"} {abs(65 - ahead):.0f} cm')
            if abs(down) > 0.05 * ahead:
                todo.append(f'{"Up" if down > 0 else "Down"} {abs(down):.0f} cm')
            if abs(right) > 0.1 * ahead:
                # Someone reading the screen faces the camera, so the camera's right is their left.
                todo.append(f'{"To your right" if right > 0 else "To your left"} {abs(right):.0f} cm')
            still = before is not None and np.linalg.norm(middle - before) * self.square_mm < 4
            before = middle if before is None or not still else before
            if todo or not still:
                since = None
                self.message = '\n'.join(['Move the PC:', *todo] if todo else ['Good.', 'Let go'])
            else:
                since = since or now
                self.message = f'Good.\nHands off\n\nStarts in {max(0, 10 - (now - since)):.0f} s'
                if now - since > 10:
                    return

    def look(self, video, wanted):
        """The mean place of each corner over some pictures."""
        until = time.monotonic() + 0.8  # let the camera settle, and throw away pictures from before
        while time.monotonic() < until:
            if not video.read()[0]:
                raise RuntimeError('no pictures arrive from the camera')
        seen, until = {}, time.monotonic() + 6
        n = 0
        while n < wanted and time.monotonic() < until and not self.stop:
            ok, f = video.read()
            if not ok:
                raise RuntimeError('the video stopped')
            found = board.detect(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
            if found is None:
                continue
            n += 1
            for i, p in zip(*found):
                seen.setdefault(int(i), []).append(p)
        good = {i: np.median(p, axis=0).tolist() for i, p in seen.items() if len(p) > n / 2}
        spread = np.median([np.std(p, axis=0).max() for p in seen.values()]) if n > 1 else 0
        return n, good, float(spread)

    def run(self):
        video = None
        try:
            video = board.open_video(self.a)
            if self.look(video, 0) and not self.stop:  # nothing moves unless pictures arrive
                self.move(0)
            self.aim(video)
            for k, deg in enumerate(STEPS):
                if self.stop:
                    break
                self.message = f'Step {k + 1} of {len(STEPS)}\n{deg:+d} degrees\n\nDon\'t touch\nanything'
                self.move(deg)
                n, corners, spread = self.look(video, 20)
                print(f'{deg:+4d} degrees: {n} pictures, {len(corners)} corners, moving by {spread:.2f} pixels')
                if len(corners) >= 8:
                    # Whether the servo came from below (1) or above (-1) matters for the play.
                    came = int(np.sign(deg - STEPS[k - 1])) if k else 0
                    self.positions.append({'deg': deg, 'came': came, 'corners': corners})
                else:
                    print('     too little of the board in view, position left out')
            else:
                k = None
            if k is not None:
                self.move(0)
        except Exception as e:
            self.error = str(e) or type(e).__name__
        finally:
            if video:
                video.release()
            self.finished = True


def screen_width_mm(root):
    """The screen's real width. Tk itself only guesses it."""
    try:
        out = subprocess.run(['xrandr', '--current'], capture_output=True, text=True, timeout=5).stdout
        return float(re.search(r' connected primary .* (\d+)mm x \d+mm', out)[1])
    except (OSError, TypeError, subprocess.TimeoutExpired):
        return root.winfo_screenmmwidth()


def show_and_measure(a):
    import tkinter
    from PIL import Image, ImageTk
    root = tkinter.Tk()
    root.attributes('-fullscreen', True)
    w, h = root.winfo_screenwidth(), root.winfo_screenheight()
    panel = w // 10
    page, square = board.draw_page(w, h, panel, a.white)
    canvas = tkinter.Canvas(root, width=w, height=h, highlightthickness=0, cursor='none')
    canvas.pack()
    picture = ImageTk.PhotoImage(Image.fromarray(page))
    canvas.create_image(0, 0, anchor='nw', image=picture)
    square_mm = square * screen_width_mm(root) / w
    worker = Measuring(a)
    worker.square_mm = square_mm
    for key in ('<Escape>', 'q'):
        root.bind(key, lambda _: setattr(worker, 'stop', True))

    def refresh():
        if worker.finished:
            root.destroy()
            return
        canvas.delete('panel')
        canvas.create_text(w - panel, h // 3, anchor='nw', text=worker.message, width=panel, tags='panel',
                           fill='#404040', font=('Sans', -panel // 11))
        root.after(100, refresh)
    root.after(1500, worker.start)
    refresh()
    root.mainloop()
    if worker.error:
        print('stopped:', worker.error)
    return dict(square_mm=square_mm, range_deg=RANGE_DEG, offset=OFFSET, positions=worker.positions)


def solve(positions, k, d):
    """One still board and one turning camera: the turn at each position, together with axis and pivot."""
    obs = [(np.array([int(i) for i in p['corners']]), np.array(list(p['corners'].values()), np.float64))
           for p in positions]
    first = int(np.argmin([abs(p['deg']) for p in positions]))
    poses = []
    for ids, pts in obs:
        _, r, t = cv2.solvePnP(board.CORNERS[ids], pts.reshape(-1, 1, 2), k, d)
        poses.append((cv2.Rodrigues(r)[0], t.ravel()))
    r0, t0 = poses[first]
    # A camera tilts about its own x axis, more or less. Start from the pictures taken one by one.
    turn = [cv2.Rodrigues(r @ r0.T)[0].ravel()[0] for r, _ in poses]

    def corners(x):
        axis = x[6:9] / np.linalg.norm(x[6:9])
        still = (cv2.Rodrigues(x[:3])[0] @ board.CORNERS.T).T + x[3:6]
        out = []
        for (ids, pts), a in zip(obs, x[12:]):
            p = (cv2.Rodrigues(axis * a)[0] @ (still[ids] - x[9:12]).T).T + x[9:12]
            out.append(cv2.projectPoints(p, np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2) - pts)
        return out

    def errors(x):
        # The last ones fix what the pictures can't tell: zero, the axis' length, and the place along the axis.
        return np.concatenate([np.concatenate(corners(x)).ravel(),
                               [100 * x[12 + first], np.linalg.norm(x[6:9]) - 1, 0.1 * x[9]]])
    x = np.concatenate([cv2.Rodrigues(r0)[0].ravel(), t0, [1, 0, 0], [0, 0, 0], turn])
    x = least_squares(errors, x, loss='soft_l1', f_scale=0.5, x_scale='jac').x
    e = np.concatenate(corners(x))
    axis = x[6:9] / np.linalg.norm(x[6:9])
    r0 = cv2.Rodrigues(x[:3])[0]
    looks = [(cv2.Rodrigues(axis * a)[0] @ r0).T @ [0, 0, 1] for a in x[12:]]  # where the lens points, for the board
    return dict(looks=np.array(looks), axis=axis, pivot=x[9:12], error=float(np.sqrt((e ** 2).sum(1).mean())),
                distance=float(np.linalg.norm(x[3:6] + r0 @ [board.SQUARES[0] / 2, board.SQUARES[1] / 2, 0])))


# How the servo was set for these pictures. Change them together with JOINTS in pose_arm.py.
RANGE_DEG, OFFSET = 110, -109


def report(m, lens, screen, body):
    k, d = read_lens(lens)
    p = m['positions']
    if len({q['deg'] for q in p}) < 4:
        sys.exit('fewer than 4 different angles: move the PC so that the board stays in view, and repeat')
    s = solve(p, k, d)
    lean = np.radians(screen or 0)
    up = np.array([0, -np.cos(lean), -np.sin(lean)])  # board: x right, y down, z into the screen
    angle = np.degrees(np.arcsin(s['looks'] @ up)) - (body or 0)
    told = np.array([q['deg'] for q in p], float)
    came = np.array([q['came'] for q in p], float)
    x = np.column_stack([np.ones_like(told), told, came])
    c = np.linalg.lstsq(x, angle, rcond=None)[0]
    left = angle - x @ c
    play = -2 * c[2]  # the same angle, reached from above and from below
    print(f"fit: {s['error']:.2f} pixels, board {s['distance'] * m['square_mm'] / 10:.0f} cm away")
    print('  told   turned   left over')
    for t, a, r in zip(told, angle, left):
        print(f'{t:+6.0f} {a - c[0]:+8.2f} {r:+8.2f}')
    print(f'turns {c[1]:.3f} times as far as told: range_deg {m.get("range_deg", 126) * c[1]:.0f} in place of '
          f'{m.get("range_deg", 126)}')
    print(f'play {play:+.1f} degrees between coming from above and from below')
    print('axis is %.1f degrees off the picture\'s horizontal' % np.degrees(np.arccos(min(1, abs(s['axis'][0])))))
    print('lens is %.0f mm in front of the tilt axis and %.0f mm above it'
          % (-s['pivot'][2] * m['square_mm'], s['pivot'][1] * m['square_mm']))
    if screen is None or body is None:
        print('direction at 0: give --screen and --body')
    else:
        print(f'at 0 the lens points {c[0]:+.1f} degrees up, compared with the body')
        span = m.get('range_deg', 126) * c[1]
        print(f"offset {m.get('offset', 0) - c[0] * 1400 / span:.0f} us makes it level, in place of {m.get('offset', 0)}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--tank', help='address of the robot')
    p.add_argument('--topic', default='/camera/image_raw/compressed')
    p.add_argument('--source', help=argparse.SUPPRESS)
    p.add_argument('--move', help='command that moves the camera',
                   default='ssh -n -o BatchMode=yes -o ConnectTimeout=6 ubuntu@{tank} '
                           'python3 rasptank_ros2/tools/pose_arm.py --only camera={deg}')
    p.add_argument('--out', type=pathlib.Path, default=pathlib.Path('tilt.json'))
    p.add_argument('--from', dest='saved', type=pathlib.Path)
    p.add_argument('--lens', type=pathlib.Path, default=pathlib.Path(__file__).resolve().parent.parent /
                   'src/rasptank_bringup/config/ov5647_640x480.yaml')
    p.add_argument('--screen', type=float)
    p.add_argument('--body', type=float)
    p.add_argument('--white', type=int, default=200)
    a = p.parse_args()
    if a.saved:
        m = json.loads(a.saved.read_text())
    else:
        if not a.tank:
            p.error('--tank is needed')
        m = show_and_measure(a)
        if not m['positions']:
            sys.exit(1)
        a.out.write_text(json.dumps(m))
        print(f'saved {a.out}')
    report(m, a.lens, a.screen, a.body)


if __name__ == '__main__':
    main()

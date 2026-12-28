#!/usr/bin/env python3
"""Calibrate a camera's lens with a ChArUco board shown on this PC's screen.

  python3 tools/calibrate_camera.py                      the tank's camera, over ROS
  python3 tools/calibrate_camera.py --source URL         a phone app's video
  python3 tools/calibrate_camera.py --from FOLDER        pictures collected earlier

Point the camera at the screen and move the camera or the screen: near and far, into every corner, and tilted.
Hold still for a moment each time. Esc or q stops early. Only sharp pictures from new positions are kept.
Collecting ends by itself when there are enough. Needs OpenCV 4.6 (Ubuntu 24.04's python3-opencv).
"""
import argparse
import pathlib
import sys
import threading
import time

import cv2
import numpy as np

SQUARES = (9, 6)
MARKER = 0.75           # marker size, compared with a square
GRID = (8, 6)           # parts of the picture that must be covered
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
BOARD = cv2.aruco.CharucoBoard_create(*SQUARES, 1.0, MARKER, DICTIONARY)
CORNERS = np.asarray(BOARD.chessboardCorners, np.float32)   # in squares: the real size isn't needed for a lens


def draw_board(square):
    return BOARD.draw((SQUARES[0] * square, SQUARES[1] * square), marginSize=0, borderBits=1)


def draw_page(w, h, panel, white):
    """The board on a page that fills the screen, with room for a panel on the right."""
    square = int(min((w - panel) / (SQUARES[0] + 1), h / (SQUARES[1] + 0.8)))
    page = np.full((h, w), white, np.uint8)
    board = (draw_board(square) // 255 * white).astype(np.uint8)
    y, x = (h - board.shape[0]) // 2, (w - panel - board.shape[1]) // 2
    page[y:y + board.shape[0], x:x + board.shape[1]] = board
    return page, square


def detect(gray):
    """The board's corners in a picture: (ids, Nx2 pixels), or None."""
    p = cv2.aruco.DetectorParameters_create()
    p.adaptiveThreshWinSizeMax = 43
    markers, ids, _ = cv2.aruco.detectMarkers(gray, DICTIONARY, parameters=p)
    if ids is None or len(ids) < 4:
        return None
    n, pts, cids = cv2.aruco.interpolateCornersCharuco(markers, ids, gray, BOARD)
    if n is None or n < 8:
        return None
    cids = cids.ravel()
    # All corners on one line say nothing about the lens.
    if min(len(np.unique(CORNERS[cids][:, 0])), len(np.unique(CORNERS[cids][:, 1]))) < 2:
        return None
    # Refine with a window that fits the size of the squares in this picture. The coded markers start an eighth
    # of a square away from the corner: a window that reaches them pulls the corner aside.
    pts = pts.reshape(-1, 2)
    gap = np.percentile([np.sort(np.linalg.norm(pts - q, axis=1))[1] for q in pts], 20)
    win = int(np.clip(gap / 9, 2, 9))
    pts = cv2.cornerSubPix(gray, pts.reshape(-1, 1, 2).astype(np.float32).copy(), (win, win), (-1, -1),
                           (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.005))
    return cids, pts.reshape(-1, 2)


class Collector:
    """Decides which pictures to keep."""

    def __init__(self, size, wanted=30, still=0.6):
        self.size, self.wanted, self.still = size, wanted, still
        self.views, self.poses, self.pictures = [], [], []
        self.cover = np.zeros(GRID[::-1], int)
        self.last = None
        self.message = 'Point the camera at the board'

    def describe(self, ids, pts):
        """Where the board is, how big and how tilted, each roughly 0 to 1."""
        h, _ = cv2.findHomography(CORNERS[ids][:, :2], pts)
        if h is None:
            return None
        w, hgt = SQUARES
        quad = cv2.perspectiveTransform(np.float32([[[0, 0], [w, 0], [w, hgt], [0, hgt]]]), h)[0]
        side = [np.linalg.norm(quad[i] - quad[(i + 1) % 4]) for i in range(4)]
        if min(side) < 1:
            return None
        middle = pts.mean(axis=0) / self.size
        scale = np.sqrt(cv2.contourArea(np.float32(quad)) / (self.size[0] * self.size[1]))
        return np.array([*middle, min(scale, 1.5), 1.5 * np.log(side[0] / side[2]), 1.5 * np.log(side[1] / side[3])])

    def add(self, gray, found):
        """Offer a picture. True if it was kept."""
        previous, self.last = self.last, found
        if found is None:
            self.message = 'Board not seen'
            return False
        ids, pts = found
        # Still: the same corners were in the same place in the picture before.
        both, a, b = np.intersect1d(ids, previous[0], return_indices=True) if previous else ([], [], [])
        if len(both) < 8 or np.median(np.linalg.norm(pts[a] - previous[1][b], axis=1)) > self.still:
            self.message = 'Hold still'
            return False
        pose = self.describe(ids, pts)
        if pose is None:
            return False
        cells = np.clip((pts / self.size * GRID).astype(int), 0, np.array(GRID) - 1)
        new_cell = any(self.cover[y, x] == 0 for x, y in cells)
        near = min((np.linalg.norm(pose - q) for q in self.poses), default=9)
        if near < (0.08 if new_cell else 0.2):
            self.message = 'Got this one. Move or tilt'
            return False
        for x, y in {tuple(c) for c in cells}:
            self.cover[y, x] += 1
        self.views.append((ids, pts))
        self.poses.append(pose)
        self.pictures.append(gray.copy())
        self.message = 'Kept'
        return True

    def tilts(self):
        """How many pictures are clearly tilted: these fix the focal length."""
        return sum(max(abs(p[3]), abs(p[4])) > 0.2 for p in self.poses)

    def covered(self):
        return (self.cover > 0).mean()

    def done(self):
        return len(self.views) >= self.wanted and self.covered() >= 0.9 and self.tilts() >= self.wanted // 3

    def missing(self):
        if self.covered() < 0.9:
            return 'Fill the red areas'
        if self.tilts() < self.wanted // 3:
            return 'More tilt'
        return f'{max(0, self.wanted - len(self.views))} more'


def corner_errors(view, k, d):
    """Pixels between the found corners and where this calibration puts them."""
    ids, pts = view
    _, r, t = cv2.solvePnP(CORNERS[ids], pts.reshape(-1, 1, 2), k, d)
    return np.linalg.norm(cv2.projectPoints(CORNERS[ids], r, t, k, d)[0].reshape(-1, 2) - pts, axis=1)


def view_error(view, k, d):
    return np.sqrt((corner_errors(view, k, d) ** 2).mean())


def without_bad_corners(views, k, d):
    """Leaves out single corners that were found in the wrong place."""
    out = []
    for ids, pts in views:
        e = corner_errors((ids, pts), k, d)
        ok = e < max(4 * np.median(e), 0.3)
        if ok.sum() >= 8:
            out.append((ids[ok], pts[ok]))
    return out


def fit(views, size, flags):
    out = cv2.calibrateCameraExtended([CORNERS[i].reshape(-1, 1, 3) for i, _ in views],
                                      [p.reshape(-1, 1, 2).astype(np.float32) for _, p in views],
                                      tuple(size), None, None, flags=flags)
    return out[1], out[2].ravel()[:5], out[5].ravel()[:4]


def calibrate(views, size):
    """Drops bad pictures, picks the simplest lens model that is good enough, and tests on unused pictures."""
    if len(views) < 10:
        raise ValueError(f'only {len(views)} usable pictures, at least 10 are needed')
    test, use = views[2::5], [v for i, v in enumerate(views) if i % 5 != 2]
    # The first fit is only for finding corners that are clearly wrong.
    k, d, _ = fit(use, size, 0)
    use = without_bad_corners(use, k, d)
    test = without_bad_corners(test, k, d)
    if len(use) < 8 or not test:
        raise ValueError('the corners do not fit any lens: collect again')
    while True:
        k, d, _ = fit(use, size, 0)
        e = np.array([view_error(v, k, d) for v in use])
        bad = e > max(3 * np.median(e), 0.3)
        if not bad.any() or len(use) - bad.sum() < 8:
            break
        use = [v for v, b in zip(use, bad) if not b]

    # Bad pictures among the test ones would only blur the comparison, so judge by the median.
    def judge(k, d):
        return float(np.median([view_error(v, k, d) for v in test]))
    best = None
    for name, flags in (('k1 k2', cv2.CALIB_FIX_K3), ('k1 k2 k3', 0)):
        k, d, _ = fit(use, size, flags)
        s = judge(k, d)
        if best is None or s < 0.95 * best[0]:
            best = (s, name, flags)
    s, name, flags = best
    # The test above used held-back pictures. The final numbers use every good one.
    good = use + [v for v in test if view_error(v, k, d) < max(3 * s, 0.3)]
    k, d, sigma = fit(good, size, flags)
    return dict(k=k, d=d, sigma=sigma, model=name, test_error=s, used=len(good), dropped=len(views) - len(good),
                size=tuple(int(v) for v in size))


def report(c):
    k, (w, h) = c['k'], c['size']
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    edge = cv2.undistortPointsIter(np.float64([[[0, cy]], [[w, cy]], [[cx, 0]], [[cx, h]]]), k, c['d'], None, None,
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-9)).reshape(-1, 2)
    a = np.degrees(np.arctan(np.abs([edge[0, 0], edge[1, 0], edge[2, 1], edge[3, 1]])))
    print(f"{c['used']} pictures used, {c['dropped']} dropped, lens model {c['model']}")
    print(f"error on pictures not used for the fit: {c['test_error']:.3f} pixels")
    print('focal length  %.1f, %.1f pixels (+-%.1f, %.1f)' % (fx, fy, 2 * c['sigma'][0], 2 * c['sigma'][1]))
    print('centre        %.1f, %.1f pixels (+-%.1f, %.1f), picture middle %.1f, %.1f'
          % (cx, cy, 2 * c['sigma'][2], 2 * c['sigma'][3], w / 2, h / 2))
    print('distortion    ' + ' '.join('%.4f' % v for v in c['d']))
    print(f'view angle    {a[0] + a[1]:.1f} degrees across, {a[2] + a[3]:.1f} up and down')
    # Pixels are smaller in a larger picture, so the limit goes with its width: 0.3 pixels at 640, 1 at 1920.
    if c['test_error'] > w / 2000 or abs(fx / fy - 1) > 0.01:
        print('WARNING: not good enough. Clean the lens and screen, avoid reflections, and collect again.')


def write_yaml(c, path, name):
    """The file format of ROS camera_info_manager."""
    def m(rows, cols, v):
        return f'\n  rows: {rows}\n  cols: {cols}\n  data: [' + ', '.join('%.8g' % x for x in np.ravel(v)) + ']\n'
    w, h = c['size']
    # P is the camera matrix of the corrected picture, with only real pixels in it.
    p = np.hstack([cv2.getOptimalNewCameraMatrix(c['k'], c['d'], (w, h), 0)[0], np.zeros((3, 1))])
    path.write_text(f'image_width: {w}\nimage_height: {h}\ncamera_name: {name}\n'
                    f"camera_matrix:{m(3, 3, c['k'])}distortion_model: plumb_bob\n"
                    f"distortion_coefficients:{m(1, 5, c['d'])}"
                    f'rectification_matrix:{m(3, 3, np.eye(3))}projection_matrix:{m(3, 4, p)}')


class RosVideo:
    """The newest picture of a compressed image topic."""

    def __init__(self, topic):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        self.rclpy, self.data = rclpy, None
        rclpy.init()
        self.node = rclpy.create_node('calibrate_camera')
        self.node.create_subscription(CompressedImage, topic, self.keep, qos_profile_sensor_data)

    def keep(self, m):
        self.data = m.data

    def read(self):
        end = time.monotonic() + 10
        while self.data is None:
            if time.monotonic() > end:
                return False, None
            self.rclpy.spin_once(self.node, timeout_sec=0.2)
        data, self.data = self.data, None
        f = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        return f is not None, f

    def release(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def open_video(a):
    if not a.source:
        return RosVideo(a.topic)
    if a.source.startswith('http'):
        sys.path.insert(0, str(pathlib.Path(__file__).parent))
        from phone_video import PhoneVideo
        v = PhoneVideo(a.source)
        if not v.isOpened():
            sys.exit(f'no video: {v.error}')
        return v
    return cv2.VideoCapture(int(a.source) if a.source.isdigit() else a.source)


class Collecting(threading.Thread):
    """Reads and judges pictures while the window stays responsive."""

    def __init__(self, a):
        super().__init__(daemon=True)
        self.a, self.collector, self.error, self.stop = a, None, None, False
        self.finished = False

    def run(self):
        video = open_video(self.a)
        try:
            while not self.stop:
                ok, f = video.read()
                if not ok or f is None:
                    self.error = 'the video stopped' if self.collector else 'no pictures arrive from the camera'
                    break
                gray = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
                size = np.array(gray.shape[::-1])
                if self.collector is None:
                    self.collector = Collector(size, self.a.pictures)
                elif (size != self.collector.size).any():
                    self.error = 'the picture size changed'
                    break
                self.collector.add(gray, detect(gray))
                if self.collector.done():
                    break
        except Exception as e:
            self.error = f'{type(e).__name__}: {e}'
        finally:
            video.release()
            self.finished = True


def show_and_collect(a):
    """The board full screen, with a small panel beside it that shows the progress."""
    import tkinter
    from PIL import Image, ImageTk
    root = tkinter.Tk()
    root.attributes('-fullscreen', True)
    w, h = root.winfo_screenwidth(), root.winfo_screenheight()
    panel = w // 10
    page, _ = draw_page(w, h, panel, a.white)
    canvas = tkinter.Canvas(root, width=w, height=h, highlightthickness=0, cursor='none')
    canvas.pack()
    picture = ImageTk.PhotoImage(Image.fromarray(page))
    canvas.create_image(0, 0, anchor='nw', image=picture)
    worker = Collecting(a)
    for key in ('<Escape>', 'q'):
        root.bind(key, lambda _: setattr(worker, 'stop', True))

    def refresh():
        if worker.finished or worker.stop:
            root.destroy()
            return
        canvas.delete('panel')
        c, left, cell = worker.collector, w - panel, panel // (GRID[0] + 2)
        lines = ['Waiting for', 'the camera']
        if c:
            # Mirrored, so that it fills on the side where the board really is on this screen.
            for gy in range(GRID[1]):
                for gx in range(GRID[0]):
                    n = c.cover[gy, gx]
                    px, py = left + (GRID[0] - 1 - gx) * cell, h // 3 + (GRID[1] - 1 - gy) * cell
                    canvas.create_rectangle(px, py, px + cell - 2, py + cell - 2, width=0, tags='panel',
                                            fill='#d04040' if n == 0 else '#e0b040' if n < 3 else '#40a040')
            lines = [f'{len(c.views)} pictures', c.missing(), '', c.message]
        canvas.create_text(left, h // 3 - 20, anchor='sw', text='\n'.join(lines), width=panel, tags='panel',
                           fill='#404040', font=('Sans', -panel // 11))
        root.after(100, refresh)
    worker.start()
    refresh()
    root.mainloop()
    worker.join(12)
    if worker.error:
        print('stopped:', worker.error)
    return worker.collector


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--topic', default='/camera/image_raw/compressed')
    p.add_argument('--source', help='video address, file or camera number, in place of the ROS topic')
    p.add_argument('--from', dest='folder', type=pathlib.Path, help='use the pictures in this folder')
    p.add_argument('--save', type=pathlib.Path, help='also keep the pictures in this new folder')
    p.add_argument('--out', type=pathlib.Path, default=pathlib.Path('camera_info.yaml'))
    p.add_argument('--name', default='camera')
    p.add_argument('--pictures', type=int, default=30)
    p.add_argument('--white', type=int, default=200, help='brightness of the white squares, up to 255')
    a = p.parse_args()
    if a.folder:
        views, size = [], None
        for f in sorted(a.folder.glob('*.png')):
            g = cv2.imread(str(f), cv2.IMREAD_GRAYSCALE)
            if size and g.shape[::-1] != size:
                sys.exit('the pictures have different sizes')
            size, found = g.shape[::-1], detect(g)
            if found:
                views.append(found)
    else:
        if a.save:
            a.save.mkdir(parents=True)
        c = show_and_collect(a)
        if c is None:
            sys.exit('no pictures collected')
        print(f'{len(c.views)} pictures kept, {100 * c.covered():.0f}% of the picture covered, {c.tilts()} tilted')
        if a.save:
            for i, g in enumerate(c.pictures):
                cv2.imwrite(str(a.save / f'{i:03}.png'), g)
        views, size = c.views, c.size
    try:
        result = calibrate(views, size)
    except ValueError as e:
        sys.exit(str(e))
    report(result)
    write_yaml(result, a.out, a.name)
    print(f'saved {a.out}')


if __name__ == '__main__':
    main()

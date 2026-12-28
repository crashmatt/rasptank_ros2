"""MJPEG video of a phone app over HTTP, with login. Used like cv2.VideoCapture."""
import json
import pathlib
import urllib.request

import cv2
import numpy as np


class PhoneVideo:
    def __init__(self, url):
        handlers = []
        login = pathlib.Path.home() / '.config/rasptank/phone_camera.json'
        if login.exists():
            d = json.loads(login.read_text())
            keys = urllib.request.HTTPPasswordMgrWithDefaultRealm()
            keys.add_password(None, url, d['user'], d['password'])
            handlers = [urllib.request.HTTPDigestAuthHandler(keys), urllib.request.HTTPBasicAuthHandler(keys)]
        self.buffer, self.error = b'', None
        try:
            self.stream = urllib.request.build_opener(*handlers).open(url, timeout=8)
        except OSError as e:
            self.stream, self.error = None, e

    def isOpened(self):
        return self.stream is not None

    def set(self, *_):
        return False

    def read(self):
        """The newest complete picture. Waits for one if there is none."""
        try:
            while True:
                end = self.buffer.rfind(b'\xff\xd9')
                start = self.buffer.rfind(b'\xff\xd8', 0, end) if end > 0 else -1
                if start >= 0:
                    jpg, self.buffer = self.buffer[start:end + 2], self.buffer[end + 2:]
                    f = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    return f is not None, f
                data = self.stream.read1(1 << 18)
                if not data:
                    return False, None
                self.buffer += data
        except OSError:
            return False, None

    def release(self):
        if self.stream:
            self.stream.close()

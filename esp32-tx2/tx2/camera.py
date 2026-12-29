"""
Takes the pictures of the TX2's own camera. No ROS in here.

NVIDIA's camera program needs the TX2's own libraries, so robot.sh runs it outside the container. It
sends its pictures to a port that only the TX2 itself can reach. We keep the newest one and save none.
"""
from collections import deque
import socket
import threading
import time

import numpy as np

PORT = 6082
WIDTH, HEIGHT = 640, 360    # as in robot.sh
SILENT = 3.0                # seconds without a picture: something is wrong
START = 8.0                 # ... but at the beginning it may take this long


def take(sender, size):
    """Return the next size bytes, or None if the sender ends or goes silent."""
    raw = bytearray(size)
    rest = memoryview(raw)
    while rest:
        try:
            got = sender.recv_into(rest)
        except OSError:
            return None
        if not got:
            return None
        rest = rest[got:]
    return raw


class Camera:
    """Waits for the camera program, and keeps its newest picture (blue, green, red)."""

    def __init__(self, port=PORT, upside_down=False):
        self.upside_down, self.newest, self.good_until = upside_down, deque(maxlen=1), time.monotonic() + START
        self.door = socket.create_server(('127.0.0.1', port))
        threading.Thread(target=self.listen, daemon=True).start()

    def listen(self):
        """Take pictures from one sender after the other. Each begins with a whole picture."""
        while True:
            sender, _ = self.door.accept()
            with sender:
                sender.settimeout(SILENT)
                while (raw := take(sender, WIDTH * HEIGHT * 4)) is not None:
                    picture = np.frombuffer(raw, np.uint8).reshape(HEIGHT, WIDTH, 4)[..., :3]
                    self.newest.append(picture[::-1, ::-1] if self.upside_down else picture)
                    self.good_until = time.monotonic() + SILENT

    def look(self):
        """Return the newest picture, or None if there is no new one since the last look."""
        return np.ascontiguousarray(self.newest.pop()) if self.newest else None

    def silent(self):
        """Return True if no picture has come for a while."""
        return time.monotonic() > self.good_until

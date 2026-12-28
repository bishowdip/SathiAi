"""
Finds what walks, with the lidar alone. No ROS in here.

The camera only looks ahead. The lidar looks all round, but it can't tell a person from a box. A box
doesn't walk, though: if something stands now where the lidar looked through a moment ago, it has moved there.
"""
from collections import deque
import math

import numpy as np

AGO = 0.6           # seconds between the two looks that it compares
THROUGH = 0.15      # metres that the old beams must have gone farther
ROUND = 0.05        # radians on both sides that must have been free too
FARTHEST = 4.0      # metres
TURNED = 0.25       # radians: after such a turn the two looks don't fit well enough
ENOUGH, LEG = 3, 0.07       # lidar points that belong together, and the metres that they must cover
BODY = 0.35         # metres: points this near to each other are one person


class Movers:
    """Compares each turn of the lidar with an older one."""

    def __init__(self):
        self.old = deque()

    def look(self, now, lidar, scan, points):
        """
        Return where something has moved to, as rows of (x, y).

        lidar is its own (x, y, direction), and points are all things that don't belong to a wall. Both are
        measured from where the robot started (odom), because that place never jumps.
        """
        ranges = np.array(scan.ranges)
        ranges[~np.isfinite(ranges)] = 0.0          # no echo: we don't know whether it was free
        reach = math.ceil(ROUND / scan.angle_increment)
        free = np.min([np.roll(ranges, i) for i in range(-reach, reach + 1)], 0)
        self.old.append((now, lidar, free))
        while len(self.old) > 1 and self.old[1][0] <= now - AGO:
            self.old.popleft()
        then, (x, y, yaw), free = self.old[0]
        turn = abs(math.remainder(lidar[2] - yaw, 2 * math.pi))
        if not AGO <= now - then < 2 * AGO or turn > TURNED or not len(points):
            return np.empty((0, 2))
        points = points[np.hypot(*(points - lidar[:2]).T) < FARTHEST]
        far, angle = np.hypot(points[:, 0] - x, points[:, 1] - y), np.arctan2(points[:, 1] - y, points[:, 0] - x) - yaw
        beam = np.round((angle - scan.angle_min) / scan.angle_increment).astype(int) % len(free)
        came = points[far + THROUGH < free[beam]]
        found = []
        while len(came) >= ENOUGH:
            near = np.hypot(came[:, None, 0] - came[:, 0], came[:, None, 1] - came[:, 1]) < BODY
            group = near[near.sum(1).argmax()]
            spot = came[group].mean(0)
            # Right beside a box, even a new sliver of its edge has many points
            if group.sum() < max(ENOUGH, LEG / (math.dist(spot, lidar[:2]) * scan.angle_increment)):
                break
            found.append(spot)
            came = came[~group]
        return np.array(found).reshape(-1, 2)

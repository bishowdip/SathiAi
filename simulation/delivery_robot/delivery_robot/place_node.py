"""
The Place agent: where is the robot, and is it sure?

AMCL compares the lidar with the map. This program checks the result: it counts how many lidar
points really lie on a wall of the map. If too few do, the robot is probably somewhere else.
"""
import cv2
from delivery_robot.common import heading, KEEP, run, scan_points, to_floor
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformException, TransformListener

NEAR = 0.15         # metres from a wall of the map that still count as a fit
SURE = 0.50         # this share of the points must fit
PATIENCE = 3.0      # seconds of a bad fit before it is unsure


class WallMap:
    """Says how far any point is from the nearest wall of the map."""

    def __init__(self, grid):
        info = grid.info
        cells = np.array(grid.data, np.int8).reshape(info.height, info.width)
        self.size, self.x, self.y = info.resolution, info.origin.position.x, info.origin.position.y
        self.far = cv2.distanceTransform((cells < 65).astype(np.uint8), cv2.DIST_L2, 5) * info.resolution

    def distance(self, points):
        """Return each point's metres to the nearest wall. Outside the map is 9."""
        col = np.floor((points[:, 0] - self.x) / self.size).astype(int)
        row = np.floor((points[:, 1] - self.y) / self.size).astype(int)
        h, w = self.far.shape
        good = (col >= 0) & (row >= 0) & (col < w) & (row < h)
        out = np.full(len(points), 9.0)
        out[good] = self.far[row[good], col[good]]
        return out


def find_place(buffer, time=None, start='map'):
    """Return (x, y, direction) of the robot on the map, or None. start='odom': from where it was switched on."""
    try:
        t = buffer.lookup_transform(start, 'base_footprint', time or Time()).transform
    except TransformException:
        return None
    return t.translation.x, t.translation.y, heading(t.rotation)


class PlaceNode(Node):
    def __init__(self):
        super().__init__('place_node')
        self.walls, self.fit, self.bad_since = None, 1.0, None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.place = self.create_publisher(PoseStamped, '/place/pose', 10)
        self.fits = self.create_publisher(Float32, '/place/fit', 10)
        self.sure = self.create_publisher(Bool, '/place/sure', 10)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'walls', WallMap(m)), KEEP)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        place = find_place(self.buffer)
        if self.walls is None or place is None:
            return
        points = scan_points(msg)
        now = self.get_clock().now().nanoseconds / 1e9
        fit = float((self.walls.distance(to_floor(place, points)) < NEAR).mean()) if len(points) else 0.0
        self.fit += 0.2 * (fit - self.fit)
        if self.fit >= SURE:
            self.bad_since = None
        elif self.bad_since is None:
            self.bad_since = now
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = 'map', msg.header.stamp
        pose.pose.position.x, pose.pose.position.y = place[0], place[1]
        pose.pose.orientation.z, pose.pose.orientation.w = float(np.sin(place[2] / 2)), float(np.cos(place[2] / 2))
        self.place.publish(pose)
        self.fits.publish(Float32(data=self.fit))
        self.sure.publish(Bool(data=self.bad_since is None or now - self.bad_since < PATIENCE))


def main():
    run(PlaceNode)

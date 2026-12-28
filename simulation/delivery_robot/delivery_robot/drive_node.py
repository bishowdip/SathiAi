"""
The Driving agent: follows /route, goes round things, waits for people, and looks before it crosses.

Every 0.1 s it does this:
1. Is a person near the way ahead? Then wait.
2. Is a crossing ahead? Then wait until nothing has moved on the road for 2 seconds.
3. Choose a lane: the middle of the path, or a bit to the left or right if something stands there.
4. Try many small steers, throw away those that would touch something, and take the best one.
"""
import json
import math

from delivery_robot.common import (
    body_distance, clamp, FRONT_X, KEEP, REAR_X, ROBOT, run, scan_points, shortest, STREET, to_floor, to_robot)
from delivery_robot.movers import Movers
from delivery_robot.place_node import find_place, WallMap
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

SPEED = ROBOT['top_speed'] - 0.02
LANES = [0.0, 0.2, -0.2, 0.35, -0.35, 0.5, -0.5, 0.65, -0.65, 0.8, -0.8]    # metres beside the path
LANE_ROOM = ROBOT['half_width'] + 0.10
LOOK = 2.4              # metres ahead to choose the lane
TARGET = 0.75           # metres ahead to steer for
KEEP_AWAY = ROBOT.get('keep_away', 0.05)    # metres to keep free round the body, when it creeps
HURRY = 0.75            # ... and so much more for each m/s that it is faster than that
ARRIVED = 0.07          # metres
PERSON_NEAR, PERSON_SIDE = 1.9, 0.7    # metres along the way, and beside it
PERSON_GONE = 1.5       # seconds without seeing the person before it goes on
PERSON_STANDS = 4.0     # seconds on the same spot: then it may go round this person
PERSON_CLOSE = 0.5      # metres along the way: before that, it may still find a lane round this person
PERSON_BESIDE = 8.0     # seconds that the lidar alone may follow a person the camera can't see
PERSON_ROAD = 0.6       # metres: on the road it stops only for someone right in front of it
ROAD_FREE = 2.0         # seconds without movement before it crosses
V, W = [a.ravel() for a in np.meshgrid([0.08, 0.16, 0.22, SPEED], np.linspace(-0.9, 0.9, 19))]
STEPS = np.arange(1, 13) * 0.17     # 2 seconds ahead


def futures():
    """Return where each steer leads: arrays (steer, step) of x, y, direction."""
    safe = np.where(np.abs(W) < 1e-6, 1e-6, W)[:, None]     # straight on is a very wide turn
    turn = safe * STEPS
    return V[:, None] / safe * np.sin(turn), V[:, None] / safe * (1 - np.cos(turn)), turn


FX, FY, FT = futures()


def on_road(spot):
    """Return True if a place on the map is on the road, where cars drive."""
    x0, y0, x1, y1 = STREET.get('road', (0, 0, 0, 0))
    return x0 < spot[0] < x1 and y0 < spot[1] < y1


def choose_steer(points, target):
    """Return the best (forward, turning) to a target, or None if every steer would touch something."""
    near = points[np.hypot(points[:, 0], points[:, 1]) < 1.4]
    if len(near):
        dx, dy = near[:, 0] - FX[..., None], near[:, 1] - FY[..., None]
        c, s = np.cos(FT)[..., None], np.sin(FT)[..., None]
        room = body_distance(np.stack([c * dx + s * dy, -s * dx + c * dy], -1)).min((1, 2))
    else:
        room = np.full(len(V), 9.0)
    good = room > KEEP_AWAY + HURRY * (V - V.min())        # the nearer, the slower
    if not good.any():
        return None
    ex, ey, et = FX[:, -1], FY[:, -1], FT[:, -1]
    off = np.abs(np.arctan2(target[1] - ey, target[0] - ex) - et)
    off = np.minimum(off, 2 * math.pi - off)
    cost = (np.hypot(ex - target[0], ey - target[1]) + 0.15 * np.minimum(off, 1.5)
            + 1.5 * np.maximum(0, 0.15 - room) + 0.02 * np.abs(W))
    best = int(np.argmin(np.where(good, cost, np.inf)))
    return float(V[best]), float(W[best])


def may_turn(points, turning):
    """Return False if the body would touch something while it turns on the spot."""
    near = points[np.hypot(points[:, 0], points[:, 1]) < 0.7]
    if not len(near):
        return True
    now = body_distance(near)
    for angle in (0.15, 0.3):
        later = body_distance(to_robot((0, 0, math.copysign(angle, turning)), near))
        if ((later < 0.03) & (later < now)).any():
            return False
    return True


class Way:
    """The route as a line with a point every 5 cm."""

    def __init__(self, corners, yaw):
        points = [np.array(corners[:1], float)]
        for a, b in zip(corners, corners[1:]):
            n = max(1, round(math.dist(a, b) / 0.05))
            points.append(np.linspace(a, b, n + 1)[1:])
        self.points = np.concatenate(points)
        step = np.gradient(self.points, axis=0) if len(self.points) > 1 else np.array([[1.0, 0.0]])
        step /= np.maximum(np.linalg.norm(step, axis=1, keepdims=True), 1e-9)
        self.left = np.stack([-step[:, 1], step[:, 0]], 1)
        self.yaw, self.i = yaw, 0

    def follow(self, place):
        """Move along with the robot. It only looks a little ahead, so that it takes no short cut."""
        part = self.points[self.i:self.i + 30]
        self.i += int(np.argmin(np.hypot(*(part - place[:2]).T)))

    def ahead(self, metres):
        return self.points[self.i:self.i + int(metres / 0.05) + 1]

    def metres_left(self, place):
        return (len(self.points) - 1 - self.i) * 0.05 if self.i < len(self.points) - 6 else \
            math.dist(self.points[-1], place[:2])


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')
        self.way, self.route_id, self.walls = None, '', None
        self.points, self.scan_time = np.empty((0, 2)), None
        self.people = []            # (place, when the camera last saw them, where they stand, since when, last walked)
        self.movers = Movers()
        self.old_road, self.road_moved, self.crossing = [], None, None
        self.lane, self.lane_time = 0.0, 0.0
        self.state, self.turning_home = 'idle', False
        self.progress, self.back_until = (0.0, 0.0), 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.motors = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.status = self.create_publisher(String, '/drive/status', 10)
        self.create_subscription(Path, '/route', self.on_route, KEEP)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'walls', WallMap(m)), KEEP)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseArray, '/people', self.on_people, 10)
        self.create_subscription(String, '/drive/do', self.on_do, 10)
        self.create_timer(0.1, self.think)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_route(self, msg):
        """An empty route means: stand still."""
        corners = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.route_id = msg.header.frame_id.partition('#')[2]
        self.way = None
        if corners:
            q = msg.poses[-1].pose.orientation
            yaw = None if q.w == 0 and q.z == 0 else 2 * math.atan2(q.z, q.w)
            self.way = Way(corners, yaw)
        self.progress, self.lane, self.crossing = (self.now(), 0.0), 0.0, None

    def on_do(self, msg):
        if msg.data == 'back':
            self.back_until = self.now() + 2.5

    def on_scan(self, msg):
        """Remember what the lidar sees. Whatever walks counts as a person, also where the camera doesn't look."""
        self.points, self.scan_time = scan_points(msg), self.now()
        place, start = find_place(self.buffer), find_place(self.buffer, start='odom')
        if place is None or start is None or self.walls is None:
            return
        loose = self.points[self.walls.distance(to_floor(place, self.points)) > 0.15]
        lidar = (*to_floor(start, [[ROBOT['laser_x'], 0.0]])[0], start[2] + ROBOT.get('laser_yaw', 0.0))
        came = self.movers.look(self.now(), lidar, msg, to_floor(start, loose))
        for spot in to_floor(place, to_robot(start, came)):
            if not on_road(spot):       # there it is a car, and road_ahead takes care of it
                self.remember(spot, walked=True)

    def on_people(self, msg):
        """Remember where the camera sees people."""
        place = find_place(self.buffer)
        if place is None:
            return
        eye = to_floor(place, [[ROBOT['camera_x'], 0.0]])[0]

        def direction(spot):
            return math.atan2(spot[1] - eye[1], spot[0] - eye[0])
        for p in msg.poses:
            spot = to_floor(place, [[p.position.x, p.position.y]])[0]
            # Whoever it knows already in this direction is the same person. The lidar knows better how far away
            same = [q for q in self.people if abs(shortest(direction(q[0]) - direction(spot))) < 0.2]
            self.remember(min((q[0] for q in same), key=lambda q: math.dist(q, eye)) if same else spot)

    def remember(self, spot, walked=False):
        """Someone is here. If it knows this person already, the place that it follows with the lidar stays."""
        now = self.now()
        self.people = [p for p in self.people if now - max(p[1], p[4]) < PERSON_BESIDE]
        known = min(self.people, key=lambda p: math.dist(p[0], spot), default=None)
        if known is None or math.dist(known[0], spot) >= 0.6:
            self.people.append((spot, -99.0 if walked else now, spot, now, now if walked else -99.0))
        else:
            place, seen, stood, since, moved = known
            self.people = [p for p in self.people if p is not known]
            self.people.append((place, seen, stood, since, now) if walked else (place, now, stood, since, moved))

    def follow_people(self, place, floor):
        """The camera only looks ahead. The lidar keeps an eye on a person who is beside the robot."""
        now, kept = self.now(), []
        loose = floor[self.walls.distance(floor) > 0.15] if len(floor) else floor
        for spot, seen, stood, since, moved in self.people:
            near = loose[np.hypot(*(loose - spot).T) < 0.35] if len(loose) else loose
            x, y = to_robot(place, [spot])[0]
            in_view = abs(math.atan2(y, x - ROBOT['camera_x'])) < 0.5
            known = now - moved if in_view else now - max(seen, moved)
            if now - seen < PERSON_GONE or (len(near) >= 2 and known < PERSON_BESIDE):
                spot = near.mean(0) if len(near) >= 2 else spot
                if math.dist(spot, stood) > 0.25:       # it walked
                    stood, since = spot, now
                kept.append((spot, seen, stood, since, moved))
        self.people = kept

    def person_in_way(self, place):
        """
        Return 'walks' or 'stands' if a person is near the lane that the robot takes, or None.

        For a person who walks, the middle of the way and the robot itself count too, unless they are behind
        it. Someone who only stands there may be near the robot, if it drives away from them.
        """
        reach = PERSON_ROAD if on_road(place) or on_road(to_floor(place, [[FRONT_X, 0.0]])[0]) else PERSON_NEAR
        part = slice(self.way.i, self.way.i + int((reach + FRONT_X) / 0.05))
        line = self.way.points[part]
        lane, found = line + self.way.left[part] * self.lane, None
        close = lane[:int((PERSON_CLOSE + FRONT_X) / 0.05)]
        for person, _, _, since, _ in self.people:
            stands = self.now() - since > PERSON_STANDS
            behind = to_robot(place, [person])[0][0] < REAR_X
            gap = np.hypot(*((close if stands else lane if behind else np.vstack([lane, line, [place[:2]]])) - person).T)
            if gap.min() < PERSON_SIDE and not (stands and gap.min() > math.dist(person, place[:2]) - 0.05):
                if not stands:
                    return 'walks'
                found = 'stands'
        return found

    def road_ahead(self, place, floor):
        """Return True while the robot must wait at a crossing."""
        now = self.now()
        nose = to_floor(place, [[FRONT_X, 0.0]])[0]
        for number, (x0, y0, x1, y1) in enumerate(STREET['crossings']):
            def on_it(p, more=0.0):
                return x0 - more < p[0] < x1 + more and y0 - more < p[1] < y1 + more
            if on_it(place) or on_it(nose):
                self.crossing = number
                return False
            if self.crossing == number:
                if not on_it(place, 0.6):
                    self.crossing = None
                continue
            near = self.way.ahead(FRONT_X + 0.25)
            if not any(on_it(p) for p in near):
                continue
            road = STREET['road']
            seen = floor[(floor[:, 0] > road[0]) & (floor[:, 0] < road[2]) & (self.walls.distance(floor) > 0.2)]
            if self.road_moved is None:
                self.road_moved, self.old_road = now, []
            self.old_road.append((now, seen))
            old = [s for t, s in self.old_road if t <= now - 0.6]
            self.old_road = [(t, s) for t, s in self.old_road if t > now - 0.8]
            if any(on_it(p, 0.1) for p in seen):
                self.road_moved = now       # something stands on the crossing itself
            elif old and len(seen):
                gap = 9.0 if not len(old[0]) else np.hypot(
                    seen[:, None, 0] - old[0][None, :, 0], seen[:, None, 1] - old[0][None, :, 1]).min(1)
                if np.sum(gap > 0.12) >= 3:
                    self.road_moved = now
            if now - self.road_moved < ROAD_FREE:
                return True
            self.crossing, self.road_moved = number, None
        return False

    def choose_lane(self, place, floor):
        """
        Return how far beside the path to drive: the nearest lane with nothing standing in it. If none is
        free all the way, take the one that is free the longest, and look again on the way.
        """
        ahead = self.way.i + int(FRONT_X / 0.05)
        part = slice(ahead, ahead + int(LOOK / 0.05), 2)
        line, left = self.way.points[part], self.way.left[part]
        if not len(line):
            return 0.0
        near = floor[np.hypot(floor[:, 0] - place[0], floor[:, 1] - place[1]) < LOOK + 1.2]
        here = float(np.dot(np.array(place[:2]) - self.way.points[self.way.i], self.way.left[self.way.i]))
        metres = 0.1 * np.arange(len(line))
        room = LANE_ROOM - 0.07 * np.clip(1 - metres / 0.8, 0, 1)       # right at the robot, a bit less is enough
        standing = [p for p, _, _, since, _ in self.people if self.now() - since > PERSON_STANDS]
        free = {}       # metres
        for lane in LANES:
            # At its end the lane comes back to the path, to stop at the right spot
            rest = (len(self.way.points) - 1 - np.arange(ahead, ahead + int(LOOK / 0.05), 2)[:len(line)]) * 0.05
            beside = here + (lane - here) * np.clip(metres / 0.8, 0, 1)      # it begins where the robot is now
            spot = line + left * (beside * np.clip(rest / 0.8, 0, 1))[:, None]
            gap = np.hypot(near[:, None, 0] - spot[:, 0], near[:, None, 1] - spot[:, 1]).min(0, initial=9.0)
            good = gap > room
            for p in standing:
                good &= np.hypot(*(spot - p).T) > PERSON_SIDE + 0.05
            free[lane] = LOOK if good.all() else metres[np.argmin(good)]
        longest = max(free.values())
        if longest < 0.2:
            return self.lane
        if free[self.lane] == longest and (self.lane == 0.0 or self.now() - self.lane_time < 2.0):
            return self.lane
        good = [lane for lane in LANES if free[lane] == LOOK or longest < LOOK and free[lane] > longest - 0.15]
        # The middle is best, but don't jump from one side to the other
        best = min(good, key=lambda lane: abs(lane) + 0.4 * abs(lane - here))
        if best != self.lane:
            self.lane_time = self.now()
        return best

    def think(self):
        """Decide the speed for the next 0.1 s."""
        go, now = Twist(), self.now()
        place = find_place(self.buffer)
        left = 0.0
        if now < self.back_until:
            go.linear.x, state = -0.08, 'backing up'
        elif self.way is None:
            state = 'idle'
        elif place is None or self.walls is None or self.scan_time is None or now - self.scan_time > 0.5:
            state = 'no map or lidar yet'
        else:
            self.way.follow(place)
            left = self.way.metres_left(place)
            state, (go.linear.x, go.angular.z) = self.steer(place, left)
        self.motors.publish(go)
        self.watch(state, place, left, now)

    def steer(self, place, left):
        """Return (state, (forward, turning))."""
        floor = to_floor(place, self.points)
        if left < ARRIVED or self.turning_home:
            self.turning_home = self.way.yaw is not None
            error = shortest(self.way.yaw - place[2]) if self.turning_home else 0.0
            if abs(error) < 0.06:
                self.turning_home, self.way = False, None
                return 'arrived', (0.0, 0.0)
            turning = math.copysign(clamp(1.5 * abs(error), 0.12, 0.6), error)
            return 'driving', (0.0, turning)
        self.follow_people(place, floor)
        self.lane = self.choose_lane(place, floor)
        person = self.person_in_way(place)
        if person == 'walks':
            return 'waiting for a person', (0.0, 0.0)
        if person == 'stands':      # and no lane goes round them: after a while it takes another street
            return 'blocked', (0.0, 0.0)
        if self.road_ahead(place, floor):
            return 'waiting at the crossing', (0.0, 0.0)
        i = min(self.way.i + int(TARGET / 0.05), len(self.way.points) - 1)
        rest = (len(self.way.points) - 1 - i) * 0.05
        spot = self.way.points[i] + self.way.left[i] * self.lane * min(1.0, rest / 0.8)
        target = to_robot(place, [spot])[0]
        angle = math.atan2(target[1], target[0])
        if left < 0.25 and abs(angle) > 1.2:      # just past the end: good enough
            self.way.i = len(self.way.points) - 1
            if left < 0.15:
                self.way.points[-1] = place[:2]
                return 'driving', (0.0, 0.0)
        if abs(angle) > 0.8:
            turning = math.copysign(0.6, angle)
            if not may_turn(self.points, turning):
                if may_turn(self.points, -turning):
                    turning = -turning
                else:
                    return 'blocked', (-0.08, 0.0)
            return 'driving', (0.0, turning)
        if left < 0.5:      # the last bit: straight for the mark
            speed = min(SPEED, max(0.06, 0.6 * left))
            if body_distance(to_robot((speed, 0, 0), self.points)).min(initial=9.0) < KEEP_AWAY:
                return 'blocked', (0.0, 0.0)
            return 'driving', (speed, clamp(1.8 * angle, -0.6, 0.6))
        best = choose_steer(self.points, target)
        if best is None:
            turning = math.copysign(0.4, angle if abs(angle) > 0.05 else (self.lane or 1.0))
            return 'blocked', (0.0, turning if may_turn(self.points, turning) else 0.0)
        return 'driving', best

    def watch(self, state, place, left, now):
        """Tell the others. Not getting ahead for a while means blocked, whatever the plan says."""
        if state != 'driving' and state != 'blocked':
            self.progress = (now, left)
        elif place is not None and (abs(left - self.progress[1]) > 0.10 or self.turning_home):
            self.progress = (now, left)
        stuck = now - self.progress[0]
        if state == 'driving' and stuck > 6.0:
            state = 'blocked'
        if state != self.state:
            self.get_logger().info(state)
            self.state = state
        self.status.publish(String(data=json.dumps({
            'state': state, 'left': round(left, 2), 'stuck': round(stuck, 1), 'lane': self.lane,
            'route': self.route_id})))


def main():
    run(DriveNode)

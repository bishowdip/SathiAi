"""
The quick street: whole orders with the robot's real programs, but without ROS and without Gazebo.

It calculates only what the programs need: the walls, what the lidar and the ultrasonic sensors see, whom the
camera finds, and how the robot, a man and a car move. So one order takes seconds instead of minutes, and many
chance situations can be tried. It needs numpy, opencv-python and PyYAML:

python3 street.py                 48 orders with the man of the simulation, who steps in front of the robot
python3 street.py wild            a man who walks where and as fast as he likes, and one who stands around
python3 street.py nobody          nobody there: the robot must not wait for anyone
python3 street.py wild 200        200 orders
python3 street.py man 48 FOLDER   the programs of another delivery_robot folder, to compare two versions

The camera misses people here: always when they are nearer than 0.7 m, and in a fifth of the time anyway.
What it can't show: slipping wheels, real pictures, computers that are too slow. For that, there is Gazebo.
"""
import json
import math
import multiprocessing
from pathlib import Path
import sys
import time

import cv2
import fakeros
from fakeros import Bool, Imu, JointState, LaserScan, OccupancyGrid, Odometry, PoseStamped, String, Thing, world
import numpy as np
import yaml

FOLDER = Path(sys.argv[3] if len(sys.argv) > 3 else Path(__file__).parent.parent / 'delivery_robot').resolve()
fakeros.install(FOLDER)
sys.path.insert(0, str(FOLDER))
sys.dont_write_bytecode = True
from delivery_robot import (  # noqa: E402
    common, delivery_node, drive_node, people_node, safety_node, street_life, virtual_esp32)

ROBOT, STREET, STEP = common.ROBOT, common.STREET, 0.02
FOCUS = 212 / math.tan(people_node.VIEW / 2)
BLIND_NEAR, BLIND_SHARE = 0.7, 0.2      # metres, and the share of the time in which the camera finds nobody
MAN = 0.15                              # metres: his radius, as in trials.py
NEAR = 0.30                             # metres: the robot must not come nearer than this by itself


def box(x, y, long, wide, yaw=0.0):
    """Return the four sides of a box: (x0, y0, x1, y1)."""
    c, s = math.cos(yaw), math.sin(yaw)
    p = [(x + c * a * long / 2 - s * b * wide / 2, y + s * a * long / 2 + c * b * wide / 2)
         for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    return [(*p[i], *p[(i + 1) % 4]) for i in range(4)]


def beams(x, y, angles, walls, circles):
    """Return how far each beam gets before it meets a wall (x0, y0, x1, y1) or a circle (x, y, radius)."""
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
    walls, circles = np.asarray(walls), np.asarray(circles)
    ex, ey, fx, fy = *(walls[:, 2:] - walls[:, :2]).T, walls[:, 0] - x, walls[:, 1] - y
    cross = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        far, along = (fx * ey - fy * ex) / cross, (fx * dy - fy * dx) / cross
    wall = np.where((far > 0) & (along >= 0) & (along <= 1), far, np.inf).min(1)
    px, py = circles[:, 0] - x, circles[:, 1] - y
    along = dx * px + dy * py
    inside = circles[:, 2] ** 2 - (px ** 2 + py ** 2 - along ** 2)
    far = np.where(inside > 0, along - np.sqrt(np.maximum(inside, 0)), np.inf)
    return np.minimum(wall, np.where(far > 0, far, np.inf).min(1))


def the_map():
    """Return the map that SLAM Toolbox drew, as map_server sends it."""
    info = yaml.safe_load((FOLDER / 'maps/street.yaml').read_text())
    dark = 1 - cv2.imread(str(FOLDER / 'maps/street.pgm'), cv2.IMREAD_GRAYSCALE)[::-1] / 255.0
    cells = np.where(dark > info['occupied_thresh'], 100, np.where(dark < info['free_thresh'], 0, -1)).astype(np.int8)
    grid = OccupancyGrid(data=cells.ravel())
    grid.info.resolution, grid.info.height, grid.info.width = info['resolution'], *cells.shape
    grid.info.origin.position.x, grid.info.origin.position.y = info['origin'][:2]
    return grid


WALLS = [side for ax, ay, bx, by in STREET['walls'] for side in box(
    (ax + bx) / 2, (ay + by) / 2, math.hypot(bx - ax, by - ay) + 0.1, 0.1, math.atan2(by - ay, bx - ax))]
WALLS += [side for ax, ay, bx, by, _ in STREET['houses'] for side in box((ax + bx) / 2, (ay + by) / 2, bx - ax, by - ay)]
WALLS += box(-0.93, 0, 0.06, 1.9) + box(1.7, -0.05, 0.35, 0.35)         # the shop, and the crate on the pavement
POTS = [(x, y, 0.14) for x, y in STREET['trees']]
MAP = the_map()


class Mover:
    """A person or the car. street_life.py says how fast."""

    def __init__(self, name, x, y, yaw):
        self.name, self.x, self.y, self.yaw, self.speed, self.turning, self.swing = name, x, y, yaw, 0.0, 0.0, 0.0
        world.listen(f'/sim/{name}/cmd_vel', self.on_speed)
        world.listen(f'/sim/{name}/stride', lambda m: setattr(self, 'swing', m.data))

    def on_speed(self, msg):
        self.speed, self.turning = msg.linear.x, msg.angular.z

    def move(self):
        self.yaw += self.turning * STEP
        self.x += self.speed * math.cos(self.yaw) * STEP
        self.y += self.speed * math.sin(self.yaw) * STEP

    def legs(self):
        """Return two circles, at the lidar's height."""
        c, s, stride = math.cos(self.yaw), math.sin(self.yaw), 0.655 * math.sin(self.swing)
        return [(self.x + c * f - s * side, self.y + s * f + c * side, 0.055) for f, side in ((-stride, 0.095), (stride, -0.095))]


class Street:
    """The street with everything on it, and the robot's programs."""

    def __init__(self, seed, kind='man'):
        world.__init__()
        self.chance, self.kind = np.random.default_rng(seed), kind
        self.x, self.y, self.yaw, self.speed, self.turning = 0.0, 0.0, 0.0, 0.0, 0.0
        self.odom, self.error = (0.0, 0.0, 0.0), np.zeros(3)
        self.lid, self.lid_goal, self.later, self.asked = 0.0, 0.0, [], 0.0
        self.sees_until, self.blind_until, self.boxes = 0.0, 0.0, []
        self.state, self.drive = {}, {}
        self.nearest, self.faults, self.waited, self.on_road = 99.0, [], 0.0, 0.0

        walker = Mover('walker', 3.1, 1.0, -math.pi / 2) if kind != 'nobody' else Mover('walker', -6, 9, 0.0)
        self.people = [walker, Mover('customer', -4, 8, 0.0)]
        self.car = Mover('car', 6.0, -2.15, math.pi / 2) if kind != 'nobody' else None
        self.plan, self.rest, self.stands, self.patience, self.pace = [], 0.0, None, 0.0, 0.5
        if kind == 'wild':      # and someone who only stands around
            x = self.chance.choice([self.chance.uniform(2.3, 4.2), self.chance.uniform(7.6, 8.8)])
            y = self.chance.choice([-1, 1]) * self.chance.uniform(0.45, 1.0)
            self.people.append(Mover('bystander', x, y, self.chance.uniform(-3, 3)))

        world.listen('/sim/motors', self.on_motors)
        world.listen('/sim/lid', lambda m: setattr(self, 'lid_goal', m.data))
        world.listen('/delivery/state', lambda m: setattr(self, 'state', json.loads(m.data)))
        world.listen('/drive/status', lambda m: setattr(self, 'drive', json.loads(m.data)))
        world.listen('service /world/street/set_pose', self.on_put)
        drive_node.find_place = lambda *_, start='map', **__: self.place() if start == 'map' else self.odom
        self.programs = [virtual_esp32.VirtualEsp32(), safety_node.SafetyNode(), drive_node.DriveNode(),
                         delivery_node.DeliveryNode(), street_life.StreetLife(), people_node.PeopleNode()]
        self.programs[4].lively = kind != 'nobody'
        if kind == 'wild':
            self.programs[4].step_out = lambda: None
        self.programs[5].yolo = Thing(find=lambda _: self.boxes)
        world.publish('/map', MAP)

    def on_motors(self, msg):
        self.speed, self.turning = msg.linear.x, msg.angular.z

    def on_put(self, wish):
        """Someone is lifted to another place."""
        for thing in [*self.people, self.car]:
            if thing and thing.name == wish.entity.name:
                q = wish.pose.orientation
                thing.x, thing.y, thing.yaw = wish.pose.position.x, wish.pose.position.y, 2 * math.atan2(q.z, q.w)

    def place(self):
        """Return where AMCL thinks that the robot is: a few centimetres off."""
        return self.x + self.error[0], self.y + self.error[1], self.yaw + self.error[2]

    def stamp(self, msg):
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(world.t), int(world.t % 1 * 1e9)
        return msg

    def tell(self, name, x, y, yaw, speed=0.0):
        msg = self.stamp(Odometry())
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.twist.twist.linear.x = speed
        world.publish('/sim/' + name, msg)

    # ---- what the robot sees ----

    def gaps(self, robot, people):
        """Return the metres between the robot's outline and each person."""
        spots = common.to_robot(robot, np.array([(p.x, p.y) for p in people]))
        return common.body_distance(spots) - MAN

    def sense(self):
        """The lidar and the ultrasonic sensors. The programs get it 0.04 s later."""
        circles = POTS + [leg for p in self.people for leg in p.legs()]
        walls = WALLS + (box(self.car.x, self.car.y, 0.86, 0.46, self.car.yaw) if self.car else [])
        c, s = math.cos(self.yaw), math.sin(self.yaw)

        def look(ahead, left, angles):
            return beams(self.x + c * ahead - s * left, self.y + s * ahead + c * left, angles + self.yaw, walls, circles)
        angles = np.linspace(-math.pi, 3.12902, 500)
        far = look(ROBOT['laser_x'], 0.0, angles) + self.chance.normal(0, 0.01, 500)
        found = [('/scan', LaserScan(angle_min=-math.pi, angle_max=3.12902, angle_increment=angles[1] - angles[0],
                                     range_min=0.05, range_max=12.0, ranges=np.where(far > 12, np.inf, far)))]
        for side, sign in (('left', 1), ('front', 0), ('right', -1)):
            far = look(ROBOT['sonar_x'], sign * ROBOT['sonar_y'], np.linspace(-0.26, 0.26, 15) + sign * ROBOT['sonar_yaw'])
            found.append(('/sim/sonar/' + side, LaserScan(angle_min=-0.26, angle_max=0.26, range_min=0.02, range_max=4.0,
                                                          ranges=[float(r) if r < 4 else math.inf for r in far])))
        for topic, msg in found:
            self.stamp(msg)
            self.later.append((world.t + 0.04, lambda topic=topic, msg=msg: world.publish(topic, msg)))

    def look(self):
        """Return the boxes that YOLO would find: (left, top, right, bottom, score)."""
        if world.t > max(self.sees_until, self.blind_until):
            end = world.t + 0.2 + self.chance.exponential(1.0)
            if self.chance.random() < BLIND_SHARE:
                self.blind_until = end
            else:
                self.sees_until = end
        if world.t < self.blind_until:
            return []
        boxes = []
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for p in self.people:
            dx, dy = p.x - self.x, p.y - self.y
            ahead, left = c * dx + s * dy - ROBOT['camera_x'], -s * dx + c * dy
            if not BLIND_NEAR < ahead < 8:
                continue
            turned = p.yaw - math.atan2(dy, dx)
            half = math.hypot(0.27 * math.cos(turned), 0.13 * math.sin(turned))     # from the side he looks narrow
            a, b = 212 - FOCUS * (left + half) / ahead, 212 - FOCUS * (left - half) / ahead
            if min(b, 424) - max(a, 0) > 0.4 * (b - a):
                boxes.append((max(a, 0), 20, min(b, 424), 220, 0.8))
        return boxes

    def picture(self):
        boxes = self.look()

        def find():
            self.boxes = boxes
            black = fakeros.Image(height=240, width=424, encoding='bgr8', data=bytes(240 * 424 * 3))
            self.programs[5].on_picture(self.stamp(black))
        self.later.append((world.t + 0.12, find))

    # ---- what happens ----

    def walk_wild(self):
        """The man goes where he likes, near the robot. But he doesn't walk into it by himself."""
        man, chance = self.people[0], self.chance
        if not self.plan:
            man.speed = man.turning = 0.0
            if world.t < self.rest:
                return
            self.rest = world.t + chance.uniform(2, 14)
            x = self.x + math.copysign(chance.uniform(0.3, 2.8), math.cos(self.yaw))
            if abs(self.y) < 1.2 and (-0.3 < x < 4.6 or 7.5 < x < 11.5):
                side = math.copysign(1.0, man.y)
                if abs(man.x - x) > 3.0:        # he comes out of a door near there
                    man.x, man.y = x + chance.uniform(-0.5, 0.5), side
                self.pace = chance.uniform(0.3, 1.3)
                stop = [(x, chance.uniform(-0.4, 0.4)), chance.uniform(0.5, 6)] if chance.random() < 0.6 else []
                self.plan = [(x, side), *stop, (x + chance.uniform(-0.6, 0.6), -side)]
            return
        goal = self.plan[0]
        if isinstance(goal, float):             # stand still for so many seconds
            man.speed, self.stands = 0.0, self.stands or world.t
            if world.t - self.stands > goal:
                self.plan.pop(0)
                self.stands = None
        elif math.dist(goal, (man.x, man.y)) < 0.05:
            self.plan.pop(0)
        else:
            man.yaw = math.atan2(goal[1] - man.y, goal[0] - man.x)
            ahead = Thing(x=man.x + 0.3 * math.cos(man.yaw), y=man.y + 0.3 * math.sin(man.yaw))
            now, then = self.gaps((self.x, self.y, self.yaw), (man, ahead))
            man.speed = 0.0 if then < 0.30 and then < now else self.pace
            man.swing = 0.35 * math.sin(world.t * 2 * math.pi * man.speed / 0.9)
            self.patience = 0.0 if man.speed else self.patience + STEP
            if self.patience > 4:               # the robot stands in his way: he goes back
                self.plan, self.patience = [(man.x, math.copysign(1.0, man.y))], 0.0

    def step(self, number):
        """Go on by 0.02 s."""
        world.t += STEP
        self.yaw += self.turning * STEP
        self.x += self.speed * math.cos(self.yaw) * STEP
        self.y += self.speed * math.sin(self.yaw) * STEP
        x, y, yaw = self.odom                   # the wheels slip a little: 1 % too far, 3 % too much turning
        yaw += 1.03 * self.turning * STEP
        self.odom = x + 1.01 * self.speed * math.cos(yaw) * STEP, y + 1.01 * self.speed * math.sin(yaw) * STEP, yaw
        self.error += -self.error * STEP / 5 + self.chance.normal(0, 1, 3) * (0.0016, 0.0016, 0.0008)
        self.lid += common.clamp(self.lid_goal - self.lid, -2 * STEP, 2 * STEP)
        if self.kind == 'wild':
            self.walk_wild()
        moving = [*self.people, self.car] if self.car else self.people
        for thing in moving:
            thing.move()
        if number % 2 == 0:
            self.tell('robot', self.x, self.y, self.yaw, self.speed)
            for thing in moving:
                self.tell(thing.name, thing.x, thing.y, thing.yaw)
            spot = common.to_robot((self.x, self.y, self.yaw), np.array([(self.people[0].x, self.people[0].y)]))[0]
            hit = 0.01 if common.body_distance(spot) < 0.06 and spot[0] > common.FRONT_X - 0.05 else 0.0
            world.publish('/joint_states', JointState(name=['lid_joint', 'bumper_left_joint', 'bumper_right_joint'],
                                                      position=[self.lid, hit, hit], velocity=[0.0] * 3))
        if number % 5 == 0:
            self.sense()
            level = Imu()
            level.linear_acceleration.z = 9.8
            world.publish('/sim/imu', level)
            for corner in virtual_esp32.CORNERS:
                world.publish('/sim/edge/' + corner, LaserScan(ranges=[ROBOT['edge_z']] * 3))
            here, pose = self.place(), PoseStamped()
            pose.pose.position.x, pose.pose.position.y = here[:2]
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(here[2] / 2), math.cos(here[2] / 2)
            world.publish('/place/pose', pose)
            world.publish('/place/sure', Bool(data=True))
        if number % 10 == 0:
            self.picture()
        due, self.later = [j for j in self.later if j[0] <= world.t], [j for j in self.later if j[0] > world.t]
        for _, job in due:
            job()
        world.run_timers()
        self.measure()

    def measure(self):
        """How near was it to people while it moved, and did the robot itself come nearer to someone?"""
        state = self.state.get('state')
        self.waited += STEP * (self.drive.get('state') == 'waiting for a person')
        self.on_road += STEP * (5.0 < self.x < 7.0 and self.speed < 0.03 and state in ('DRIVING', 'HOLDING', 'RETURNING'))
        if math.hypot(self.speed, 0.3 * self.turning) < 0.03:       # as in trials.py
            return
        others = [p for p in self.people if p.name != 'customer']
        gaps = self.gaps((self.x, self.y, self.yaw), others)
        yaw = self.yaw + 0.1 * self.turning
        then = self.gaps((self.x + 0.1 * self.speed * math.cos(yaw), self.y + 0.1 * self.speed * math.sin(yaw), yaw), others)
        self.nearest = min(self.nearest, float(gaps.min()))
        self.faults += [float(now) for now, soon in zip(gaps, then) if now < NEAR and now - soon > 0.003]

    def ask(self, **wish):
        """Press a button of the web page, at most once a second."""
        if world.t - self.asked > 1.0:
            self.asked = world.t
            world.publish('/delivery/ask', String(data=json.dumps({'id': 1, **wish})))

    def order(self, door, limit=400):
        """Drive one order, there and back. Return what happened."""
        start, since, last = world.t, world.t, None
        for number in range(1, round(limit / STEP)):
            self.step(number)
            state = self.state.get('state')
            if state != last:
                since, last = world.t, state
            result = self.state['orders'][-1]['result'] if self.state.get('orders') else None
            if state == 'WAITING' and result == 'delivered':
                break
            if state == 'WAITING' and result is None:
                self.ask(do='order', door=door, name='Test', secret=delivery_node.fingerprint('key'))
            elif state == 'LOADING' and world.t - since > 4:
                self.ask(do='go')
            elif state == 'ARRIVED':
                self.ask(do='unlock', token='key')
            elif state == 'OPEN' and world.t - since > 3:
                self.ask(do='close', token='key')
            elif state in ('NEEDS_HELP', 'EMERGENCY_STOP'):
                break
        return Thing(home=state == 'WAITING' and result == 'delivered', note=self.state['note'], seconds=world.t - start, waited=self.waited,
                     on_road=self.on_road, nearest=self.nearest, faults=self.faults)


def one(job):
    """Drive one order. The number decides everything that happens by chance."""
    number, kind = job
    return Street(number, kind).order('23'[number % 2])


def main():
    kind, orders = sys.argv[1] if len(sys.argv) > 1 else 'man', int(sys.argv[2]) if len(sys.argv) > 2 else 48
    began = time.time()
    with multiprocessing.get_context('spawn').Pool(max(1, multiprocessing.cpu_count() - 2)) as pool:
        done = pool.map(one, [(number, kind) for number in range(orders)], chunksize=1)

    def middle(values):
        return sorted(values)[len(done) // 2]
    print(f'{orders} orders ({kind}), {FOLDER}')
    print(f'  delivered, and home again without help: {sum(d.home for d in done)}')
    for note in sorted({d.note for d in done if not d.home}):
        print(f'    the others: {note} ({sum(d.note == note and not d.home for d in done)} times)')
    if kind != 'nobody':
        near = [100 * d.nearest for d in done]
        print(f'  nearest to a person while it moved: {min(near):.0f} cm, middle {middle(near):.0f} cm')
        print(f'  under 10 cm in {sum(n < 10 for n in near)} orders, under 30 cm in {sum(n < 30 for n in near)}')
        print(f'  came nearer by itself to someone closer than 30 cm: in {sum(bool(d.faults) for d in done)} orders, '
              f'{sum(len(d.faults) for d in done) * STEP / orders:.1f} s for each order')
    print(f'  middle time: {middle(d.seconds for d in done):.0f} s, waited for people: {middle(d.waited for d in done):.0f} s')
    print(f'  longest stand on the road: {max(d.on_road for d in done):.1f} s')
    print(f'  ({time.time() - began:.0f} s to calculate)')


if __name__ == '__main__':
    main()

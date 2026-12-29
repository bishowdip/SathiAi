#!/usr/bin/env python3
"""
Drive the robot by hand once, to draw the map and to show it the doors.

It starts at its home. Press p at each corner and a number at each door. The robot
may later drive straight from each mark to the next one, so nothing may stand between
two marks. m saves everything: map.pgm, map.yaml and street.yaml.
"""
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import termios
import time
import tty

from delivery_robot.common import HALF_WIDTH, KEEP
from delivery_robot.place_node import find_place, WallMap
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

FOLDER = Path(os.environ['SATHI_CONFIG'])
KEYS = {'w': (0.2, 0.0), 'a': (0.0, 0.4), 'd': (0.0, -0.4), 'q': (0.15, 0.3), 'e': (0.15, -0.3)}
HOLD = 0.6          # seconds that one key press counts. Hold the key to go on
SAME = 0.5          # metres: a mark this near to an old one is the same place
COLOURS = ['0.80 0.15 0.12', '0.12 0.30 0.80', '0.10 0.55 0.25', '0.85 0.55 0.10', '0.45 0.20 0.65',
           '0.10 0.55 0.60', '0.70 0.25 0.50', '0.40 0.35 0.15', '0.35 0.35 0.40']
HELP = """
Hold w: ahead, a: turn left, d: turn right, q and e: ahead in a curve. Space: stop.
p: mark a corner or crossing. 1 to 9: mark this door. u: forget the last mark.
m: save the map and finish. x: finish without saving.
"""


class Marks:
    """The places that were marked, and which of them are joined."""

    def __init__(self):
        self.nodes, self.paths, self.last = {'home': (0.0, 0.0)}, [], 'home'
        self.steps = []         # to take a mark back

    def add(self, name, place):
        """Mark a place. name is a door's number, or None for a corner. Return what happened."""
        self.steps.append((dict(self.nodes), list(self.paths), self.last))
        near = [n for n, p in self.nodes.items() if math.dist(p, place) < SAME and (name is None or n == name)]
        if near:
            name = min(near, key=lambda n: math.dist(self.nodes[n], place))
        elif name in self.nodes:
            self.steps.pop()
            return f'Door {name} is already somewhere else. Press u to take a mark back.'
        else:
            name = name or f'p{sum(n[0] == "p" for n in self.nodes) + 1}'
            self.nodes[name] = (round(place[0], 2), round(place[1], 2))
        pair = sorted((self.last, name))
        if self.last != name and pair not in self.paths:
            self.paths.append(pair)
        self.last = name
        return f'Marked: {name}. Marks so far: {", ".join(self.nodes)}'

    def undo(self):
        """Take the last mark back."""
        if not self.steps:
            return 'There is no mark to take back.'
        self.nodes, self.paths, self.last = self.steps.pop()
        return f'Taken back. Marks: {", ".join(self.nodes)}'

    def too_narrow(self, walls):
        """Return the paths that lead through a wall, or too near past one."""
        bad = []
        for a, b in self.paths:
            line = np.linspace(self.nodes[a], self.nodes[b], 100)
            if walls.distance(line).min() < HALF_WIDTH:
                bad.append(f'{a} to {b}')
        return bad

    def street(self):
        """Return everything for street.yaml, as in the simulation."""
        doors = {name: {'name': f'Door {name}', 'colour': COLOURS[int(name) - 1], 'mark': list(self.nodes[name])}
                 for name in sorted(self.nodes) if name.isdigit()}
        return {'doors': doors, 'nodes': {n: list(p) for n, p in self.nodes.items()},
                'paths': [[a, b, 0] for a, b in self.paths], 'crossings': []}


class Teacher(Node):
    """Drives by keyboard and collects the marks."""

    def __init__(self):
        super().__init__('teacher')
        self.marks, self.walls, self.safety = Marks(), None, ''
        self.speed, self.until = (0.0, 0.0), 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.motors = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'walls', WallMap(m)), KEEP)
        self.create_subscription(String, '/safety/status', self.on_safety, 10)

    def on_safety(self, msg):
        good = ('driving', 'standing still')
        if msg.data not in good and msg.data != self.safety:
            print('  ' + msg.data)
        elif msg.data in good and self.safety not in good:
            print('  all is well, you can drive')
        self.safety = msg.data

    def drive(self):
        """Send the speed of the last key, or 0."""
        go = Twist()
        if time.monotonic() < self.until:
            go.linear.x, go.angular.z = self.speed
        self.motors.publish(go)

    def mark(self, name):
        """Mark the place where the robot stands."""
        place = find_place(self.buffer)
        return self.marks.add(name, place[:2]) if place else 'No map yet. Wait a moment.'

    def save(self):
        """Write the map and the marks. Return True if both are there."""
        if not any(name.isdigit() for name in self.marks.nodes):
            print('Mark at least one door first: stop there and press its number.')
            return False
        bad = self.marks.too_narrow(self.walls) if self.walls else []
        if bad:
            print('A straight line between these marks is too near to a wall: ' + '; '.join(bad))
            print('Press u until they are gone. Then drive there again, with a p at each corner.')
            return False
        done = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(FOLDER / 'map')],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if done.returncode or not (FOLDER / 'map.yaml').exists():
            print('The map could not be saved. Try m again.')
            return False
        text = '# Made by teach.py. You may change the doors\' names.\n'
        (FOLDER / 'street.yaml').write_text(text + yaml.safe_dump(self.marks.street(), default_flow_style=None))
        print('Saved. Put the robot back at its home, looking the same way as at the start.')
        return True

    def key(self, key):
        """Do what a key says. Return True to finish."""
        if key in KEYS:
            self.speed, self.until = KEYS[key], time.monotonic() + HOLD
            return False
        self.until = 0.0
        if key == 'p' or key in '123456789':
            print(self.mark(None if key == 'p' else key))
        elif key == 'u':
            print(self.marks.undo())
        elif key == 'm':
            self.drive()
            return self.save()
        return key == 'x'


def main():
    """Run until m or x."""
    rclpy.init()
    teacher = Teacher()
    print(HELP)
    before = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin)
        while True:
            key = ''
            while select.select([sys.stdin], [], [], 0)[0]:
                key = os.read(sys.stdin.fileno(), 1).decode('ascii', 'ignore')
            if key and teacher.key(key):
                return
            teacher.drive()
            end = time.monotonic() + 0.05
            while time.monotonic() < end:
                rclpy.spin_once(teacher, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, before)


if __name__ == '__main__':
    main()

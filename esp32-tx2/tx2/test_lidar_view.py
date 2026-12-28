"""Tests of the lidar's picture. They need no lidar and no ROS: pytest test_lidar_view.py."""
import json
import math
from urllib.request import urlopen

from lidar_view import describe, find_points, View


def one_thing(angle, away, beams=360):
    """Return a turn in which only one beam meets something."""
    ranges = [math.inf] * beams
    ranges[round((angle + math.pi) / (2 * math.pi) * beams) % beams] = away
    return ranges, -math.pi, 2 * math.pi / beams, 0.05, 12.0


def test_ahead_left_behind_and_right():
    for angle, x, y, side in ((0, 1, 0, 'ahead'), (math.pi / 2, 0, 1, 'on the left'),
                              (math.pi, -1, 0, 'behind'), (-math.pi / 2, 0, -1, 'on the right')):
        points = find_points(*one_thing(angle, 1.0))
        assert len(points) == 1 and math.dist(points[0], (x, y)) < 0.01
        assert describe(points, 360, 10.0).endswith('Nearest: 1.00 m, ' + side)


def test_beams_without_an_echo_are_no_points():
    assert find_points([math.inf, 0.0, math.nan, 0.01, 99.0, 2.0], 0.0, 0.1, 0.05, 12.0) == [
        (round(2 * math.cos(0.5), 3), round(2 * math.sin(0.5), 3))]
    assert 'sees nothing' in describe([], 360, 10.0)


def test_the_page_gets_the_newest_turn():
    view = View(port=0)
    address = 'http://localhost:{}'.format(view.server.server_address[1])
    assert 'Nothing from the lidar' in json.load(urlopen(address + '/scan'))['text']
    view.show(*one_thing(0, 1.5))
    answer = json.load(urlopen(address + '/scan'))
    assert answer['points'] == [[1.5, 0.0]] and 'Nearest: 1.50 m, ahead' in answer['text']
    assert b'Lidar test' in urlopen(address + '/').read()
    view.server.shutdown()

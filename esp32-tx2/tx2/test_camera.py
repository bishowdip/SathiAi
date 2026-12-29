"""Tests of the camera's programs. They need no camera and no ROS: pytest test_camera.py."""
import socket
import time
from urllib.error import HTTPError
from urllib.request import urlopen

import camera
from camera import Camera, HEIGHT, WIDTH
from camera_view import describe, Page
import cv2
import numpy as np
import pytest


def plain(blue, green, red):
    """Return the bytes of a picture in one colour, as NVIDIA's program sends them."""
    return bytes((blue, green, red, 0)) * (WIDTH * HEIGHT)


def wait_for(look, seconds=3.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        found = look()
        if found is not None:
            return found
        time.sleep(0.01)
    raise AssertionError('no picture came')


@pytest.fixture
def eye():
    found = Camera(port=0)
    found.port = found.door.getsockname()[1]
    return found


def test_pictures_arrive_whole_and_only_once(eye):
    with socket.create_connection(('127.0.0.1', eye.port)) as sender:
        data = plain(10, 20, 30)
        for start in range(0, len(data), 77777):        # pieces that end in the middle of a dot
            sender.sendall(data[start:start + 77777])
        picture = wait_for(eye.look)
        assert picture.shape == (HEIGHT, WIDTH, 3) and (picture == (10, 20, 30)).all()
        assert eye.look() is None
        sender.sendall(plain(1, 1, 1) + plain(2, 2, 2) + plain(3, 3, 3))
        time.sleep(0.5)
        assert (eye.look() == 3).all()                  # it was busy: only the newest one counts


def test_a_broken_picture_does_not_shift_the_next_one(eye):
    with socket.create_connection(('127.0.0.1', eye.port)) as sender:
        sender.sendall(plain(200, 0, 0)[:-1001])        # the camera program ends too early
    with socket.create_connection(('127.0.0.1', eye.port)) as sender:
        sender.sendall(plain(10, 20, 30))
        assert (wait_for(eye.look) == (10, 20, 30)).all()


def test_upside_down():
    turned = Camera(port=0, upside_down=True)
    data = np.zeros((HEIGHT, WIDTH, 4), np.uint8)
    data[0, 0] = 255                                    # one bright dot at the top left
    with socket.create_connection(turned.door.getsockname()) as sender:
        sender.sendall(data.tobytes())
        picture = wait_for(turned.look)
    assert (picture[-1, -1] == 255).all() and picture.sum() == 3 * 255


def test_a_camera_that_goes_silent_is_noticed(eye, monkeypatch):
    monkeypatch.setattr(camera, 'SILENT', 0.3)
    with socket.create_connection(('127.0.0.1', eye.port)) as sender:
        sender.sendall(plain(1, 2, 3))
        wait_for(eye.look)
        assert not eye.silent()
        time.sleep(0.5)
        assert eye.silent()


def test_only_the_whole_link_shows_the_picture():
    page = Page('secret', port=0)
    address = 'http://localhost:{}/'.format(page.server.server_address[1])
    assert b'Waiting for the camera' in urlopen(address + 'secret/text').read()
    page.good_until = 0.0
    assert b'No picture from the camera' in urlopen(address + 'secret/text').read()
    page.show(np.zeros((HEIGHT, WIDTH, 3), np.uint8), [((100, 50, 200, 300), 0.8, 2.13)], True)
    shown = cv2.imdecode(np.frombuffer(urlopen(address + 'secret/picture?7').read(), np.uint8), cv2.IMREAD_COLOR)
    assert shown.shape == (HEIGHT, WIDTH, 3)
    assert shown[250, 100].max() > 100 and shown[250, 400].max() < 20       # the box is drawn, the rest is black
    assert b'1 person: 2.1 m' in urlopen(address + 'secret/text').read()
    assert b'Camera test' in urlopen(address + 'secret/').read()
    for wrong in ('', 'picture', 'text', 'secre/picture', 'secret2/picture', '/picture', 'secret/other', '%73ecret/picture'):
        with pytest.raises(HTTPError) as refused:
            urlopen(address + wrong)
        assert refused.value.code == 404
    page.server.shutdown()


def test_without_a_key_nobody_sees_the_picture():
    page = Page('', port=0)
    for path in ('/', '/picture', '//picture'):
        with pytest.raises(HTTPError):
            urlopen('http://localhost:{}'.format(page.server.server_address[1]) + path)
    page.server.shutdown()


def test_the_line_says_what_is_known():
    box = (0, 0, 9, 9)
    assert describe([], 5.0, True) == '5.0 pictures a second. Nobody in sight.'
    assert describe([(box, 0.9, 1.04), (box, 0.5, 3.0)], 5.0, True).endswith('2 people: 1.0 m, 3.0 m')
    assert describe([(box, 0.9, None)], 5.0, True).endswith('1 person: the lidar sees nothing there')
    assert 'Without the lidar' in describe([(box, 0.9, None)], 5.0, False)

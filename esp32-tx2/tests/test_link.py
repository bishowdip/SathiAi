"""
Run the real ESP32 program on a pretend board, and talk to it over a pretend cable.

    pip install pytest pyserial
    pytest tests

Needs Linux and g++. The motors, wires and timing of the real board still need
their own tests.
"""
import math
import os
import re
import subprocess
import sys
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tx2'))
from sathi_link import checksum, Esp32Link, pack, unpack    # noqa: E402

SKETCH = os.path.join(HERE, '..', 'esp32', 'sathi_esp32')
LIGHT = 2
LEFT_A, LEFT_B, RIGHT_A, RIGHT_B, ENABLE, LOCK, LID = 27, 33, 25, 26, 32, 15, 12


class Board:
    """The pretend board, with every part wired. Maybe not the lid switch."""

    def __init__(self, program, lid=True):
        self.process = subprocess.Popen(
            [program], stdin=subprocess.PIPE, stdout=subprocess.PIPE, universal_newlines=True)
        self.port = self.process.stdout.readline().strip()
        self.outputs, self.log = {}, []
        threading.Thread(target=self.read, daemon=True).start()
        self.do('i2c 1')
        for pin in (4, 13, 14, 5) + ((LID,) if lid else ()):
            self.do('pin {} 0'.format(pin))     # there is floor, and the lid is closed

    def read(self):
        for line in self.process.stdout:
            at, what, *rest = line.split()
            if what in ('pin', 'pwm'):
                self.outputs[int(rest[0])] = int(rest[1])
            self.log.append((int(at), what, rest))

    def do(self, text):
        self.process.stdin.write(text + '\n')
        self.process.stdin.flush()

    def when(self, *wanted):
        """Return the board's time of the newest event that begins like this."""
        return [at for at, what, rest in self.log if [what, *rest][:len(wanted)] == list(wanted)][-1]


@pytest.fixture(scope='session')
def programs(tmp_path_factory):
    """Build the ESP32 program once for each kind of motor driver."""
    built = {}
    for motors in ('MOTORS_TWO_PWM', 'MOTORS_PWM_DIR'):
        folder = tmp_path_factory.mktemp(motors)
        for name in os.listdir(SKETCH):
            with open(os.path.join(SKETCH, name)) as file:
                text = file.read()
            if name == 'config.h':
                text = re.sub(r'(#define HAVE_\w+ +)0', r'\g<1>1', text)
                text = re.sub(r'#define MOTORS MOTORS_\w+', '#define MOTORS ' + motors, text)
            (folder / name).write_text(text)
        built[motors] = str(folder / 'board')
        subprocess.check_call([
            'g++', '-std=gnu++2a', '-Wall', '-I', str(folder), '-I', HERE + '/fake_board',
            HERE + '/fake_board/main.cpp', '-o', built[motors], '-lutil'])
    return built


@pytest.fixture
def board(programs):
    made = Board(programs['MOTORS_TWO_PWM'])
    yield made
    made.process.stdin.close()
    made.process.wait(2)


@pytest.fixture
def link(board):
    made = Esp32Link(board.port)
    run(made, 1.3)              # the box needs a moment to lock
    yield made
    made.close()


def run(link, seconds, speed=(0.0, 0.0)):
    """Do what a driving program does: send a speed, and listen, 20 times a second."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if speed:
            link.drive(*speed)
        link.update()
        time.sleep(0.05)


def moving(board):
    return board.outputs.get(LIGHT, 0) == 1


def test_messages():
    assert pack('V,0.300,-0.250') == b'V,0.300,-0.250*7F\n'     # the example in the group's guide
    assert unpack(b'O,15230,15411*4A') == ['O', '15230', '15411']
    assert checksum('T,0,0') == 0x54
    for bad in (b'', b'*', b'V,1*00', b'\xff\xfe*12', b'V,0.3', b'V*1*2*3'):
        assert unpack(bad) is None


def test_it_drives_both_ways_and_turns(board, link):
    assert link.status == 'ok'
    run(link, 0.8, (0.2, 0.0))
    assert board.outputs[LEFT_A] == board.outputs[RIGHT_A] > 300
    assert board.outputs.get(LEFT_B, 0) == board.outputs.get(RIGHT_B, 0) == 0
    assert board.outputs[ENABLE] == 1
    run(link, 1.0, (-0.2, 0.0))
    assert board.outputs[LEFT_B] == board.outputs[RIGHT_B] > 300
    assert board.outputs[LEFT_A] == board.outputs[RIGHT_A] == 0
    run(link, 1.0, (0.0, 1.0))      # to the left: the right wheel goes ahead
    assert board.outputs[RIGHT_A] > 0 and board.outputs[LEFT_B] > 0


@pytest.mark.parametrize('attempt', range(5))
def test_motors_stop_when_the_tx2_goes_silent(board, link, attempt):
    run(link, 1.0, (0.3, 0.0))
    assert moving(board)
    link.drive(0.3, 0.0)
    last = time.monotonic() * 1000
    time.sleep(0.7)
    assert not moving(board)
    assert board.when('pin', str(LIGHT), '0') - last < 500      # the group's limit
    run(link, 0.4, (0.3, 0.0))      # it doesn't drive on by itself
    assert not moving(board) and link.status == 'waiting for speed 0'
    run(link, 0.2)
    run(link, 0.4, (0.3, 0.0))
    assert moving(board)


@pytest.mark.parametrize('pin, level, name', [
    (17, 0, 'bumper'), (4, 1, 'front edge'), (13, 1, 'front edge')])
def test_danger_in_front(board, link, pin, level, name):
    run(link, 0.8, (0.3, 0.0))
    board.do('pin {} {}'.format(pin, level))
    run(link, 0.4, (0.3, 0.5))
    assert not moving(board) and link.status == name
    stopped = board.when('pin', str(LIGHT), '0') - board.when('did', 'pin', str(pin), str(level))
    assert stopped < 50
    run(link, 0.5, (-0.3, 0.0))     # it may back away, slowly
    assert 0 < board.outputs[LEFT_B] < 250
    board.do('pin {} {}'.format(pin, 1 - level))
    run(link, 0.4, (0.3, 0.0))      # still careful
    assert not moving(board)
    run(link, 0.2)
    assert link.status == 'ok'
    run(link, 0.4, (0.3, 0.0))
    assert moving(board)


def test_edge_behind(board, link):
    board.do('pin 5 1')
    run(link, 0.4, (-0.3, 0.0))
    assert not moving(board) and link.status == 'rear edge' and link.edges['rear_right']
    run(link, 0.4, (0.3, 0.0))
    assert moving(board)


def test_sonar(board, link):
    board.do('sonar 19 0.52')
    run(link, 0.5)
    assert link.sonar['front'] == pytest.approx(0.52, abs=0.05)
    assert math.isinf(link.sonar['left'])
    board.do('sonar 19 0.10')
    run(link, 0.5, (0.2, 0.0))
    assert not moving(board) and link.status == 'too close'
    board.do('sonar 19 -1')
    run(link, 0.8, (0.2, 0.0))
    assert moving(board)
    board.do('sonar 23 -2')         # a loose wire
    run(link, 0.6, (0.2, 0.0))
    assert not moving(board) and link.status == 'sonar silent' and link.sonar['left'] is None


def test_an_empty_room_is_not_a_broken_sonar(board, link):
    seen = set()
    for _ in range(40):
        run(link, 0.05, (0.2, 0.0))
        seen.add(link.status)
    assert seen == {'ok'}


def test_box_opens_only_while_it_stands(board, link):
    shut = board.outputs[LOCK]
    run(link, 0.5, (0.3, 0.0))
    link.set_box(True)
    run(link, 0.4, (0.3, 0.0))
    assert not link.box_open and moving(board) and board.outputs[LOCK] == shut


def open_box(board, link):
    link.set_box(True)
    run(link, 0.2)
    assert link.box_open and link.status == 'box open'


def held(board, link, seconds):
    """Return True if the motors stay off and the box stays open all the time."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        run(link, 0.05, (0.3, 0.0))
        if moving(board) or not link.box_open or link.status != 'box open':
            return False
    return True


def test_asking_to_lock_is_not_enough(board, link):
    shut = board.outputs[LOCK]
    open_box(board, link)
    board.do('pin 12 1')            # the customer opens the lid
    assert held(board, link, 0.5)
    link.set_box(False)
    assert held(board, link, 2.0)   # the lid is still open
    assert board.outputs[LOCK] != shut
    board.do('pin 12 0')
    assert held(board, link, 0.6)   # the lid is closed, but the lock needs time
    run(link, 1.0, (0.3, 0.0))
    assert moving(board) and link.box_open is False and board.outputs[LOCK] == shut
    closed = board.when('did', 'pin', '12', '0')
    locked = board.when('pwm', str(LOCK))
    assert locked - closed >= 290                                   # LID_TIME
    assert board.when('pin', str(LIGHT), '1') - locked >= 490       # LOCK_TIME


def test_a_closed_lid_is_not_enough(board, link):
    open_box(board, link)
    board.do('pin 12 1')
    run(link, 0.2)
    board.do('pin 12 0')
    assert held(board, link, 1.5)   # nobody has asked to lock it


def test_a_lid_that_bounces_is_not_closed(board, link):
    open_box(board, link)
    board.do('pin 12 1')
    link.set_box(False)
    for _ in range(6):
        board.do('pin 12 0')
        assert held(board, link, 0.15)
        board.do('pin 12 1')
        assert held(board, link, 0.05)


def test_lid_opens_while_it_drives(board, link):
    run(link, 0.8, (0.3, 0.0))
    board.do('pin 12 1')            # forced, or the switch has lost its wire
    run(link, 0.3, (0.3, 0.0))
    assert not moving(board) and link.box_open and link.status == 'box open'
    assert board.when('pin', str(LIGHT), '0') - board.when('did', 'pin', '12', '1') < 50
    board.do('pin 12 0')
    assert held(board, link, 1.2)   # it waits until someone asks to lock it
    link.set_box(False)
    run(link, 1.2, (0.3, 0.0))
    assert moving(board) and not link.box_open


def test_missing_lid_switch_counts_as_open(programs):
    board = Board(programs['MOTORS_TWO_PWM'], lid=False)
    link = Esp32Link(board.port)
    run(link, 0.5)
    link.set_box(False)
    assert held(board, link, 2.0)
    assert LOCK not in board.outputs        # after a restart, the lock stays where it was
    link.close()
    board.process.stdin.close()


def test_gyro(board, link):
    run(link, 1.2)              # after a failure, it tries again each second
    assert link.gyro == pytest.approx([0, 0, 9.81, 0, 0, 0], abs=0.01)


@pytest.mark.parametrize('bad', [
    b'V,0.3,0*00\n', b'V,0.3,0\n', pack('V,nan,0'), pack('V,inf,0'), pack('V,0.3'), pack('V,0.3,0,1'),
    pack('V,,'), b'go\n', b'x' * 500 + b'\n', bytes(range(128, 256)) + b'\n'], ids=range(10))
def test_bad_lines_never_move_it(board, link, bad):
    for _ in range(8):
        link.serial.write(pack('V,0,0'))
        link.serial.write(bad)
        link.update()
        time.sleep(0.05)
        assert not moving(board)
    run(link, 0.3)
    run(link, 0.3, (0.2, 0.0))
    assert moving(board)


def test_words_in_the_serial_monitor(board, link):
    link.serial.write(b'test\r\n')
    time.sleep(0.6)
    link.serial.write(b'go\r\n')
    time.sleep(1.0)
    assert moving(board)
    link.serial.write(b'open\r\n')
    time.sleep(2.0)
    assert not moving(board)
    text = link.serial.read(10000).decode()
    assert 'motors: TURNING (ok)' in text and 'bumper: free' in text
    assert 'motors: off (no command)' in text and 'Not while it drives' in text


def test_the_cable_comes_back(programs, board, link):
    run(link, 0.3)
    board.process.kill()
    board.process.wait()
    run(link, 0.3)
    assert not link.connected and link.status is None and link.bumper is None
    second = Board(programs['MOTORS_TWO_PWM'])
    link.wanted_port = second.port
    run(link, 3.5)
    assert link.connected and link.status == 'ok'
    second.process.stdin.close()


def test_direction_driver(programs):
    board = Board(programs['MOTORS_PWM_DIR'])
    link = Esp32Link(board.port)
    run(link, 1.3)
    run(link, 0.6, (0.2, 0.0))
    assert board.outputs[LEFT_A] > 300 and board.outputs.get(LEFT_B, 0) == 0
    run(link, 0.8, (-0.2, 0.0))
    assert board.outputs[LEFT_A] > 300 and board.outputs[LEFT_B] == 1
    link.close()
    time.sleep(0.6)
    assert board.outputs[LEFT_A] == board.outputs[RIGHT_A] == 0
    board.process.stdin.close()

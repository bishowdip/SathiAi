#!/usr/bin/env python3
"""
Connect the TX2 to the ESP32 over the USB cable.

Run it alone to try the connection, without ROS 2:

    python3 sathi_link.py                       # finds the ESP32 by itself
    python3 sathi_link.py --port /dev/ttyUSB0   # or name its port

Other programs use the class Esp32Link. link_node.py does that for ROS 2.
Works with Python 3.6 and newer. It needs pyserial: sudo apt install python3-serial
"""
import argparse
import math
import sys
import time

import serial
from serial.tools import list_ports

BAUD = 115200
PERIOD = 0.05           # seconds between two speed commands. The ESP32 stops after 0.2
SILENT = 1.0            # seconds without a message: the connection is lost
USB_CHIPS = (0x10C4, 0x1A86)    # makers of the USB chips on ESP32 boards. The lidar has one too
SIDES = ('left', 'front', 'right')
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def checksum(text):
    """Return the XOR of all letters."""
    result = 0
    for letter in text.encode('ascii'):
        result ^= letter
    return result


def pack(text):
    """Return a message with its checksum, ready for the cable."""
    return '{}*{:02X}\n'.format(text, checksum(text)).encode('ascii')


def unpack(line):
    """Return the message as a list of texts, or None if it is damaged."""
    try:
        text, star, code = line.decode('ascii').strip().rpartition('*')
        if not star or len(code) != 2 or int(code, 16) != checksum(text):
            return None
    except ValueError:          # strange letters
        return None
    return text.split(',')


class Esp32Link:
    """
    The connection to the ESP32.

    Call drive() and update() again and again, about 20 times a second. drive()
    never repeats a command by itself. So when your program hangs, the ESP32
    hears nothing and stops the motors.
    """

    def __init__(self, port=None):
        self.wanted_port = port
        self.serial = None
        self.buffer = b''
        self.last_heard = None
        self.next_try = 0.0
        self.problem = 'not connected yet'
        self.on_message = None      # called with each good message's letter
        self.forget()

    def forget(self):
        """Forget what the sensors said. None means: not known, or not wired."""
        self.status = None          # 'ok', or why the ESP32 holds the motors
        self.bumper = None          # True: pressed
        self.edges = dict.fromkeys(CORNERS)     # True: no floor there
        self.sonar = dict.fromkeys(SIDES)       # metres, or inf: nothing there
        self.gyro = None            # pull x, y, z in m/s2, turning x, y, z in rad/s
        self.wheels = None          # metres rolled left and right, and metres between the wheels
        self.box_open = None        # False only when the lid is closed and the lock is shut

    @property
    def connected(self):
        """Return True while the ESP32 talks to us."""
        return self.last_heard is not None and time.monotonic() - self.last_heard < SILENT

    def drive(self, forward, turning):
        """Ask for a speed: m/s ahead, and rad/s to the left."""
        if math.isfinite(forward) and math.isfinite(turning):
            self.send('V,{:.3f},{:.3f}'.format(forward, turning))

    def set_box(self, is_open):
        """
        Ask to open or lock the box. Look at box_open to see if it has happened.

        The ESP32 refuses to open it while it drives, and locks it only when the
        lid is closed.
        """
        self.send('L,{:d}'.format(bool(is_open)))

    def send(self, text):
        """Send one message, if there is a connection."""
        if self.serial is None:
            return
        try:
            self.serial.write(pack(text))
        except (serial.SerialException, OSError) as error:
            self.close(error)

    def update(self):
        """Read everything that has come. Connect again if the cable was out."""
        if self.serial is None:
            if time.monotonic() >= self.next_try:
                self.connect()
            return
        try:
            self.buffer += self.serial.read(self.serial.in_waiting)
        except (serial.SerialException, OSError) as error:
            self.close(error)
            return
        *lines, self.buffer = self.buffer.split(b'\n')
        self.buffer = self.buffer[-200:]
        for line in lines:
            message = unpack(line)
            if message:
                self.on_line(message)
        if not self.connected:
            self.forget()
            self.problem = 'the ESP32 is silent. Is its program loaded?'

    def on_line(self, message):
        """Remember what one message says."""
        kind, values = message[0], message[1:]
        try:
            if kind == 'P':
                self.status = values[1]
            elif kind == 'T':
                self.bumper = known(values[0])
            elif kind == 'E':
                self.edges = dict(zip(CORNERS, [known(value) for value in values]))
            elif kind == 'R':
                self.sonar = dict(zip(SIDES, [distance(value) for value in values]))
            elif kind == 'G':
                self.gyro = [float(value) for value in values]
            elif kind == 'O':
                self.wheels = [float(value) for value in values]
            elif kind == 'L':
                self.box_open = known(values[0])
            elif kind == 'H':       # the ESP32 has just started
                self.forget()
            else:
                return
        except (ValueError, IndexError):
            return
        self.last_heard = time.monotonic()
        self.problem = None
        if self.on_message:
            self.on_message(kind)

    def connect(self):
        """Open the ESP32's port. Try again after 2 seconds if that fails."""
        self.next_try = time.monotonic() + 2.0
        ports = [self.wanted_port] if self.wanted_port else [
            port.device for port in list_ports.comports() if port.vid in USB_CHIPS]
        if not ports:
            self.problem = 'no ESP32 found. Is its USB cable in?'
        for port in ports:
            try:
                candidate = open_port(port)
            except (serial.SerialException, OSError) as error:
                self.problem = explain(port, error)
                continue
            if self.wanted_port or talks_like_esp32(candidate):
                self.serial = candidate
                self.buffer = b''
                self.last_heard = time.monotonic()      # give it a moment to speak
                self.problem = None
                return
            candidate.close()
            self.problem = 'no ESP32 found. Something else is on ' + port

    def close(self, error=None):
        """Close the port, and forget what the sensors said."""
        if self.serial is not None:
            self.serial.close()
        self.serial = None
        self.last_heard = None
        self.forget()
        self.problem = 'the cable is out ({})'.format(error)


def known(value):
    """Return True or False, or None for a sensor that is not wired."""
    return {'0': False, '1': True}.get(value)


def distance(value):
    """Return metres, inf for "nothing there", or None for "no answer"."""
    metres = float(value)
    if metres >= 0:
        return metres
    return math.inf if metres == -1 else None


def open_port(name):
    """Open a serial port without restarting the board, if the board allows it."""
    port = serial.Serial(baudrate=BAUD, timeout=0, write_timeout=0.1)
    port.port = name
    port.dtr = False        # these two wires can restart an ESP32
    port.rts = False
    if hasattr(port, 'exclusive'):
        port.exclusive = True       # no second program on the same port
    port.open()
    return port


def talks_like_esp32(port):
    """Listen for up to 2 seconds for one good message. The lidar sends none."""
    data = b''
    end = time.monotonic() + 2.0
    try:
        while time.monotonic() < end:
            data += port.read(port.in_waiting)
            if any(unpack(line) for line in data.split(b'\n')[:-1]):
                return True
            time.sleep(0.05)
    except (serial.SerialException, OSError):
        pass
    return False


def explain(port, error):
    """Return a hint for the two most common errors."""
    text = str(error)
    if 'ermission' in text:
        return ('no permission for {}. Run: sudo usermod -aG dialout $USER '
                'and then restart the TX2'.format(port))
    if 'lock' in text or 'busy' in text:
        return 'another program uses ' + port
    return text


# ---- The test screen ----

KEYS = {'w': (0.1, 0.0), 's': (-0.1, 0.0), 'a': (0.0, 0.5), 'd': (0.0, -0.5)}
HOLD = 0.6      # seconds that one key press counts. Hold the key to go on
HELP = ('Hold w: ahead, s: back, a: left, d: right. Space: stop.\n'
        'o: open the box, l: lock it, q: quit.\n')


def describe(link):
    """Return one line that shows everything the ESP32 says."""
    if not link.connected or link.problem:
        return 'NO CONNECTION: {}'.format(link.problem or 'waiting for the ESP32')
    parts = ['motors: ' + (link.status or '?')]
    if link.bumper is not None:
        parts.append('bumper: ' + ('PRESSED' if link.bumper else 'free'))
    if None not in link.edges.values():
        parts.append('no floor: ' + (', '.join(
            name for name in CORNERS if link.edges[name]) or 'nowhere'))
    if any(value is not None for value in link.sonar.values()):
        parts.append('cm: ' + ' '.join(
            '?' if value is None else '-' if math.isinf(value) else '{:.0f}'.format(value * 100)
            for value in (link.sonar[side] for side in SIDES)))
    if link.wheels:
        parts.append('rolled: {:.2f} {:.2f} m'.format(*link.wheels[:2]))
    if link.gyro:
        parts.append('pull: ' + ' '.join('{:.1f}'.format(value) for value in link.gyro[:3]))
    if link.box_open is not None:
        parts.append('box: ' + ('NOT LOCKED' if link.box_open else 'locked'))
    return ' | '.join(parts)


def test_screen(link):
    """Drive with the keyboard, and show the sensors."""
    import select
    import termios
    import tty

    print(HELP)
    before = termios.tcgetattr(sys.stdin)
    speed, until, shown = (0.0, 0.0), 0.0, None
    try:
        tty.setcbreak(sys.stdin)
        while True:
            key = ''
            while select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
                if not key:
                    return
            if key == 'q':
                return
            if key in KEYS:
                speed, until = KEYS[key], time.monotonic() + HOLD
            elif key == ' ':
                until = 0.0
            elif key and key in 'ol':
                link.set_box(key == 'o')
            driving = time.monotonic() < until
            link.drive(*(speed if driving else (0.0, 0.0)))
            link.update()
            line = ('> ' if driving else '  ') + describe(link)
            if line != shown:
                print(line)
                shown = line
            time.sleep(PERIOD)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, before)
        link.drive(0.0, 0.0)
        link.close('finished')


def main():
    """Start the test screen."""
    parser = argparse.ArgumentParser(description='Try the connection to the ESP32')
    parser.add_argument('--port', help='for example /dev/ttyUSB0')
    test_screen(Esp32Link(parser.parse_args().port))


if __name__ == '__main__':
    main()

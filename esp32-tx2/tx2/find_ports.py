#!/usr/bin/env python3
"""
Find out which USB port is the ESP32 and which is the lidar. Prints two names.

Both can be called ttyUSB0, and the two can swap. But only the ESP32 sends our messages.
"""
import glob
import os
import sys

import serial
from sathi_link import explain, open_port, talks_like_esp32


def lasting_name(port):
    """Return the name of the USB socket. It stays the same when the cable was out."""
    for name in sorted(glob.glob('/dev/serial/by-path/*')):
        if os.path.realpath(name) == port:
            return name
    return port


def main():
    """Print the port of the ESP32 and of the lidar."""
    ports, esp32 = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')), None
    for port in ports:
        try:
            opened = open_port(port)
        except (serial.SerialException, OSError) as error:
            sys.exit(explain(port, error))
        if talks_like_esp32(opened):
            esp32 = port
        opened.close()
        if esp32:
            break
    if not esp32:
        sys.exit('No ESP32 found on: {}. Is its program loaded, and its cable in?'.format(
            ', '.join(ports) or 'no USB port at all'))
    others = [port for port in ports if port != esp32]
    if len(others) != 1:
        sys.exit('The ESP32 is {}. For the lidar there should be one more port, but I see {}.'.format(
            esp32, ', '.join(others) or 'none'))
    print(lasting_name(esp32), lasting_name(others[0]))


if __name__ == '__main__':
    main()

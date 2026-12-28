#!/usr/bin/env python3
"""
The People agent of the real robot: the simulation's people_node, with the TX2's own camera.

It sends out only where people stand (/people). The pictures stay inside this program.
"""
from array import array

from camera import Camera
from delivery_robot.common import ROBOT, run
from delivery_robot.people_node import PeopleNode
from sensor_msgs.msg import Image


class CameraNode(PeopleNode):
    def __init__(self):
        super().__init__()
        self.camera = Camera(upside_down=ROBOT.get('camera_upside_down', False))
        self.works = None           # not known yet
        self.create_timer(0.02, self.look)

    def look(self):
        """Look for people in the newest picture."""
        picture = self.camera.look()
        if picture is not None:
            message = Image(height=picture.shape[0], width=picture.shape[1], encoding='bgr8',
                            data=array('B', picture.tobytes()))
            message.header.stamp = self.get_clock().now().to_msg()
            self.on_picture(message)
            if not self.works:
                self.works = True
                self.get_logger().info('the camera works')
        elif self.works is not False and self.camera.silent():
            self.works = False
            self.get_logger().error('no picture from the camera: it can not tell people from things now')


if __name__ == '__main__':
    run(CameraNode)

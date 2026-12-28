"""
Write down where the robot goes, from the GPS.

It makes one GPX file for each run, in ~/sathi_data/journeys. Most map
programs can open it. It also marks the place of every photo. Indoors the GPS
finds nothing, and there is no file. The GPS is only for this: it is much too
rough to steer with.
"""
from datetime import datetime, timezone
import math
import os
from xml.sax.saxutils import escape

from companion_robot.common import run
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

SAVE = 10       # places between two times that it writes the file

GPX = """<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="SathiAI" xmlns="http://www.topografix.com/GPX/1/1">
{photos}  <trk>
    <name>{name}</name>
    <trkseg>
{places}    </trkseg>
  </trk>
</gpx>
"""


def as_gpx(name, places, photos):
    """
    Return a journey as the text of a GPX file.

    places is [(latitude, longitude, height, time)], and photos is
    [(latitude, longitude, height, time, file name)].
    """
    def point(latitude, longitude, height, time):
        height = f'<ele>{height:.1f}</ele>' if math.isfinite(height) else ''    # or unknown
        return f'lat="{latitude:.7f}" lon="{longitude:.7f}">{height}<time>{time}</time>'
    return GPX.format(
        name=escape(name),
        photos=''.join('  <wpt ' + point(*photo[:4])
                       + f'<name>{escape(photo[4])}</name></wpt>\n' for photo in photos),
        places=''.join('      <trkpt ' + point(*place) + '</trkpt>\n'
                       for place in places))


class JourneyLog(Node):
    """Collect GPS places, and save them every 10 seconds."""

    def __init__(self):
        super().__init__('journey_log')
        folder = self.declare_parameter('folder', '~/sathi_data').value
        self.folder = os.path.join(os.path.expanduser(folder), 'journeys')
        self.name = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self.places = []
        self.photos = []
        self.create_subscription(
            NavSatFix, '/gps/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(String, '/photo/saved', self.on_photo, 10)

    def on_fix(self, msg):
        """Add one place, if the GPS knows where it is."""
        if (msg.status.status < NavSatStatus.STATUS_FIX
                or not math.isfinite(msg.latitude + msg.longitude)):
            return
        time = datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
        self.places.append((msg.latitude, msg.longitude, msg.altitude, time))
        if len(self.places) % SAVE == 0:
            self.save()

    def on_photo(self, msg):
        """Mark the place of a photo."""
        if self.places:
            self.photos.append(self.places[-1] + (os.path.basename(msg.data),))
            self.save()

    def save(self):
        """Write the whole file again. A power cut can't leave half a file."""
        os.makedirs(self.folder, exist_ok=True)
        path = os.path.join(self.folder, self.name + '.gpx')
        with open(path + '.new', 'w') as file:
            file.write(as_gpx(self.name, self.places, self.photos))
        os.replace(path + '.new', path)
        if len(self.places) == SAVE:
            self.get_logger().info('writing this journey to ' + path)


def main():
    """Run the node until Ctrl+C."""
    run(JourneyLog)


if __name__ == '__main__':
    main()

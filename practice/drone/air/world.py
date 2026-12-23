"""Gazebo Harmonic sensors. Ground truth audits observations, never drives the aircraft."""
from collections import deque
from math import dist
from time import monotonic

from .plan import AIRCRAFT

WORLD = '/world/default/'
CAMERA = f'model/{AIRCRAFT}/link/camera_link/sensor/imager/image'


def map_xyz(position):
    """The workshop places the origin of robot_map at (-19, 6, 0) in Gazebo ENU."""
    return position.x + 19., position.y - 6., position.z


def seconds(stamp):
    return stamp.sec + stamp.nsec * 1e-9


class World:
    def __init__(self):
        # These modules exist only in the Jazzy vehicle container.
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.image_pb2 import Image as Frame
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        self.node = Node()
        self.clock = 0.
        self.last_tick = monotonic()
        self.poses = deque(maxlen=256)
        self.frame = None
        self.topics = []
        for kind, name, callback in [(Clock, 'clock', self._time), (Pose_V, 'pose/info', self._pose),
                                     (Frame, CAMERA, self._frame)]:
            if not self.node.subscribe(kind, WORLD + name, callback):
                raise RuntimeError('Cannot subscribe to ' + WORLD + name)
            self.topics.append(WORLD + name)

    def _time(self, message):
        stamp = seconds(message.sim)
        if stamp > self.clock:
            self.clock = stamp
            self.last_tick = monotonic()

    def _pose(self, message):
        for model in message.pose:
            if model.name == AIRCRAFT:
                self.poses.append((seconds(message.header.stamp), map_xyz(model.position)))
                break

    def _frame(self, message):
        self.frame = (seconds(message.header.stamp), message)

    def position(self, stamp):
        sample = min(self.poses.copy(), key=lambda pair: abs(stamp - pair[0]), default=None)
        if sample and abs(stamp - sample[0]) <= .1:
            return sample[1]
        return None

    def ready(self, plan):
        point = self.position(self.clock)
        if point is None or dist(point, (*plan.home, 0.)) > 1.5:
            return 'waiting for Gazebo aircraft at the workshop pad'
        if not self.frame or not -.1 <= self.clock - self.frame[0] <= .6:
            return 'waiting for the Gazebo downward camera'
        return ''

    def close(self):
        for topic in self.topics:
            self.node.unsubscribe(topic)


class Camera:
    def __init__(self, world, folder, start):
        self.world, self.start = world, start
        self.file = folder / 'frame.png'
        self.sample = None

    def poll(self):
        frame = self.world.frame
        if not frame or frame[0] <= self.start or not 0 <= self.world.clock - frame[0] <= .5:
            return None
        stamp, msg = frame
        point = self.world.position(stamp)
        if point is None:
            return None
        # gz.msgs.PixelFormatType.RGB_INT8, tightly packed.
        if msg.pixel_format_type != 3 or msg.step != 3 * msg.width or len(msg.data) != msg.step * msg.height:
            return False
        from PIL import Image
        with Image.frombytes('RGB', (msg.width, msg.height), msg.data) as image:
            image.save(self.file, compress_level=1)
        self.sample = dict(truth_xyz=point, frame_sim_s=stamp, dwell_end_sim_s=self.start)
        return True

    def close(self):
        pass

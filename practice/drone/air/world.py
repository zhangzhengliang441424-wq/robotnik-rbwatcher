"""Gazebo Harmonic sensors. Ground truth audits observations, never drives the aircraft."""
from collections import deque
from contextlib import nullcontext
from math import dist
import threading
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

        self._lock = threading.Lock()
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

    def _guard(self):
        lock = getattr(self, '_lock', None)
        return lock if lock is not None else nullcontext()

    def _time(self, message):
        stamp = seconds(message.sim)
        with self._guard():
            if stamp > self.clock:
                self.clock = stamp
                self.last_tick = monotonic()

    def _pose(self, message):
        for model in message.pose:
            if model.name == AIRCRAFT:
                sample = (seconds(message.header.stamp), map_xyz(model.position))
                with self._guard():
                    self.poses.append(sample)
                break

    def _frame(self, message):
        sample = (seconds(message.header.stamp), message)
        with self._guard():
            self.frame = sample

    def snapshot_clock(self):
        with self._guard():
            return self.clock, self.last_tick

    def _position_locked(self, stamp):
        sample = min(self.poses.copy(), key=lambda pair: abs(stamp - pair[0]), default=None)
        if sample and abs(stamp - sample[0]) <= .1:
            return sample[1]
        return None

    def position(self, stamp):
        with self._guard():
            return self._position_locked(stamp)

    def ready(self, plan):
        with self._guard():
            clock = self.clock
            point = self._position_locked(clock)
            frame = self.frame
        if point is None or dist(point, (*plan.home, 0.)) > 1.5:
            return 'waiting for Gazebo aircraft at the workshop pad'
        if not frame or not -.1 <= clock - frame[0] <= .6:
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

    def poll(self, now=None):
        with self.world._guard():
            frame = self.world.frame
            clock = self.world.clock if now is None else now
            if not frame or frame[0] <= self.start or not 0 <= clock - frame[0] <= .5:
                return None
            stamp, msg = frame
            point = self.world._position_locked(stamp)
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

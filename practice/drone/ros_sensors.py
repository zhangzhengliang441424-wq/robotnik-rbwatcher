"""Read-only Gazebo to ROS 2 telemetry. Ground truth never enters the flight control loop."""
from functools import partial
from math import cos, isfinite, sin
from pathlib import Path
from xml.etree import ElementTree

from .air.plan import AIRCRAFT
from .air.world import CAMERA, WORLD, map_xyz

MODEL = AIRCRAFT + '/ground_truth/model'
BASE = AIRCRAFT + '/ground_truth/base_link'
RIG = Path(__file__).with_name('gazebo') / 'x500_cameras.sdf'
DEPTH = f'/{AIRCRAFT}/depth/image'


def mount_pose(pose, parent=None):
    """The pinned X500 uses metre translations and pitch-only rotations in radians."""
    expected = {} if parent is None else {'relative_to': parent}
    if pose is None or pose.attrib != expected:
        raise ValueError(f'Expected an X500 mount relative to {parent or "the model"}')
    x, y, z, roll, pitch, yaw = map(float, pose.text.split())
    if roll or yaw or not all(map(isfinite, (x, y, z, pitch))):
        raise ValueError('Expected a fixed pitch-only X500 mount')
    return (x, y, z), (0., sin(pitch / 2), 0., cos(pitch / 2))


def mounts(models, rig=RIG):
    # Both X500 includes use merge=true. x500_base lifts the chassis above the
    # model origin, which is what Gazebo pose/info and the flight audit report.
    base = ElementTree.parse(models / 'x500_base/model.sdf')
    vehicle = ElementTree.parse(rig)
    return [
        (MODEL, BASE, *mount_pose(base.find('./model/pose'))),
        (BASE, AIRCRAFT + '/camera_link',
         *mount_pose(vehicle.find("./model/link[@name='camera_link']/pose"), 'base_link')),
        (BASE, AIRCRAFT + '/depth_camera_link',
         *mount_pose(vehicle.find("./model/link[@name='depth_camera_link']/pose"), 'base_link')),
    ]


def valid_image(frame, encoding):
    # gz.msgs10 PixelFormatType RGB_INT8 and R_FLOAT32. Preserve floating-point
    # values and out-of-range infinities instead of normalizing the depth map.
    pixel_format, size = {'rgb8': (3, 3), '32FC1': (13, 4)}[encoding]
    return (frame.pixel_format_type == pixel_format and min(frame.width, frame.height) > 0
            and frame.step == size * frame.width and len(frame.data) == frame.step * frame.height)


def stamp(target, source):
    target.sec, target.nanosec = source.sec, source.nsec


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from gz.msgs10.camera_info_pb2 import CameraInfo as Calibration
    from gz.msgs10.image_pb2 import Image as Frame
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    rclpy.init()
    node = rclpy.create_node('station_drone_sensors')
    transport = Node()
    poses = node.create_publisher(PoseStamped, f'/{AIRCRAFT}/ground_truth/pose', 5)
    dynamic_tf = TransformBroadcaster(node)
    fixed_tf = StaticTransformBroadcaster(node)
    last_stamp_ns = None

    def fixed(parent, child, xyz, rotation):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        p, q = tf.transform.translation, tf.transform.rotation
        p.x, p.y, p.z = xyz
        q.x, q.y, q.z, q.w = rotation
        return tf

    static = [fixed(*mount) for mount in mounts(Path('/opt/rb-px4/models'))]

    def receive_pose(message):
        nonlocal last_stamp_ns
        t = message.header.stamp
        ns = t.sec * 10**9 + t.nsec
        if last_stamp_ns is not None and 0 <= ns - last_stamp_ns < 50_000_000:
            return
        model = next((p for p in message.pose if p.name == AIRCRAFT), None)
        if model is None or not rclpy.ok():
            return
        last_stamp_ns = ns
        msg = PoseStamped()
        msg.header.frame_id = 'robot_map'
        stamp(msg.header.stamp, t)
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = map_xyz(model.position)
        rotation = model.orientation
        q.x, q.y, q.z, q.w = rotation.x, rotation.y, rotation.z, rotation.w
        poses.publish(msg)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = msg.header, MODEL
        v = tf.transform.translation
        v.x, v.y, v.z = p.x, p.y, p.z
        tf.transform.rotation = q
        dynamic_tf.sendTransform(tf)

    def receive_info(calibration, optical, data):
        if not rclpy.ok() or not calibration.get_subscription_count():
            return
        if (data.distortion.model != 0 or len(data.distortion.k) != 5 or len(data.intrinsics.k) != 9
                or len(data.projection.p) != 12 or len(data.rectification_matrix) != 9):
            node.get_logger().warning('Expected pinhole camera calibration')
            return
        info = CameraInfo()
        info.header.frame_id = optical
        stamp(info.header.stamp, data.header.stamp)
        info.width, info.height = data.width, data.height
        info.distortion_model = 'plumb_bob'
        info.d, info.k = list(data.distortion.k), list(data.intrinsics.k)
        info.r, info.p = list(data.rectification_matrix), list(data.projection.p)
        calibration.publish(info)

    def receive_frame(images, optical, encoding, frame):
        if not rclpy.ok() or not images.get_subscription_count():
            return
        if not valid_image(frame, encoding):
            node.get_logger().warning(f'Expected packed {encoding} image', throttle_duration_sec=30.)
            return
        image = Image()
        image.header.frame_id = optical
        stamp(image.header.stamp, frame.header.stamp)
        image.width, image.height, image.step = frame.width, frame.height, frame.step
        image.encoding = encoding
        image.data.frombytes(frame.data)
        images.publish(image)

    subscriptions = [(Pose_V, WORLD + 'pose/info', receive_pose)]
    for camera, namespace, topic, encoding in [('camera', 'camera', WORLD + CAMERA, 'rgb8'),
                                                ('depth_camera', 'depth', DEPTH, '32FC1')]:
        optical = f'{AIRCRAFT}/{camera}_optical'
        # Gazebo body (forward, left, up) to ROS optical (right, down, forward).
        static.append(fixed(f'{AIRCRAFT}/{camera}_link', optical, (0., 0., 0.), (-.5, .5, -.5, .5)))
        prefix = f'/{AIRCRAFT}/{namespace}/'
        images = node.create_publisher(Image, prefix + 'image_raw', qos_profile_sensor_data)
        calibration = node.create_publisher(CameraInfo, prefix + 'camera_info', qos_profile_sensor_data)
        subscriptions.append((Calibration, topic.rsplit('/', 1)[0] + '/camera_info',
                              partial(receive_info, calibration, optical)))
        subscriptions.append((Frame, topic, partial(receive_frame, images, optical, encoding)))
    fixed_tf.sendTransform(static)
    registered = []
    try:
        for kind, topic, callback in subscriptions:
            if not transport.subscribe(kind, topic, callback):
                raise RuntimeError('Cannot subscribe to ' + topic)
            registered.append(topic)
        node.get_logger().info('X500 ROS 2 simulation sensors ready')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for topic in registered:
            transport.unsubscribe(topic)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

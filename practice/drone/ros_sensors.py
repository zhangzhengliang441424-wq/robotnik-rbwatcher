"""Read-only Gazebo to ROS 2 telemetry. Ground truth never enters the flight control loop."""
from math import cos, isfinite, sin
from pathlib import Path
from xml.etree import ElementTree

from .air.plan import AIRCRAFT
from .air.world import CAMERA, WORLD, map_xyz

BASE = AIRCRAFT + '/ground_truth/base_link'
CAMERA_LINK = AIRCRAFT + '/camera_link'
OPTICAL = AIRCRAFT + '/camera_optical'
INFO = CAMERA.rsplit('/', 1)[0] + '/camera_info'


def camera_mount(models):
    """Read the fixed, pitch-only mount of the pinned X500 model, in its FLU frame."""
    model = ElementTree.parse(models / 'x500_mono_cam_down/model.sdf')
    mount = model.find("./model/include[uri='model://mono_cam']/pose")
    if mount is None or mount.attrib:
        raise ValueError('Expected the X500 mono_cam mount')
    x, y, z, roll, pitch, yaw = map(float, mount.text.split())
    if roll or yaw or not all(map(isfinite, (x, y, z, pitch))):
        raise ValueError('Expected a fixed pitch-only X500 camera mount')
    return (x, y, z), (0., sin(pitch / 2), 0., cos(pitch / 2))


def stamp(target, source):
    target.sec, target.nanosec = source.sec, source.nsec


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from gz.msgs10.camera_info_pb2 import CameraInfo as Calibration
    from gz.msgs10.image_pb2 import Image as Frame
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    rclpy.init()
    node = rclpy.create_node('station_drone_sensors')
    transport = Node()
    poses = node.create_publisher(PoseStamped, f'/{AIRCRAFT}/ground_truth/pose', 5)
    images = node.create_publisher(Image, f'/{AIRCRAFT}/camera/image_raw', qos_profile_sensor_data)
    calibration = node.create_publisher(CameraInfo, f'/{AIRCRAFT}/camera/camera_info', qos_profile_sensor_data)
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

    fixed_tf.sendTransform([
        fixed(BASE, CAMERA_LINK, *camera_mount(Path('/opt/rb-px4/models'))),
        # Gazebo body (forward, left, up) to ROS optical (right, down, forward).
        fixed(CAMERA_LINK, OPTICAL, (0., 0., 0.), (-.5, .5, -.5, .5)),
    ])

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
        tf.header, tf.child_frame_id = msg.header, BASE
        v = tf.transform.translation
        v.x, v.y, v.z = p.x, p.y, p.z
        tf.transform.rotation = q
        dynamic_tf.sendTransform(tf)

    def receive_info(data):
        if not rclpy.ok() or not calibration.get_subscription_count():
            return
        if (data.distortion.model != 0 or len(data.distortion.k) != 5 or len(data.intrinsics.k) != 9
                or len(data.projection.p) != 12 or len(data.rectification_matrix) != 9):
            node.get_logger().warning('Expected pinhole camera calibration from the mono_cam model')
            return
        info = CameraInfo()
        info.header.frame_id = OPTICAL
        stamp(info.header.stamp, data.header.stamp)
        info.width, info.height = data.width, data.height
        info.distortion_model = 'plumb_bob'
        info.d, info.k = list(data.distortion.k), list(data.intrinsics.k)
        info.r, info.p = list(data.rectification_matrix), list(data.projection.p)
        calibration.publish(info)

    def receive_frame(frame):
        if not rclpy.ok() or not images.get_subscription_count():
            return
        if frame.pixel_format_type != 3 or frame.step != 3 * frame.width or len(frame.data) != frame.step * frame.height:
            node.get_logger().warning('Expected packed RGB8 image', throttle_duration_sec=30.)
            return
        image = Image()
        image.header.frame_id = OPTICAL
        stamp(image.header.stamp, frame.header.stamp)
        image.width, image.height, image.step = frame.width, frame.height, frame.step
        image.encoding = 'rgb8'
        image.data.frombytes(frame.data)
        images.publish(image)

    registered = []
    try:
        for kind, topic, callback in [(Pose_V, WORLD + 'pose/info', receive_pose),
                                      (Calibration, WORLD + INFO, receive_info),
                                      (Frame, WORLD + CAMERA, receive_frame)]:
            if not transport.subscribe(kind, topic, callback):
                raise RuntimeError('Cannot subscribe to ' + topic)
            registered.append(topic)
        node.get_logger().info('X500 ROS 2 simulation sensors ready')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for topic in registered:
            transport.unsubscribe(topic)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""Read-only Gazebo to ROS 2 telemetry. Ground truth never enters the flight control loop."""
from .air.plan import AIRCRAFT
from .air.world import CAMERA, WORLD, map_xyz


def stamp(target, source):
    target.sec, target.nanosec = source.sec, source.nsec


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from gz.msgs10.image_pb2 import Image as Frame
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('station_drone_sensors')
    transport = Node()
    poses = node.create_publisher(PoseStamped, f'/{AIRCRAFT}/ground_truth/pose', 5)
    images = node.create_publisher(Image, f'/{AIRCRAFT}/camera/image_raw', qos_profile_sensor_data)
    last_stamp_ns = None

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

    def receive_frame(frame):
        if not rclpy.ok() or not images.get_subscription_count():
            return
        if frame.pixel_format_type != 3 or frame.step != 3 * frame.width or len(frame.data) != frame.step * frame.height:
            node.get_logger().warning('Expected packed RGB8 image', throttle_duration_sec=30.)
            return
        image = Image()
        image.header.frame_id = AIRCRAFT + '/camera_optical'
        stamp(image.header.stamp, frame.header.stamp)
        image.width, image.height, image.step = frame.width, frame.height, frame.step
        image.encoding = 'rgb8'
        image.data.frombytes(frame.data)
        images.publish(image)

    registered = []
    try:
        for kind, topic, callback in [(Pose_V, WORLD + 'pose/info', receive_pose), (Frame, WORLD + CAMERA, receive_frame)]:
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

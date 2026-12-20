"""Passive ROS 2 check. Run inside the PX4 fleet container without a task planner."""
import argparse
import json
from hashlib import sha256
from math import isfinite
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description='Passive synchronized X500 image, calibration and TF check')
    parser.add_argument('--frames', type=int, default=3, help='number of matched camera frames (3..300)')
    args, ros_args = parser.parse_known_args()
    if not 3 <= args.frames <= 300:
        parser.error('expected 3 to 300 frames')
    rclpy.init(args=ros_args)
    node = rclpy.create_node('verify_station_uav_sensors')
    sample = {}
    counts = {}
    last = {}

    transforms = Buffer()
    listener = TransformListener(transforms, node)
    frames, calibrated = {}, {}
    pairs, pixels = {}, {}

    def record(topic, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= last.get(topic, 0.):
            return
        last[topic] = stamp
        counts[topic] = counts.get(topic, 0) + 1
        if isinstance(msg, Image):
            if (msg.encoding != 'rgb8' or msg.step != 3 * msg.width or len(msg.data) != msg.step * msg.height
                    or min(msg.width, msg.height) < 16 or msg.header.frame_id != 'uav_1/camera_optical'):
                raise ValueError('Invalid simulated image')
            sample[topic] = dict(width=msg.width, height=msg.height, encoding=msg.encoding)
            frames[stamp] = (msg.header, msg.width, msg.height)
            pixels[stamp] = sha256(msg.data).hexdigest()
        elif isinstance(msg, CameraInfo):
            if (msg.distortion_model != 'plumb_bob' or len(msg.d) != 5 or msg.k[0] <= 0 or msg.k[4] <= 0
                    or not 0 < msg.k[2] < msg.width or not 0 < msg.k[5] < msg.height
                    or not all(map(isfinite, [*msg.d, *msg.k, *msg.r, *msg.p]))):
                raise ValueError('Invalid camera intrinsics')
            sample[topic] = dict(width=msg.width, height=msg.height, k=list(msg.k), d=list(msg.d),
                                 r=list(msg.r), p=list(msg.p))
            calibrated[stamp] = (msg.header, msg.width, msg.height)
        elif isinstance(msg, PoseStamped):
            p = msg.pose.position
            xyz = [p.x, p.y, p.z]
            if msg.header.frame_id != 'robot_map' or not all(map(isfinite, xyz)):
                raise ValueError('Invalid robot_map pose')
            sample[topic] = dict(frame=msg.header.frame_id, xyz=xyz)
        else:
            sample[topic] = dict(frame=msg.header.frame_id)

    topics = [('/uav_1/camera/image_raw', Image), ('/uav_1/camera/camera_info', CameraInfo),
              ('/uav_1/ground_truth/pose', PoseStamped),
              ('/robot/robotnik_base_control/odom', Odometry), ('/robot_2/robotnik_base_control/odom', Odometry)]
    for topic, kind in topics:
        node.create_subscription(kind, topic, lambda msg, t=topic: record(t, msg), qos_profile_sensor_data)
    try:
        deadline = monotonic() + 150. + args.frames * 4.
        while len(pairs) < args.frames or not all(counts.get(topic, 0) >= 3 for topic, _ in topics):
            if monotonic() > deadline:
                raise TimeoutError(f'Waiting for synchronized images, intrinsics and TF, {counts=}, pairs={len(pairs)}')
            rclpy.spin_once(node, timeout_sec=.5)
            for stamp in sorted((frames.keys() & calibrated.keys()) - pairs.keys()):
                if frames[stamp] != calibrated[stamp]:
                    raise ValueError('Camera calibration stamp, size or frame differs from the image')
                header = frames[stamp][0]
                when = Time.from_msg(header.stamp)
                if not transforms.can_transform('robot_map', header.frame_id, when):
                    continue
                tf = transforms.lookup_transform('robot_map', header.frame_id, when).transform
                t, q = tf.translation, tf.rotation
                axis_z = 1. - 2. * (q.x ** 2 + q.y ** 2)
                if not all(map(isfinite, [t.x, t.y, t.z, q.x, q.y, q.z, q.w])) or axis_z > -.85:
                    raise ValueError('Expected a valid downward camera in robot_map')
                pairs[stamp] = dict(sim_s=stamp, rgb8_sha256=pixels[stamp], camera_xyz=[t.x, t.y, t.z], optical_axis_z=axis_z,
                                    rotation_xyzw=[q.x, q.y, q.z, q.w])
        print(json.dumps(dict(source='Gazebo ROS 2 passive subscriptions', samples=sample,
                              received=counts, last_sim_s=last, synchronized=[pairs[t] for t in sorted(pairs)[-args.frames:]]),
                         indent=2, allow_nan=False))
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

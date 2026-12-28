"""Passive ROS 2 check. Run inside the PX4 fleet container without a task planner."""
import argparse
import json
from hashlib import sha256
from math import isfinite
from struct import unpack_from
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
    parser.add_argument('--uav-only', action='store_true', help='skip both ground odometry checks')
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
    pairs = {'camera': {}, 'depth': {}}

    def record(topic, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= last.get(topic, 0.):
            return
        last[topic] = stamp
        counts[topic] = counts.get(topic, 0) + 1
        if isinstance(msg, (Image, CameraInfo)):
            camera = topic.split('/')[2]
            key = (camera, stamp)
            depth = camera == 'depth'
            optical = 'uav_1/depth_camera_optical' if depth else 'uav_1/camera_optical'
            if msg.header.frame_id != optical or (msg.width, msg.height) != (640, 480):
                raise ValueError(f'Invalid frame or size on {topic}')
        if isinstance(msg, Image):
            encoding, size = ('32FC1', 4) if depth else ('rgb8', 3)
            if msg.encoding != encoding or msg.step != size * msg.width or len(msg.data) != msg.step * msg.height:
                raise ValueError(f'Invalid simulated image on {topic}')
            sample[topic] = dict(width=msg.width, height=msg.height, encoding=msg.encoding)
            if depth:
                offset = (msg.height // 2) * msg.step + (msg.width // 2) * size
                center, = unpack_from('>f' if msg.is_bigendian else '<f', msg.data, offset)
                # Sky or objects beyond the clip planes can be non-finite.
                data = dict(center_m=center if isfinite(center) else None)
            else:
                data = dict(rgb8_sha256=sha256(msg.data).hexdigest())
            frames[key] = (msg.header, data)
        elif isinstance(msg, CameraInfo):
            if (msg.distortion_model != 'plumb_bob' or len(msg.d) != 5 or msg.k[0] <= 0 or msg.k[4] <= 0
                    or not 0 < msg.k[2] < msg.width or not 0 < msg.k[5] < msg.height
                    or not all(map(isfinite, [*msg.d, *msg.k, *msg.r, *msg.p]))):
                raise ValueError('Invalid camera intrinsics')
            sample[topic] = dict(width=msg.width, height=msg.height, k=list(msg.k), d=list(msg.d),
                                 r=list(msg.r), p=list(msg.p))
            calibrated[key] = msg.header
        elif isinstance(msg, PoseStamped):
            p = msg.pose.position
            xyz = [p.x, p.y, p.z]
            if msg.header.frame_id != 'robot_map' or not all(map(isfinite, xyz)):
                raise ValueError('Invalid robot_map pose')
            sample[topic] = dict(frame=msg.header.frame_id, xyz=xyz)
        else:
            sample[topic] = dict(frame=msg.header.frame_id)

    topics = [('/uav_1/ground_truth/pose', PoseStamped)]
    for camera in pairs:
        topics.extend([(f'/uav_1/{camera}/image_raw', Image), (f'/uav_1/{camera}/camera_info', CameraInfo)])
    if not args.uav_only:
        topics.extend([('/robot/robotnik_base_control/odom', Odometry),
                       ('/robot_2/robotnik_base_control/odom', Odometry)])
    for topic, kind in topics:
        node.create_subscription(kind, topic, lambda msg, t=topic: record(t, msg), qos_profile_sensor_data)
    try:
        deadline = monotonic() + 150. + args.frames * 4.
        while (any(len(group) < args.frames for group in pairs.values())
               or not all(counts.get(topic, 0) >= 3 for topic, _ in topics)):
            if monotonic() > deadline:
                matched = {name: len(group) for name, group in pairs.items()}
                raise TimeoutError(f'Waiting for synchronized images, intrinsics and TF, {counts=}, {matched=}')
            rclpy.spin_once(node, timeout_sec=.5)
            for key in sorted(frames.keys() & calibrated.keys()):
                camera, stamp = key
                header, data = frames[key]
                if header != calibrated[key]:
                    raise ValueError('Camera frame differs from calibration')
                when = Time.from_msg(header.stamp)
                if not transforms.can_transform('robot_map', header.frame_id, when):
                    continue
                tf = transforms.lookup_transform('robot_map', header.frame_id, when).transform
                t, q = tf.translation, tf.rotation
                axis_z = 1. - 2. * (q.x ** 2 + q.y ** 2)
                wrong_axis = axis_z > -.85 if camera == 'camera' else abs(axis_z) > .5
                if not all(map(isfinite, [t.x, t.y, t.z, q.x, q.y, q.z, q.w])) or wrong_axis:
                    raise ValueError(f'Invalid {camera} transform in robot_map')
                pairs[camera][stamp] = dict(sim_s=stamp, **data, camera_xyz=[t.x, t.y, t.z],
                                            optical_axis_z=axis_z, rotation_xyzw=[q.x, q.y, q.z, q.w])
                del frames[key], calibrated[key]

        def latest(group):
            return [group[t] for t in sorted(group)[-args.frames:]]

        print(json.dumps(dict(source='Gazebo ROS 2 passive subscriptions', samples=sample,
                              received=counts, last_sim_s=last, synchronized=latest(pairs['camera']),
                              depth_synchronized=latest(pairs['depth'])), indent=2, allow_nan=False))
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

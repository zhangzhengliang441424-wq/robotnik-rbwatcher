"""Passive ROS 2 check. Run inside the PX4 fleet container without a task planner."""
import json
from math import isfinite
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node('verify_station_uav_sensors')
    sample = {}
    counts = {}
    last = {}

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
        elif isinstance(msg, PoseStamped):
            p = msg.pose.position
            xyz = [p.x, p.y, p.z]
            if msg.header.frame_id != 'robot_map' or not all(map(isfinite, xyz)):
                raise ValueError('Invalid robot_map pose')
            sample[topic] = dict(frame=msg.header.frame_id, xyz=xyz)
        else:
            sample[topic] = dict(frame=msg.header.frame_id)

    topics = [('/uav_1/camera/image_raw', Image), ('/uav_1/ground_truth/pose', PoseStamped),
              ('/robot/robotnik_base_control/odom', Odometry), ('/robot_2/robotnik_base_control/odom', Odometry)]
    for topic, kind in topics:
        node.create_subscription(kind, topic, lambda msg, t=topic: record(t, msg), qos_profile_sensor_data)
    try:
        deadline = monotonic() + 150.
        while not all(counts.get(topic, 0) >= 3 for topic, _ in topics):
            if monotonic() > deadline:
                raise TimeoutError(f'Waiting for three increasing stamps on four topics, counts={counts}')
            rclpy.spin_once(node, timeout_sec=.5)
        print(json.dumps(dict(source='Gazebo ROS 2 passive subscriptions', samples=sample,
                              received=counts, last_sim_s=last), indent=2, allow_nan=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

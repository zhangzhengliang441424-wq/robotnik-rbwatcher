"""Read-only comparison of map TF and AMCL against timestamped Gazebo poses."""
import argparse
import csv
from math import hypot
from pathlib import Path
from threading import Lock

from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Transport
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

ROBOTS = ('robot', 'robot_2')
# Same world-to-map translation as platform.launch.py / sim_odometry.
WORLD_MAP_ORIGIN = (-19., 6.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--stop-file', type=Path, help='Exit after the lab requests a clean shutdown')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('oath_amcl_pose_observer')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    truth, amcl, last = {}, {}, {}
    lock = Lock()
    transport = Transport()
    topic = '/world/default/dynamic_pose/info'

    def gazebo_poses(message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec / 1e9
        with lock:
            for pose in message.pose:
                if pose.name in ROBOTS:
                    truth[pose.name] = (stamp, pose.position.x - WORLD_MAP_ORIGIN[0],
                                       pose.position.y - WORLD_MAP_ORIGIN[1])

    if not transport.subscribe(Pose_V, topic, gazebo_poses):
        raise RuntimeError(f'Unable to observe {topic}')
    amcl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)
    for name in ROBOTS:
        node.create_subscription(
            PoseWithCovarianceStamped, f'/{name}/amcl_pose',
            lambda message, robot=name: amcl.__setitem__(robot, message), amcl_qos)

    try:
        with args.output.open('x', newline='', buffering=1) as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(('sim_s', 'robot', 'truth_x', 'truth_y', 'tf_sim_s',
                             'tf_x', 'tf_y', 'error_m', 'amcl_sim_s', 'amcl_x', 'amcl_y',
                             'amcl_var_x', 'amcl_var_y'))
            while rclpy.ok() and not (args.stop_file and args.stop_file.exists()):
                rclpy.spin_once(node, timeout_sec=.05)
                with lock:
                    samples = truth.copy()
                for name, (stamp, x, y) in samples.items():
                    if stamp - last.get(name, -1.) < .19:
                        continue
                    try:
                        transform = buffer.lookup_transform('robot_map', name + '_base_footprint',
                                                            Time())
                    except TransformException:
                        continue
                    tf_stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
                    xy = transform.transform.translation
                    estimate = amcl.get(name)
                    extra = []
                    if estimate is not None:
                        est_stamp = estimate.header.stamp
                        pose = estimate.pose.pose.position
                        cov = estimate.pose.covariance
                        extra = [est_stamp.sec + est_stamp.nanosec / 1e9,
                                 pose.x, pose.y, cov[0], cov[7]]
                    writer.writerow((stamp, name, x, y, tf_stamp, xy.x, xy.y,
                                     hypot(x - xy.x, y - xy.y), *extra))
                    last[name] = stamp
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        transport.unsubscribe(topic)
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

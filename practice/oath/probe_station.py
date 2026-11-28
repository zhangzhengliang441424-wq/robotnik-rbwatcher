"""Select inspection locations from the live grid and check both Nav2 planners."""
import argparse
import csv
from math import atan2, cos, dist, hypot, sin
from pathlib import Path

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from nav_msgs.srv import GetMap
import numpy as np
from scipy.ndimage import distance_transform_edt
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter


def await_result(node, future, timeout=12):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


def candidates(grid, bounds):
    info = grid.info
    grid_array = np.asarray(grid.data).reshape(info.height, info.width)
    # Unknown, occupied, and the map exterior all restrict the robot center.
    free = np.pad(grid_array == 0, 1, constant_values=False)
    resolution = info.resolution
    clear = distance_transform_edt(free)[1:-1, 1:-1] * resolution
    origin = info.origin
    q = origin.orientation
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    step = max(1, round(2 / resolution))
    for row in range(step // 2, info.height, step):
        for col in range(step // 2, info.width, step):
            if clear[row, col] < 0.75:
                continue
            u, v = (col + .5) * resolution, (row + .5) * resolution
            point = (origin.position.x + cos(yaw) * u - sin(yaw) * v,
                     origin.position.y + sin(yaw) * u + cos(yaw) * v)
            if bounds[0] <= point[0] <= bounds[1] and bounds[2] <= point[1] <= bounds[3]:
                yield point, float(clear[row, col])


def lengths(node, clients, xy, frame):
    goal = ComputePathToPose.Goal()
    goal.goal.header.frame_id = frame
    goal.goal.pose.position.x, goal.goal.pose.position.y = xy
    goal.goal.pose.orientation.w = 1.0
    goal.use_start = False
    handles = [await_result(node, future) for future in
               [client.send_goal_async(goal) for client in clients]]
    values = []
    for result_future in [handle.get_result_async() if handle.accepted else None for handle in handles]:
        if result_future is None:
            values.append(None)
            continue
        result = await_result(node, result_future)
        points = [pose.pose.position for pose in result.result.path.poses]
        if (result.status != GoalStatus.STATUS_SUCCEEDED or not points
                or hypot(xy[0] - points[-1].x, xy[1] - points[-1].y) > .15):
            values.append(None)
        else:
            values.append(sum(hypot(a.x - b.x, a.y - b.y) for a, b in zip(points, points[1:])))
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--map-snapshot', type=Path)
    parser.add_argument('--count', type=int, default=12)
    parser.add_argument('--bounds', nargs=4, type=float, default=[-5, 27, -64, 2])
    args = parser.parse_args()
    if args.count < 1:
        parser.error('--count must be positive')
    rclpy.init()
    node = Node('oath_station_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        map_service = node.create_client(GetMap, '/robot/map_server/map')
        if not map_service.wait_for_service(timeout_sec=12):
            raise RuntimeError('Live map server unavailable')
        grid = await_result(node, map_service.call_async(GetMap.Request())).map
        other = node.create_client(GetMap, '/robot_2/map_server/map')
        if not other.wait_for_service(timeout_sec=12):
            raise RuntimeError('Second robot map server unavailable')
        second = await_result(node, other.call_async(GetMap.Request())).map
        if (second.header.frame_id != grid.header.frame_id or second.info.width != grid.info.width
                or second.info.height != grid.info.height or second.info.origin != grid.info.origin
                or second.info.resolution != grid.info.resolution):
            raise ValueError('Robot maps need alignment before combining grids')
        first_data, second_data = np.asarray(grid.data), np.asarray(second.data)
        changed_cells = int(np.count_nonzero(first_data != second_data))
        if changed_cells:
            # Occupancy or unknown in either map rules out the cell for both robots.
            from array import array
            fused = np.where((first_data == 0) & (second_data == 0), 0,
                             np.where((first_data < 0) | (second_data < 0), -1,
                                      np.maximum(first_data, second_data)))
            grid.data = array('b', fused.tolist())
        print(f'Second map aligned; different cells={changed_cells}', flush=True)
        print(f'Map frame={grid.header.frame_id}, size={grid.info.width}x{grid.info.height}, '
              f'resolution={grid.info.resolution}, origin={grid.info.origin.position}', flush=True)
        if args.map_snapshot:
            position, q = grid.info.origin.position, grid.info.origin.orientation
            yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with args.map_snapshot.open('xb') as stream:
                np.savez_compressed(
                    stream, occupancy=np.asarray(grid.data).reshape(grid.info.height, grid.info.width),
                    resolution=grid.info.resolution, origin=[position.x, position.y, yaw],
                    frame=grid.header.frame_id)
        robots = ['robot', 'robot_2']
        clients = [ActionClient(node, ComputePathToPose, f'/{name}/compute_path_to_pose')
                   for name in robots]
        if not all(client.wait_for_server(timeout_sec=12) for client in clients):
            raise RuntimeError('Nav2 planner unavailable')
        pool = dict(candidates(grid, args.bounds))
        accepted = []
        with args.out.open('x', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['task', 'type', 'x', 'y', 'map_clearance_m', 'A_path_m', 'B_path_m'])
            while len(accepted) < args.count and pool:
                xy = max(pool, key=lambda p: (min(dist(p, q) for q in [(0, 0), *accepted]), pool[p]))
                clearance = pool.pop(xy)
                paths = lengths(node, clients, xy, grid.header.frame_id)
                if all(path is not None for path in paths):
                    accepted.append(xy)
                    number = len(accepted)
                    writer.writerow([f'P{number:02d}', 'special' if number % 3 == 0 else 'normal',
                                     *xy, clearance, *paths])
                    stream.flush()
                    print(f'P{number:02d} {xy} accepted A={paths[0]:.2f}m B={paths[1]:.2f}m', flush=True)
        if len(accepted) != args.count:
            raise RuntimeError(f'Only {len(accepted)} sites passed both planners')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

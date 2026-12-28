"""Run the workshop's scan, localization and Nav2 launches for one robot."""
import os
from pathlib import Path
import re
import shutil
import signal
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessIO, OnShutdown
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration


def make_profile(root, robot, settings, share, live_obstacles=True, long_routes=False,
                 truth_map_tf=False, arrival_check="auto"):
    """Make a private ament prefix. Both vehicles use the same map frame."""
    # Auto keeps the original workshop/demo settings. Experiments can hold the checker fixed.
    position_only = truth_map_tf if arrival_check == "auto" else arrival_check == "position"
    simulated_pose = os.environ.get("RB_SIM_ODOM") == "1"
    for part in ("bringup", "localization", "navigation"):
        package = "robotnik_simulation_" + part
        dest = root / "share" / package
        shutil.copytree(share(package), dest)
        marker = root / "share/ament_index/resource_index/packages" / package
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.touch()
        for path in dest.rglob("*"):
            if path.suffix not in (".py", ".yaml"):
                continue
            content = path.read_text().replace("/robot/", f"/{robot}/")
            content = re.sub(r"\brobot_(odom|base_link|base_footprint)\b", robot + r"_\1", content)
            if simulated_pose:
                content = content.replace("robotnik_base_control/odom", "sim_odom").replace(
                    "robotnik_base_control/cmd_vel", "sim_cmd_vel")
                if path.name == "demo_map.yaml":
                    grid = yaml.safe_load(content)
                    grid.update(image=str(Path(share("station_fleet")) / "config/task8-site.png"),
                                resolution=0.05, origin=[-15.025, -70.025, 0.0])
                    content = yaml.safe_dump(grid)
            elif path.name == "demo_map.yaml":
                grid = yaml.safe_load(content)
                x, y, yaw = grid["origin"]
                grid["origin"] = [x + 19.0, y - 6.0, yaw]
                content = yaml.safe_dump(grid)
            if path.name in ("nav2_task.launch.py", "nav2_mission.launch.py"):
                # Start the manager after the Jazzy node service endpoints have been discovered.
                manager = ("lifecycle_manager_navigation" if path.name == "nav2_task.launch.py"
                           else "lifecycle_manager_mission_navigation")
                content = content.replace("from launch import LaunchDescription",
                                          "from launch import LaunchDescription\nfrom launch.actions import TimerAction")
                content = re.sub(rf"(?m)^([ ]+){manager},?$",
                                 rf"\1TimerAction(period=4.0, actions=[{manager}]),", content)
            if path.name == "laser_filters.launch.py":
                content = content.replace("name='pointcloud_to_laserscan',",
                                          f"name='pointcloud_to_laserscan', namespace='{robot}',")
            if path.name == "planner_server.yaml" and live_obstacles:
                config = yaml.safe_load(content)
                costmap = config["/**"]["global_costmap"]["global_costmap"]["ros__parameters"]
                local = yaml.safe_load((Path(share(package)) / "config/controller_server.yaml").read_text())
                layer = local["/**"]["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]
                layer["footprint_clearing_enabled"] = True
                layer["front_laser"]["topic"] = f"/{robot}/front_laser/scan"
                costmap["plugins"].insert(costmap["plugins"].index("inflation_layer"), "obstacle_layer")
                costmap["obstacle_layer"] = layer
                if simulated_pose or long_routes:
                    costmap["footprint_padding"] = 0.15 if simulated_pose else 0.10
                    planner = config["/**"]["planner_server"]["ros__parameters"]
                    planner["GridBased"] = {
                        "plugin": "nav2_smac_planner::SmacPlanner2D",
                        "tolerance": 0.15 if position_only else 0.0, "cost_travel_multiplier": 4.0,
                    }
                    if long_routes:
                        planner["GridBased"]["allow_unknown"] = False
                    costmap["inflation_layer"]["cost_scaling_factor"] = 2.5
                content = yaml.safe_dump(config, sort_keys=False)
            if path.name in ("amcl.yaml", "controller_server.yaml", "bt_navigator.yaml", "waypoint_follower.yaml"):
                config = yaml.safe_load(content)
                params = config["/**"][path.stem]["ros__parameters"]
                if path.stem == "amcl":
                    if simulated_pose or truth_map_tf:
                        params["tf_broadcast"] = False
                    params["initial_pose"]["x"], params["initial_pose"]["y"] = settings["initial_xy"]
                elif path.stem == "waypoint_follower":
                    params["stop_on_failure"] = True
                elif path.stem == "bt_navigator":
                    # At full sensor load the local action server can exceed the workshop's 20 ms.
                    params["default_server_timeout"] = 500
                    params["default_cancel_timeout"] = 500
                    params["wait_for_service_timeout"] = 5000
                elif simulated_pose or long_routes:
                    local = config["/**"]["local_costmap"]["local_costmap"]["ros__parameters"]
                    local["obstacle_layer"]["footprint_clearing_enabled"] = True
                    params["controller_frequency"] = 15.0
                    params["failure_tolerance"] = 1.0
                    params["progress_checker"] = {
                        "plugin": "nav2_controller::PoseProgressChecker",
                        "required_movement_radius": 0.15, "required_movement_angle": 0.15,
                        "movement_time_allowance": 25.0,
                    }
                    if position_only:
                        # OATH survey checkpoints specify positions, with no required heading.
                        params["general_goal_checker"].update(
                            plugin="nav2_controller::PositionGoalChecker",
                            xy_goal_tolerance=0.30)
                        params["general_goal_checker"].pop("yaw_goal_tolerance", None)
                    else:
                        params["general_goal_checker"].update(xy_goal_tolerance=0.20, yaw_goal_tolerance=0.18)
                    params["FollowPath"] = {
                        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                        "desired_linear_vel": settings.get("speed", 0.45), "lookahead_dist": 0.45,
                        "rotate_to_heading_min_angle": 0.50,
                        "rotate_to_heading_angular_vel": 0.9, "max_angular_accel": 1.5,
                        "use_collision_detection": True, "transform_tolerance": 0.35,
                    }
                elif "speed" in settings:
                    params["FollowPath"]["max_vel_x"] = settings["speed"]
                    params["FollowPath"]["max_speed_xy"] = settings["speed"]
                content = yaml.safe_dump(config, sort_keys=False)
            path.write_text(content)


def navigation_process(command, env, robot, attempt=1):
    """Recover a partial lifecycle startup by restarting only this robot's Nav2 processes."""
    process = ExecuteProcess(cmd=command, additional_env=env, output="screen")
    failed = False

    def watch(event):
        nonlocal failed
        if failed or b"Failed to bring up all requested nodes" not in event.text:
            return []
        failed = True
        if attempt >= 3:
            return [LogInfo(msg=f"{robot} Nav2 failed to start after {attempt} attempts")]
        return [LogInfo(msg=f"Restarting {robot} Nav2 after incomplete lifecycle startup"),
                EmitEvent(event=SignalProcess(signal_number=signal.SIGINT,
                                              process_matcher=lambda action: action is process))]

    def exited(event, context):
        if failed and attempt < 3 and not context.is_shutdown:
            return [TimerAction(period=2.0, actions=navigation_process(command, env, robot, attempt+1))]
        return []

    return [RegisterEventHandler(OnProcessIO(target_action=process, on_stdout=watch, on_stderr=watch)),
            RegisterEventHandler(OnProcessExit(target_action=process, on_exit=exited)), process]


def start(context):
    robot = LaunchConfiguration("robot_id").perform(context)
    part = LaunchConfiguration("component").perform(context)
    config = Path(get_package_share_directory("station_fleet")) / "config/station.yaml"
    settings = yaml.safe_load(config.read_text())["robots"][robot]
    if LaunchConfiguration("workshop_speeds").perform(context) == "true":
        settings.pop("speed")
    root = Path(tempfile.mkdtemp(prefix=f"station_fleet_{robot}_"))
    try:
        make_profile(root, robot, settings, get_package_share_directory,
                     LaunchConfiguration("live_obstacles").perform(context) == "true",
                     LaunchConfiguration("long_routes").perform(context) == "true",
                     LaunchConfiguration("truth_map_tf").perform(context) == "true",
                     LaunchConfiguration("arrival_check").perform(context))
    except Exception:
        shutil.rmtree(root)
        raise

    def cleanup(context):
        shutil.rmtree(root, ignore_errors=True)
        return []

    actions = [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]
    entries = {
        "scan": ("bringup", "laser_filters.launch.py"),
        "localization": ("localization", "localization.launch.py", "run_mapping:=false"),
        "nav2": ("navigation", "navigation.launch.py"),
    }
    for name, (package, launch_file, *arguments) in entries.items():
        if part in ("all", name):
            command = ["ros2", "launch", "robotnik_simulation_" + package, launch_file,
                       f"robot_id:={robot}", *arguments]
            env = {"AMENT_PREFIX_PATH": str(root) + os.pathsep + os.environ["AMENT_PREFIX_PATH"]}
            if name == "nav2":
                actions.extend(navigation_process(command, env, robot))
            else:
                actions.append(ExecuteProcess(cmd=command, additional_env=env, output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_id", choices=["robot", "robot_2"]),
        DeclareLaunchArgument("workshop_speeds", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("truth_map_tf", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("arrival_check", default_value="auto", choices=["auto", "position", "pose"]),
        DeclareLaunchArgument("long_routes", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("live_obstacles", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("component", default_value="all",
                              choices=["all", "scan", "localization", "nav2"]),
        OpaqueFunction(function=start),
    ])

"""Start the workshop world for a fleet experiment or the official Task 8."""
from copy import deepcopy
from pathlib import Path
import os
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / "launch" / filename
    return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                                launch_arguments=arguments.items())])


def after_message(topic, message_type, next_actions, *, latched=False, required=True):
    qos = (["--qos-reliability", "reliable", "--qos-durability", "transient_local"]
           if latched else ["--qos-reliability", "best_effort"])
    waiter = ExecuteProcess(
        cmd=["timeout", "120s", "ros2", "topic", "echo", "--once", *qos, topic, message_type],
        output="log",
    )

    def ready(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            if event.returncode == 124 and not required:
                return [LogInfo(msg=f"二号车未就绪，继续等待 {topic}。一号车和显示窗口继续运行。"),
                        *after_message(topic, message_type, next_actions, latched=latched, required=False)]
            return [EmitEvent(event=Shutdown(reason=f"Startup stopped while waiting for {topic}"))]
        return next_actions

    return [RegisterEventHandler(OnProcessExit(target_action=waiter, on_exit=ready)), waiter]


def after_localization(robot, next_actions, *, required=True):
    # AMCL publishes its first pose after activation, map reception and a usable scan.
    return after_message(f"/{robot}/amcl_pose", "geometry_msgs/msg/PoseWithCovarianceStamped",
                         next_actions, latched=True, required=required)


def add_multicopter(scene):
    """Place a single PX4 vehicle in the station scene, before the first physics step."""
    if scene.get("name") != "default" or not Path("/opt/rb-px4/models/x500").is_dir():
        raise RuntimeError("Expected the workshop world and the drone setup runtime")
    scene.find("physics/max_step_size").text = "0.004"
    scene.find("physics/real_time_update_rate").text = "250"
    for library, name in [("air-pressure", "AirPressure"), ("magnetometer", "Magnetometer")]:
        ET.SubElement(scene, "plugin", name=f"gz::sim::systems::{name}",
                      filename=f"libgz-sim-{library}-system.so")
    drone = ET.SubElement(scene, "include")
    ET.SubElement(drone, "name").text = "uav_1"
    ET.SubElement(drone, "uri").text = "file:///practice/drone/gazebo/x500_cameras.sdf"
    # robot_map (-3, 1) in the workshop ENU world. The PX4 worker verifies this pad before flight.
    ET.SubElement(drone, "pose").text = "-22 7 0.25 0 0 0"


def start_platform(context):
    task8 = LaunchConfiguration("mode").perform(context) == "task8"
    px4 = LaunchConfiguration("px4").perform(context) == "true"
    if task8 and px4:
        raise ValueError("px4 is a fleet-only option")
    truth_map_tf = not task8 and LaunchConfiguration("truth_map_tf").perform(context) == "true"
    arrival = LaunchConfiguration("arrival_check").perform(context)
    if task8 and arrival != "auto":
        raise ValueError("arrival_check is a fleet-only option")
    long_routes = (px4 or truth_map_tf or arrival != "auto" or
                   LaunchConfiguration("long_routes").perform(context) == "true")
    if arrival == "auto":
        arrival = "position" if truth_map_tf else "pose"
    gazebo = "robotnik_gazebo_ignition"
    world = Path(get_package_share_directory("electrical_substation_world")) / "worlds/electrical_substation.world"
    spawn_a = include(gazebo, "spawn_robot.launch.py", robot="rbwatcher", robot_id="robot",
                      x="-19", y="6", run_rviz="false")
    # The workshop file restores the author's second-monitor window position.
    layout = yaml.safe_load((Path(get_package_share_directory(gazebo)) / "config/rviz_config.rviz").read_text())
    layout["Window Geometry"].update(X=32, Y=32, Width=1100, Height=720)
    if task8:
        detector_config = Path(get_package_share_directory("station_fleet")) / "config/task8_detector.yaml"
        for display in layout["Visualization Manager"]["Displays"]:
            if display["Class"] == "rviz_default_plugins/Image":
                display["Topic"]["Value"] = "/robot/top_ptz_rgbd_camera/color/image_raw"
                tracker = deepcopy(display)
                tracker.update(Name="WorkerDetection", Enabled=False, Value=False)
                tracker["Topic"]["Value"] = "/person_detector/image_annotated"
                layout["Visualization Manager"]["Displays"].append(tracker)
                break
    if px4:
        layout["Visualization Manager"]["Displays"].extend([
            {"Class": "rviz_default_plugins/Pose", "Name": "X500 Gazebo pose",
             "Enabled": True, "Topic": {"Value": "/uav_1/ground_truth/pose"}, "Color": "255; 145; 40"},
            {"Class": "rviz_default_plugins/Image", "Name": "X500 down camera", "Enabled": True,
             "Topic": {"Value": "/uav_1/camera/image_raw", "Reliability Policy": "Best Effort"}},
            {"Class": "rviz_default_plugins/Image", "Name": "X500 forward depth", "Enabled": True,
             "Topic": {"Value": "/uav_1/depth/image_raw", "Reliability Policy": "Best Effort"}},
        ])
    layout_dir = TemporaryDirectory(prefix="station_rviz_")
    layout_path = Path(layout_dir.name) / "workshop.rviz"
    layout_path.write_text(yaml.safe_dump(layout, sort_keys=False))
    stage_worker = task8 and LaunchConfiguration("worker").perform(context) == "crossing"
    if task8 or long_routes:
        model = world.parent.parent / "models/station_worker_actor/model.sdf"
        world_data = ET.parse(world)
        scene = world_data.find("world")
        includes = {element.findtext("name"): element for element in scene.findall("include")}
        # Keep the flat ground plane above the overlapping road mesh. A mesh seam
        # along the third waypoint otherwise catches the front wheels.
        base_pose = includes["station_base"].find("pose")
        pose = base_pose.text.split()
        pose[2] = str(float(pose[2]) - 0.04)
        base_pose.text = " ".join(pose)
        if stage_worker:
            scene.remove(includes["station_worker_actor"])
        if px4:
            add_multicopter(scene)
        world = Path(layout_dir.name) / world.name
        world_data.write(world, encoding="utf-8", xml_declaration=True)
    def cleanup_layout(context):
        layout_dir.cleanup()
        return []
    rviz = Node(package="rviz2", executable="rviz2", namespace="robot",
                arguments=["-d", str(layout_path), "-f", "robot_map", "-t", "RB-Watcher RViz"],
                parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))
    def stack(robot, component):
        return include("station_fleet", "navigation.launch.py", robot_id=robot, component=component,
                       live_obstacles=LaunchConfiguration("live_obstacles"),
                       workshop_speeds="true" if task8 else "false",
                       long_routes="true" if long_routes else "false",
                       truth_map_tf="true" if truth_map_tf else "false",
                       arrival_check=arrival)

    focus = ExecuteProcess(cmd=["gz", "service", "-s", "/gui/move_to", "--reqtype", "gz.msgs.StringMsg",
                                "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", 'data: "robot"'],
                           output="log")
    if task8:
        scan, localization = stack("robot", "scan"), stack("robot", "localization")
        localized = [
            stack("robot", "nav2"),
            include("simple_person_detector", "simple_person_detector.launch.py", config_file=str(detector_config)),
            include("ptz_tracker", "ptz_tracker.launch.py"),
            include("rbwatcher_behaviors", "behavior_tree_action_server.launch.py"),
        ]
        if stage_worker:
            localized.append(Node(package="station_fleet", executable="task8_worker", output="screen",
                                  parameters=[{"model": str(model)}]))
    else:
        scan, localization = stack("robot", "scan"), stack("robot", "localization")
        spawn_b = include(gazebo, "spawn_robot.launch.py", robot="rbwatcher", robot_id="robot_2",
                          x="-19", y="4", run_rviz="false")
        second_ready = after_message(
            "/robot_2/robotnik_base_control/odom", "nav_msgs/msg/Odometry",
            [stack("robot_2", "scan"), stack("robot_2", "localization"),
             *after_localization("robot_2", [stack("robot_2", "nav2")], required=False)],
            required=False,
        )
        localized = [stack("robot", "nav2"), spawn_b, *second_ready]
    first_ready = after_message(
        "/robot/robotnik_base_control/odom", "nav_msgs/msg/Odometry",
        [focus, scan, localization, *after_localization("robot", localized)],
    )
    nodes = [] if task8 else [Node(package="station_fleet", executable="dispatcher", output="screen",
                                   parameters=[{"use_sim_time": True, "policy": LaunchConfiguration("policy"),
                                                "truth_map_tf": truth_map_tf, "long_routes": long_routes,
                                                "arrival_check": arrival if long_routes else "workshop",
                                                "live_obstacles": LaunchConfiguration("live_obstacles"),
                                                "px4": px4, "result_dir": LaunchConfiguration("result_dir")}])]
    if px4:
        nodes.append(ExecuteProcess(cmd=["python3", "-m", "drone.ros_sensors"], cwd="/practice", output="screen"))
    if truth_map_tf:
        nodes.extend(Node(package="station_fleet", executable="sim_odometry", output="screen",
                          name=f"{robot}_map_truth", parameters=[{
                              "robot_id": robot, "map_only": True, "spawn_xy": [-19., 6.]}])
                     for robot in ("robot", "robot_2"))
    if task8 and os.environ.get("RB_SIM_ODOM") == "1":
        nodes.extend([
            Node(package="station_fleet", executable="sim_odometry", output="screen"),
            Node(package="tf2_ros", executable="static_transform_publisher",
                 arguments=["--frame-id", "robot_map", "--child-frame-id", "robot_odom"]),
        ])
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_layout)])),
        include(gazebo, "spawn_world.launch.py", world_path=str(world), gui=LaunchConfiguration("gui")),
        rviz, *nodes, *after_message("/clock", "rosgraph_msgs/msg/Clock", [spawn_a, *first_ready]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value=os.environ.get("RB_MODE", "fleet"), choices=["fleet", "task8"]),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("px4", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("truth_map_tf", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("arrival_check", default_value="auto", choices=["auto", "position", "pose"]),
        DeclareLaunchArgument("long_routes", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("live_obstacles", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("result_dir", default_value="/practice/results"),
        DeclareLaunchArgument("policy", default_value="dynamic", choices=["static", "dynamic"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("worker", default_value="crossing", choices=["crossing", "workshop"]),
        OpaqueFunction(function=start_platform),
    ])

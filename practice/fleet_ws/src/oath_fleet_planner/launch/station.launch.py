from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('socket'),
        Node(package='oath_fleet_planner', executable='oath_station', output='screen',
             parameters=[{'socket': LaunchConfiguration('socket'), 'use_sim_time': True}]),
    ])

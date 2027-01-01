"""Open the workshop inspection layers without starting a world or taking an execution lease."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    review = '/practice/oath_review'
    return LaunchDescription([
        ExecuteProcess(cmd=['python3', f'{review}/oath_rviz_viz.py'], output='screen',
                       on_exit=Shutdown(reason='Marker observer exited')),
        Node(package='rviz2', executable='rviz2', name='fleet_inspection_map',
             arguments=['-d', f'{review}/oath_viz.rviz', '-t', '空地协同巡检地图'],
             parameters=[{'use_sim_time': True}],
             on_exit=Shutdown(reason='Inspection map closed')),
    ])

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='get_workpiece_position',
            executable='get_workpiece_position',
            name='get_workpiece_position'
        ),
        Node(
            package='camera_detection',
            executable='camera_detection',
            name='camera_detection'
        ),
        Node(
            package='lidar_detection',
            executable='lidar_detection',
            name='lidar_detection'
        )
    ])

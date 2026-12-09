import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # turtlebot3_gazebo の empty_world.launch.py のパスを取得
    gazebo_launch_dir = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'), 'launch'
    )

    return LaunchDescription([
        # 1. Gazebo (empty_world) を起動
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_launch_dir, 'empty_world.launch.py')
            )
        ),
        # 2. safe_square_move ノードを起動
        Node(
            package='my_topic_pkg',
            executable='safe_square_move',
            output='screen'
        ),
    ])


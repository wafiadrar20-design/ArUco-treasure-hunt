from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('erl1_aruco_treasure_hunt')
    params = os.path.join(share, 'config', 'treasure_hunt.yaml')
    return LaunchDescription([
        Node(
            package='erl1_aruco_treasure_hunt',
            executable='treasure_hunt',
            name='aruco_treasure_hunt',
            output='screen',
            parameters=[params],
        )
    ])

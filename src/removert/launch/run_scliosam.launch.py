from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("removert")
    rviz_config = os.path.join(pkg_share, "launch", "removert_visualization.rviz")
    params_file = os.path.join(pkg_share, "config", "params_mulran_scliosam.yaml")

    return LaunchDescription([
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
        Node(
            package="removert",
            executable="removert_node",
            name="removert",
            parameters=[params_file],
            output="screen",
        ),
    ])

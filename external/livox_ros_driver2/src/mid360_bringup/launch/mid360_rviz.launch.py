import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    livox_share = get_package_share_directory("livox_ros_driver2")
    rviz_config = os.path.join(
        livox_share, "config", "display_point_cloud_ROS2.rviz"
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="mid360_rviz",
        output="screen",
        arguments=["-d", rviz_config],
    )

    return LaunchDescription([rviz_node])

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory(
        "qrb_remote_assistant_sim"
    )

    return LaunchDescription([
        Node(
            package="qrb_remote_assistant_sim",
            executable="followme_people_controller",
            name="followme_people_controller",
            output="screen",
        ),
    ])

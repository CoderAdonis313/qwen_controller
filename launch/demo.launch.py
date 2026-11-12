from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    controller = Node(
        package="my_robot_pkg",
        executable="controller",
        name="controller",
        output="screen",
        parameters=[
            {
                "arena_marker": "ARENA1_MARKER",
                "bot_prefix": "BOT*_MARKER",
                "prefix": "relative_pose/estimated",
                "n_robots": 4
            }
        ],
    )

    return LaunchDescription([
        controller,

    ])

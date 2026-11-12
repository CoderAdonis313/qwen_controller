from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    snapshot_topic = "/qwen/pose_snapshot"
    plan_topic = "/qwen/validated_plan"
    cancel_topic = "/qwen/cancel"

    pose_grab = Node(
        package="qwen_controller",
        executable="pose_grab_node",
        name="pose_grab_node",
        # output="screen",
        parameters=[
            {
                "arena_marker": "ARENA1_MARKER",
                "bot_prefix": "SS_TB3_*",
                "pose_topic_prefix": "/vicon",
                "n_bots": 4,
            }
        ],
    )

    controller = Node(
        package="qwen_controller",
        executable="controller_node",
        name="controller_node",
        output="screen",
        parameters=[
            {
                "bot_prefix": "SS_TB3_*",
                "n_bots": 4,
                "cmd_vel_prefix": "TB*",
                "plan_topic": plan_topic,
                "snapshot_topic": snapshot_topic,
                'cancel_topic': cancel_topic
            }
        ],
    )

    return LaunchDescription(
        [
            pose_grab,
            controller
        ]
    )

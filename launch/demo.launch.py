from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path
import time


def generate_launch_description():
    VID_DIR = Path.home() / "qwen_controller_videos"
    VID_DIR.mkdir(parents=True, exist_ok=True)
    vid_file = str(VID_DIR / f"qwen_run_{int(time.time())}.mp4")

    snapshot_topic = "/qwen/pose_snapshot"
    plan_topic = "/qwen/validated_plan"
    cancel_topic = "/qwen/cancel"
    request_image_service = "/qwen/get_image"
    response_topic = "/qwen/response_text"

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
                "cmd_vel_prefix": "TB3_*",
                "plan_topic": plan_topic,
                "snapshot_topic": snapshot_topic,
                "cancel_topic": cancel_topic,
            }
        ],
    )

    cam_capture = Node(
        package="qwen_controller",
        executable="cam_node",
        name="cam_node",
        output="screen",
        parameters=[
            {
                "request_image_service": request_image_service,
                "response_topic": response_topic,
                "save_path": vid_file,
                "calib_file": "see_cam2_1080p_raw_calib.json",
                "cam_id": 0,
                "fps": 30,
            }
        ],
    )

    return LaunchDescription(
        [
            pose_grab,
            controller,
            # cam_capture,
            # extra line
        ]
    )

from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path
import time


def generate_launch_description():
    VID_DIR = Path.home() / "qwen_demo_videos"
    VID_DIR.mkdir(parents=True, exist_ok=True)
    vid_file = str(VID_DIR / f"qwen_run_{int(time.time())}.mp4")
    request_image_service = "/qwen/get_image"
    response_topic = "/qwen/response_text"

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
                "show_video": True,
            }
        ],
    )

    return LaunchDescription([cam_capture])

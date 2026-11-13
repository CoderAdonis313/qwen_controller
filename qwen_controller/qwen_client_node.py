import json
import math
import queue
import threading
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String
import os
from std_srvs.srv import Trigger


class QwenClientNode(Node):
    def __init__(self):
        super().__init__("qwen_client_node")
        arena_path = Path(get_package_share_directory("qwen_controller")) / "config" / "arena.json"

        QWEN_HOST = os.environ["QWEN_HOST"]
        QWEN_PORT = os.environ["QWEN_PORT"]
        QWEN_MODEL = os.environ["QWEN_MODEL"]
        QWEN_API_KEY = os.environ["QWEN_API_KEY"]
        self.api_url = f"http://{QWEN_HOST}:{QWEN_PORT}/v1/chat/completions"
        self.api_key = QWEN_API_KEY
        self.model = QWEN_MODEL

        self.snapshot_timeout = 1.0
        plan_topic = "/qwen/validated_plan"
        snapshot_topic = "/qwen/pose_snapshot"

        if not self.api_key:
            raise RuntimeError("QWEN_API_KEY is not set")

        self.req_in_progress = False
        self.pending_instruction = None
        self.arena = self.load_arena(arena_path)
        self.poses = {}
        self.last_snapshot_time = None
        self.instructions = queue.Queue()

        self.cam_client = self.create_client(srv_name="/qwen/get_image", srv_type=Trigger)

        self.create_subscription(
            msg_type=String,
            topic=snapshot_topic,  # type: ignore
            callback=self.on_snapshot,
            qos_profile=10,
        )

        self.plan_publisher = self.create_publisher(
            msg_type=String,
            topic=plan_topic,  # type: ignore
            qos_profile=10,
        )

        self.res_publisher = self.create_publisher(
            msg_type=String, topic="/qwen/response_text", qos_profile=10
        )

        self.create_timer(0.1, self.process_instruction)
        self.log_ = self.get_logger()
        self.log_.info("Qwen client ready")

        threading.Thread(
            target=self.read_input,
            daemon=True,
        ).start()

    def load_arena(self, path):
        with path.open("r", encoding="utf-8") as file:
            arena = json.load(file)

        bounds = arena.get("bounds")
        required = ("x_min", "x_max", "y_min", "y_max")

        if not isinstance(bounds, dict):
            raise RuntimeError("arena.json needs a bounds object")

        if any(not self.is_number(bounds.get(name)) for name in required):
            raise RuntimeError("arena bounds must be finite numbers")

        if bounds["x_min"] >= bounds["x_max"]:
            raise RuntimeError("x_min must be less than x_max")

        if bounds["y_min"] >= bounds["y_max"]:
            raise RuntimeError("y_min must be less than y_max")

        return arena

    def on_snapshot(self, message):
        try:
            data = json.loads(message.data)
            poses = data["poses"]

            if not isinstance(poses, dict):
                raise ValueError("poses must be an object")

            validated = {}

            for bot, pose in poses.items():
                if not isinstance(pose, dict):
                    raise ValueError(f"Invalid pose for {bot}")

                if not all(self.is_number(pose.get(name)) for name in ("x", "y", "yaw")):
                    raise ValueError(f"Invalid pose for {bot}")

                validated[bot] = {
                    "x": float(pose["x"]),
                    "y": float(pose["y"]),
                    "yaw": float(pose["yaw"]),
                }

            self.poses = validated
            self.last_snapshot_time = self.get_clock().now().nanoseconds * 1e-9

        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.log_.warning(f"Rejected pose snapshot: {exc}")

    def on_camera_image(self, future):
        try:
            response = future.result()

            if response is None or not response.success:
                message = "No camera response" if response is None else response.message
                raise RuntimeError(message)

            plan = self.call_qwen(
                self.pending_instruction,
                response.message,
            )
            self.validate_plan(plan)

            self.log_.info("Validated plan:\n" + json.dumps(plan, indent=2))

            plan_message = String()
            plan_message.data = json.dumps(plan)
            self.plan_publisher.publish(plan_message)

            thought = plan["goals"][0]["thought"]

            response_message = String()
            response_message.data = thought
            self.res_publisher.publish(response_message)

        except (RuntimeError, ValueError, KeyError) as exc:
            self.log_.error(str(exc))

        finally:
            self.req_in_progress = False
            self.pending_instruction = None

    def read_input(self):
        while rclpy.ok():  # type: ignore
            try:
                instruction = input("instruction> ").strip()
            except (EOFError, KeyboardInterrupt):
                return

            if instruction:
                self.instructions.put(instruction)

    # Looping function
    def process_instruction(self):
        if self.req_in_progress:
            return

        try:
            instruction = self.instructions.get_nowait()
        except queue.Empty:
            return

        if not self.snapshot_is_fresh():
            self.log_.error("Instruction rejected: pose snapshot is stale")
            return

        if not self.poses:
            self.log_.error("Instruction rejected: no tracked robots")
            return

        if not self.cam_client.service_is_ready():
            self.log_.error("Camera service is unavailable")
            return

        self.req_in_progress = True
        self.pending_instruction = instruction

        future = self.cam_client.call_async(Trigger.Request())
        future.add_done_callback(self.on_camera_image)

    def call_qwen(self, instruction, img):
        prompt_data = {
            "instruction": instruction,
            "current_poses": self.poses,
            "arena": self.arena,
        }

        system_prompt = (
            "Create planar waypoint goals for mobile robots. "
            "Use only robot names from current_poses. "
            "All coordinates must be inside the arena bounds. "
            "Return JSON only in this format: "
            '{"goals":[{"bot":"robot_name",'
            '"thought": "<your response>",'
            '"waypoints":[{"x":0.0,"y":0.0}]}]}. '
            "The goals array is the robot execution order."
            "You can return multiple waypoints, if user describes a complex path, like a circle , which may require 10-20 waypoints"
            "You should return what you understood from the user prompt and your response in thought field in output json"
            "You can use camera image to identify which turtlebot is being referred to using color"
        )

        body = {
            "model": self.model,
            "messages": [
                {
                    "role": "system",
                    "content": system_prompt,
                },
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": json.dumps(prompt_data),
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": ("data:image/jpeg;base64," + img)},
                        },
                    ],
                },
            ],
            "temperature": 0.1,
            "max_tokens": 1024,
            "response_format": {
                "type": "json_object",
            },
        }

        request = urllib.request.Request(
            self.api_url,  # type: ignore
            data=json.dumps(body).encode("utf-8"),
            headers={
                "Authorization": f"Bearer {self.api_key}",
                "Content-Type": "application/json",
            },
            method="POST",
        )

        try:
            with urllib.request.urlopen(
                request,
                timeout=60.0,
            ) as response:
                result = json.loads(response.read().decode("utf-8"))

            content = result["choices"][0]["message"]["content"]
            return json.loads(content)

        except urllib.error.HTTPError as exc:
            details = exc.read().decode(
                "utf-8",
                errors="replace",
            )
            raise RuntimeError(f"vLLM HTTP {exc.code}: {details[:500]}") from exc

        except (
            urllib.error.URLError,
            TimeoutError,
            KeyError,
            IndexError,
            TypeError,
            json.JSONDecodeError,
        ) as exc:
            raise RuntimeError(f"Invalid vLLM response: {exc}") from exc

    def validate_plan(self, plan):
        if not isinstance(plan, dict):
            raise ValueError("Plan must be an object")

        goals = plan.get("goals")
        if not isinstance(goals, list) or not goals:
            raise ValueError("Plan needs a non-empty goals list")

        bounds = self.arena["bounds"]
        planned_bots = set()

        for goal in goals:
            if not isinstance(goal, dict):
                raise ValueError("Each goal must be an object")

            bot = goal.get("bot")
            waypoints = goal.get("waypoints")
            thought = goal.get("thought")

            if thought is None:
                raise ValueError("No explaination from qwen")

            if bot not in self.poses:
                raise ValueError(f"Unknown robot: {bot}")

            if bot in planned_bots:
                raise ValueError(f"Duplicate robot: {bot}")

            if not isinstance(waypoints, list) or not waypoints:
                raise ValueError(f"{bot} has no waypoints")

            planned_bots.add(bot)

            for waypoint in waypoints:
                if not isinstance(waypoint, dict):
                    raise ValueError(f"Invalid waypoint for {bot}")

                x = waypoint.get("x")
                y = waypoint.get("y")

                if not self.is_number(x) or not self.is_number(y):
                    raise ValueError(f"Invalid waypoint for {bot}")

                if not bounds["x_min"] <= x <= bounds["x_max"]:
                    raise ValueError(f"{bot} x goal is outside arena")

                if not bounds["y_min"] <= y <= bounds["y_max"]:
                    raise ValueError(f"{bot} y goal is outside arena")

    def snapshot_is_fresh(self):
        if self.last_snapshot_time is None:
            return False

        now = self.get_clock().now().nanoseconds * 1e-9
        return now - self.last_snapshot_time <= self.snapshot_timeout

    @staticmethod
    def is_number(value):
        return (
            not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
        )


def main(args=None):
    rclpy.init(args=args)
    node = QwenClientNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok(): # type: ignore
            rclpy.shutdown()


if __name__ == "__main__":
    main()

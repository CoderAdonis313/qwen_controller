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
from std_msgs.msg import String, Empty
import os
from std_srvs.srv import Trigger


class QwenClientNode(Node):
    def __init__(self, node_name="qwen_client_node"):
        super().__init__(node_name)
        arena_path = Path(get_package_share_directory("qwen_controller")) / "config" / "arena.json"
        settings_path = (
            Path(get_package_share_directory("qwen_controller")) / "config" / "server_config.json"
        )

        self.api_key = os.environ["API_KEY"]
        if not self.api_key:
            raise RuntimeError("API key is missing")

        self.load_settings(settings_path)
        self.n_chat_history = 20
        self.debug = True

        self.snapshot_timeout = 1.0
        plan_topic = "/qwen/validated_plan"
        snapshot_topic = "/qwen/pose_snapshot"
        get_image_service = "/qwen/get_image"
        response_topic = "/qwen/response_text"
        cancel_topic = "/qwen/cancel"

        if not self.api_key:
            raise RuntimeError("QWEN_API_KEY is not set")

        self.req_in_progress = False
        self.pending_instruction = None
        self.arena = self.load_arena(arena_path)
        self.poses = {}
        self.last_snapshot_time = None
        self.instructions = queue.Queue()
        self.history = []
        self.pending_plan = None

        self.cam_client = self.create_client(
            srv_name=get_image_service,
            srv_type=Trigger,
            # extra line
        )

        self.create_subscription(
            msg_type=String,
            topic=snapshot_topic,  # type: ignore
            callback=self.on_snapshot,
            qos_profile=10,
        )

        self.cancel_publisher = self.create_publisher(
            msg_type=Empty, topic=cancel_topic, qos_profile=10
        )

        self.plan_publisher = self.create_publisher(
            msg_type=String,
            topic=plan_topic,  # type: ignore
            qos_profile=10,
        )

        self.res_publisher = self.create_publisher(
            msg_type=String,
            topic=response_topic,
            qos_profile=10,
            # type: ignore
        )

        self.create_timer(0.1, self.process_instruction)
        self.log_ = self.get_logger()
        self.log_.info(f"{self.model_tag} client ready")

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

    def load_settings(self, path):
        with path.open("r", encoding="utf-8") as file:
            settings = json.load(file)
            model_name = settings["current_profile"]
            self.model_tag = model_name

            if model_name not in settings["profiles"].keys():
                raise RuntimeError("Model name unknown")

            if model_name == "Qwen_offline":
                QWEN_HOST = os.environ["HOST"]
                QWEN_PORT = os.environ["PORT"]
                QWEN_MODEL = os.environ["MODEL"]
                self.api_url = f"http://{QWEN_HOST}:{QWEN_PORT}/v1/chat/completions"
                self.model = QWEN_MODEL
            else:
                model_config = settings["profiles"][model_name]
                self.api_url = model_config["base_url"]
                self.model = model_config["model"]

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

            result = self.call_qwen(
                self.pending_instruction,
                response.message,
            )

            if not isinstance(result, dict):
                raise ValueError("VLM response must be a JSON object")

            response_text = result.get("response")
            goals = result.get("goals")

            if not isinstance(response_text, str) or not response_text.strip():
                raise ValueError("VLM response needs a response string")

            if not isinstance(goals, list):
                raise ValueError("VLM response needs a goals list")

            if goals:
                self.validate_plan(result)
                self.pending_plan = result

                self.log_.info("Plan validated and stored:\n" + json.dumps(result, indent=2))
                self.log_.info("Type 'execute' to send this plan to the controller")
                print(f"\n{self.model_tag} Instruction>")
                
            else:
                self.pending_plan = None
                self.log_.info(f"{self.model_tag} response: {response_text}")
                print(f"\n{self.model_tag} Instruction>")

            # Save only text in the conversation history.
            # Do not keep old base64 images.
            self.history.append(
                {
                    "role": "user",
                    "content": self.pending_instruction,
                }
            )
            self.history.append(
                {
                    "role": "assistant",
                    "content": json.dumps(result),
                }
            )
            # Keep the five most recent user/assistant exchanges.
            self.history = self.history[-self.n_chat_history :]
            self.send_text_prompt(response_text)

        except (RuntimeError, ValueError, KeyError) as exc:
            self.log_.error(str(exc))

        finally:
            self.req_in_progress = False
            self.pending_instruction = None

    def send_text_prompt(self, prompt):
        response_message = String()
        response_message.data = f"User: {self.pending_instruction}\n" f"{self.model_tag}: {prompt}"
        self.res_publisher.publish(response_message)

    def read_input(self):
        while rclpy.ok():  # type: ignore
            try:
                instruction = input(f"\n{self.model_tag} instruction> ").strip()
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

        command = instruction.lower()

        if command == "reset" or command == 'r':
            self.history.clear()
            self.pending_plan = None
            self.cancel_publisher.publish(Empty())
            self.log_.info("Conversation and stored plan cleared")
            return

        if command == "execute" or command == 'e':
            self.execute_pending_plan()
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

        # A new Qwen instruction invalidates the previously stored plan.
        self.pending_plan = None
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
            "You are controlling tracked mobile robots in a bounded arena. "
            "Use the camera image, current_poses, arena bounds, user instruction, "
            "and previous conversation to answer the user. "
            "Return JSON only in this format: "
            '{"response":"your answer","goals":[]}. '
            "For questions about the scene, explain what you see in response and "
            "return an empty goals list. "
            "For motion-planning requests, explain the plan in response and return "
            "goals in this format: "
            '{"response":"plan explanation","goals":['
            '{"bot":"robot_name","waypoints":[{"x":0.0,"y":0.0}]}]}. '
            "Use only robot names from current_poses. "
            "Every waypoint must be inside the arena bounds. "
            "All robot goals execute simultaneously. "
            "You can use multiple waypoints for obstacle avoidance paths"
            "You can use multiple waypoints for Complex paths"
            "Do not claim that a plan has been executed."
            "Bot id and their colors: SS_TB3_1 - pink turtlebot, SS_TB3_2 - green turtlebot, SS_TB3_3 - orange turtlebot, SS_TB3_4 - yellow turtlebot"
        )

        body = {
            "model": self.model,
            "messages": [
                {
                    "role": "system",
                    "content": system_prompt,
                },
                *self.history,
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
            "max_tokens": 8192 * 2,
            "reasoning_effort": "high",
            "response_format": {
                "type": "json_object",
            },
        }

        json_body = json.dumps(body).encode("utf-8")
        if self.debug:
            # self.log_.warn(f'REQ: {json_body}')
            body_path = Path.home() / "text_body.txt"
            with open(f"{body_path}", "w+") as f:
                f.write(json_body.decode("utf-8"))

        request = urllib.request.Request(
            self.api_url,  # type: ignore
            data=json_body,
            headers={
                "Authorization": f"Bearer {self.api_key}",
                "Content-Type": "application/json",
                "User-Agent": "qwen-controller/0.1",
            },
            method="POST",
        )

        try:
            with urllib.request.urlopen(
                request,
                timeout=60,
            ) as response:
                result = json.loads(response.read().decode("utf-8"))

            content = result["choices"][0]["message"]["content"]
            if self.debug:
                self.log_.warn(f"RES: {content}")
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

    def execute_pending_plan(self):
        if self.pending_plan is None:
            self.log_.error("There is no stored plan to execute")
            return

        if not self.snapshot_is_fresh():
            self.log_.error("Cannot execute: pose snapshot is stale")
            return

        if not self.poses:
            self.log_.error("Cannot execute: no tracked robots")
            return

        try:
            self.validate_plan(self.pending_plan)
        except ValueError as exc:
            self.log_.error(f"Stored plan is no longer valid: {exc}")
            self.pending_plan = None
            return

        plan_message = String()
        plan_message.data = json.dumps(self.pending_plan)
        self.plan_publisher.publish(plan_message)

        self.log_.info("Stored plan sent to controller")
        self.pending_plan = None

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

        if rclpy.ok():  # type: ignore
            rclpy.shutdown()


if __name__ == "__main__":
    main()

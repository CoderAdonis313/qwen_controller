import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty, String


class ControllerNode(Node):
    def __init__(self):
        super().__init__("controller_node")

        self.bot_prefix = str(self.declare_parameter("bot_prefix", "").value)
        self.cmd_vel_prefix = str(
            self.declare_parameter(
                "cmd_vel_prefix",
                "",
            ).value
        )
        self.n_bots = int(self.declare_parameter("n_bots", 0).value)  # type: ignore
        plan_topic = self.declare_parameter("plan_topic", "").value
        snapshot_topic = self.declare_parameter("snapshot_topic", "").value
        cancel_topic = self.declare_parameter("cancel_topic", "").value

        self.snapshot_timeout = 0.6
        self.position_tolerance = 0.08
        self.linear_kp = 0.8
        self.angular_kp = 1.8
        self.max_linear = 0.12
        self.max_angular = 0.8
        self.heading_gate = 0.35

        self.bot_names = [self.bot_prefix.replace("*", str(i + 1)) for i in range(self.n_bots)]
        self.cmd_vel_topics = [
            self.cmd_vel_prefix.replace("*", f"{i+1}/cmd_vel") for i in range(self.n_bots)
        ]

        self.pubs = {
            bot: self.create_publisher(Twist, topic, 10)
            for bot, topic in zip(
                self.bot_names,
                self.cmd_vel_topics,
            )
        }

        self.create_subscription(
            String,
            snapshot_topic,  # type: ignore
            self.on_snapshot,
            10,
        )

        self.create_subscription(
            String,
            plan_topic,  # type: ignore
            self.on_plan,
            10,
        )

        self.create_subscription(
            Empty,
            cancel_topic,  # type: ignore
            self.on_cancel,
            10,
        )

        self.poses = {}
        self.last_snapshot_time = None

        self.goals = []
        self.goal_index = 0
        self.waypoint_index = 0

        self.create_timer(0.05, self.control_step)
        self.stop_all()
        self.get_logger().info("Controller ready")

    def on_snapshot(self, message):
        try:
            data = json.loads(message.data)
            poses = data["poses"]
            validated = {}

            for bot, pose in poses.items():
                if bot not in self.pubs:
                    continue

                if not all(self.is_number(pose.get(name)) for name in ("x", "y", "yaw")):
                    raise ValueError(f"Invalid pose for {bot}")

                validated[bot] = {
                    "x": float(pose["x"]),
                    "y": float(pose["y"]),
                    "yaw": float(pose["yaw"]),
                }

            self.poses = validated
            self.last_snapshot_time = self.get_clock().now().nanoseconds * 1e-9

        except (
            KeyError,
            TypeError,
            ValueError,
            json.JSONDecodeError,
        ):
            if self.goals:
                self.stop("invalid pose snapshot")

    def on_plan(self, message):
        try:
            plan = json.loads(message.data)
            goals = self.validate_plan(plan)
        except (
            TypeError,
            ValueError,
            json.JSONDecodeError,
        ) as exc:
            self.stop(f"invalid plan: {exc}")
            return

        if not self.snapshot_is_fresh():
            self.stop("pose snapshot is stale")
            return

        self.stop_all()
        self.goals = goals
        self.goal_index = 0
        self.waypoint_index = 0

        self.get_logger().info(f"Accepted {len(goals)} robot goal(s)")

    def validate_plan(self, plan):
        goals = plan.get("goals")

        if not isinstance(goals, list) or not goals:
            raise ValueError("goals must be a non-empty list")

        planned_bots = set()

        for goal in goals:
            bot = goal.get("bot")
            waypoints = goal.get("waypoints")

            if bot not in self.pubs:
                raise ValueError(f"Unknown robot: {bot}")

            if bot in planned_bots:
                raise ValueError(f"Duplicate robot: {bot}")

            if not isinstance(waypoints, list) or not waypoints:
                raise ValueError(f"{bot} has no waypoints")

            planned_bots.add(bot)

            for waypoint in waypoints:
                if not self.is_number(waypoint.get("x")):
                    raise ValueError(f"Invalid x goal for {bot}")

                if not self.is_number(waypoint.get("y")):
                    raise ValueError(f"Invalid y goal for {bot}")

        return goals

    def control_step(self):
        if not self.goals:
            return

        if not self.snapshot_is_fresh():
            self.stop("pose snapshot is stale")
            return

        goal = self.goals[self.goal_index]
        bot = goal["bot"]
        pose = self.poses.get(bot)

        if pose is None:
            self.stop(f"tracking is stale for {bot}")
            return

        waypoint = goal["waypoints"][self.waypoint_index]

        dx = waypoint["x"] - pose["x"]
        dy = waypoint["y"] - pose["y"]
        distance = math.hypot(dx, dy)

        if distance <= self.position_tolerance:
            self.publish_zero(bot)
            self.advance_waypoint()
            return

        target_yaw = math.atan2(dy, dx)
        yaw_error = self.normalize_angle(target_yaw - pose["yaw"])

        angular = self.clamp(
            self.angular_kp * yaw_error,
            -self.max_angular,
            self.max_angular,
        )

        if abs(yaw_error) > self.heading_gate:
            linear = 0.0
        else:
            linear = min(
                self.max_linear,
                self.linear_kp * distance,
            )

        for other_bot in self.bot_names:
            if other_bot != bot:
                self.publish_zero(other_bot)

        command = Twist()
        command.linear.x = linear
        command.angular.z = angular

        self.pubs[bot].publish(command)

    def advance_waypoint(self):
        goal = self.goals[self.goal_index]
        self.waypoint_index += 1

        if self.waypoint_index < len(goal["waypoints"]):
            return

        self.get_logger().info(f"{goal['bot']} completed its goal")

        self.goal_index += 1
        self.waypoint_index = 0

        if self.goal_index >= len(self.goals):
            self.stop("plan completed", warning=False)

    def on_cancel(self, _message):
        self.stop("operator cancellation")

    def snapshot_is_fresh(self):
        if self.last_snapshot_time is None:
            return False

        now = self.get_clock().now().nanoseconds * 1e-9
        return now - self.last_snapshot_time <= self.snapshot_timeout

    def stop(self, reason, warning=True):
        self.stop_all()
        self.goals = []
        self.goal_index = 0
        self.waypoint_index = 0

        if warning:
            self.get_logger().warning(reason)
        else:
            self.get_logger().info(reason)

    def stop_all(self):
        for bot in self.pubs:
            self.publish_zero(bot)

    def publish_zero(self, bot):
        self.pubs[bot].publish(Twist())

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(
            math.sin(angle),
            math.cos(angle),
        )

    @staticmethod
    def clamp(value, lower, upper):
        return max(lower, min(value, upper))

    @staticmethod
    def is_number(value):
        return (
            not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
        )


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop("shutdown", warning=False)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

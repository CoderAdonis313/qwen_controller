import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
import json


class PoseGrabNode(Node):
    def __init__(self):
        super().__init__(node_name="pose_grab_node")

        self.arena_frame = self.declare_parameter("arena_marker", "").value
        self.bot_prefix = str(self.declare_parameter("bot_prefix", "").value)
        self.pose_topic_prefix = str(self.declare_parameter("pose_topic_prefix", "").value).rstrip(
            "/"
        )
        self.n_bots = int(self.declare_parameter("n_bots", 0).value)  # type: ignore

        self.pose_timeout = 0.5  # seconds
        self.poses = {}
        self.subscribers = []
        self.bot_names = []
        self.log_ = self.get_logger()

        for i in range(self.n_bots):
            bot_name = self.bot_prefix.replace("*", str(i + 1))
            self.bot_names.append(bot_name)
            topic = f"{self.pose_topic_prefix}/{bot_name}/{bot_name}"
            self.log_.info(f"Topic subscribed: {topic}")

            subscriber = self.create_subscription(
                TransformStamped,
                topic,
                lambda msg, name=bot_name: self.on_pose(name, msg),  # type: ignore
                qos_profile_sensor_data,
            )
            self.subscribers.append(subscriber)

        self.snapshot_pub = self.create_publisher(
            msg_type=String, topic="/qwen/pose_snapshot", qos_profile=10
        )

        self.create_timer(1.0, self.log_poses)
        self.create_timer(0.1, self.publish_snapshot)

    def on_pose(self, name, msg):
        # if msg.header.frame_id != self.arena_frame:
        #     return

        # if msg.child_frame_id != name:
        #     return

        translation = msg.transform.translation
        quaternion = msg.transform.rotation

        roll, pitch, yaw = Rotation.from_quat(
            [
                quaternion.x,
                quaternion.y,
                quaternion.z,
                quaternion.w,
            ]
        ).as_euler("xyz", degrees=False)

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Ignore duplicate or out-of-order observations.
        previous = self.poses.get(name)
        if previous is not None and stamp <= previous["stamp"]:
            return

        self.poses[name] = {
            "x": translation.x,
            "y": translation.y,
            "yaw": yaw,
            "stamp": stamp,
        }

    def get_snapshot(self):
        """Return fresh poses only, ready to send to Qwen."""
        now = self.get_clock().now().nanoseconds * 1e-9

        return {
            bot: {
                "x": pose["x"],
                "y": pose["y"],
                "yaw": pose["yaw"],
            }
            for bot, pose in self.poses.items()
            if pose["stamp"] > 0 and -0.1 <= now - pose["stamp"] <= self.pose_timeout
        }

    def publish_snapshot(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        poses = {}

        for bot, pose in self.poses.items():
            age = now - pose["stamp"]

            if pose["stamp"] > 0 and -0.1 <= age <= self.pose_timeout:
                poses[bot] = {
                    "x": pose["x"],
                    "y": pose["y"],
                    "yaw": pose["yaw"],
                    "observation_stamp": pose["stamp"],
                }

        message = String()
        message.data = json.dumps(
            {
                "generated_at": now,
                "poses": poses,
            }
        )
        self.snapshot_pub.publish(message)

    def log_poses(self):
        snapshot = self.get_snapshot()

        for bot_name in self.bot_names:
            pose = snapshot.get(bot_name)

            if pose is None:
                self.log_.warn(f"{bot_name}: missing or stale", throttle_duration_sec=5.0)
            else:
                self.log_.info(
                    f"{bot_name}: "
                    f"x={pose['x']:.2f} m, "
                    f"y={pose['y']:.2f} m, "
                    f"yaw={math.degrees(pose['yaw']):.1f}°",
                    throttle_duration_sec=5.0
                )


def main():
    rclpy.init()
    node = PoseGrabNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

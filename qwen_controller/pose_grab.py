import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped


class PoseGrabNode(Node):
    def __init__(self):
        super().__init__("pose_grab_node")

        self.arena_frame = self.declare_parameter('arena_marker', '').value
        bot_prefix = str(self.declare_parameter('bot_prefix', '').value)
        self.pose_timeout = 0.5  # seconds
        self.poses = {}
        self.subscribers = []

        for i in range(1, 5):
            bot_name = bot_prefix.replace('*', str(i))
            topic = f"/relative_pose/estimated/{bot_name}/{bot_name}"

            subscriber = self.create_subscription(
                TransformStamped,
                topic,
                lambda msg, name=bot_name: self.on_pose(name, msg),
                qos_profile_sensor_data,
            )
            self.subscribers.append(subscriber)

        # Temporary diagnostic output; this does not call Qwen.
        self.log_ = self.get_logger()
        self.create_timer(1.0, self.log_poses)


    def on_pose(self, robot, msg):
        if msg.header.frame_id != self.arena_frame:
            return

        if msg.child_frame_id != f"{robot}_marker":
            return

        p = msg.transform.translation
        q = msg.transform.rotation

        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        norm = math.hypot(q.x, q.y, q.z, q.w)

        if not all(math.isfinite(v) for v in values) or not math.isfinite(norm) or norm < 1e-9:
            self.poses.pop(robot, None)
            return

        # Normalize the quaternion, then extract yaw.
        x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
        yaw = math.atan2(
            2 * (w * z + x * y),
            1 - 2 * (y * y + z * z),
        )

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Ignore duplicate or out-of-order observations.
        previous = self.poses.get(robot)
        if previous is not None and stamp <= previous["stamp"]:
            return

        self.poses[robot] = {
            "x": p.x,
            "y": p.y,
            "yaw": yaw,
            "stamp": stamp,
        }


    def get_snapshot(self):
        """Return fresh poses only, ready to send to Qwen."""
        now = self.get_clock().now().nanoseconds * 1e-9

        return {
            robot: {
                "x": pose["x"],
                "y": pose["y"],
                "yaw": pose["yaw"],
            }
            for robot, pose in self.poses.items()
            if pose["stamp"] > 0 and -0.1 <= now - pose["stamp"] <= self.pose_timeout
        }


    def log_poses(self):
        snapshot = self.get_snapshot()

        for i in range(1, 5):
            robot = f"bot{i}"
            pose = snapshot.get(robot)

            if pose is None:
                self.log_.warn(f"{robot}: missing or stale")
            else:
                self.log_.info(
                    f"{robot}: "
                    f"x={pose['x']:.2f} m, "
                    f"y={pose['y']:.2f} m, "
                    f"yaw={math.degrees(pose['yaw']):.1f}°"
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

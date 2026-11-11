"""Run with python3 -m qwen_tbot --config demo_config.json [--execute]."""

import argparse
from functools import partial
import json
from pathlib import Path
import queue
import signal
import threading
import time

from .core import Controller
from .planner import request_plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(Path(__file__).resolve().parent.parent / "demo_config.json"))
    parser.add_argument("--execute", action="store_true", help="Publish real robot velocities; default is read-only dry run")
    args, ros_args = parser.parse_known_args()
    with open(args.config, encoding="utf-8") as handle:
        core = Controller(json.load(handle))
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from geometry_msgs.msg import TransformStamped, Twist
        from std_msgs.msg import Empty, String
    except ImportError as error:
        parser.error(f"Source your ROS 2 setup and use its system Python: {error}")

    inbox, replies = queue.Queue(), queue.Queue()

    class DemoNode(Node):
        def __init__(self):
            super().__init__("qwen_tbot_demo")
            self.quit_requested = False
            self.busy = False
            self.pending_revision = None
            self.last_status = None
            self.last_graph_check = -float("inf")
            self.conflict = False
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.pose_subs = [self.create_subscription(TransformStamped, spec["pose_topic"],
                              partial(self.on_pose, name), qos) for name, spec in core.config["robots"].items()]
            self.packet_sub = self.create_subscription(String, core.config["packet_topic"], self.on_packet, qos)
            self.stop_sub = self.create_subscription(Empty, "/qwen_demo/stop", lambda _: core.stop("External stop"), 1)
            self.status_pub = self.create_publisher(String, "/qwen_demo/status", 10)
            # Dry-run mode never creates a cmd_vel publisher, even for zero commands.
            self.drivers = {name: self.create_publisher(Twist, spec["cmd_vel_topic"], 1)
                            for name, spec in core.config["robots"].items()} if args.execute else {}
            self.timer = self.create_timer(1.0 / core.config["control_hz"], self.tick)

        def clocks(self):
            return self.get_clock().now().nanoseconds / 1e9, time.monotonic()

        def on_pose(self, robot, msg):
            p, q = msg.transform.translation, msg.transform.rotation
            core.update_pose(robot, msg.header.frame_id, msg.child_frame_id, (p.x, p.y, p.z),
                             (q.x, q.y, q.z, q.w), msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, *self.clocks())

        def on_packet(self, msg):
            core.update_packet(msg.data, *self.clocks())

        def publish(self, commands):
            for robot, publisher in self.drivers.items():
                msg = Twist()
                msg.linear.x, msg.angular.z = commands[robot]
                publisher.publish(msg)

        def zero(self):
            self.publish({name: (0.0, 0.0) for name in self.drivers})

        def command(self, command):
            if self.quit_requested:
                return
            command = command.strip()
            if not command:
                return
            if command.lower() in ("stop", "stop all", "stop all robots", "quit", "exit"):
                core.stop("Operator stop")
                self.zero()
                self.quit_requested = command.lower() in ("quit", "exit")
                return
            if command.lower() == "status":
                now, mono = self.clocks()
                print(json.dumps({"status": core.status, "readiness": core.readiness(now, mono) or "ready",
                                  "poses": {name: vars(pose) for name, pose in core.poses.items()}}, indent=2), flush=True)
                return
            if self.busy or core.goals:
                print("Busy. Type stop to cancel; wait for the outstanding Qwen request to return before replanning.", flush=True)
                return
            try:
                if self.conflict:
                    raise ValueError("Another cmd_vel publisher is present; stop the old controller/teleop first")
                snapshot = core.snapshot(*self.clocks())
            except ValueError as error:
                print(f"Cannot plan: {error}", flush=True)
                return
            self.busy = True
            self.pending_revision = core.revision
            revision = core.revision
            core.status = "Qwen is planning; robots remain stopped"

            def infer():
                try:
                    replies.put((revision, request_plan(command, snapshot, core.config), None))
                except Exception as error:
                    replies.put((revision, None, str(error)))

            threading.Thread(target=infer, daemon=True).start()

        def tick(self):
            now, mono = self.clocks()
            if self.drivers and mono - self.last_graph_check >= 1.0:
                self.last_graph_check = mono
                self.conflict = any(self.count_publishers(spec["cmd_vel_topic"]) > 1
                                    for spec in core.config["robots"].values())
                if self.conflict:
                    core.stop("Another velocity publisher detected; stop all other controllers/teleop")
            # Also cancel pending inference if tracking becomes stale while Qwen runs.
            if self.pending_revision == core.revision and core.readiness(now, mono):
                core.stop("Tracking became unavailable during planning; command cancelled")
            for _ in range(20):
                try:
                    self.command(inbox.get_nowait())
                except queue.Empty:
                    break
            try:
                revision, response, error = replies.get_nowait()
                self.busy = False
                self.pending_revision = None
                if error:
                    core.stop("Qwen request failed: " + error)
                else:
                    try:
                        plan = core.accept_plan(response, revision, now, mono, args.execute)
                        print("Validated plan: " + json.dumps(plan), flush=True)
                    except (ValueError, TypeError) as error:
                        core.stop("Plan rejected: " + str(error))
            except queue.Empty:
                pass
            self.publish(core.tick(now, mono))
            if core.status != self.last_status:
                self.last_status = core.status
                print(core.status, flush=True)
                msg = String()
                msg.data = core.status
                self.status_pub.publish(msg)

    def read_input():
        while True:
            try:
                inbox.put(input())
            except EOFError:
                inbox.put("quit")
                return

    # Keep the context alive long enough to publish stop on Ctrl+C / SIGTERM.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    signal.signal(signal.SIGTERM, lambda *_: inbox.put("quit"))
    try:
        node = DemoNode()
        print("EXECUTION ENABLED" if args.execute else "DRY RUN: no robot velocity publishers", flush=True)
        print("Type a task, status, stop, or quit. Enter submits. Ctrl+C stops and exits.", flush=True)
        threading.Thread(target=read_input, daemon=True).start()
        while rclpy.ok() and not node.quit_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        core.stop("Shutdown")
        if node is not None:
            node.timer.cancel()
            for _ in range(5):
                if rclpy.ok():
                    node.zero()
                    time.sleep(0.03)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

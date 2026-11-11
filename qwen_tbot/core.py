"""ROS-independent validation and control. All distances are in metres."""

import json
import math
from dataclasses import dataclass


def number(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError("Expected a finite JSON number")
    return float(value)


def validate_config(config):
    for key in ("arena_frame", "packet_topic"):
        if not isinstance(config[key], str) or not config[key]:
            raise ValueError(f"{key} must be a nonempty string")
    for key in ("pose_timeout_s", "goal_timeout_s", "control_hz", "max_linear_speed",
                "max_angular_speed", "distance_tolerance", "heading_tolerance_rad",
                "linear_kp", "angular_kp", "clearance", "boundary_margin"):
        if number(config[key]) <= 0:
            raise ValueError(f"{key} must be positive")
    bounds = config["bounds"]
    if len(bounds) != 4:
        raise ValueError("bounds must be [xmin, xmax, ymin, ymax]")
    xmin, xmax, ymin, ymax = map(number, bounds)
    if xmin >= xmax or ymin >= ymax:
        raise ValueError("Invalid arena bounds")
    robots = config["robots"]
    if not isinstance(robots, dict) or not robots:
        raise ValueError("Configure every robot present in the arena")
    for key in ("pose_topic", "cmd_vel_topic", "marker"):
        values = [r[key] for r in robots.values()]
        if any(not isinstance(v, str) or not v for v in values) or len(set(values)) != len(values):
            raise ValueError(f"Each robot needs a unique {key}")
    for robot, spec in robots.items():
        if not isinstance(robot, str) or not robot:
            raise ValueError("Invalid robot ID")
        number(spec["heading_offset_rad"])
        radius = number(spec["radius"])
        pad = radius + config["boundary_margin"]
        if radius <= 0 or min(xmax - xmin, ymax - ymin) <= 2 * pad:
            raise ValueError(f"Invalid radius or arena size for {robot}")
    return config


def parse_plan(text, config):
    # Accept a single JSON object, optionally wrapped in one Markdown fence.
    text = text.strip()
    if text.startswith("```"):
        lines = text.splitlines()
        if lines[0] not in ("```", "```json") or lines[-1] != "```":
            raise ValueError("Malformed JSON fence")
        text = "\n".join(lines[1:-1])
    plan = json.loads(text)
    if not isinstance(plan, dict) or set(plan) != {"action", "goals", "reason"}:
        raise ValueError("Plan requires exactly action, goals and reason")
    if plan["action"] not in ("navigate", "stop") or not isinstance(plan["reason"], str):
        raise ValueError("Invalid action or reason")
    goals = plan["goals"]
    if not isinstance(goals, list) or len(goals) > 16:
        raise ValueError("Expected at most 16 sequential goals")
    if (plan["action"] == "stop") != (len(goals) == 0):
        raise ValueError("Stop requires no goals; navigate requires goals")
    for goal in goals:
        if not isinstance(goal, dict) or set(goal) != {"robot", "x", "y"}:
            raise ValueError("Each goal requires exactly robot, x and y")
        if not isinstance(goal["robot"], str) or goal["robot"] not in config["robots"]:
            raise ValueError("Unknown robot")
        goal["x"], goal["y"] = number(goal["x"]), number(goal["y"])
        if not in_bounds(config, goal["robot"], goal["x"], goal["y"]):
            raise ValueError("Goal is outside the footprint-adjusted arena bounds")
    return plan


def in_bounds(config, robot, x, y):
    xmin, xmax, ymin, ymax = config["bounds"]
    pad = config["robots"][robot]["radius"] + config["boundary_margin"]
    return xmin + pad <= x <= xmax - pad and ymin + pad <= y <= ymax - pad


def segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    t = 0 if length2 == 0 else max(0, min(1, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2))
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float
    stamp: float
    received: float


class Controller:
    """Single-thread-owned state; inference workers only receive snapshots."""

    def __init__(self, config):
        self.config = validate_config(config)
        self.poses = {}
        self.goals = []
        self.goal_started = None
        self.revision = 0  # Stop/tracking faults invalidate outstanding Qwen replies.
        self.status = "Waiting for fresh poses and mpose packets"
        self.packet_time = None
        self.packet_stamp = None
        self.packet_valid = False
        self.session = None
        self.retired_sessions = set()
        self.sequence = -1
        self.last_pose_stamps = {}

    def stop(self, reason):
        self.goals = []
        self.goal_started = None
        self.revision += 1
        self.status = reason

    def update_pose(self, robot, frame, child, translation, quaternion, stamp, now, mono):
        spec = self.config["robots"][robot]
        if frame != self.config["arena_frame"] or child != spec["marker"]:
            return  # Other arenas may legitimately share this topic.
        try:
            x, y, _ = map(number, translation)
            qx, qy, qz, qw = map(number, quaternion)
            stamp = number(stamp)
            norm = math.hypot(qx, qy, qz, qw)
            if not math.isfinite(norm) or norm < 1e-9 or stamp <= 0 or not -0.1 <= now - stamp <= self.config["pose_timeout_s"]:
                raise ValueError("Invalid or stale pose")
            if stamp <= self.last_pose_stamps.get(robot, -1):
                return  # Replayed observations never renew the watchdog.
            qx, qy, qz, qw = (q / norm for q in (qx, qy, qz, qw))
            yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            self.poses[robot] = Pose(x, y, yaw + spec["heading_offset_rad"], stamp, mono)
            self.last_pose_stamps[robot] = stamp
        except (ValueError, TypeError, OverflowError):
            self.poses.pop(robot, None)
            self.stop(f"Invalid pose for {robot}; submit a new command after recovery")

    def update_packet(self, text, now, mono):
        try:
            packet = json.loads(text)
            if not isinstance(packet, dict) or packet.get("schema_version") != 1:
                raise ValueError("Invalid mpose packet")
            stamp = number(packet["send_time_ns"]) / 1e9
            session, seq = packet["session_id"], packet["packet_seq"]
            if not isinstance(session, str) or not session or type(seq) is not int or seq < 0:
                raise ValueError("Invalid source identity")
            if not -0.1 <= now - stamp <= self.config["pose_timeout_s"]:
                raise ValueError("Stale mpose packet")
            if session in self.retired_sessions or (session == self.session and seq <= self.sequence):
                return
            if self.packet_stamp is not None and stamp < self.packet_stamp:
                return
            if session != self.session:
                if self.session is not None:
                    self.retired_sessions.add(self.session)
                self.session = session
                self.poses.clear()
                self.last_pose_stamps.clear()
                self.stop("New mpose session; waiting for fresh poses")
            self.sequence = seq
            self.packet_time, self.packet_stamp = mono, stamp
            labels = [self.config["arena_frame"]] + [r["marker"] for r in self.config["robots"].values()]
            poses = packet.get("poses", {})
            self.packet_valid = (
                packet.get("valid") is True and packet.get("status") in ("TRACKING", "PARTIAL")
                and isinstance(poses, dict)
                and all(isinstance(poses.get(label), dict) and poses[label].get("valid") is True for label in labels)
            )
            if not self.packet_valid:
                self.poses.clear()
                self.stop("Tracking lost/reset; submit a new command after recovery")
        except (ValueError, TypeError, KeyError, OverflowError):
            self.packet_valid = False
            self.stop("Invalid/stale mpose packet; waiting for recovery")

    def readiness(self, now, mono):
        timeout = self.config["pose_timeout_s"]
        if (not self.packet_valid or self.packet_time is None or mono - self.packet_time > timeout
                or not -0.1 <= now - self.packet_stamp <= timeout):
            return "Waiting for fresh valid mpose packets"
        for robot in self.config["robots"]:
            p = self.poses.get(robot)
            if p is None or mono - p.received > timeout or not -0.1 <= now - p.stamp <= timeout:
                return f"Missing/stale pose: {robot}"
            if not in_bounds(self.config, robot, p.x, p.y):
                return f"{robot} is outside footprint-adjusted arena bounds"
        return None

    def snapshot(self, now, mono):
        error = self.readiness(now, mono)
        if error:
            raise ValueError(error)
        return {name: {"x": p.x, "y": p.y, "yaw_rad": p.yaw, "age_s": max(0, now - p.stamp)}
                for name, p in self.poses.items()}

    def check_segment(self, robot, start, end, positions):
        for other, position in positions.items():
            if other == robot:
                continue
            minimum = (self.config["robots"][robot]["radius"] + self.config["robots"][other]["radius"]
                       + self.config["clearance"] + 2 * self.config["distance_tolerance"])
            if segment_distance(position, start, end) <= minimum:
                raise ValueError(f"{robot} path blocked by {other}; request another route")

    def accept_plan(self, text, revision, now, mono, execute):
        if revision != self.revision:
            raise ValueError("Discarded Qwen reply because stop/tracking state changed")
        plan = parse_plan(text, self.config)
        if plan["action"] == "stop":
            self.stop("Qwen requested stop: " + plan["reason"])
            return plan
        self.snapshot(now, mono)  # Revalidate current observations after inference.
        positions = {name: (p.x, p.y) for name, p in self.poses.items()}
        for goal in plan["goals"]:
            robot, end = goal["robot"], (goal["x"], goal["y"])
            self.check_segment(robot, positions[robot], end, positions)
            positions[robot] = end
        self.goals = [dict(g) for g in plan["goals"]] if execute else []
        self.goal_started = mono if execute else None
        self.status = "Executing sequential goals" if execute else "Dry run: plan validated; no velocity publishers"
        return plan

    def tick(self, now, mono):
        commands = {name: (0.0, 0.0) for name in self.config["robots"]}
        if not self.goals:
            return commands
        error = self.readiness(now, mono)
        if error:
            self.stop(error + "; command cancelled")
            return commands
        if mono - self.goal_started > self.config["goal_timeout_s"]:
            self.stop("Goal timed out; command cancelled")
            return commands
        goal = self.goals[0]
        robot = goal["robot"]
        p = self.poses[robot]
        dx, dy = goal["x"] - p.x, goal["y"] - p.y
        distance = math.hypot(dx, dy)
        try:
            self.check_segment(robot, (p.x, p.y), (goal["x"], goal["y"]),
                               {name: (pose.x, pose.y) for name, pose in self.poses.items()})
        except ValueError as error:
            self.stop(str(error))
            return commands
        if distance <= self.config["distance_tolerance"]:
            self.goals.pop(0)
            self.goal_started = mono
            self.status = f"Reached {robot} ({goal['x']:.2f}, {goal['y']:.2f}); {len(self.goals)} goals remaining"
            return commands
        error = math.atan2(dy, dx) - p.yaw
        error = math.atan2(math.sin(error), math.cos(error))
        angular = max(-self.config["max_angular_speed"], min(self.config["max_angular_speed"], self.config["angular_kp"] * error))
        linear = 0.0
        if abs(error) <= self.config["heading_tolerance_rad"]:
            linear = min(self.config["max_linear_speed"], self.config["linear_kp"] * distance)
        commands[robot] = (linear, angular)
        return commands

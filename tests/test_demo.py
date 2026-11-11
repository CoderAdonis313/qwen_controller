import copy
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import math
import os
from pathlib import Path
import threading
import unittest
from unittest.mock import patch

from qwen_tbot.core import Controller, parse_plan, validate_config
from qwen_tbot.planner import request_plan


CONFIG = json.loads((Path(__file__).resolve().parents[1] / "demo_config.json").read_text())


def plan(goals=None):
    return json.dumps({"action": "navigate", "goals": goals or [{"robot": "bot1", "x": 1.2, "y": 0.5}], "reason": "test"})


def packet(now, seq=1, session="a", **overrides):
    labels = [CONFIG["arena_frame"]] + [s["marker"] for s in CONFIG["robots"].values()]
    value = {"schema_version": 1, "send_time_ns": round(now * 1e9), "packet_seq": seq,
             "session_id": session, "valid": True, "status": "TRACKING",
             "poses": {label: {"valid": True} for label in labels}}
    value.update(overrides)
    return json.dumps(value)


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(copy.deepcopy(CONFIG))
        self.c.update_packet(packet(100), 100, 10)
        self.positions = {"bot1": (0.5, 0.5), "bot2": (2.5, 0.5), "bot3": (0.5, 2.5), "bot4": (2.5, 2.5)}
        self.refresh()

    def refresh(self, now=100, mono=10, yaw=0.0):
        for robot, (x, y) in self.positions.items():
            spec = self.c.config["robots"][robot]
            self.c.update_pose(robot, "arena1_marker", spec["marker"], (x, y, 0),
                               (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)), now, now, mono)

    def start(self, text=None, execute=True):
        return self.c.accept_plan(text or plan(), self.c.revision, 100, 10, execute)

    def assert_stopped(self, commands):
        self.assertTrue(all(value == (0.0, 0.0) for value in commands.values()))
        self.assertEqual(self.c.goals, [])

    def test_dry_run_does_not_start_motion(self):
        self.start(execute=False)
        self.assert_stopped(self.c.tick(100, 10))

    def test_only_selected_bot_moves_and_speeds_are_bounded(self):
        self.start()
        commands = self.c.tick(100, 10)
        self.assertEqual(commands["bot1"], (CONFIG["max_linear_speed"], 0.0))
        self.assertTrue(all(commands[r] == (0.0, 0.0) for r in ("bot2", "bot3", "bot4")))

    def test_turn_before_translation(self):
        self.refresh(100.01, 10.01, yaw=math.pi)
        self.c.accept_plan(plan(), self.c.revision, 100.01, 10.01, True)
        linear, angular = self.c.tick(100.01, 10.01)["bot1"]
        self.assertEqual(linear, 0)
        self.assertAlmostEqual(abs(angular), CONFIG["max_angular_speed"])

    def test_stop_invalidates_inflight_reply(self):
        revision = self.c.revision
        self.c.stop("operator")
        with self.assertRaisesRegex(ValueError, "Discarded"):
            self.c.accept_plan(plan(), revision, 100, 10, True)
        self.assert_stopped(self.c.tick(100, 10))

    def test_stale_observation_aborts_without_auto_resume(self):
        self.start()
        self.assert_stopped(self.c.tick(100.6, 10.6))
        self.c.update_packet(packet(100.7, 2), 100.7, 10.7)
        self.refresh(100.7, 10.7)
        self.assert_stopped(self.c.tick(100.7, 10.7))

    def test_duplicate_pose_does_not_refresh_monotonic_watchdog(self):
        self.start()
        self.refresh(now=100, mono=10.49)
        self.assertEqual(self.c.poses["bot1"].received, 10)
        self.c.update_packet(packet(100.4, 2), 100.4, 10.6)
        self.assert_stopped(self.c.tick(100.4, 10.6))

    def test_invalid_and_future_pose_clear_existing_measurement(self):
        for stamp, quaternion in [(101, (0, 0, 0, 1)), (100.01, (0, 0, 0, 0)), (100.01, (0, 0, float("nan"), 1))]:
            with self.subTest(stamp=stamp, quaternion=quaternion):
                self.c.update_pose("bot1", "arena1_marker", "bot1_marker", (1, 1, 0), quaternion, stamp, 100, 10)
                self.assertNotIn("bot1", self.c.poses)

    def test_other_arena_and_child_are_ignored(self):
        original = self.c.poses["bot1"]
        for frame, child in [("arena2_marker", "bot1_marker"), ("arena1_marker", "bot2_marker")]:
            self.c.update_pose("bot1", frame, child, (2, 2, 0), (0, 0, 0, 1), 100.1, 100.1, 10.1)
            self.assertEqual(self.c.poses["bot1"], original)

    def test_reset_or_missing_stationary_bot_aborts(self):
        self.start()
        self.c.update_packet(packet(100.1, 2, status="RESET", valid=False, poses={}), 100.1, 10.1)
        self.assert_stopped(self.c.tick(100.1, 10.1))
        self.assertFalse(self.c.packet_valid)
        data = json.loads(packet(100.2, 3))
        del data["poses"]["bot4_marker"]
        self.c.update_packet(json.dumps(data), 100.2, 10.2)
        self.assertFalse(self.c.packet_valid)

    def test_retired_session_cannot_reactivate_motion(self):
        self.start()
        self.c.update_packet(packet(100.1, 1, session="b"), 100.1, 10.1)
        self.assert_stopped(self.c.tick(100.1, 10.1))
        self.c.update_packet(packet(100.2, 20, session="a"), 100.2, 10.2)
        self.assertEqual(self.c.session, "b")

    def test_stale_packet_blocks_motion_even_with_fresh_poses(self):
        self.start()
        self.refresh(100.6, 10.6)
        self.assert_stopped(self.c.tick(100.6, 10.6))

    def test_plan_rejects_unknown_robot_bad_numbers_extra_fields_and_bounds(self):
        cases = [dict(robot="bot99", x=1, y=1), dict(robot="bot1", x=True, y=1),
                 dict(robot="bot1", x=float("nan"), y=1), dict(robot="bot1", x=0.1, y=1),
                 dict(robot="bot1", x=1, y=1, speed=100)]
        for goal in cases:
            with self.subTest(goal=goal), self.assertRaises(ValueError):
                parse_plan(plan([goal]), CONFIG)

    def test_blocked_route_rejected_before_execution(self):
        self.positions["bot2"] = (1.4, 0.5)
        self.refresh(100.01, 10.01)
        with self.assertRaisesRegex(ValueError, "blocked"):
            self.c.accept_plan(plan([dict(robot="bot1", x=2.4, y=0.5)]), self.c.revision, 100.01, 10.01, True)
        self.assertEqual(self.c.goals, [])

    def test_later_blocked_leg_rejects_whole_plan(self):
        goals = [dict(robot="bot1", x=1.2, y=0.5), dict(robot="bot1", x=2.5, y=0.5)]
        with self.assertRaisesRegex(ValueError, "blocked"):
            self.start(plan(goals))
        self.assertEqual(self.c.goals, [])

    def test_new_obstacle_position_aborts_active_route(self):
        self.start()
        self.positions["bot2"] = (1.3, 0.5)
        self.refresh(100.1, 10.1)
        self.assert_stopped(self.c.tick(100.1, 10.1))

    def test_current_positions_revalidated_after_inference(self):
        revision = self.c.revision
        self.positions["bot2"] = (1.2, 0.5)
        self.refresh(100.1, 10.1)
        with self.assertRaisesRegex(ValueError, "blocked"):
            self.c.accept_plan(plan(), revision, 100.1, 10.1, True)

    def test_outside_arena_aborts(self):
        self.start()
        self.positions["bot1"] = (0.2, 0.5)
        self.refresh(100.1, 10.1)
        self.assert_stopped(self.c.tick(100.1, 10.1))

    def test_goal_timeout(self):
        self.start()
        self.c.goal_started = -100
        self.assert_stopped(self.c.tick(100, 10))
        self.assertIn("timed out", self.c.status)

    def test_config_rejects_shared_drive_topic(self):
        config = copy.deepcopy(CONFIG)
        config["robots"]["bot2"]["cmd_vel_topic"] = "/TB1/cmd_vel"
        with self.assertRaises(ValueError):
            validate_config(config)

    def test_heading_offset(self):
        self.c.config["robots"]["bot1"]["heading_offset_rad"] = math.pi / 2
        self.refresh(100.01, 10.01)
        self.assertAlmostEqual(self.c.poses["bot1"].yaw, math.pi / 2)

    def test_closed_loop_reaches_two_sequential_robot_goals(self):
        self.start(plan([dict(robot="bot1", x=1.2, y=1.0), dict(robot="bot4", x=1.8, y=2.4)]))
        yaws = {robot: 0.0 for robot in self.positions}
        for i in range(1, 1600):
            now, mono = 100 + i * 0.05, 10 + i * 0.05
            self.c.update_packet(packet(now, i + 1), now, mono)
            for robot, (x, y) in self.positions.items():
                yaw = yaws[robot]
                self.c.update_pose(robot, "arena1_marker", self.c.config["robots"][robot]["marker"],
                                   (x, y, 0), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)), now, now, mono)
            commands = self.c.tick(now, mono)
            self.assertLessEqual(sum(v != 0 or w != 0 for v, w in commands.values()), 1)
            for robot, (v, w) in commands.items():
                x, y = self.positions[robot]
                self.positions[robot] = (x + v * math.cos(yaws[robot]) * 0.05, y + v * math.sin(yaws[robot]) * 0.05)
                yaws[robot] += w * 0.05
            if not self.c.goals:
                break
        self.assertIn("0 goals remaining", self.c.status)
        self.assertLessEqual(math.dist(self.positions["bot1"], (1.2, 1.0)), CONFIG["distance_tolerance"])
        self.assertLessEqual(math.dist(self.positions["bot4"], (1.8, 2.4)), CONFIG["distance_tolerance"])


class PlannerHTTPTests(unittest.TestCase):
    def test_request_uses_actual_pose_context_and_matching_api_key(self):
        captured = {}

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                captured["path"] = self.path
                captured["auth"] = self.headers["Authorization"]
                captured["body"] = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                response = json.dumps({"choices": [{"finish_reason": "stop", "message": {"content": plan()}}]}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(response)

            def log_message(self, *_):
                pass

        server = HTTPServer(("127.0.0.1", 0), Handler)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            with patch.dict(os.environ, {"QWEN_API_URL": f"http://127.0.0.1:{server.server_port}/v1", "QWEN_API_KEY": "test-key"}):
                result = request_plan("move bot1", {"bot1": {"x": 0.5, "y": 0.5}}, CONFIG)
            self.assertEqual(result, plan())
            self.assertEqual(captured["path"], "/v1/chat/completions")
            self.assertEqual(captured["auth"], "Bearer test-key")
            context = json.loads(captured["body"]["messages"][1]["content"])
            self.assertEqual(context["poses"]["bot1"]["x"], 0.5)
            self.assertEqual(captured["body"]["response_format"], {"type": "json_object"})
        finally:
            server.shutdown()
            server.server_close()
            worker.join()

    def test_missing_key_fails_before_request(self):
        with patch.dict(os.environ, {}, clear=True), self.assertRaisesRegex(ValueError, "QWEN_API_KEY"):
            request_plan("move", {}, CONFIG)


if __name__ == "__main__":
    unittest.main()

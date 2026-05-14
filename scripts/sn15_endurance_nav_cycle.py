#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from time import monotonic, sleep, time
from typing import Any

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def yaw_from_quat_z_w(z: float, w: float) -> float:
    return 2.0 * math.atan2(z, w)


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class EnduranceRunner(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("sn15_endurance_nav_cycle")
        self.args = args
        self.output_dir = Path(args.output_dir).expanduser().resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = self.output_dir / "events.jsonl"
        self.report_path = self.output_dir / "report.md"
        self.summary: dict[str, Any] = {
            "started_wall_time_s": time(),
            "duration_s": args.duration_s,
            "cycles_started": 0,
            "nav_success": 0,
            "nav_failed": 0,
            "home_success": 0,
            "home_failed": 0,
            "preflight_failures": [],
            "issues": [],
            "usb_lab_override": args.lab_allow_usb_high,
        }
        self.map: OccupancyGrid | None = None
        self.current_pose: tuple[float, float, float] | None = None
        self.latest_states: dict[str, Any] = {}
        self.topic_stats: dict[str, dict[str, Any]] = {}
        self._last_state_event_s: dict[str, float] = {}
        self.latest_safe_cmd: Twist | None = None
        self._home_state: dict[str, Any] | None = None

        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(OccupancyGrid, "/sn15/static_map", self._on_map, latched_qos)
        self.create_subscription(String, "/sn15_map_odom_anchor/state", self._on_anchor_state, state_qos)
        self.create_subscription(String, "/sn15_vslam_gate/health", lambda m: self._record_state("vslam_health", m), state_qos)
        self.create_subscription(String, "/sn15_safety_gate/state", lambda m: self._record_state("safety_gate", m), state_qos)
        self.create_subscription(String, "/sn15_drive_bridge/state", lambda m: self._record_state("drive_bridge", m), state_qos)
        self.create_subscription(String, "/sn15_navigation_supervisor/state", lambda m: self._record_state("navigation_supervisor", m), state_qos)
        self.create_subscription(String, "/sn15_oak_usb_monitor/state", lambda m: self._record_state("oak_usb_monitor", m), state_qos)
        self.create_subscription(String, "/sn15_home_navigator/state", self._on_home_state, state_qos)
        self.create_subscription(Twist, "/sn15/safe_cmd_vel", self._on_safe_cmd, 20)
        image_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Image, "/oak/left/image_raw", lambda m: self._stamp("oak_left", m.header.stamp), image_qos)
        self.create_subscription(Image, "/oak/right/image_raw", lambda m: self._stamp("oak_right", m.header.stamp), image_qos)
        self.create_subscription(Image, "/oak/stereo/image_raw", lambda m: self._stamp("oak_depth", m.header.stamp), image_qos)
        self.create_subscription(Imu, "/oak/imu/data", lambda m: self._stamp("oak_imu", m.header.stamp), qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/oak/rgbd/scan", lambda m: self._stamp("oak_depth_scan", m.header.stamp), qos_profile_sensor_data)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.plan_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.go_home_client = self.create_client(Trigger, "/sn15_home_navigator/go_home")
        self.estop_client = self.create_client(Trigger, "/sn15_safety_gate/estop")
        self._event("runner_started", vars(args))

    def _event(self, event: str, payload: Any) -> None:
        row = {"wall_time_s": time(), "event": event, "payload": payload}
        with self.events_path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(row, sort_keys=True) + "\n")

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.map = msg

    def _on_anchor_state(self, msg: String) -> None:
        self._record_state("map_odom_anchor", msg)
        try:
            payload = json.loads(msg.data)
            pose = payload.get("current_map_base") or {}
            self.current_pose = (float(pose["x_m"]), float(pose["y_m"]), float(pose["yaw_rad"]))
        except Exception:
            return

    def _on_home_state(self, msg: String) -> None:
        self._record_state("home_navigator", msg)
        try:
            self._home_state = json.loads(msg.data)
        except json.JSONDecodeError:
            self._home_state = {"state": msg.data}

    def _record_state(self, name: str, msg: String) -> None:
        try:
            payload: Any = json.loads(msg.data)
        except json.JSONDecodeError:
            payload = msg.data
        self.latest_states[name] = payload
        now_s = monotonic()
        if now_s - float(self._last_state_event_s.get(name, 0.0)) >= 1.0:
            self._last_state_event_s[name] = now_s
            self._event(name, payload)

    def _on_safe_cmd(self, msg: Twist) -> None:
        self.latest_safe_cmd = msg

    def _stamp(self, name: str, stamp: Any) -> None:
        stamp_s = float(stamp.sec) + float(stamp.nanosec) / 1e9
        stat = self.topic_stats.setdefault(name, {"count": 0, "first": stamp_s, "last": stamp_s, "max_gap_s": 0.0})
        if stat["count"] > 0:
            stat["max_gap_s"] = max(float(stat["max_gap_s"]), stamp_s - float(stat["last"]))
        stat["count"] += 1
        stat["last"] = stamp_s

    def wait_ready(self, timeout_s: float) -> bool:
        deadline = monotonic() + timeout_s
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.map is not None and self.current_pose is not None:
                if self.nav_client.server_is_ready() and self.plan_client.server_is_ready() and self.go_home_client.service_is_ready():
                    return True
        return False

    def preflight(self) -> bool:
        ok = True
        if not self.wait_ready(self.args.preflight_timeout_s):
            self.summary["preflight_failures"].append("Nav2/map/current pose/home service not ready before timeout")
            return False
        for _ in range(max(30, int(self.args.sample_window_s * 10))):
            rclpy.spin_once(self, timeout_sec=0.1)
        nav = self.latest_states.get("navigation_supervisor", {})
        if isinstance(nav, dict) and not bool(nav.get("ready", False)):
            ok = False
            self.summary["preflight_failures"].append(f"navigation_supervisor not ready: {nav.get('reason')}")
        oak = self.latest_states.get("oak_usb_monitor", {})
        if isinstance(oak, dict) and bool(oak.get("fault", False)):
            message = f"oak_usb_monitor fault: {oak.get('reason')}"
            if self.args.lab_allow_usb_high:
                self.summary["issues"].append("LAB OVERRIDE: " + message)
            else:
                ok = False
                self.summary["preflight_failures"].append(message)
        for topic in ("oak_left", "oak_right", "oak_depth", "oak_imu", "oak_depth_scan"):
            if self.topic_stats.get(topic, {}).get("count", 0) <= 0:
                message = f"{topic} has no samples in runner diagnostic subscriber"
                if self.args.lab_allow_usb_high:
                    self.summary["issues"].append("LAB OBSERVATION: " + message)
                else:
                    ok = False
                    self.summary["preflight_failures"].append(message)
        self._event("preflight", {"ok": ok, "summary": self.summary, "topic_stats": self.topic_stats})
        return ok

    def run(self) -> None:
        end_s = monotonic() + float(self.args.duration_s)
        if not self.preflight():
            self._write_report("preflight_failed")
            return
        while monotonic() < end_s:
            self.summary["cycles_started"] += 1
            candidate = self._select_candidate_goal()
            if candidate is None:
                self.summary["issues"].append("No planner-valid candidate found; trying Go Home only")
                self._event("no_candidate", {"pose": self.current_pose})
            else:
                result = self._navigate(candidate, timeout_s=self.args.goal_timeout_s)
                if result.get("succeeded"):
                    self.summary["nav_success"] += 1
                else:
                    self.summary["nav_failed"] += 1
                    self.summary["issues"].append(f"nav failed: {result}")
            home = self._go_home(timeout_s=self.args.home_timeout_s)
            if home.get("succeeded"):
                self.summary["home_success"] += 1
            else:
                self.summary["home_failed"] += 1
                self.summary["issues"].append(f"go_home failed: {home}")
            self._write_report("running")
            for _ in range(max(1, int(self.args.settle_s * 10))):
                rclpy.spin_once(self, timeout_sec=0.1)
        self._write_report("completed")

    def _select_candidate_goal(self) -> PoseStamped | None:
        assert self.current_pose is not None
        x, y, yaw = self.current_pose
        candidates = []
        for radius in (0.6, 0.9, 1.2, 1.5):
            for delta in (0.0, math.pi / 4, -math.pi / 4, math.pi / 2, -math.pi / 2, math.pi):
                heading = yaw + delta
                gx = x + radius * math.cos(heading)
                gy = y + radius * math.sin(heading)
                gyaw = heading
                if self._static_footprint_clear(gx, gy):
                    candidates.append((gx, gy, gyaw, radius, delta))
        for gx, gy, gyaw, radius, delta in candidates:
            goal = self._pose(gx, gy, gyaw)
            plan = self._compute_path(goal, timeout_s=8.0)
            if plan.get("succeeded"):
                self._event("candidate_selected", {"x": gx, "y": gy, "yaw": gyaw, "radius": radius, "delta": delta, "plan": plan})
                return goal
            self._event("candidate_rejected", {"x": gx, "y": gy, "yaw": gyaw, "plan": plan})
        return None

    def _pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation = yaw_to_quat(yaw)
        return msg

    def _static_footprint_clear(self, x: float, y: float) -> bool:
        grid = self.map
        if grid is None:
            return False
        info = grid.info
        resolution = float(info.resolution)
        radius_cells = max(1, int(math.ceil(0.38 / resolution)))
        cx = int((x - float(info.origin.position.x)) / resolution)
        cy = int((y - float(info.origin.position.y)) / resolution)
        if cx < radius_cells or cy < radius_cells or cx >= int(info.width) - radius_cells or cy >= int(info.height) - radius_cells:
            return False
        for yy in range(cy - radius_cells, cy + radius_cells + 1):
            for xx in range(cx - radius_cells, cx + radius_cells + 1):
                if math.hypot(xx - cx, yy - cy) > radius_cells:
                    continue
                value = int(grid.data[yy * int(info.width) + xx])
                if value < 0 or value >= 65:
                    return False
        return True

    def _compute_path(self, goal: PoseStamped, timeout_s: float) -> dict[str, Any]:
        request = ComputePathToPose.Goal()
        request.goal = goal
        request.planner_id = "GridBased"
        if not self.plan_client.wait_for_server(timeout_sec=1.0):
            return {"succeeded": False, "reason": "planner unavailable"}
        future = self.plan_client.send_goal_async(request)
        if not self._spin_future(future, timeout_s):
            return {"succeeded": False, "reason": "planner goal request timeout"}
        handle = future.result()
        if not handle.accepted:
            return {"succeeded": False, "reason": "planner rejected"}
        result_future = handle.get_result_async()
        if not self._spin_future(result_future, timeout_s):
            return {"succeeded": False, "reason": "planner result timeout"}
        result = result_future.result()
        poses = len(result.result.path.poses)
        return {"succeeded": result.status == GoalStatus.STATUS_SUCCEEDED and poses > 1, "status": result.status, "poses": poses}

    def _navigate(self, goal: PoseStamped, timeout_s: float) -> dict[str, Any]:
        request = NavigateToPose.Goal()
        request.pose = goal
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            return {"succeeded": False, "reason": "navigate_to_pose unavailable"}
        self._event("nav_goal_send", {"x": goal.pose.position.x, "y": goal.pose.position.y, "yaw": yaw_from_quat_z_w(goal.pose.orientation.z, goal.pose.orientation.w)})
        future = self.nav_client.send_goal_async(request)
        if not self._spin_future(future, 5.0):
            return {"succeeded": False, "reason": "nav request timeout"}
        handle = future.result()
        if not handle.accepted:
            return {"succeeded": False, "reason": "nav rejected"}
        result_future = handle.get_result_async()
        if not self._spin_future(result_future, timeout_s):
            cancel = handle.cancel_goal_async()
            self._spin_future(cancel, 2.0)
            return {"succeeded": False, "reason": "nav timeout canceled"}
        result = result_future.result()
        nav_result = result.result
        payload = {"succeeded": result.status == GoalStatus.STATUS_SUCCEEDED, "status": result.status, "error_code": getattr(nav_result, "error_code", None), "error_msg": getattr(nav_result, "error_msg", "")}
        self._event("nav_goal_result", payload)
        return payload

    def _go_home(self, timeout_s: float) -> dict[str, Any]:
        self._home_state = None
        if not self.go_home_client.wait_for_service(timeout_sec=2.0):
            return {"succeeded": False, "reason": "go_home service unavailable"}
        future = self.go_home_client.call_async(Trigger.Request())
        if not self._spin_future(future, 5.0):
            return {"succeeded": False, "reason": "go_home service timeout"}
        response = future.result()
        self._event("go_home_requested", {"success": response.success, "message": response.message})
        if not response.success:
            return {"succeeded": False, "reason": response.message}
        deadline = monotonic() + timeout_s
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            state = (self._home_state or {}).get("state")
            if state == "finished":
                return {"succeeded": True, "state": self._home_state}
            if state in {"failed", "rejected"}:
                return {"succeeded": False, "state": self._home_state}
        return {"succeeded": False, "reason": "go_home state timeout", "last_state": self._home_state}

    def _spin_future(self, future: Any, timeout_s: float) -> bool:
        deadline = monotonic() + timeout_s
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if future.done():
                return True
        return False

    def _write_report(self, status: str) -> None:
        elapsed = time() - float(self.summary["started_wall_time_s"])
        topic_lines = []
        for name, stat in sorted(self.topic_stats.items()):
            span = max(float(stat["last"]) - float(stat["first"]), 1e-6)
            hz = max(int(stat["count"]) - 1, 0) / span
            topic_lines.append(f"- `{name}`: count={stat['count']} avg_hz={hz:.2f} max_stamp_gap_s={float(stat['max_gap_s']):.3f}")
        text = "\n".join(
            [
                "# SN15 Endurance Navigation Report",
                "",
                f"Status: `{status}`",
                f"Elapsed wall time: `{elapsed:.1f}s`",
                "",
                "## Summary",
                "",
                "```json",
                json.dumps(self.summary, indent=2, sort_keys=True),
                "```",
                "",
                "## Topic Timing",
                "",
                *topic_lines,
                "",
                "## Latest States",
                "",
                "```json",
                json.dumps(self.latest_states, indent=2, sort_keys=True)[:20000],
                "```",
            ]
        )
        self.report_path.write_text(text + "\n", encoding="utf-8")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration-s", type=float, default=7200.0)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--goal-timeout-s", type=float, default=75.0)
    parser.add_argument("--home-timeout-s", type=float, default=75.0)
    parser.add_argument("--preflight-timeout-s", type=float, default=120.0)
    parser.add_argument("--sample-window-s", type=float, default=8.0)
    parser.add_argument("--settle-s", type=float, default=3.0)
    parser.add_argument("--lab-allow-usb-high", action="store_true")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = EnduranceRunner(args)
    try:
        node.run()
    finally:
        node._write_report("shutdown")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

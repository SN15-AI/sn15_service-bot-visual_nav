from __future__ import annotations

import json
from pathlib import Path
from time import monotonic, time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_bringup.teleop_replay_core import (
    TeleopReplayEvent,
    TeleopReplaySession,
    coalesce_events,
    event_from_teleop_state,
    event_from_twist,
    load_session,
    save_session,
)


class TeleopReplayNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_teleop_replay")
        self.declare_parameter("session_file", "data/runs/teleop_replay/latest.json")
        self.declare_parameter("record_source", "state")
        self.declare_parameter("teleop_state_topic", "/sn15_manual_teleop/state")
        self.declare_parameter("manual_cmd_vel_topic", "/sn15/manual_cmd_vel")
        self.declare_parameter("replay_mode", "service")
        self.declare_parameter("teleop_service_prefix", "/sn15_manual_teleop")
        self.declare_parameter("record_on_start", False)
        self.declare_parameter("replay_on_start", False)
        self.declare_parameter("loop_replay", False)
        self.declare_parameter("timer_period_s", 0.02)
        self.declare_parameter("coalesce_min_interval_s", 0.02)

        self._session_file = self._resolve_path(str(self.get_parameter("session_file").value))
        self._record_source = str(self.get_parameter("record_source").value)
        self._replay_mode = str(self.get_parameter("replay_mode").value)
        self._events: list[TeleopReplayEvent] = []
        self._recording = bool(self.get_parameter("record_on_start").value)
        self._record_first_wall_s: float | None = None
        self._replaying = False
        self._replay_events: tuple[TeleopReplayEvent, ...] = ()
        self._replay_started_s = 0.0
        self._replay_index = 0

        self._manual_pub = self.create_publisher(Twist, str(self.get_parameter("manual_cmd_vel_topic").value), 10)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        service_prefix = str(self.get_parameter("teleop_service_prefix").value)
        self._service_clients = {
            label: self.create_client(Trigger, f"{service_prefix}/{label}")
            for label in ("forward", "back", "left", "right", "stop")
        }
        self.create_subscription(String, str(self.get_parameter("teleop_state_topic").value), self._on_teleop_state, 20)
        self.create_subscription(Twist, str(self.get_parameter("manual_cmd_vel_topic").value), self._on_manual_cmd, 20)
        self.create_service(Trigger, "~/start_recording", self._on_start_recording)
        self.create_service(Trigger, "~/stop_recording", self._on_stop_recording)
        self.create_service(Trigger, "~/start_replay", self._on_start_replay)
        self.create_service(Trigger, "~/stop_replay", self._on_stop_replay)
        self.create_timer(float(self.get_parameter("timer_period_s").value), self._on_timer)

        if bool(self.get_parameter("replay_on_start").value):
            self._start_replay()
        self._publish_state("ready")
        self.get_logger().info(f"SN15 teleop replay ready; session_file={self._session_file}")

    def _resolve_path(self, value: str) -> Path:
        path = Path(value).expanduser()
        if path.is_absolute():
            return path
        return Path.cwd() / path

    def _on_teleop_state(self, msg: String) -> None:
        if not self._recording or self._record_source != "state":
            return
        now_s = time()
        try:
            event = event_from_teleop_state(msg.data, first_wall_time_s=self._record_first_wall_s, wall_time_s=now_s)
        except (json.JSONDecodeError, ValueError) as exc:
            self.get_logger().warning(f"ignoring invalid teleop state while recording: {exc}")
            return
        if self._record_first_wall_s is None:
            self._record_first_wall_s = now_s
        self._events.append(event)

    def _on_manual_cmd(self, msg: Twist) -> None:
        if not self._recording or self._record_source != "twist":
            return
        now_s = time()
        event = event_from_twist(
            float(msg.linear.x),
            float(msg.angular.z),
            first_wall_time_s=self._record_first_wall_s,
            wall_time_s=now_s,
        )
        if self._record_first_wall_s is None:
            self._record_first_wall_s = now_s
        self._events.append(event)

    def _on_start_recording(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._events = []
        self._record_first_wall_s = None
        self._recording = True
        self._replaying = False
        self._publish_state("recording")
        response.success = True
        response.message = f"recording teleop source={self._record_source}"
        return response

    def _on_stop_recording(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        try:
            saved = self._save_recording()
            response.success = True
            response.message = f"saved {len(self._events)} raw events to {saved}"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        self._recording = False
        self._publish_state("ready")
        return response

    def _on_start_replay(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        try:
            self._start_replay()
            response.success = True
            response.message = f"replaying {len(self._replay_events)} events from {self._session_file}"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _on_stop_replay(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._stop_replay("stopped")
        response.success = True
        response.message = "teleop replay stopped"
        return response

    def _save_recording(self) -> Path:
        source_topic = (
            str(self.get_parameter("teleop_state_topic").value)
            if self._record_source == "state"
            else str(self.get_parameter("manual_cmd_vel_topic").value)
        )
        session = TeleopReplaySession(
            events=coalesce_events(
                self._events,
                min_interval_s=float(self.get_parameter("coalesce_min_interval_s").value),
            ),
            source_topic=source_topic,
            created_wall_time_s=time(),
        )
        return save_session(self._session_file, session)

    def _start_replay(self) -> None:
        session = load_session(self._session_file)
        if not session.events:
            raise ValueError(f"teleop replay session has no events: {self._session_file}")
        self._recording = False
        self._replay_events = session.events
        self._replay_index = 0
        self._replay_started_s = monotonic()
        self._replaying = True
        self._publish_state("replaying")

    def _stop_replay(self, status: str) -> None:
        self._replaying = False
        self._publish_stop()
        self._publish_state(status)

    def _on_timer(self) -> None:
        if not self._replaying:
            return
        elapsed_s = monotonic() - self._replay_started_s
        while self._replay_index < len(self._replay_events) and self._replay_events[self._replay_index].time_s <= elapsed_s:
            self._publish_event(self._replay_events[self._replay_index])
            self._replay_index += 1
        if self._replay_index >= len(self._replay_events):
            if bool(self.get_parameter("loop_replay").value):
                self._replay_index = 0
                self._replay_started_s = monotonic()
                return
            self._stop_replay("finished")

    def _publish_event(self, event: TeleopReplayEvent) -> None:
        if self._replay_mode == "twist":
            msg = Twist()
            msg.linear.x = event.linear_x_mps
            msg.angular.z = event.angular_z_radps
            self._manual_pub.publish(msg)
            return
        if self._replay_mode != "service":
            raise ValueError(f"unsupported replay_mode: {self._replay_mode}")
        client = self._service_clients[event.service_label()]
        if client.service_is_ready():
            client.call_async(Trigger.Request())
        else:
            self.get_logger().warning(f"teleop service not ready: {client.srv_name}")

    def _publish_stop(self) -> None:
        if self._replay_mode == "twist":
            self._manual_pub.publish(Twist())
            return
        client = self._service_clients["stop"]
        if client.service_is_ready():
            client.call_async(Trigger.Request())

    def _publish_state(self, status: str) -> None:
        self._state_pub.publish(
            String(
                data=json.dumps(
                    {
                        "status": status,
                        "recording": self._recording,
                        "replaying": self._replaying,
                        "event_count": len(self._events),
                        "replay_index": self._replay_index,
                        "session_file": str(self._session_file),
                    },
                    sort_keys=True,
                )
            )
        )


def main() -> None:
    rclpy.init()
    node = TeleopReplayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node._recording and node._events:
            try:
                node._save_recording()
            except Exception as exc:
                node.get_logger().error(f"failed to save teleop replay recording on shutdown: {exc}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

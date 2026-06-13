import json
from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.teleop_replay_core import (
    SESSION_FORMAT,
    TeleopReplayEvent,
    TeleopReplaySession,
    coalesce_events,
    event_from_teleop_state,
    event_from_twist,
    load_session,
    save_session,
)


class TeleopReplayCoreTests(TestCase):
    def test_builds_event_from_manual_teleop_state(self) -> None:
        event = event_from_teleop_state(
            json.dumps(
                {
                    "active": True,
                    "label": "forward",
                    "linear_x_mps": 0.03,
                    "angular_z_radps": 0.0,
                }
            ),
            first_wall_time_s=10.0,
            wall_time_s=10.25,
        )

        self.assertAlmostEqual(event.time_s, 0.25)
        self.assertEqual(event.service_label(), "forward")
        self.assertTrue(event.active)

    def test_stopped_event_replays_stop_service(self) -> None:
        event = event_from_teleop_state(
            json.dumps({"active": False, "label": "stopped", "linear_x_mps": 0.0, "angular_z_radps": 0.0}),
            first_wall_time_s=3.0,
            wall_time_s=3.5,
        )

        self.assertEqual(event.service_label(), "stop")

    def test_twist_event_labels_direction(self) -> None:
        self.assertEqual(event_from_twist(0.04, 0.0, first_wall_time_s=1.0, wall_time_s=1.1).label, "forward")
        self.assertEqual(event_from_twist(-0.04, 0.0, first_wall_time_s=1.0, wall_time_s=1.1).label, "back")
        self.assertEqual(event_from_twist(0.0, 0.10, first_wall_time_s=1.0, wall_time_s=1.1).label, "left")
        self.assertEqual(event_from_twist(0.0, -0.10, first_wall_time_s=1.0, wall_time_s=1.1).label, "right")

    def test_coalesces_duplicate_events_within_interval(self) -> None:
        events = [
            TeleopReplayEvent(0.00, "forward", 0.03, 0.0, True),
            TeleopReplayEvent(0.01, "forward", 0.03, 0.0, True),
            TeleopReplayEvent(0.05, "forward", 0.03, 0.0, True),
        ]

        coalesced = coalesce_events(events, min_interval_s=0.02)

        self.assertEqual(len(coalesced), 2)
        self.assertAlmostEqual(coalesced[-1].time_s, 0.05)

    def test_round_trips_session_file(self) -> None:
        path = Path("/tmp/sn15_teleop_replay_test.json")
        session = TeleopReplaySession(
            events=(TeleopReplayEvent(0.0, "left", 0.0, 0.07, True), TeleopReplayEvent(0.5, "stopped", 0.0, 0.0, False)),
            source_topic="/sn15_manual_teleop/state",
            created_wall_time_s=12.0,
        )

        save_session(path, session)
        loaded = load_session(path)

        self.assertEqual(loaded.to_dict()["format"], SESSION_FORMAT)
        self.assertEqual(loaded.events, session.events)

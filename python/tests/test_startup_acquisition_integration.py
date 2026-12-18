"""Exercise the real controller loop with virtual motors and SDK-shaped samples."""

import contextlib
import io
import json
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import faro_yaw_follow as follow
from faro_startup_search import StartupSearch
from streaming_motor import MotorSnapshot


class AcquisitionIntegrationTests(unittest.TestCase):
    def trace(self, *, signal_after=1.0, duplicate=False, ambiguous=False,
              fail_feedback=False, readback_motion=False,
              stop_failures=0, initial_feedback_failures=0, acquisition_feedback_failures=0,
              unsent_moves=0, initial_position=100.0):
        clock = [10.0]
        tick = [-1]
        state = {"position": initial_position, "target": initial_position, "speed": 0.0,
                 "at": 10.0, "ready_at": None, "motor_events": [], "absolute_targets": []}
        failures = {"stop": stop_failures, "position": initial_feedback_failures,
                    "acquisition": acquisition_feedback_failures, "move": unsent_moves}
        position_reads = [0]
        calls, stops, engines = [], [], []
        imu, faro, imu_listener, faro_listener = Mock(), Mock(), Mock(), Mock()
        imu_listener.accept.return_value = (imu, ("127.0.0.1", 1234))
        faro_listener.accept.return_value = (faro, ("127.0.0.1", 1235))
        selector = Mock()

        def update_motor():
            remaining = state["target"] - state["position"]
            distance = min(abs(remaining), state["speed"] * (clock[0] - state["at"]))
            state["position"] += distance if remaining >= 0 else -distance
            state["at"] = clock[0]

        def select(timeout):
            tick[0] += 1
            if tick[0] >= 150:
                raise KeyboardInterrupt
            clock[0] += 0.11
            update_motor()
            events = []
            if tick[0] == 0:
                events += [(SimpleNamespace(fileobj=faro_listener, data="faro_listener"), 1),
                           (SimpleNamespace(fileobj=imu_listener, data="imu_listener"), 1)]
            return events + [(SimpleNamespace(fileobj=imu, data="imu"), 1),
                             (SimpleNamespace(fileobj=faro, data="faro"), 1)]

        def sample(channel, buffer, stream, mode, on_imu_sample=None):
            timestamp = 1_000_000_000 + tick[0] * 110_000_000
            if stream == "imu":
                yaw = 0.0
                if state["ready_at"] is not None and clock[0] > state["ready_at"] + 0.3:
                    yaw = 2.0 if readback_motion else 0.0
                value = {"yaw_deg": yaw, "source_time_ns": timestamp}
                if on_imu_sample:
                    on_imu_sample(value)
                return value, clock[0]
            if clock[0] - 10 < signal_after:
                return None, clock[0]
            return {"azimuth_deg": 0.0, "distance_mm": 1000.0,
                    "zenith_deg": 90.0, "source_time_ns": timestamp,
                    "measurement_id": 1 if duplicate else timestamp}, clock[0]

        def read_position(port):
            position_reads[0] += 1
            state["motor_events"].append("p")
            update_motor()
            if failures["position"]:
                failures["position"] -= 1
                return None
            if position_reads[0] > 1 and failures["acquisition"]:
                failures["acquisition"] -= 1
                return None
            if fail_feedback and calls:
                return None
            return state["position"]

        def stop(port):
            state["motor_events"].append("m 0")
            update_motor()
            state["target"] = state["position"]
            state["speed"] = 0.0
            stops.append(clock[0])
            if failures["stop"]:
                failures["stop"] -= 1
                return False
            return True

        def move(port, target, speed, sequence, timestamp):
            update_motor()
            state["absolute_targets"].append(target)
            delta = target - state["position"]
            phase = engines[0].phase
            calls.append((delta, speed, phase, state["position"]))
            if failures["move"]:
                failures["move"] -= 1
                raise follow.PositionCommandNotSent("position unavailable")
            state["target"] = target
            state["speed"] = speed
            return None if ambiguous else True

        class ObservedSearch(StartupSearch):
            def advance(self, **kwargs):
                result = super().advance(**kwargs)
                if self.phase == "ready" and state["ready_at"] is None:
                    state["ready_at"] = clock[0]
                return result

        def make_search(**kwargs):
            instance = ObservedSearch(**kwargs)
            engines.append(instance)
            return instance

        class FakeStream:
            def start(self):
                pass

            def snapshot(self):
                return MotorSnapshot(connected=True, position_deg=state["position"],
                                     position_received_at=clock[0])

            def drain_messages(self):
                return []

            def publish_target(self, target, speed, seq, timestamp):
                move(None, target, speed, seq, timestamp)

            def close(self, send_stop=False):
                return True

        selector.select.side_effect = select
        output = io.StringIO()
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(sys, "argv", ["faro_yaw_follow.py", "--arm"]))
            args = follow.parse_args()
            stack.enter_context(contextlib.redirect_stdout(output))
            for name, replacement in (
                ("open_faro_listener", Mock(return_value=faro_listener)),
                ("open_tcp_listener", Mock(return_value=imu_listener)),
                ("WifiMotorPort", Mock()),
                ("YawTelemetryPublisher", Mock()),
                ("create_wifi_follow_selector", Mock(return_value=selector)),
                ("drain_latest_sample", sample),
                ("read_motor_position", read_position),
                ("send_zero_speed", stop),
                ("send_position_step", move),
                ("send_soft_stop", Mock()),
                ("StartupSearch", make_search),
                ("STARTUP_SEARCH_SWEEP_DEG", 20.0),
            ):
                stack.enter_context(patch.object(follow, name, replacement))
            stack.enter_context(patch.object(follow.time, "monotonic", side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(follow.StreamingMotorClient, "adopt", return_value=FakeStream()))
            result = follow.run(args)
        return result, calls, stops, engines[0], state, output.getvalue()

    def test_search_preserves_nonzero_multiturn_origin_with_absolute_targets(self):
        for origin in (-725.0, 100.0, 725.0):
            with self.subTest(origin=origin):
                result, calls, stops, engine, state, log = self.trace(initial_position=origin)
                self.assertEqual(result, 0, log)
                self.assertTrue(state["absolute_targets"], log)
                self.assertGreater(state["absolute_targets"][0], origin)
                self.assertLessEqual(state["absolute_targets"][0], origin + follow.STARTUP_SEARCH_STEP_DEG)

    def test_signal_during_search_stops_then_builds_follow_reference(self):
        result, calls, stops, engine, state, log = self.trace(readback_motion=True)
        self.assertEqual(result, 0, log)
        self.assertEqual(engine.phase, "ready")
        self.assertTrue(any(c[2] == "searching" for c in calls), log)
        self.assertGreaterEqual(len(stops), 2)
        self.assertTrue(any(c[2] == "ready" and c[0] < 0 for c in calls), log)
        self.assertIn("Stable SDK measurement acquired", log)
        self.assertIn("motor position baseline=", log)

    def test_already_valid_signal_does_not_force_a_turn(self):
        result, calls, stops, engine, state, log = self.trace(signal_after=0)
        self.assertEqual(result, 0, log)
        self.assertEqual(engine.phase, "ready")
        self.assertEqual(calls, [], log)
        self.assertGreaterEqual(len(stops), 1)
        self.assertEqual(state["motor_events"][0], "m 0")

    def test_no_signal_uses_one_budget_then_stops_without_following(self):
        result, calls, stops, engine, state, log = self.trace(signal_after=100)
        self.assertEqual(result, 1, log)
        self.assertEqual(engine.phase, "failed")
        self.assertEqual(len(calls), 3, log)
        self.assertTrue(all(c[2] == "searching" for c in calls))
        self.assertLessEqual(state["position"] - engine.origin, 15.0)
        self.assertNotIn("motor position baseline=", log)
        self.assertGreaterEqual(len(stops), 2)

    def test_same_measurement_repeated_never_starts_follow(self):
        result, calls, stops, engine, state, log = self.trace(signal_after=0, duplicate=True)
        self.assertEqual(result, 1, log)
        self.assertEqual(calls, [], log)
        self.assertIsNone(state["ready_at"])
        self.assertNotIn("motor position baseline=", log)

    def test_ambiguous_search_move_is_not_replayed(self):
        result, calls, stops, engine, state, log = self.trace(signal_after=100, ambiguous=True)
        self.assertEqual(result, 1, log)
        self.assertEqual(len(calls), 1)
        self.assertIsNone(state["ready_at"])
        self.assertGreaterEqual(len(stops), 2)

    def test_feedback_failure_prevents_another_search_move(self):
        result, calls, stops, engine, state, log = self.trace(signal_after=100, fail_feedback=True)
        self.assertEqual(result, 0, log)
        self.assertEqual(len(calls), 1)
        self.assertGreaterEqual(len(stops), 2)
        self.assertIn("Startup position feedback unavailable", log)
        self.assertNotIn("Startup acquisition failed", log)

    def test_acquisition_resumes_after_feedback_outage_longer_than_stop_timeout(self):
        result, calls, stops, engine, state, log = self.trace(
            signal_after=0, acquisition_feedback_failures=5
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(engine.phase, "ready", log)
        self.assertEqual(calls, [], log)
        self.assertIn("Startup position feedback unavailable", log)
        self.assertIn("Stable SDK measurement acquired", log)

    def test_known_unsent_search_move_recovers_without_exiting(self):
        result, calls, stops, engine, state, log = self.trace(unsent_moves=1)
        self.assertEqual(result, 0, log)
        self.assertEqual(engine.phase, "ready", log)
        self.assertIn("Search command was not sent", log)
        self.assertNotIn("Startup acquisition failed", log)

    def test_zero_speed_ack_and_reply_are_not_a_position_completion_check(self):
        port = Mock()
        port.readline.side_effect = [b"RX id=0x141 dlc=8 data=A4 00 00 00 00 00 00 00\n",
                                    b"TX ACK: OK\n",
                                    b"RX id=0x141 dlc=8 data=A2 00 00 00 00 00 00 00\n"]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(follow.send_zero_speed(port))
        port.write.assert_called_once_with(b"m 0\n")

    def test_zero_speed_ack_followed_by_rx_timeout_is_not_success(self):
        port = Mock()
        port.readline.side_effect = [b"TX ACK: OK\n", b"RX timeout\n"]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(follow.send_zero_speed(port))

    def test_old_speed_reply_before_new_ack_does_not_confirm_zero_speed(self):
        port = Mock()
        port.readline.side_effect = [b"RX id=0x141 dlc=8 data=A2 00 00 00 00 00 00 00\n",
                                    b"TX ACK: OK\n", b"RX timeout\n"]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(follow.send_zero_speed(port))

    def test_initial_stop_is_retried_without_any_interleaved_position_request(self):
        result, calls, stops, engine, state, log = self.trace(signal_after=0, stop_failures=1)
        self.assertEqual(result, 0, log)
        self.assertEqual(state["motor_events"][:3], ["m 0", "m 0", "p"])
        self.assertEqual(calls, [], log)
        self.assertEqual(engine.phase, "ready")

    def test_initial_feedback_never_available_still_requests_stop_on_cleanup(self):
        result, calls, stops, engine, state, log = self.trace(initial_feedback_failures=1000)
        self.assertEqual(result, 0, log)
        self.assertEqual(calls, [], log)
        self.assertGreaterEqual(len(stops), 2, log)
        self.assertEqual(state["motor_events"][-1], "m 0")
        self.assertNotIn("motor position baseline=", log)

    def test_zero_speed_connection_error_is_not_masked_by_cleanup(self):
        port = Mock()
        port.write.side_effect = OSError("disconnected")
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(follow.send_zero_speed(port))


if __name__ == "__main__":
    unittest.main()

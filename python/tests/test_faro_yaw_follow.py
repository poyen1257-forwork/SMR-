import ast
import contextlib
import io
import json
import math
import socket
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
from streaming_motor import MotorSnapshot, StreamingMotorClient

import faro_yaw_follow as follow
from faro_yaw_follow import (
    accumulate_heading_target,
    bounded_position_correction,
    desired_motor_angle_from_azimuth,
    drain_latest_sample,
    encoder_moved_opposite_command,
    faro_source_is_fresh,
    filter_yaw_step,
    is_position_command_failure,
    motor_world_heading_from_position,
    parse_faro_line,
    parse_imu_line,
    parse_args,
    parse_motor_position_response,
    read_motor_position,
    received_samples_are_pairable,
    run_motor_test,
    send_position_step,
    WifiMotorPort,
    YawTelemetryPublisher,
    wrap_degrees,
)


class FaroYawFollowTests(unittest.TestCase):
    def run_feedback_trace(self, start, targets, positions, initial_positions=None,
                           tick_s=0.21, send_results=None, absolute_targets=False,
                           send_delay_s=0.0, control_period_s=0.01, fault_at_seq=None,
                           stop_via_disconnect=False, lead_s=0.0, azimuths=None,
                           arrival_lag_s=0.0, speed_match=False, return_speeds=False):
        """Run the real control loop with recorded sensors and no hardware access.

        fault_at_seq models StreamingMotorClient(stop_on_failure=True): that
        sequence's RESULT is FAILED and the snapshot latches a fault.
        """
        clock = [10.0]
        base_wall_ns = time.time_ns()
        step = [-1]
        sensor, faro = Mock(), Mock()
        listener = Mock()
        listener.accept.return_value = (faro, ("127.0.0.1", 12345))
        selector = Mock()

        def select(timeout):
            step[0] += 1
            if step[0] > len(targets):
                raise KeyboardInterrupt
            clock[0] += tick_s
            events = []
            if step[0] == 0:
                events.append((SimpleNamespace(fileobj=listener, data="faro_listener"), 1))
            return events + [
                (SimpleNamespace(fileobj=sensor, data="imu"), 1),
                (SimpleNamespace(fileobj=faro, data="faro"), 1),
            ]

        def sample(channel, buffer, stream, mode, on_imu_sample=None):
            if stream == "imu":
                target = start if step[0] == 0 else targets[step[0] - 1]
                result = {"yaw_deg": start - target, "source_time_ns": time.time_ns()}
                if on_imu_sample is not None:
                    on_imu_sample(result)
                return result, clock[0] - arrival_lag_s
            azimuth = (0.0 if azimuths is None or step[0] == 0
                       else azimuths[step[0] - 1])
            return {"azimuth_deg": azimuth, "distance_mm": 300.0,
                    "zenith_deg": 90.0, "source_time_ns": time.time_ns()}, clock[0] - arrival_lag_s

        selector.select.side_effect = select
        log = io.StringIO()
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(sys, "argv", ["faro_yaw_follow.py", "--arm"]))
            args = parse_args()
            # This fixture covers the retained follow loop, after acquisition.
            args.startup_search = False
            stack.enter_context(contextlib.redirect_stdout(log))
            stack.enter_context(patch.object(follow.time, "monotonic", side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(
                follow.time, "time_ns",
                side_effect=lambda: base_wall_ns + int((clock[0] - 10.0) * 1_000_000_000),
            ))
            stack.enter_context(patch.object(follow, "open_faro_listener", return_value=listener))
            stack.enter_context(patch.object(follow, "open_tcp_listener", return_value=Mock()))
            stack.enter_context(patch.object(follow, "open_remote_sensor_connection",
                                           return_value=Mock(sensor_socket=sensor)))
            stack.enter_context(patch.object(follow, "WifiMotorPort"))
            stack.enter_context(patch.object(follow, "create_wifi_follow_selector", return_value=selector))
            stack.enter_context(patch.object(follow, "YawTelemetryPublisher"))
            stack.enter_context(patch.object(follow, "drain_latest_sample", side_effect=sample))
            initial_positions = [start] if initial_positions is None else initial_positions
            stack.enter_context(patch.object(follow, "read_motor_position",
                                           side_effect=[*initial_positions, *positions]))
            stack.enter_context(patch.object(follow, "POSITION_CORRECTION_PERIOD_S", control_period_s))
            stack.enter_context(patch.object(follow, "FEEDFORWARD_LEAD_S", lead_s))
            stack.enter_context(patch.object(follow, "SPEED_MATCH_ENABLED", speed_match))
            send = stack.enter_context(patch.object(follow, "send_position_step", return_value=True))
            requested_deltas = []
            if send_results is not None:
                send.side_effect = send_results
            stop = stack.enter_context(patch.object(follow, "send_soft_stop"))

            class FakeStream:
                def __init__(self):
                    self.position = start
                    self.received_at = 10.0
                    self.sample_step = -1
                    self.messages = []
                    self.fault = None
                    self.closed = False

                def start(self):
                    pass

                def snapshot(self):
                    position = (positions[min(max(step[0] - 1, 0), len(positions) - 1)]
                                if positions and step[0] >= 1 else start)
                    if self.sample_step != step[0]:
                        self.sample_step = step[0]
                        if position is not None and not isinstance(position, BaseException):
                            self.position, self.received_at = position, clock[0]
                        else:
                            self.messages.append("Position response timeout; telemetry remains unchanged.")
                    return MotorSnapshot(connected=True, position_deg=self.position,
                                         position_received_at=self.received_at,
                                         fault=self.fault,
                                         stop_via_disconnect=self.closed and stop_via_disconnect)

                def drain_messages(self):
                    messages, self.messages = self.messages, []
                    return messages

                def publish_target(self, target, speed, seq, timestamp):
                    if self.fault is not None:
                        return  # the real stream refuses targets after a fault
                    if seq == fault_at_seq:
                        self.fault = f"RESULT,{seq},FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4"
                    requested_deltas.append(target - self.snapshot().position_deg)
                    try:
                        result = send(None, target, speed, seq, timestamp)
                    except (follow.PositionCommandNotSent, StopIteration):
                        result = False
                    self.messages.append(f"RESULT,{seq},{'OK' if result is True else 'FAILED'}")

                def close(self, send_stop=False):
                    if send_stop:
                        stop(None)
                    self.closed = True
                    return not (send_stop and stop_via_disconnect)

            stack.enter_context(patch.object(follow.StreamingMotorClient, "adopt", return_value=FakeStream()))
            result = follow.run(args)
        self.assertEqual(stop.call_count, 1 if send.call_count else 0, log.getvalue())
        values = ([call.args[1] for call in send.call_args_list]
                  if absolute_targets else requested_deltas)
        if return_speeds:
            values = [call.args[2] for call in send.call_args_list]
        return result, values, log.getvalue()

    def test_startup_no_ack_waits_then_uses_real_angle_and_fresh_heading(self):
        result, commands, log = self.run_feedback_trace(
            100.0, [110.0] * 5 + [112.0], [100.0], initial_positions=[None, 100.0]
        )
        self.assertEqual(result, 0, log)
        self.assertIn("retrying p every second", log)
        self.assertIn("motor position baseline=+100.00", log)
        self.assertEqual(commands, [2.0])

    def test_repeated_startup_no_ack_keeps_running_without_assuming_zero_angle(self):
        result, commands, log = self.run_feedback_trace(
            100.0, [110.0] * 30, [], initial_positions=[None] * 20
        )
        self.assertEqual(result, 0, log)
        self.assertGreaterEqual(log.count("retrying without exiting"), 5)
        self.assertIn("Stopped by user", log)
        self.assertNotIn("motor position baseline=", log)
        self.assertEqual(commands, [])

    def test_recorded_correct_negative_moves_do_not_trigger_wrong_way_stop(self):
        result, commands, log = self.run_feedback_trace(
            -53.07,
            [-51.78, -51.08, -51.08, -51.44, -53.03, -54.68, -55.83, -55.83],
            [-53.04, -51.76, -51.78, -51.78, -51.78, -53.74, -55.38, -56.54],
            absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertNotIn("Encoder is moving away", log)
        self.assertAlmostEqual(commands[-1], -55.83, places=2)

    def test_first_failed_result_stops_following_without_more_targets(self):
        targets = [float(value) for value in range(1, 13)]
        result, commands, log = self.run_feedback_trace(
            0.0, targets, [0.0] * len(targets), absolute_targets=True, fault_at_seq=3,
        )
        self.assertEqual(result, 1, log)
        # Targets 1..3 were published; nothing after the latched fault.
        self.assertEqual(commands, [1.0, 2.0, 3.0], log)
        self.assertIn("Motor CAN/ESP fault (RESULT,3,FAILED,NO_ACK_OR_BUS_ERROR", log)
        self.assertNotIn("Stopped by user", log)

    def test_follow_reports_stop_via_disconnect_as_unconfirmed(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [1.0, 2.0, 3.0], [0.0] * 3, fault_at_seq=1,
            stop_via_disconnect=True,
        )
        self.assertEqual(result, 1, log)
        self.assertEqual(commands, [1.0], log)
        self.assertIn("STOP LINE NOT COMPLETED; the Wi-Fi connection was closed", log)
        self.assertIn("Unconfirmed: check the motor has physically stopped.", log)
        self.assertNotIn("Stop line written", log)

    def test_latest_absolute_target_replaces_unfinished_move(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [1.0, 2.0], [0.0, 0.4], absolute_targets=True)
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [1.0, 2.0])

    def test_more_than_five_failed_results_do_not_block_latest_goals(self):
        targets = [float(value) for value in range(1, 13)]
        result, commands, log = self.run_feedback_trace(
            0.0, targets, [0.0] * len(targets), send_results=[False] * len(targets),
            absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, targets)
        self.assertIn("RESULT,12,FAILED", log)

    def test_recorded_targets_continue_between_one_second_encoder_updates(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [20.0, 40.0, 60.0, 80.0], [None] * 4, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [20.0, 40.0, 60.0, 80.0])
        self.assertTrue(all(abs(b-a) <= 30.0 for a, b in zip([0.0] + commands, commands)))

    def test_failed_target_is_not_replayed_but_next_changed_target_is_sent(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [10.0, 0.0, 0.0, 0.0, 2.0], [0.0] * 5,
            send_results=[True, False, True], absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [10.0, 0.0, 2.0])
        self.assertIn("RESULT,2,FAILED", log)

    def test_zero_or_sub_deadband_target_cancels_an_inflight_old_target(self):
        for target in (0.0, 0.4, -0.4):
            with self.subTest(target=target):
                result, commands, log = self.run_feedback_trace(
                    0.0, [10.0, target, target], [0.0] * 3, absolute_targets=True,
                )
                self.assertEqual(result, 0, log)
                self.assertEqual(commands, [10.0, target], log)

    def test_reversal_deceleration_is_not_a_wrong_way_fault(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [2.0] + [-2.0] * 8,
            [0.0, 0.0, 0.4, 0.7, 0.9, 1.0, 0.5, -0.5, -2.0],
            tick_s=0.0101, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [2.0, -2.0], log)
        self.assertNotIn("Encoder is moving away", log)

    def test_reversal_grace_expires_even_with_same_target_updates(self):
        positions = [0.0, 0.0] + [index * 0.1 for index in range(1, 31)]
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] + [-2.0] * (len(positions) - 1), positions, tick_s=0.0101,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)

    def test_reversal_grace_does_not_hide_large_wrong_way_displacement(self):
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] + [-2.0] * 6,
            [0.0, 0.0, 0.8, 1.6, 2.4, 3.2, 4.0], tick_s=0.0101,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)

    def test_small_wrong_way_steps_accumulate_into_a_detectable_fault(self):
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] * 20, [-index * 0.05 for index in range(20)], tick_s=0.0101,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)

    def test_small_wrong_way_steps_after_reversal_grace_still_stop(self):
        positions = [0.0, 0.0] + [index * 0.05 for index in range(1, 45)]
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] + [-2.0] * (len(positions) - 1), positions, tick_s=0.0101,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)

    def test_duplicate_encoder_readings_do_not_erase_slow_wrong_way_motion(self):
        positions = [-(index // 2) * 0.05 for index in range(40)]
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] * len(positions), positions, tick_s=0.0101,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)

    def test_alternating_small_encoder_noise_does_not_accumulate_wrong_way(self):
        positions = [0.0 if index % 2 == 0 else -0.05 for index in range(30)]
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] * len(positions), positions, tick_s=0.0101,
        )
        self.assertEqual(result, 0, log)
        self.assertNotIn("Encoder is moving away", log)

    def test_motor_poll_period_starts_after_motion_tx_confirmation(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [1.0, 2.0, 3.0, 4.0], [0.0] * 4, tick_s=0.0051,
            absolute_targets=True, send_delay_s=0.05,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [2.0, 4.0], log)

    def test_real_opposite_direction_still_stops(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [2.0] * 4, [0.0, -0.5, -1.0, -1.5]
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)
        self.assertEqual(commands, [2.0])

    def test_no_encoder_motion_does_not_replay_target_or_exit(self):
        result, commands, log = self.run_feedback_trace(0.0, [2.0] * 8, [0.0] * 8)
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [2.0], log)
        self.assertIn("Encoder made no progress", log)
        self.assertIn("latest target without exiting", log)
        self.assertIn("Stopped by user", log)

    def test_latest_target_in_deadband_does_not_stall_on_old_setpoint(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                start = -443.50
                positions = [start] + [start - direction * (0.01 if i % 2 else 0)
                                       for i in range(12)]
                targets = [start + direction * 0.57] + [
                    position + direction * 0.45 for position in positions[1:]
                ]
                result, commands, log = self.run_feedback_trace(start, targets, positions)
                self.assertEqual(result, 0, log)
                self.assertEqual(len(commands), 2)
                self.assertAlmostEqual(commands[0], direction * 0.57)
                self.assertAlmostEqual(commands[1], direction * 0.45)
                self.assertNotIn("Encoder made no progress", log)
                self.assertIn("Position check OK", log)

    def test_stalled_old_setpoint_does_not_block_latest_target_forever(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [0.57] + [0.4] * 10 + [2.0] * 8, [0.0] * 19
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [0.57, 0.4, 2.0], log)
        self.assertIn("Encoder made no progress", log)

    def test_deadband_boundary_preserves_existing_command_threshold(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                result, commands, log = self.run_feedback_trace(
                    0.0, [direction * 0.5] * 8, [0.0] * 8
                )
                self.assertEqual(result, 0, log)
                self.assertTrue(commands)
                self.assertTrue(all(command == direction * 0.5 for command in commands))
                # The existing encoder tolerance accepts exactly 0.5 degrees.
                self.assertNotIn("Encoder made no progress", log)

    def test_sub_tenth_degree_yaw_steps_are_discarded_without_accumulation(self):
        previous_raw = accepted = 0.0
        for current_raw in (0.03, 0.06, 0.09, 0.12, 0.15, 0.18):
            previous_raw, accepted = filter_yaw_step(previous_raw, accepted, current_raw)
        self.assertAlmostEqual(accepted, 0.0)

        previous_raw, accepted = filter_yaw_step(previous_raw, accepted, 0.28)
        self.assertAlmostEqual(accepted, 0.1)
        previous_raw, accepted = filter_yaw_step(previous_raw, accepted, 0.31)
        self.assertAlmostEqual(accepted, 0.1)

    def test_yaw_noise_filter_handles_wrap_without_false_full_turn(self):
        previous_raw, accepted = filter_yaw_step(179.95, 179.95, -179.95)
        self.assertAlmostEqual(previous_raw, -179.95)
        self.assertAlmostEqual(accepted, -179.95)

    def test_slow_yaw_motion_is_not_reconstructed_from_discarded_steps(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [0.03 * index for index in range(1, 21)], [0.0] * 20
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [])

    def test_stall_just_outside_deadband_does_not_replay_or_exit(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                result, commands, log = self.run_feedback_trace(
                    0.0, [direction * 0.51] * 8, [0.0] * 8
                )
                self.assertEqual(result, 0, log)
                self.assertEqual(len(commands), 1, log)
                self.assertTrue(all(abs(c-direction*0.51) < 0.001 for c in commands))
                self.assertIn("Encoder made no progress", log)

    def test_recorded_stall_recalculates_from_actual_angle_and_latest_target(self):
        result, commands, log = self.run_feedback_trace(
            -187.14,
            [-187.79] * 6 + [-198.23] * 6,
            [-187.14] + [-187.0] * 6 + [-198.23] * 5,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(len(commands), 2, log)
        self.assertAlmostEqual(commands[0], -0.65)
        self.assertAlmostEqual(commands[1], -11.23)
        self.assertIn("latest target without exiting", log)

    def test_stalled_increment_is_not_replayed_at_each_10ms_feedback(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [2.0] * 240, [0.0] * 240, tick_s=0.01
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [2.0], log)
        self.assertEqual(log.count("latest target without exiting"), 2)

    def test_missing_result_does_not_stop_absolute_target_follow(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [2.0] * 8 + [3.0], [0.0] * 9, send_results=[None, True],
            absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [2.0, 3.0], log)
        self.assertIn("RESULT,1,FAILED", log)

    def test_full_turns_keep_counter_rotating_across_yaw_wrap(self):
        for direction in (-1, 1):
            for turns in (1, 2):
                with self.subTest(direction=direction, turns=turns):
                    start = -59.03
                    targets = [start + direction * 5 * i
                               for i in range(1, 72 * turns + 1)]
                    positions = [start, *targets[:-1]]
                    result, commands, log = self.run_feedback_trace(
                        start, targets, positions
                    )
                    self.assertEqual(result, 0, log)
                    self.assertEqual(len(commands), 72 * turns)
                    self.assertAlmostEqual(sum(commands), direction * 360 * turns)
                    self.assertTrue(all(abs(c - direction * 5) < 0.001 for c in commands))
                    self.assertNotIn("stopping.", log)

    def test_repeated_feedback_failures_keep_latest_target_from_known_baseline(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [5.0] * 7, [None] * 7
        )
        self.assertEqual(result, 0, log)
        self.assertTrue(commands)
        self.assertTrue(all(c == 5.0 for c in commands))
        self.assertIn("telemetry unavailable/stale", log)
        self.assertNotIn("Maximum consecutive position feedback failures", log)

    def test_feedback_loss_after_movement_does_not_exit(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [5.0] * 7, [0.0, *([None] * 6)]
        )
        self.assertEqual(result, 0, log)
        self.assertTrue(all(c == 5.0 for c in commands))
        self.assertIn("telemetry unavailable/stale", log)

    def test_feedback_recovery_after_more_than_five_failures_uses_latest_target(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [5.0] * 6 + [12.0], [None] * 6 + [0.0]
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands[-1], 12.0)
        self.assertIn("Position response timeout", log)

    def test_feedback_outage_does_not_replay_unchanged_absolute_target(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [5.0] * 8, [0.0, *([None] * 6), 0.0]
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [5.0], log)

    def test_known_unsent_move_waits_then_recalculates_from_latest_target(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [5.0] * 5 + [12.0], [0.0, 0.0],
            send_results=[follow.PositionCommandNotSent("position unavailable"), True],
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [5.0, 12.0])
        self.assertIn("RESULT,1,FAILED", log)

    def test_position_command_recognizes_explicit_no_motion_failure(self):
        port = Mock()
        port.readline.return_value = b"Increment command failed: motor position unavailable; no move sent.\n"
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(follow.PositionCommandNotSent):
            send_position_step(port, 1, 180, 1, 0)
        port.write.assert_called_once()

    def test_startup_position_command_accepts_correlated_result_not_another_sequence(self):
        port = Mock()
        port.readline.side_effect = [b"RESULT,6,OK,CAN_TX_SUCCESS\n",
                                    b"RESULT,7,FAILED,NO_ACK_OR_BUS_ERROR\n"]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(send_position_step(port, 1, 30, 7, 0))

    def test_startup_position_command_accepts_correlated_result_success(self):
        port = Mock()
        port.readline.return_value = b"RESULT,7,OK,CAN_TX_SUCCESS\n"
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(send_position_step(port, 1, 30, 7, 0))

    def test_position_reply_timeout_after_movement_is_not_a_follow_stop(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [5.0] * 3, [0.0, TimeoutError("serial transaction is unsynchronized")]
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [5.0])
        self.assertIn("Position response timeout", log)

    def test_read_failure_at_yaw_wrap_preserves_full_turn_target(self):
        targets = [-5.0 * i for i in range(1, 73)]
        positions = [0.0, *targets[:-1]]
        positions[35] = None
        positions[36] = targets[34]  # No movement was issued on the failed read.
        result, commands, log = self.run_feedback_trace(0.0, targets, positions, absolute_targets=True)
        self.assertEqual(result, 0, log)
        self.assertEqual(commands[-1], -360.0)
        self.assertIn(-180.0, commands)
        self.assertIn("Position response timeout", log)
        self.assertNotIn("stopping.", log)

    def test_rapid_target_reversals_do_not_stack_relative_moves(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [2.0, -2.0, 2.0, -2.0, 2.0, -2.0],
            [0.0, 0.0, 1.0, -1.0, 1.0, -1.0],
            absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [2.0, -2.0, 2.0, -2.0, 2.0, -2.0])

    def test_persistent_wrong_direction_after_reversal_still_stops(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [2.0] + [-2.0] * 8,
            [0.0, 0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5],
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)
        self.assertEqual(len(commands), 2)

    def test_every_args_attribute_exists_in_runtime_namespace(self):
        source_path = Path(__file__).resolve().parents[1] / "faro_yaw_follow.py"
        tree = ast.parse(source_path.read_text(encoding="utf-8"))
        referenced = {
            node.attr
            for node in ast.walk(tree)
            if isinstance(node, ast.Attribute)
            and isinstance(node.value, ast.Name)
            and node.value.id == "args"
        }

        with patch.object(sys, "argv", ["faro_yaw_follow.py"]):
            args = parse_args()

        self.assertEqual(referenced - vars(args).keys(), set())

    def test_connection_and_motion_settings_come_from_module_constants(self):
        with patch.object(sys, "argv", ["faro_yaw_follow.py"]):
            args = parse_args()

        for argument, setting in {
            "faro_mode": "FARO_MODE",
            "esp_host": "ESP32_HOST",
            "esp_tcp_port": "ESP32_TCP_PORT",
            "sensor_ip": "SENSOR_IP",
            "sensor_port": "SENSOR_PORT",
            "remote_user": "REMOTE_USER",
            "remote_root": "REMOTE_ROOT",
            "remote_python": "REMOTE_PYTHON",
            "faro_bind_host": "FARO_BIND_HOST",
            "speed_dps": "SPEED_DPS",
            "max_misses": "MAX_MISSES",
            "angle_deadband": "ANGLE_DEADBAND_DEG",
            "max_age_ms": "MAX_SAMPLE_AGE_MS",
            "max_arrival_skew_ms": "MAX_ARRIVAL_SKEW_MS",
        }.items():
            self.assertEqual(getattr(args, argument), getattr(follow, setting))

    def test_unused_faro_settings_and_alignment_helper_are_removed(self):
        with patch.object(sys, "argv", ["faro_yaw_follow.py"]):
            args = parse_args()
        self.assertFalse(hasattr(args, "command_period"))
        for name in ("COMMAND_PERIOD_S", "EXISTING_READER_PORT", "motor_alignment_delta"):
            self.assertFalse(hasattr(follow, name))

    def test_runtime_settings_are_not_cli_overrides(self):
        options = (
            ("--faro-mode", "azimuth"), ("--esp-port", "COM8"),
            ("--sensor-ip", "127.0.0.1"), ("--sensor-port", "5009"),
            ("--remote-user", "user"), ("--remote-root", "C:\\reader"),
            ("--remote-python", "python.exe"), ("--faro-bind-host", "0.0.0.0"),
            ("--speed-dps", "100"), ("--command-period", "0.1"),
            ("--max-misses", "3"), ("--max-step-deg", "10"),
            ("--angle-deadband", "0.2"), ("--max-age-ms", "500"),
            ("--max-arrival-skew-ms", "10"), ("--feedforward-lead-s", "0.07"),
        )
        for option, value in options:
            argv = ["faro_yaw_follow.py", option, value]
            with (patch.object(sys, "argv", argv),
                  contextlib.redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit)):
                parse_args()

    def test_azimuth_is_default_without_startup_origin_coordinates(self):
        with patch.object(sys, "argv", ["faro_yaw_follow.py"]):
            args = parse_args()

        self.assertEqual(args.faro_mode, "azimuth")
        self.assertFalse(hasattr(args, "origin_x_mm"))
        self.assertFalse(hasattr(args, "origin_y_mm"))

    def test_armed_azimuth_needs_no_confirmation_flags(self):
        argv = ["faro_yaw_follow.py", "--arm"]
        with patch.object(sys, "argv", argv):
            parse_args()

    def test_yaw_offset_is_not_a_command_line_argument(self):
        for option in ("--yaw_offset", "--yaw-offset-deg"):
            with (patch.object(sys, "argv", ["faro_yaw_follow.py", option, "0"]),
                  contextlib.redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit)):
                parse_args()

    def test_armed_mode_keeps_local_arrival_skew_limit(self):
        argv = [
            "faro_yaw_follow.py", "--arm",
        ]
        with (patch.object(sys, "argv", argv),
              patch.object(follow, "MAX_ARRIVAL_SKEW_MS", 25.0),
              contextlib.redirect_stderr(io.StringIO()),
              self.assertRaises(SystemExit)):
            parse_args()

    def test_armed_mode_keeps_local_sample_age_limit(self):
        argv = [
            "faro_yaw_follow.py", "--arm",
        ]
        with (patch.object(sys, "argv", argv),
              patch.object(follow, "MAX_SAMPLE_AGE_MS", 300.0),
              contextlib.redirect_stderr(io.StringIO()),
              self.assertRaises(SystemExit)):
            parse_args()

    def test_sample_pairing_uses_fresh_local_arrival_times(self):
        self.assertTrue(received_samples_are_pairable(100.0, 99.99, 99.985, 250.0, 20.0))
        self.assertFalse(received_samples_are_pairable(100.0, 99.70, 99.99, 250.0, 20.0))
        self.assertFalse(received_samples_are_pairable(100.0, 99.99, 99.96, 250.0, 20.0))

    def test_faro_source_time_must_be_recent(self):
        now_ns = 1_000_000_000
        self.assertTrue(faro_source_is_fresh(now_ns - 10_000_000, now_ns, 250.0))
        self.assertFalse(faro_source_is_fresh(now_ns - 300_000_000, now_ns, 250.0))
        self.assertFalse(faro_source_is_fresh(now_ns + 30_000_000, now_ns, 250.0))

    def test_imu_packet_queued_too_long_before_tcp_send_is_rejected(self):
        packet = {"stream_version": 1, "host_read_ns": 1_000_000_000,
                  "imu_tx_ns": 1_300_000_000, "yaw": 5.0,
                  "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0}
        self.assertIsNone(parse_imu_line(json.dumps(packet).encode()))
        packet["imu_tx_ns"] = 1_010_000_000
        self.assertEqual(parse_imu_line(json.dumps(packet).encode())["yaw_deg"], 5.0)

    def test_invalid_final_faro_line_clears_earlier_valid_sample(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        try:
            packets = [
                {"timestamp_ns": stamp, "distance_mm": 300.0,
                 "azimuth_deg": 0.0, "zenith_deg": 90.0, "valid": valid}
                for stamp, valid in ((1, True), (2, False))
            ]
            sender.sendall(b"".join(json.dumps(packet).encode() + b"\n" for packet in packets))
            sample, received_at = drain_latest_sample(receiver, bytearray(), "faro", "azimuth")
            self.assertIsNone(sample)
            self.assertIsNotNone(received_at)
        finally:
            sender.close()
            receiver.close()

    def test_drain_uses_only_newest_valid_sample_from_tcp_backlog(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        try:
            packets = [
                {"stream_version": 1, "host_read_ns": stamp, "yaw": yaw,
                 "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0}
                for stamp, yaw in ((1, 10), (2, 20), (3, 30))
            ]
            sender.sendall(b"".join(json.dumps(packet).encode() + b"\n" for packet in packets))

            sample, received_at = drain_latest_sample(receiver, bytearray(), "imu", "xyz")

            self.assertEqual(sample["yaw_deg"], 30)
            self.assertEqual(sample["source_time_ns"], 3)
            self.assertIsNotNone(received_at)
            self.assertIsNone(drain_latest_sample(receiver, bytearray(), "imu", "xyz")[0])
        finally:
            sender.close()
            receiver.close()

    def test_yaw_noise_filter_processes_every_imu_line_in_backlog(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        previous_raw = accepted = None

        def accept(sample):
            nonlocal previous_raw, accepted
            yaw = float(sample["yaw_deg"])
            if previous_raw is None:
                previous_raw = accepted = yaw
            else:
                previous_raw, accepted = filter_yaw_step(previous_raw, accepted, yaw)

        try:
            packets = [
                {"stream_version": 1, "host_read_ns": stamp, "yaw": yaw,
                 "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0}
                for stamp, yaw in ((1, 0.0), (2, 0.06), (3, 0.12))
            ]
            sender.sendall(b"".join(json.dumps(packet).encode() + b"\n" for packet in packets))
            latest, _ = drain_latest_sample(receiver, bytearray(), "imu", "azimuth", accept)
            self.assertEqual(latest["yaw_deg"], 0.12)
            self.assertEqual(accepted, 0.0)
        finally:
            sender.close()
            receiver.close()

    def test_drain_waits_for_complete_line_before_parsing(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        buffer = bytearray()
        try:
            packet = {"stream_version": 1, "host_read_ns": 1, "yaw": 5,
                      "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0}
            line = json.dumps(packet).encode()
            sender.sendall(line)
            sample, _ = drain_latest_sample(receiver, buffer, "imu", "xyz")
            self.assertIsNone(sample)
            self.assertEqual(buffer, line)

            sender.sendall(b"\n")
            sample, _ = drain_latest_sample(receiver, buffer, "imu", "xyz")
            self.assertEqual(sample["yaw_deg"], 5)
            self.assertEqual(buffer, b"")
        finally:
            sender.close()
            receiver.close()

    def test_azimuth_points_back_toward_tracker_at_origin(self):
        angle = desired_motor_angle_from_azimuth(90.0, 10.0)
        self.assertAlmostEqual(angle, -100.0)

    def test_startup_heading_is_assumed_aligned_then_only_heading_change_is_commanded(self):
        startup_heading = desired_motor_angle_from_azimuth(90.0, 10.0)
        target, heading = accumulate_heading_target(25.0, startup_heading, startup_heading)
        self.assertAlmostEqual(target, 25.0)

        moved_heading = desired_motor_angle_from_azimuth(80.0, 10.0)
        target, _ = accumulate_heading_target(target, heading, moved_heading)
        self.assertAlmostEqual(target, 15.0)

    def test_heading_target_accumulates_across_angle_wrap(self):
        target, heading = accumulate_heading_target(25.0, 179.0, -179.0)
        self.assertAlmostEqual(target, 27.0)
        self.assertEqual(heading, -179.0)
        target, _ = accumulate_heading_target(target, heading, -170.0)
        self.assertAlmostEqual(target, 36.0)

    def test_position_correction_is_limited_and_signed(self):
        self.assertEqual(bounded_position_correction(40.0, 0.0, 10.0), 10.0)
        self.assertEqual(bounded_position_correction(-40.0, 0.0, 10.0), -10.0)
        self.assertEqual(bounded_position_correction(5.0, 3.0, 10.0), 2.0)

    def test_position_correction_matches_centidegree_increment(self):
        self.assertEqual(bounded_position_correction(0.706, 0.0, 10.0), 0.71)
        self.assertEqual(bounded_position_correction(-0.706, 0.0, 10.0), -0.71)
        self.assertEqual(bounded_position_correction(100.0, 0.0, 1.234), 1.23)

    def test_crossing_target_and_small_settling_are_not_wrong_way_motion(self):
        for previous, actual, target in (
            (-51.78, -53.74, -53.03),
            (-53.74, -55.38, -54.68),
            (-55.38, -56.54, -55.83),
            (0.0, 2.1, 2.0),
            (2.1, 2.2, 2.0),
        ):
            with self.subTest(previous=previous, actual=actual, target=target):
                self.assertFalse(encoder_moved_opposite_command(previous, actual, target, 0.5))
        self.assertTrue(encoder_moved_opposite_command(0.0, -0.5, 2.0, 0.5))
        self.assertTrue(encoder_moved_opposite_command(0.0, 0.5, -2.0, 0.5))

    def test_calculation_is_100hz_and_changed_target_dispatch_is_50ms(self):
        self.assertEqual(follow.POSITION_CORRECTION_PERIOD_S, 0.01)
        self.assertEqual(StreamingMotorClient.TARGET_PERIOD_S, 0.05)

    def test_control_loop_sends_corrections_at_100ms_intervals(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [1.0, 2.0, 3.0], [0.0, 1.0, 2.0], tick_s=0.1001, control_period_s=0.1
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [1.0, 1.0, 1.0])

    def test_new_samples_replace_targets_without_accumulating_relative_moves(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [1.0, 2.0, 3.0], [0.0, 0.0, 0.0], tick_s=0.0101,
            absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, [1.0, 2.0, 3.0])

    def test_follow_wire_uses_exact_absolute_target_not_feedback_delta(self):
        port = Mock()
        port.readline.return_value = b"LAT,7,0,0,0,0\n"
        with patch.object(follow.time, "time_ns", return_value=123), contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(send_position_step(port, 2.0, 180, 7, 456))
        port.write.assert_called_once_with(b"t 2.00 180 7 456 123\n")

    def test_position_helper_always_sends_absolute_target(self):
        port = Mock()
        port.readline.return_value = b"LAT,7,0,0,0,0\n"
        with patch.object(follow.time, "time_ns", return_value=123), contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(send_position_step(port, -0.5, 180, 7, 456))
        port.write.assert_called_once_with(b"t -0.50 180 7 456 123\n")

    def test_invalid_absolute_targets_are_not_written(self):
        for target in (float("nan"), float("inf"), 21474836.48, -21474836.49):
            with self.subTest(target=target):
                port = Mock()
                with self.assertRaises(ValueError):
                    send_position_step(port, target, 180, 7, 0)
                port.write.assert_not_called()

    def test_old_firmware_rejecting_target_is_not_reported_as_accepted(self):
        port = Mock()
        port.readline.return_value = b"Invalid command. Use r, m, n, or s.\n"
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(send_position_step(port, 1, 180, 7, 0))

    def test_latest_absolute_goal_is_not_clipped_around_old_encoder_position(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                result, commands, log = self.run_feedback_trace(
                    0.0, [direction * 40.0], [0.0], tick_s=0.0501,
                    absolute_targets=True,
                )
                self.assertEqual(result, 0, log)
                self.assertEqual(commands, [direction * 40.0])

    def test_full_turn_goal_survives_sparse_encoder_feedback(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                targets = [direction * angle for angle in range(20, 361, 20)]
                result, commands, log = self.run_feedback_trace(
                    0.0, targets, [None] * len(targets), absolute_targets=True,
                )
                self.assertEqual(result, 0, log)
                self.assertEqual(commands, targets)

    # --- 12/18 前饋預測（FEEDFORWARD_LEAD_S；預設 0.0 = 關閉）---

    def test_feedforward_sparse_samples_disable_lead(self):
        # 0.21 s 的樣本間隔大於 FEEDFORWARD_MAX_GAP_S：每筆都重新開始視窗，提前量為 0。
        targets = [angle for angle in range(20, 361, 20)]
        result, commands, log = self.run_feedback_trace(
            0.0, targets, [None] * len(targets), absolute_targets=True, lead_s=0.07,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, targets)

    def test_feedforward_baseline_has_no_initial_movement(self):
        result, commands, log = self.run_feedback_trace(
            0.0, [0.0] * 20, [0.0] * 20, tick_s=0.0101, lead_s=0.07, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertIn("no initial movement", log)
        self.assertEqual(commands, [])

    def test_feedforward_ramp_is_published_ahead_by_rate_times_lead(self):
        # 編碼器落後 1°：每一步的修正量都大於死區，命令和目標一對一。
        targets = [0.5 * index for index in range(1, 41)]   # 0.5°/0.0101 s ≈ 49.5 dps
        positions = [max(0.0, target - 1.0) for target in targets]
        result, commands, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(len(commands), len(targets), log)
        expected_lead = 0.5 / 0.0101 * 0.07
        for command, target in list(zip(commands, targets))[15:]:
            self.assertAlmostEqual(command - target, expected_lead, delta=0.02)
        self.assertTrue(all(b > a for a, b in zip(commands, commands[1:])), commands)
        self.assertIn("lead=+3.47 deg", log)

    def test_feedforward_lead_combines_azimuth_and_yaw_rates(self):
        # 目標 = azimuth + 180 - yaw：azimuth 每步 +0.2°、yaw 每步 -0.3°，
        # 目標角速度 = (0.2 + 0.3) / 0.0101 ≈ 49.5 dps。azimuth 項正負號錯就會失敗。
        yaw_targets = [0.3 * index for index in range(1, 41)]
        azimuths = [0.2 * index for index in range(1, 41)]
        geometric = [y + a for y, a in zip(yaw_targets, azimuths)]
        positions = [max(0.0, value - 1.0) for value in geometric]
        result, commands, log = self.run_feedback_trace(
            0.0, yaw_targets, positions, tick_s=0.0101, lead_s=0.07,
            absolute_targets=True, azimuths=azimuths,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(len(commands), len(geometric), log)
        expected_lead = 0.5 / 0.0101 * 0.07
        for command, target in list(zip(commands, geometric))[15:]:
            self.assertAlmostEqual(command - target, expected_lead, delta=0.02)

    def test_feedforward_old_arrivals_disable_lead(self):
        # 兩路都在 0.18 s 前收到：仍可配對（< 250 ms），但超過 FEEDFORWARD_MAX_GAP_S，不預測。
        targets = [0.5 * index for index in range(1, 41)]
        positions = [max(0.0, target - 1.0) for target in targets]
        result, commands, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07,
            absolute_targets=True, arrival_lag_s=0.18,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(commands, targets)

    def test_feedforward_wrong_way_with_active_lead_still_stops(self):
        targets = [0.5 * index for index in range(1, 41)]
        result, _, log = self.run_feedback_trace(
            0.0, targets, [-index * 0.05 for index in range(40)], tick_s=0.0101,
            lead_s=0.07,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)
        self.assertRegex(log, r"lead=\+3\.\d\d deg")

    def test_feedforward_lead_is_clamped(self):
        targets = [2.0 * index for index in range(1, 31)]   # ≈ 198 dps
        positions = [max(0.0, target - 2.0) for target in targets]
        result, commands, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        leads = [command - target for command, target in zip(commands, targets)]
        self.assertLessEqual(max(leads), follow.FEEDFORWARD_MAX_LEAD_DEG + 0.01)
        self.assertAlmostEqual(leads[-1], follow.FEEDFORWARD_MAX_LEAD_DEG, delta=0.01)

    def test_feedforward_lead_retracts_when_target_stops(self):
        targets = [0.5 * index for index in range(1, 21)] + [10.0] * 30
        positions = [max(0.0, target - 1.0) for target in targets[:20]] + [9.0] * 30
        result, commands, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertGreater(max(commands), 10.0 + 3.0, commands)
        self.assertAlmostEqual(commands[-1], 10.0, delta=0.01)
        self.assertNotIn("Encoder is moving away", log)

    def test_feedforward_step_overshoot_is_bounded_by_window(self):
        # 視窗已滿時，步階 S 的過衝最多 S × lead / window。
        targets = [0.0] * 20 + [2.0] * 30
        positions = [0.0] * 20 + [1.0] * 30
        result, commands, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        bound = 2.0 * 0.07 / follow.FEEDFORWARD_RATE_WINDOW_S
        self.assertLessEqual(max(commands), 2.0 + bound + 0.01, commands)
        self.assertAlmostEqual(commands[-1], 2.0, delta=0.01)

    def test_feedforward_step_soon_after_start_is_bounded_by_clamp(self):
        # 啟動後視窗只涵蓋 MIN_SPAN 時，步階的過衝只受 FEEDFORWARD_MAX_LEAD_DEG 限制。
        targets = [3.0] * 30
        positions = [1.0] * 30
        result, commands, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07, absolute_targets=True,
        )
        self.assertEqual(result, 0, log)
        self.assertLessEqual(max(commands), 3.0 + follow.FEEDFORWARD_MAX_LEAD_DEG + 0.01)
        self.assertAlmostEqual(commands[-1], 3.0, delta=0.01)

    def test_feedforward_wrong_way_is_still_detected(self):
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] * 20, [-index * 0.05 for index in range(20)], tick_s=0.0101,
            lead_s=0.07,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)
        result, _, log = self.run_feedback_trace(
            0.0, [2.0] * 4, [0.0, -0.5, -1.0, -1.5], lead_s=0.07,
        )
        self.assertEqual(result, 1, log)
        self.assertIn("Encoder is moving away", log)

    # --- 12/18 方案 1：A4 速度上限跟著目標角速度走（SPEED_MATCH_ENABLED）---

    def test_speed_match_disabled_keeps_fixed_speed(self):
        targets = [0.5 * index for index in range(1, 31)]
        positions = [max(0.0, target - 1.0) for target in targets]
        result, speeds, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07, return_speeds=True,
        )
        self.assertEqual(result, 0, log)
        self.assertEqual(set(speeds), {follow.SPEED_DPS})

    def test_speed_match_follows_target_rate(self):
        targets = [0.5 * index for index in range(1, 31)]   # ≈ 49.5 dps
        positions = [max(0.0, target - 1.0) for target in targets]
        result, speeds, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07,
            speed_match=True, return_speeds=True,
        )
        self.assertEqual(result, 0, log)
        expected = math.ceil(1.5 * 0.5 / 0.0101 + 20.0)
        self.assertTrue(all(isinstance(speed, int) for speed in speeds), speeds)
        for speed in speeds[15:]:
            self.assertAlmostEqual(speed, expected, delta=1)
        # 角速度還沒估出來之前（啟動後不到 MIN_SPAN）用最小值。
        self.assertEqual(speeds[0], follow.SPEED_MATCH_MIN_DPS)
        self.assertIn(f"at {expected} dps", log)

    def test_speed_match_is_capped_by_speed_dps(self):
        targets = [2.0 * index for index in range(1, 31)]   # ≈ 198 dps
        positions = [max(0.0, target - 2.0) for target in targets]
        result, speeds, log = self.run_feedback_trace(
            0.0, targets, positions, tick_s=0.0101, lead_s=0.07,
            speed_match=True, return_speeds=True,
        )
        self.assertEqual(result, 0, log)
        self.assertLessEqual(max(speeds), follow.SPEED_DPS)
        self.assertEqual(speeds[-1], follow.SPEED_DPS)

    def test_matched_speed_helper(self):
        with patch.object(follow, "SPEED_MATCH_ENABLED", True):
            self.assertEqual(follow.matched_speed_dps(0.0, 180), 20)
            self.assertEqual(follow.matched_speed_dps(-53.0, 180), math.ceil(1.5 * 53 + 20))
            self.assertEqual(follow.matched_speed_dps(500.0, 180), 180)
            self.assertEqual(follow.matched_speed_dps(float("nan"), 180), 20)
            self.assertEqual(follow.matched_speed_dps(0.0, 10), 10)
        with patch.object(follow, "SPEED_MATCH_ENABLED", False):
            self.assertEqual(follow.matched_speed_dps(53.0, 180), 180)

    def test_feedforward_constants_are_consistent(self):
        self.assertGreaterEqual(follow.FEEDFORWARD_LEAD_S, 0.0)
        self.assertGreater(follow.FEEDFORWARD_MAX_LEAD_DEG, 0.0)
        self.assertLess(follow.FEEDFORWARD_MAX_LEAD_DEG, 5.0)
        self.assertLess(follow.FEEDFORWARD_MAX_GAP_S, follow.MAX_SAMPLE_AGE_MS / 1000.0)
        self.assertGreaterEqual(follow.FEEDFORWARD_RATE_WINDOW_S, follow.FEEDFORWARD_LEAD_S)
        self.assertLess(follow.FEEDFORWARD_MIN_SPAN_S, follow.FEEDFORWARD_RATE_WINDOW_S)

    def test_motor_world_heading_combines_imu_delta_and_encoder_delta(self):
        heading = motor_world_heading_from_position(0.0, 20.0, 30.0, 100.0, 90.0)
        self.assertAlmostEqual(heading, -180.0)
        heading = motor_world_heading_from_position(0.0, 20.0, 20.0, 100.0, 115.0)
        self.assertAlmostEqual(heading, -165.0)

    def test_motor_position_feedback_decodes_signed_centidegrees(self):
        self.assertEqual(parse_motor_position_response("POS_CDEG,-1234"), -12.34)
        self.assertIsNone(parse_motor_position_response("POS_CDEG,invalid"))

        class FakeSerial:
            def __init__(self):
                self.written = b""
                self.lines = [b"CAN RX id=0x141\n", b"POS_CDEG,-1234\n"]

            def write(self, data):
                self.written += data

            def flush(self):
                pass

            def readline(self):
                return self.lines.pop(0) if self.lines else b""

        port = FakeSerial()
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(read_motor_position(port, timeout_s=0.1), -12.34)
        self.assertEqual(port.written, b"p\n")

    def test_failed_position_read_consumes_final_line_before_next_request(self):
        responses = iter([
            [b"TX ACK: OK\n", b"RX timeout\n", b"Motor position read failed\n"],
            [b"TX ACK: OK\n", b"POS_CDEG,200\n"],
        ])
        lines = []
        port = Mock()

        def write(command):
            self.assertEqual(command, b"p\n")
            self.assertEqual(lines, [], "Previous p reply was left in the serial queue")
            lines.extend(next(responses))

        port.write.side_effect = write
        port.readline.side_effect = lambda: lines.pop(0) if lines else b""
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIsNone(read_motor_position(port))
            self.assertEqual(read_motor_position(port), 2.0)
        self.assertEqual(lines, [])

    def test_incomplete_position_reply_does_not_allow_another_transaction(self):
        port = Mock()
        port.readline.return_value = b"RX timeout\n"
        with (patch.object(follow.time, "monotonic", side_effect=[0.0, 0.0, 3.0]),
              contextlib.redirect_stdout(io.StringIO()),
              self.assertRaises(TimeoutError)):
            read_motor_position(port)
        self.assertEqual(port.write.call_args.args[0], b"p\n")

    def test_yaw_telemetry_publisher_sends_current_heading_as_ndjson(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        listener.settimeout(2.0)
        publisher = YawTelemetryPublisher("127.0.0.1", listener.getsockname()[1])
        publisher.start()
        connection = None
        try:
            connection, _ = listener.accept()
            connection.settimeout(2.0)
            publisher.update(12.5, 987654, 81.25, "encoder")
            payload = bytearray()
            while b"\n" not in payload:
                payload.extend(connection.recv(256))
            packet = json.loads(payload.partition(b"\n")[0])
            self.assertEqual(packet["type"], "imu_yaw")
            self.assertEqual(packet["yaw_deg"], 12.5)
            self.assertEqual(packet["timestamp_ns"], 987654)
            self.assertAlmostEqual(packet["local_monotonic_s"], time.monotonic(), delta=2.0)
            self.assertEqual(packet["motor_heading_deg"], 81.25)
            self.assertEqual(packet["motor_heading_source"], "encoder")
        finally:
            publisher.close()
            listener.close()
            if connection is not None:
                connection.close()

    def test_position_tx_failures_match_single_motor_firmware_output(self):
        self.assertTrue(is_position_command_failure("Increment TX failed: no CAN ACK"))
        self.assertTrue(is_position_command_failure("Increment command failed"))
        self.assertFalse(is_position_command_failure("LAT,12,0,0,123,456"))

    def test_xy_motion_toward_negative_x_commands_negative_motor_delta(self):
        # With fixed yaw, moving from (20, -20) to (0, -20) changes the
        # bearing-to-origin from +135 to +90 degrees.
        before = desired_motor_angle_from_azimuth(-45.0, 0.0)
        after = desired_motor_angle_from_azimuth(-90.0, 0.0)

        self.assertAlmostEqual(before, 135.0)
        self.assertAlmostEqual(after, 90.0)
        self.assertAlmostEqual(wrap_degrees(after - before), -45.0)

    def test_tracker_and_base_yaw_changes_are_both_compensated(self):
        before = desired_motor_angle_from_azimuth(-45.0, 0.0)
        after = desired_motor_angle_from_azimuth(-90.0, 10.0)

        self.assertAlmostEqual(wrap_degrees(after - before), -55.0)

    def test_parse_faro_azimuth_range_zenith_and_timestamp(self):
        packet = {
            "distance_mm": 1234.5,
            "azimuth_deg": -12.25,
            "zenith_deg": 88.0,
            "timestamp_ns": 123456,
            "valid": True,
        }
        parsed = parse_faro_line(json.dumps(packet).encode(), "azimuth")
        self.assertEqual(parsed["azimuth_deg"], -12.25)
        self.assertEqual(parsed["distance_mm"], 1234.5)
        self.assertEqual(parsed["zenith_deg"], 88.0)
        azimuth_only = parse_faro_line(b'{"azimuth_deg":1,"timestamp_ns":2}', "azimuth")
        self.assertIsNone(azimuth_only)

    def test_parse_faro_azimuth_rejects_invalid_range_or_zenith(self):
        base = {"distance_mm": 100.0, "azimuth_deg": 0.0, "zenith_deg": 90.0,
                "timestamp_ns": 123}
        for field, value in (("distance_mm", 0.0), ("zenith_deg", -1.0),
                             ("zenith_deg", 181.0)):
            packet = {**base, field: value}
            self.assertIsNone(parse_faro_line(json.dumps(packet).encode(), "azimuth"))

    def test_parse_faro_rejects_xyz_only_payload(self):
        packet = {"x_mm": 10.5, "y_mm": -2.0, "z_mm": 3.0, "timestamp_ns": 123456, "valid": True}
        self.assertIsNone(parse_faro_line(json.dumps(packet).encode()))

    def test_parse_imu_yaw_and_quaternion(self):
        packet = {
            "stream_version": 1,
            "host_read_ns": 987654,
            "yaw": -15.0,
            "q_w": 1.0,
            "q_x": 0.0,
            "q_y": 0.0,
            "q_z": 0.0,
        }
        parsed = parse_imu_line(json.dumps(packet).encode())
        self.assertEqual(parsed["yaw_deg"], -15.0)
        self.assertIsNone(parse_imu_line(b'{"stream_version":1,"yaw":0}'))

    def test_wifi_motor_transport_reads_fragmented_replies_without_handshake(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        errors = []

        def peer():
            try:
                connection, _ = listener.accept()
                with connection:
                    connection.settimeout(2.0)
                    self.assertEqual(connection.recv(128), b"p\n")
                    connection.sendall(b"TX ACK: OK\nPOS_CDEG,-")
                    time.sleep(0.03)
                    connection.sendall(b"1234\n")
                    self.assertTrue(connection.recv(128).startswith(b"t 0.50 180 7 "))
                    connection.sendall(b"LAT,7,0,0,1,2\n")
            except BaseException as error:
                errors.append(error)

        worker = threading.Thread(target=peer, daemon=True)
        worker.start()
        try:
            motor = WifiMotorPort("127.0.0.1", listener.getsockname()[1])
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(read_motor_position(motor), -12.34)
                    self.assertTrue(send_position_step(motor, 0.5, 180, 7, 0))
            finally:
                motor.close()
        finally:
            listener.close()
            worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(errors, [])

    def test_wifi_motor_transport_does_not_hide_mid_transaction_disconnect(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)

        def peer():
            connection, _ = listener.accept()
            with connection:
                connection.settimeout(2.0)
                self.assertEqual(connection.recv(128), b"p\n")

        worker = threading.Thread(target=peer, daemon=True)
        worker.start()
        try:
            motor = WifiMotorPort("127.0.0.1", listener.getsockname()[1])
            try:
                with (contextlib.redirect_stdout(io.StringIO()),
                      self.assertRaisesRegex(ConnectionError, "connection closed")):
                    read_motor_position(motor)
            finally:
                motor.close()
        finally:
            listener.close()
            worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())

    def test_wifi_motor_transport_exposes_busy_before_peer_closes(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        errors = []

        def peer():
            try:
                connection, _ = listener.accept()
                with connection:
                    connection.settimeout(2.0)
                    self.assertEqual(connection.recv(128), b"p\n")
                    connection.sendall(b"BUSY\n")
            except BaseException as error:
                errors.append(error)

        worker = threading.Thread(target=peer, daemon=True)
        worker.start()
        try:
            motor = WifiMotorPort("127.0.0.1", listener.getsockname()[1])
            try:
                output = io.StringIO()
                with (contextlib.redirect_stdout(output),
                      self.assertRaisesRegex(ConnectionError, "connection closed")):
                    read_motor_position(motor)
                self.assertIn("ESP32> BUSY", output.getvalue())
            finally:
                motor.close()
        finally:
            listener.close()
            worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(errors, [])

    def test_motor_only_wifi_test_uses_read_commands_without_sensors(self):
        port = Mock()
        port.readline.return_value = b"MF5015V2 temp=28C voltage=16.42V error=0x00\n"
        args = SimpleNamespace(esp_host="127.0.0.1", esp_tcp_port=5007)
        with (patch.object(follow, "WifiMotorPort", return_value=port),
              patch.object(follow, "read_motor_position", return_value=12.34),
              patch.object(follow, "open_remote_sensor_connection") as remote,
              contextlib.redirect_stdout(io.StringIO())):
            self.assertEqual(run_motor_test(args), 0)
        self.assertEqual(port.write.call_args.args[0], b"r\n")
        remote.assert_not_called()


class SourceRateEstimatorTests(unittest.TestCase):
    NS = 1_000_000_000

    def make(self):
        return follow.SourceRateEstimator(0.10, 0.04, 0.15)

    def feed(self, estimator, rate_dps, hz, count, start_deg=0.0, start_ns=0):
        period_ns = self.NS // hz
        for index in range(count):
            estimator.update(start_ns + index * period_ns,
                             wrap_degrees(start_deg + rate_dps * index * period_ns / self.NS))

    def test_constant_ramp(self):
        estimator = self.make()
        self.feed(estimator, 50.0, 100, 30)
        self.assertAlmostEqual(estimator.rate_dps(), 50.0, delta=0.5)

    def test_duplicate_timestamp_is_ignored(self):
        estimator = self.make()
        self.feed(estimator, 50.0, 100, 30)
        estimator.update(29 * self.NS // 100, 999.0)
        self.assertAlmostEqual(estimator.rate_dps(), 50.0, delta=0.5)

    def test_backwards_timestamp_resets(self):
        estimator = self.make()
        self.feed(estimator, 50.0, 100, 30)
        estimator.update(0, 0.0)
        self.assertEqual(estimator.rate_dps(), 0.0)

    def test_gap_resets_until_min_span(self):
        estimator = self.make()
        self.feed(estimator, 50.0, 100, 30)
        restart_ns = 29 * self.NS // 100 + int(0.2 * self.NS)
        estimator.update(restart_ns, 40.0)
        self.assertEqual(estimator.rate_dps(), 0.0)
        estimator.update(restart_ns + int(0.03 * self.NS), 41.5)
        self.assertEqual(estimator.rate_dps(), 0.0)
        estimator.update(restart_ns + int(0.05 * self.NS), 42.5)
        self.assertAlmostEqual(estimator.rate_dps(), 50.0, delta=0.5)

    def test_wrap_crossing_has_no_spike(self):
        # 175° 起、60 dps：約 0.083 s 跨過 ±180，0.11 s 時視窗仍包含跨越點。
        for rate in (60.0, -60.0):
            with self.subTest(rate=rate):
                estimator = self.make()
                self.feed(estimator, rate, 100, 12, start_deg=175.0 if rate > 0 else -175.0)
                self.assertAlmostEqual(estimator.rate_dps(), rate, delta=0.5)

    def test_ten_hz_stream_still_gives_rate(self):
        estimator = self.make()
        self.feed(estimator, 30.0, 10, 5)
        self.assertAlmostEqual(estimator.rate_dps(), 30.0, delta=0.5)

    def test_short_span_gives_zero(self):
        estimator = self.make()
        self.feed(estimator, 50.0, 100, 4)   # span 0.03 s < 0.04 s
        self.assertEqual(estimator.rate_dps(), 0.0)


class FeedforwardLeadTests(unittest.TestCase):
    def test_disabled_or_invalid_gives_zero(self):
        self.assertEqual(follow.feedforward_lead_deg(50.0, 0.0, 4.0), 0.0)
        self.assertEqual(follow.feedforward_lead_deg(float("nan"), 0.07, 4.0), 0.0)
        self.assertEqual(follow.feedforward_lead_deg(float("inf"), 0.07, 4.0), 0.0)

    def test_sign_and_clamp(self):
        self.assertAlmostEqual(follow.feedforward_lead_deg(50.0, 0.07, 4.0), 3.5)
        self.assertAlmostEqual(follow.feedforward_lead_deg(-50.0, 0.07, 4.0), -3.5)
        self.assertEqual(follow.feedforward_lead_deg(200.0, 0.07, 4.0), 4.0)
        self.assertEqual(follow.feedforward_lead_deg(-200.0, 0.07, 4.0), -4.0)


if __name__ == "__main__":
    unittest.main()

import contextlib
import io
import json
import socket
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import faro_pitch_follow as follow


class FakeSerial:
    def __init__(self, replies):
        self.replies = iter(replies)
        self.writes = []

    def write(self, data):
        self.writes.append(data)

    def flush(self):
        pass

    def readline(self):
        return next(self.replies, b"")


class FaroPitchFollowTests(unittest.TestCase):
    def test_feedback_period_is_10ms(self):
        self.assertEqual(follow.FEEDBACK_PERIOD_S, 0.01)

    def test_pitch_formula_and_zenith_boundary(self):
        self.assertEqual(follow.desired_motor_pitch(90, 0), 0)
        self.assertEqual(follow.desired_motor_pitch(90, 10), -10)
        self.assertEqual(follow.desired_motor_pitch(90, -10), 10)
        self.assertEqual(follow.desired_motor_pitch(80, 0), -10)
        self.assertEqual(follow.desired_motor_pitch(100, 0), 10)
        self.assertAlmostEqual(follow.desired_motor_pitch(89.9, 0), -0.1)
        self.assertAlmostEqual(follow.desired_motor_pitch(90.1, 0), 0.1)

    def test_pitch_reader_uses_full_xsens_stream(self):
        packet = {
            "stream_version": 1, "host_read_ns": 123, "yaw": 0.0,
            "pitch": 12.5, "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0,
        }
        self.assertEqual(follow.parse_imu_pitch_line(json.dumps(packet).encode()), {
            "pitch_deg": 12.5, "source_time_ns": 123,
        })
        packet["pitch"] = 89.0
        self.assertIsNone(follow.parse_imu_pitch_line(json.dumps(packet).encode()))
        packet["pitch"] = 30.0
        self.assertEqual(follow.parse_imu_pitch_line(json.dumps(packet).encode())["pitch_deg"], 30.0)
        packet["pitch"] = -30.0
        self.assertEqual(follow.parse_imu_pitch_line(json.dumps(packet).encode())["pitch_deg"], -30.0)
        packet["pitch"] = 30.01
        self.assertIsNone(follow.parse_imu_pitch_line(json.dumps(packet).encode()))
        packet["pitch"] = None
        self.assertIsNone(follow.parse_imu_pitch_line(json.dumps(packet).encode()))

    def test_pitch_target_is_limited_to_thirty_degrees_from_startup(self):
        controller = follow.PitchFollower(None)
        with contextlib.redirect_stdout(io.StringIO()):
            controller.update_target(90.0, 0.0)
            controller.update_target(120.0, 0.0)
            self.assertAlmostEqual(controller.target, 30.0)
            with self.assertRaisesRegex(RuntimeError, r"\+/-30 degrees"):
                controller.update_target(121.0, 0.0)
            self.assertAlmostEqual(controller.target, 30.0)
            controller.update_target(90.0, 0.0)
            controller.update_target(60.0, 0.0)
            self.assertAlmostEqual(controller.target, -30.0)

    def test_pitch_noise_filter_discards_small_steps_without_accumulating(self):
        previous_raw = accepted = 0.0
        for raw in (0.006, 0.012, 0.018):
            previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, raw)
            self.assertEqual(accepted, 0.0)
        previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, 0.028)
        self.assertAlmostEqual(accepted, 0.01)
        previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, 0.018)
        self.assertAlmostEqual(accepted, 0.0)

    def test_pitch_noise_filter_checks_every_imu_line_in_backlog(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        previous_raw = accepted = None

        def accept(sample):
            nonlocal previous_raw, accepted
            pitch = None if sample is None else float(sample["pitch_deg"])
            previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, pitch)
            if sample is not None:
                sample["pitch_used_deg"] = accepted

        try:
            packets = [
                {"stream_version": 1, "host_read_ns": stamp, "yaw": 0.0,
                 "pitch": pitch, "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0}
                for stamp, pitch in ((1, 0.0), (2, 0.006), (3, 0.012))
            ]
            sender.sendall(b"".join(json.dumps(packet).encode() + b"\n" for packet in packets))
            sample, _ = follow.drain_latest(receiver, bytearray(), "imu", accept)
            self.assertAlmostEqual(sample["pitch_deg"], 0.012)
            self.assertEqual(sample["pitch_used_deg"], 0.0)
        finally:
            sender.close()
            receiver.close()

    def test_invalid_pitch_gap_does_not_release_discarded_motion(self):
        previous_raw = accepted = 0.0
        for i in range(1, 501):
            previous_raw, accepted = follow.filter_pitch_step(
                previous_raw, accepted, i * 0.006
            )
        self.assertEqual(accepted, 0.0)
        previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, None)
        previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, 3.006)
        self.assertEqual(accepted, 0.0)
        previous_raw, accepted = follow.filter_pitch_step(previous_raw, accepted, 3.016)
        self.assertAlmostEqual(accepted, 0.01)

    def test_invalid_latest_faro_sample_clears_previous_valid_sample(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        try:
            packets = [
                {"timestamp_ns": stamp, "distance_mm": 300.0,
                 "azimuth_deg": 0.0, "zenith_deg": 90.0, "valid": valid}
                for stamp, valid in ((1, True), (2, False))
            ]
            sender.sendall(b"".join(json.dumps(packet).encode() + b"\n" for packet in packets))
            sample, received_at = follow.drain_latest(receiver, bytearray(), "faro")
            self.assertIsNone(sample)
            self.assertIsNotNone(received_at)
        finally:
            sender.close()
            receiver.close()

    def test_slow_encoder_read_never_uses_expired_sensor_pair(self):
        controller = follow.PitchFollower(FakeSerial([]))
        controller.start_position = controller.actual = 0.0
        controller.target = 1.0
        with (patch.object(follow, "read_m2_position", return_value=0.0),
              patch.object(follow, "send_m2_increment") as send,
              patch.object(follow.time, "monotonic", side_effect=[100.0, 100.4])):
            controller.tick(1, imu_received_at=99.99, faro_received_at=99.99)
        send.assert_not_called()

    def test_source_expiring_during_encoder_read_does_not_move(self):
        controller = follow.PitchFollower(FakeSerial([]))
        controller.start_position = controller.actual = 0.0
        controller.target = 1.0
        with (patch.object(follow, "read_m2_position", return_value=0.0),
              patch.object(follow, "send_m2_increment") as send,
              patch.object(follow.time, "monotonic", side_effect=[100.0, 100.08, 100.08]),
              patch.object(follow.time, "time_ns", return_value=1_000_000_000)):
            controller.tick(
                700_000_000, imu_received_at=99.99, faro_received_at=99.99,
                faro_source_ns=700_000_000, clock_sync=(0, 0),
            )
        send.assert_not_called()

    def test_invalid_latest_pitch_sample_clears_previous_valid_sample(self):
        sender, receiver = socket.socketpair()
        receiver.setblocking(False)
        try:
            packets = [
                {"stream_version": 1, "host_read_ns": stamp, "yaw": 0.0,
                 "pitch": pitch, "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0}
                for stamp, pitch in ((1, 29.0), (2, 31.0))
            ]
            sender.sendall(b"".join(json.dumps(packet).encode() + b"\n" for packet in packets))
            sample, received_at = follow.drain_latest(receiver, bytearray(), "imu")
            self.assertIsNone(sample)
            self.assertIsNotNone(received_at)
        finally:
            sender.close()
            receiver.close()

    def test_actual_pitch_outside_travel_stops_even_within_deadband(self):
        controller = follow.PitchFollower(FakeSerial([]))
        controller.start_position = controller.actual = 0.0
        controller.target = 30.0
        with patch.object(follow, "read_m2_position", return_value=30.3):
            with self.assertRaisesRegex(RuntimeError, "actual pitch exceeded"):
                controller.tick(1)

    def test_m2_position_transaction_matches_dual_firmware(self):
        port = FakeSerial([
            b"MF4015V2 TX ACK: OK\n", b"POS_CDEG,m2,-1234\n",
        ])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(follow.read_m2_position(port, 0.1), -12.34)
        self.assertEqual(port.writes, [b"m2 p\n"])
        self.assertIsNone(follow.parse_m2_position("POS_CDEG,m1,-1234"))

    def test_m2_increment_includes_speed_and_sequence(self):
        port = FakeSerial([b"LAT,7,0,0,100,101\n"])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(follow.send_m2_increment(port, -0.75, 7, 123))
        self.assertTrue(port.writes[0].startswith(b"m2 n -0.750 180 7 123 "))

    def test_stop_requires_motor_reply_not_only_serial_write(self):
        port = FakeSerial([
            b"Stop MF4015V2\n", b"MF4015V2 TX ACK: OK\n",
            b"MF4015V2 RX id=0x141 dlc=8 data=81 00 00 00 00 00 00 00\n",
        ])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(follow.send_m2_stop(port, 0.1))
        self.assertEqual(port.writes, [b"m2 s\n"])
        port = FakeSerial([b"MF4015V2 TX failed: no CAN ACK\n"])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(follow.send_m2_stop(port, 0.1))
        port = FakeSerial([b"MF4015V2 RX id=0x321 dlc=8 data=81 00 00 00 00 00 00 00\n"])
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(follow.send_m2_stop(port, 0.01))

    def test_armed_mode_requires_calibrated_encoder_limits(self):
        with patch.object(sys, "argv", ["faro_pitch_follow.py", "--arm"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                follow.parse_args()
        with (patch.object(sys, "argv", ["faro_pitch_follow.py", "--arm"]),
              patch.object(follow, "M2_MIN_POSITION_DEG", -90.0),
              patch.object(follow, "M2_MAX_POSITION_DEG", 90.0)):
            self.assertTrue(follow.parse_args().arm)

    def test_target_jump_and_calibrated_limit_do_not_issue_motion(self):
        controller = follow.PitchFollower(FakeSerial([]))
        controller.start_position = controller.actual = 10.0
        with (contextlib.redirect_stdout(io.StringIO()),
              patch.object(follow, "M2_MIN_POSITION_DEG", 0.0),
              patch.object(follow, "M2_MAX_POSITION_DEG", 30.0)):
            controller.update_target(90.0, 0.0)
            with self.assertRaisesRegex(RuntimeError, "soft limits"):
                controller.update_target(90.0, -30.0)
            with self.assertRaisesRegex(RuntimeError, "jumped"):
                controller.update_target(145.0, 0.0)
        self.assertFalse(controller.move_attempted)

    def test_source_timing_rejects_old_local_or_backlogged_samples(self):
        with patch.object(follow.time, "time_ns", return_value=1_000_000_000):
            self.assertTrue(follow.source_timing_is_plausible(
                900_000_000, 10.0, None, True
            ))
            self.assertFalse(follow.source_timing_is_plausible(
                700_000_000, 10.0, None, True
            ))
            self.assertFalse(follow.source_timing_is_plausible(
                700_000_000, 10.0, None, False, (0, 10_000_000)
            ))
            self.assertTrue(follow.source_timing_is_plausible(
                900_000_000, 10.0, None, False, (0, 10_000_000)
            ))
        self.assertFalse(follow.source_timing_is_plausible(
            1_100_000_000, 11.0, (1_000_000_000, 10.0), False
        ))
        self.assertTrue(follow.source_timing_is_plausible(
            2_000_000_000, 11.0, (1_000_000_000, 10.0), False
        ))

    def test_pair_uses_source_time_not_only_arrival_time(self):
        self.assertTrue(follow.source_pair_is_synchronized(
            1_000_000_000, 1_010_000_000, (0, 10_000_000)
        ))
        self.assertFalse(follow.source_pair_is_synchronized(
            1_000_000_000, 1_200_000_000, (0, 10_000_000)
        ))

    def test_reverse_encoder_motion_stops_before_another_increment(self):
        port = FakeSerial([b"POS_CDEG,m2,10100\n"])
        controller = follow.PitchFollower(port)
        controller.start_position = controller.actual = 100.0
        controller.target = 90.0
        controller.outstanding_origin = 100.0
        controller.outstanding_target = 90.0
        with contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "opposite"):
                controller.tick(123)
        self.assertEqual(port.writes, [b"m2 p\n"])

    def test_controller_uses_startup_baseline_and_waits_for_previous_move(self):
        port = FakeSerial([
            b"POS_CDEG,m2,10000\n", b"LAT,1,0,0,100,101\n",
            b"POS_CDEG,m2,10010\n", b"POS_CDEG,m2,9000\n",
            b"LAT,2,0,0,200,201\n",
        ])
        controller = follow.PitchFollower(port)
        controller.start_position = controller.actual = 100.0
        with (contextlib.redirect_stdout(io.StringIO()),
              patch.object(follow, "M2_MIN_POSITION_DEG", 0.0),
              patch.object(follow, "M2_MAX_POSITION_DEG", 180.0)):
            controller.update_target(90.0, 0.0)
            controller.update_target(90.0, 10.0)
            controller.tick(123)
            self.assertEqual(controller.sequence, 1)
            controller.next_feedback_at = 0
            controller.tick(124)
            self.assertEqual(controller.sequence, 1)
            controller.next_feedback_at = 0
            controller.update_target(90.0, -10.0)
            controller.tick(125)
        self.assertEqual(controller.sequence, 2)
        self.assertEqual(controller.target, 110.0)
        self.assertTrue(port.writes[1].startswith(b"m2 n -10.000 180 1 "))
        self.assertTrue(port.writes[4].startswith(b"m2 n 20.000 180 2 "))


if __name__ == "__main__":
    unittest.main()

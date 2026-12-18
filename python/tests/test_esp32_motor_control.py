import argparse
import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from esp32_motor_control import (
    bounded_position_step,
    motor_target_angle,
    parse_args,
    quantize_angle_increment,
    read_imu_line,
    run_origin_follow,
    send_position_step,
    segment_approaches_origin,
)


class Esp32MotorControlTests(unittest.TestCase):
    def test_dual_increment_confirmation_keeps_motor_and_sequence(self):
        class Port:
            def __init__(self):
                self.writes = []
                self.lines = iter([
                    b"MF4015V2 Increment TX ACK: OK\n",
                    b"LAT,6,0,0,100,101\n",
                    b"LAT,7,0,0,200,201\n",
                ])

            def write(self, data):
                self.writes.append(data)

            def flush(self):
                pass

            def readline(self):
                return next(self.lines, b"")

        port = Port()
        with redirect_stdout(io.StringIO()):
            self.assertTrue(send_position_step(port, "m2", -0.5, 7, 180))
        self.assertEqual(port.writes, [b"m2 n -0.500 180 7 0 0\n"])

    def test_dual_increment_failure_does_not_resend(self):
        class Port:
            def __init__(self, failure):
                self.writes = []
                self.lines = iter([
                    failure,
                    b"TWAI state=1 tx_error=128 rx_error=0 bus_error=1\n",
                ])

            def write(self, data):
                self.writes.append(data)

            def flush(self):
                pass

            def readline(self):
                return next(self.lines, b"")

        for delta, failure in (
            (0.5, b"MF5015V2 Increment TX failed: no CAN ACK; not resending\n"),
            (0.0, b"Increment command failed: angle rounds to zero; no movement sent.\n"),
        ):
            with self.subTest(delta=delta):
                port = Port(failure)
                with redirect_stdout(io.StringIO()):
                    self.assertFalse(send_position_step(port, "m1", delta, 8, 180))
                self.assertEqual(port.writes, [f"m1 n {delta:.3f} 180 8 0 0\n".encode()])

    @staticmethod
    def origin_args():
        return argparse.Namespace(
            imu_ip="127.0.0.1",
            imu_port=5006,
            arm=False,
            calibration_seconds=0.0,
            angle_deadband=0.01,
            origin_distance_mm=200.0,
            motor="m1",
            port="COM7",
            baud=115200,
            accel_deadband=0.0,
            command_period=0.2,
            max_angle_step=10.0,
            follow_speed_dps=180,
        )

    @staticmethod
    def imu_packet(yaw, sample_time_fine, packet_counter, free_acc_frame="local_earth_default_ENU"):
        return {
            "stream_version": 1,
            "device_clock_hz": 10000,
            "packet_counter_rate_hz": 100,
            "reader_queue_drops": 0,
            "free_acc_frame": free_acc_frame,
            "time_s": sample_time_fine / 10000,
            "host_read_ns": packet_counter,
            "packet_counter": packet_counter,
            "sample_time_fine": sample_time_fine,
            "acc_x": 0.0, "acc_y": 0.0, "acc_z": 9.8,
            "free_acc_x": 0.0, "free_acc_y": 0.0, "free_acc_z": 0.0,
            "roll": 0.0, "pitch": 0.0, "yaw": yaw,
            "q_w": 1.0, "q_x": 0.0, "q_y": 0.0, "q_z": 0.0,
        }

    def run_origin_with_packets(self, packets):
        class FakeSocket:
            def __init__(self, payload):
                self.payload = payload

            def settimeout(self, _timeout):
                pass

            def recv(self, _size):
                if self.payload is None:
                    return b""
                payload, self.payload = self.payload, None
                return payload

            def close(self):
                pass

        payload = b"".join(
            json.dumps(packet).encode("utf-8") + b"\n" for packet in packets
        )
        output = io.StringIO()
        with patch("esp32_motor_control.socket.create_connection", return_value=FakeSocket(payload)):
            with redirect_stdout(output):
                result = run_origin_follow(self.origin_args())
        return result, output.getvalue()

    def test_origin_target_counter_rotates_positive_yaw(self):
        self.assertAlmostEqual(motor_target_angle(0.0, 0.0, 0.2, 10.0), -10.0)

    def test_origin_target_turns_toward_origin_after_lateral_motion(self):
        self.assertLess(motor_target_angle(0.0, 0.1, 0.2, 0.0), 0.0)

    def test_origin_guard_detects_crossing_inside_singularity_radius(self):
        self.assertTrue(segment_approaches_origin((0.0, 0.0), (0.4, 0.0), 0.2))
        self.assertFalse(segment_approaches_origin((0.0, 0.0), (0.1, 0.0), 0.2))

    def test_origin_stream_emits_counter_rotation_with_requested_speed(self):
        packets = [
            self.imu_packet(0.0, 100, 1),
            self.imu_packet(0.0, 200, 2),
            self.imu_packet(10.0, 300, 3),
        ]
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 0)
        self.assertIn("MOTOR> m1 n -10.000 180 ", output)

    def test_origin_stream_rejects_unexpected_acceleration_frame(self):
        packets = [self.imu_packet(0.0, 100, 1, free_acc_frame="sensor_fixed")]
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 1)
        self.assertIn("lacks valid free_acc/device-clock fields", output)
        self.assertNotIn("MOTOR>", output)

    def test_origin_stream_tolerates_small_packet_counter_gap(self):
        packets = [
            self.imu_packet(0.0, 100, 1),
            self.imu_packet(0.0, 300, 3),
            self.imu_packet(10.0, 400, 4),
        ]
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 0)
        self.assertIn("skipped 1 packet(s); continuing", output)
        self.assertIn("MOTOR> m1 n -10.000 180 ", output)

    def test_origin_stream_ignores_duplicate_packet_counter(self):
        packets = [
            self.imu_packet(0.0, 100, 1),
            self.imu_packet(5.0, 200, 1),
            self.imu_packet(10.0, 300, 2),
        ]
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 0)
        self.assertIn("MOTOR> m1 n -10.000 180 ", output)

    def test_origin_stream_stops_after_five_consecutive_duplicate_counters(self):
        packets = [self.imu_packet(0.0, 100, 1)]
        packets.extend(self.imu_packet(0.0, 100 + i * 100, 1) for i in range(1, 6))
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 1)
        self.assertIn("repeated the same packet counter 5 times", output)
        self.assertNotIn("MOTOR>", output)

    def test_origin_stream_stops_when_reader_queue_drops_packets(self):
        packets = [
            self.imu_packet(0.0, 100, 1),
            self.imu_packet(0.0, 200, 2),
        ]
        packets[1]["reader_queue_drops"] = 1
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 1)
        self.assertIn("reader dropped packets", output)
        self.assertNotIn("MOTOR>", output)

    def test_origin_stream_stops_on_severe_device_clock_gap(self):
        packets = [
            self.imu_packet(0.0, 100, 1),
            self.imu_packet(0.0, 700, 7),
        ]
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 1)
        self.assertIn("Invalid Xsens device-clock interval", output)
        self.assertNotIn("MOTOR>", output)

    def test_origin_stream_accepts_packet_counter_wrap(self):
        packets = [
            self.imu_packet(0.0, 100, 0xFFFF),
            self.imu_packet(10.0, 200, 0),
        ]
        result, output = self.run_origin_with_packets(packets)

        self.assertEqual(result, 0)
        self.assertIn("MOTOR> m1 n -10.000 180 ", output)

    def test_increment_quantizes_to_centidegrees(self):
        self.assertAlmostEqual(quantize_angle_increment(0.005), 0.01)
        self.assertAlmostEqual(quantize_angle_increment(-0.005), -0.01)

    def test_position_step_honors_hard_angle_cap(self):
        self.assertEqual(bounded_position_step(25.0, 10.0, 180, 0.2), 10.0)
        self.assertEqual(bounded_position_step(-25.0, 10.0, 180, 0.2), -10.0)

    def test_position_step_also_respects_speed_times_period(self):
        self.assertEqual(bounded_position_step(15.0, 10.0, 180, 0.05), 9.0)

    def test_imu_parser_retains_free_acceleration_and_device_clock(self):
        packet = {
            "time_s": 1.0,
            "acc_x": 0.0, "acc_y": 0.0, "acc_z": 9.8,
            "roll": 0.0, "pitch": 0.0, "yaw": 12.0,
            "q_w": 1.0, "q_x": 0.0, "q_y": 0.0, "q_z": 0.0,
            "stream_version": 1,
            "packet_counter": 5,
            "sample_time_fine": 500,
            "device_clock_hz": 10000,
            "packet_counter_rate_hz": 100,
            "reader_queue_drops": 0,
            "free_acc_frame": "local_earth_default_ENU",
            "free_acc_x": 0.12, "free_acc_y": -0.03, "free_acc_z": 0.0,
        }
        sample = read_imu_line(json.dumps(packet).encode("utf-8"))

        self.assertIsNotNone(sample)
        self.assertEqual(sample["stream_version"], 1)
        self.assertEqual(sample["sample_time_fine"], 500)
        self.assertEqual(sample["device_clock_hz"], 10000)
        self.assertEqual(sample["reader_queue_drops"], 0)
        self.assertEqual(sample["free_acc_frame"], "local_earth_default_ENU")
        self.assertAlmostEqual(sample["free_acc_x"], 0.12)

    def test_dual_motor_preflight_requires_matching_read_state_reply(self):
        from esp32_motor_control import verify_dual_motor_ready

        class FakeSerial:
            def __init__(self, responses):
                self.responses = list(responses)
                self.writes = []
                self.reset_count = 0

            def reset_input_buffer(self):
                self.reset_count += 1

            def write(self, data):
                self.writes.append(data)

            def flush(self):
                pass

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        matching = FakeSerial([b"MF5015V2 RX id=0x141 dlc=8 data=9A 1C 6A 06 00 00 00 00\n"])
        self.assertTrue(verify_dual_motor_ready(matching, "m1"))
        self.assertEqual(matching.writes, [b"m1 r\n"])

        single_motor_firmware = FakeSerial([b"Invalid command. Use r, m, n, or s.\n"])
        self.assertFalse(verify_dual_motor_ready(single_motor_firmware, "m1"))

    def test_follow_defaults_match_fine_increment_limits(self):
        with patch.object(sys, "argv", ["esp32_motor_control.py", "--mode", "origin"]):
            args = parse_args()

        self.assertEqual(args.angle_deadband, 0.01)
        self.assertEqual(args.max_angle_step, 10.0)
        self.assertEqual(args.follow_speed_dps, 180)

    def test_parser_rejects_angle_step_above_hard_limit(self):
        with patch.object(
            sys, "argv", ["esp32_motor_control.py", "--max-angle-step", "10.01"]
        ):
            with self.assertRaises(SystemExit):
                parse_args()

    def test_parser_rejects_follow_speed_above_180_dps(self):
        with patch.object(
            sys, "argv", ["esp32_motor_control.py", "--follow-speed-dps", "181"]
        ):
            with self.assertRaises(SystemExit):
                parse_args()


if __name__ == "__main__":
    unittest.main()

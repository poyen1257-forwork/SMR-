from __future__ import annotations

import json
import math
import queue
import threading
import unittest
from unittest.mock import Mock, patch

from python.tracker_simulator import (
    encode_faro_for_controller,
    faro_xyz_mm,
    parse_faro_sdk_line,
    parse_imu_sample,
    TrackerSimulator,
)


class TrackerSimulatorStreamTests(unittest.TestCase):
    def test_official_spherical_measurement_maps_to_tracker_relative_xyz(self):
        packet = {
            "type": "faro_measurement", "status": 0,
            "azimuth_rad": math.pi / 2, "zenith_rad": math.pi / 2,
            "distance_m": 2.0, "timestamp_ns": 123,
        }
        with patch("python.tracker_simulator.time.time_ns", return_value=456):
            sample = parse_faro_sdk_line(json.dumps(packet).encode())
        self.assertIsNotNone(sample)
        assert sample is not None
        x, y, z = faro_xyz_mm(sample)
        self.assertAlmostEqual(x, 0.0, places=8)
        self.assertAlmostEqual(y, 2000.0, places=8)
        self.assertAlmostEqual(z, 0.0, places=8)

    def test_faro_controller_stream_uses_project_units(self):
        sample = {
            "azimuth_rad": math.pi,
            "zenith_rad": math.pi / 2,
            "distance_m": 1.25,
            "timestamp_ns": 789,
        }
        packet = json.loads(encode_faro_for_controller(sample))
        self.assertEqual(packet["azimuth_deg"], 180.0)
        self.assertEqual(packet["zenith_deg"], 90.0)
        self.assertEqual(packet["distance_mm"], 1250.0)
        self.assertEqual(packet["timestamp_ns"], 789)
        self.assertTrue(packet["valid"])

    def test_sdk_measurement_identity_survives_receipt_time_rebasing(self):
        from python.faro_yaw_follow import parse_faro_line
        raw = json.dumps({"type": "faro_measurement", "status": 0,
                          "azimuth_rad": 0.0, "zenith_rad": math.pi / 2,
                          "distance_m": 1.0, "timestamp_ns": 123}).encode()
        samples = []
        for received_ns in (456, 789):
            with patch("python.tracker_simulator.time.time_ns", return_value=received_ns):
                sample = parse_faro_sdk_line(raw)
            self.assertEqual(sample["measurement_id"], 123)
            self.assertEqual(sample["timestamp_ns"], received_ns)
            decoded = parse_faro_line(encode_faro_for_controller(sample))
            self.assertEqual(decoded["measurement_id"], 123)
            samples.append(decoded)
        self.assertNotEqual(samples[0]["source_time_ns"], samples[1]["source_time_ns"])
        self.assertEqual(samples[0]["measurement_id"], samples[1]["measurement_id"])

    def test_legacy_or_invalid_sdk_identity_is_not_invented_from_arrival_time(self):
        base = {"type": "faro_measurement", "status": 0,
                "azimuth_rad": 0.0, "zenith_rad": math.pi / 2, "distance_m": 1.0}
        for identity in (None, True, "123", -1, 0):
            packet = dict(base)
            if identity is not None:
                packet["timestamp_ns"] = identity
            sample = parse_faro_sdk_line(json.dumps(packet).encode())
            self.assertNotIn("measurement_id", sample)
            self.assertNotIn("measurement_id", json.loads(encode_faro_for_controller(sample)))

    def test_inaccurate_or_invalid_sdk_samples_are_ignored(self):
        base = {"type": "faro_measurement", "status": 0, "azimuth_rad": 0,
                "zenith_rad": math.pi/2, "distance_m": 1}
        self.assertIsNone(parse_faro_sdk_line(json.dumps({**base, "status": 1}).encode()))
        self.assertIsNone(parse_faro_sdk_line(json.dumps({**base, "distance_m": -1}).encode()))
        self.assertIsNone(parse_faro_sdk_line(b'{"status":0,"azimuth_rad":NaN}'))

    def test_non_object_json_does_not_crash_source_workers(self):
        for raw in (b'null', b'[]', b'12', b'"text"'):
            with self.subTest(raw=raw):
                self.assertIsNone(parse_faro_sdk_line(raw))
                self.assertIsNone(parse_imu_sample(raw))

    def test_invalid_optional_imu_value_does_not_reach_json_sender(self):
        packet = {
            "stream_version": 1, "yaw": 0, "host_read_ns": 100,
            "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0, "acc_x": float("nan"),
        }
        self.assertIsNone(parse_imu_sample(json.dumps(packet).encode()))

    def test_imu_clock_is_rebased_at_remote_hub_and_packet_is_preserved(self):
        source = {
            "stream_version": 1, "yaw": 35.0, "host_read_ns": 100,
            "q_w": 1.0, "q_x": 0.0, "q_y": 0.0, "q_z": 0.0,
        }
        with patch("python.tracker_simulator.time.time_ns", return_value=500):
            result = parse_imu_sample(json.dumps(source).encode())
        self.assertIsNotNone(result)
        assert result is not None
        packet, yaw = result
        self.assertEqual(yaw, 35.0)
        self.assertEqual(packet["reader_host_read_ns"], 100)
        self.assertEqual(packet["host_read_ns"], 500)
        self.assertEqual(packet["imu_tx_ns"], 500)

    def test_source_worker_recovers_from_malformed_packet_on_same_connection(self):
        hub = TrackerSimulator.__new__(TrackerSimulator)
        hub.stop_event = threading.Event()
        hub.latest_lock = threading.Lock()
        hub.forward_queues = {"imu": queue.Queue(maxsize=1)}
        hub._ui_put = Mock()
        packet = {
            "stream_version": 1, "yaw": 35, "host_read_ns": 100,
            "q_w": 1, "q_x": 0, "q_y": 0, "q_z": 0,
        }
        source = Mock()
        source.__enter__ = Mock(return_value=source)
        source.__exit__ = Mock(return_value=False)
        source.recv.side_effect = [
            b'null\n',
            json.dumps({**packet, "acc_x": float("nan")}).encode() + b'\n',
            json.dumps(packet).encode() + b'\n', b'',
        ]
        listener = Mock()
        listener.accept.side_effect = [(source, ("127.0.0.1", 1234)), OSError("done")]
        hub._source_loop("imu", listener)
        forwarded = json.loads(hub.forward_queues["imu"].get_nowait())
        self.assertEqual(forwarded["yaw"], 35)
        self.assertEqual(hub.imu_yaw_deg, 35)

    def test_faro_worker_skips_unit_conversion_overflow_then_forwards_valid_sample(self):
        packet = {"type": "faro_measurement", "status": 0, "azimuth_rad": 0,
                  "zenith_rad": math.pi / 2, "distance_m": 1}
        for bad_values in ({"distance_m": 1e308}, {"azimuth_rad": 1e308}):
            with self.subTest(bad_values=bad_values):
                hub = TrackerSimulator.__new__(TrackerSimulator)
                hub.stop_event = threading.Event()
                hub.latest_lock = threading.Lock()
                hub.forward_queues = {"faro": queue.Queue(maxsize=1)}
                hub._ui_put = Mock()
                source = Mock()
                source.__enter__ = Mock(return_value=source)
                source.__exit__ = Mock(return_value=False)
                source.recv.side_effect = [
                    json.dumps({**packet, **bad_values}).encode() + b'\n',
                    json.dumps(packet).encode() + b'\n', b'',
                ]
                listener = Mock()
                listener.accept.side_effect = [(source, ("127.0.0.1", 1234)), OSError("done")]
                hub._source_loop("faro", listener)
                forwarded = json.loads(hub.forward_queues["faro"].get_nowait())
                self.assertEqual(forwarded["distance_mm"], 1000)
                self.assertEqual(forwarded["azimuth_deg"], 0)
                self.assertAlmostEqual(hub.xyz_mm[0], 1000)
                self.assertEqual(sum(item.args[0][0] == "faro" for item in hub._ui_put.call_args_list), 1)

    def test_telemetry_worker_ignores_bad_packets_and_delivers_motor_heading(self):
        hub = TrackerSimulator.__new__(TrackerSimulator)
        hub.stop_event = threading.Event()
        hub._ui_put = Mock()
        source = Mock()
        source.__enter__ = Mock(return_value=source)
        source.__exit__ = Mock(return_value=False)
        source.recv.side_effect = [
            b'null\n{"type":"imu_yaw","yaw_deg":NaN}\n',
            json.dumps({"type": "imu_yaw", "yaw_deg": 10**400}).encode() + b'\n',
            json.dumps({"type": "imu_yaw", "yaw_deg": 10, "motor_heading_deg": 10**400}).encode() + b'\n',
            b'{"type":"imu_yaw","yaw_deg":10,"motor_heading_deg":20}\n', b'',
        ]
        hub.yaw_listener = Mock()
        hub.yaw_listener.accept.side_effect = [(source, ("127.0.0.1", 1234)), OSError("done")]
        hub._yaw_loop()
        hub._ui_put.assert_called_once_with(("telemetry", (10.0, 20.0, "encoder")))


if __name__ == "__main__":
    unittest.main()

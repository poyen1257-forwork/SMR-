from __future__ import annotations

import json
import math
import queue
import socket
import threading
import unittest
from unittest.mock import Mock, patch

from python.faro_tcp_publisher import (
    encode_tracker_sample,
    forward_latest_samples,
    iter_json_lines,
    parse_official_measurement,
)


class FaroSimulatorBridgeTests(unittest.TestCase):
    def test_converts_official_radians_and_metres(self) -> None:
        row = {
            "type": "faro_measurement",
            "status": 0,
            "azimuth_rad": math.pi / 2,
            "zenith_rad": math.pi / 2,
            "distance_m": 5.385164807135,
            "timestamp_ns": 123,
        }
        measurement = parse_official_measurement(json.dumps(row).encode())
        self.assertIsNotNone(measurement)
        assert measurement is not None
        self.assertAlmostEqual(measurement["azimuth_deg"], 90.0)
        self.assertAlmostEqual(measurement["zenith_deg"], 90.0)
        self.assertAlmostEqual(measurement["distance_mm"], 5385.164807135)
        self.assertEqual(measurement["sdk_timestamp_ns"], 123)

    def test_ignores_inaccurate_or_malformed_samples(self) -> None:
        inaccurate = b'{"status":1,"azimuth_rad":0,"zenith_rad":1,"distance_m":1}'
        boolean_status = b'{"status":false,"azimuth_rad":0,"zenith_rad":1,"distance_m":1}'
        malformed = b'{"status":0,"azimuth_rad":NaN}'
        self.assertIsNone(parse_official_measurement(inaccurate))
        self.assertIsNone(parse_official_measurement(boolean_status))
        self.assertIsNone(parse_official_measurement(malformed))

    def test_encodes_sdk_contract_for_remote_tracker_simulator(self) -> None:
        sample = {
            "azimuth_rad": math.pi / 2,
            "zenith_rad": math.pi / 2,
            "distance_m": 5.385,
            "azimuth_deg": 90.0,
            "zenith_deg": 90.0,
            "distance_mm": 5385.0,
            "sdk_timestamp_ns": 123,
        }
        with patch("python.faro_tcp_publisher.time.time_ns", return_value=456):
            packet = json.loads(encode_tracker_sample(sample))
        self.assertEqual(packet["type"], "faro_measurement")
        self.assertEqual(packet["status"], 0)
        self.assertAlmostEqual(packet["azimuth_rad"], math.pi / 2)
        self.assertAlmostEqual(packet["zenith_rad"], math.pi / 2)
        self.assertEqual(packet["distance_m"], 5.385)
        self.assertEqual(packet["timestamp_ns"], 123)

    def test_ndjson_reader_handles_split_and_combined_frames(self) -> None:
        left, right = socket.socketpair()
        try:
            right.sendall(b'{"n":1}\n{"n":')
            right.sendall(b'2}\r\n')
            frames = iter_json_lines(left)
            self.assertEqual(next(frames), b'{"n":1}')
            self.assertEqual(next(frames), b'{"n":2}')
        finally:
            left.close()
            right.close()

    def test_sdk_timeout_preserves_partial_frame_and_connection(self) -> None:
        source = Mock()
        source.recv.side_effect = [b'{"n":', socket.timeout(), socket.timeout(), b'1}\n', b'']
        frames = iter_json_lines(source)
        self.assertEqual(next(frames), b'{"n":1}')
        with self.assertRaises(ConnectionError):
            next(frames)

    def test_oversized_complete_frame_is_rejected(self) -> None:
        source = Mock()
        source.recv.return_value = b'123456789\n'
        with patch("python.faro_tcp_publisher.MAX_LINE_BYTES", 8):
            with self.assertRaises(ValueError):
                next(iter_json_lines(source))

    def test_reconnect_sends_latest_sample_instead_of_backlog(self) -> None:
        samples = queue.Queue(maxsize=1)
        samples.put(b'old\n')
        stop = threading.Event()
        attempted = threading.Event()
        reconnect = threading.Event()
        left, right = socket.socketpair()
        right.settimeout(2)
        calls = 0

        def connect(*_args, **_kwargs):
            nonlocal calls
            calls += 1
            if calls == 1:
                attempted.set()
                raise ConnectionRefusedError("GUI not ready")
            if not reconnect.wait(2):
                raise TimeoutError("test did not permit reconnect")
            return left

        # socketpair is not necessarily TCP; ignore only its TCP_NODELAY option.
        channel = Mock(wraps=left)
        channel.setsockopt = Mock()
        def connect_channel(*args, **kwargs):
            connect(*args, **kwargs)
            return channel

        with patch("python.faro_tcp_publisher.socket.create_connection", side_effect=connect_channel), patch(
            "python.faro_tcp_publisher.RECONNECT_DELAY_S", 0.01
        ):
            sender = threading.Thread(target=forward_latest_samples, args=(samples, stop))
            sender.start()
            try:
                self.assertTrue(attempted.wait(2))
                self.assertEqual(samples.get_nowait(), b'old\n')
                samples.put_nowait(b'new\n')
                reconnect.set()
                self.assertEqual(right.recv(100), b'new\n')
            finally:
                stop.set()
                reconnect.set()
                sender.join(3)
                right.close()
            self.assertFalse(sender.is_alive())


if __name__ == "__main__":
    unittest.main()

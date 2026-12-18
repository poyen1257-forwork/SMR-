import json
import unittest

from yaw_follow import parse_imu_line


class ImuStreamTests(unittest.TestCase):
    def test_accepts_versioned_sample_with_optional_sdi_values(self):
        sample = {
            "stream_version": 1,
            "time_s": 1_750_000_000.0,
            "host_read_ns": 1_750_000_000_000_000_000,
            "packet_counter": 65535,
            "sample_time_fine": 4294967290,
            "packet_counter_rate_hz": 400,
            "yaw": 12.0,
            "free_acc_x": 0.1,
            "free_acc_y": -0.2,
            "free_acc_z": 0.0,
            "q_w": 1.0,
            "q_x": 0.0,
            "q_y": 0.0,
            "q_z": 0.0,
            "dv_x": None,
            "dv_y": None,
            "dv_z": None,
            "dq_w": None,
            "dq_x": None,
            "dq_y": None,
            "dq_z": None,
        }
        parsed = parse_imu_line(json.dumps(sample).encode("utf-8"))
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["packet_counter"], 65535)
        self.assertEqual(parsed["sample_time_fine"], 4294967290)
        self.assertEqual(parsed["counter_rate_hz"], 400)

    def test_rejects_legacy_stream_without_versioned_motion_fields(self):
        parsed = parse_imu_line(b'{"yaw":0,"time_s":1}')
        self.assertIsNone(parsed)


if __name__ == "__main__":
    unittest.main()

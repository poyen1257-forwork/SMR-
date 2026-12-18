import contextlib
import io
import json
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import faro_yaw_follow_v2 as follow
from faro_yaw_follow_v2 import LegacyInertialEstimator, parse_imu_line


def imu_sample(tick, ax, ay=0.0):
    return {
        "free_acc_frame": "local_earth_default_ENU",
        "sample_time_fine": tick,
        "free_acc_x": ax,
        "free_acc_y": ay,
    }


class LegacyInertialEstimatorTests(unittest.TestCase):
    def test_small_acceleration_is_zeroed(self):
        estimator = LegacyInertialEstimator()
        for tick in (0, 100, 200, 300):
            self.assertTrue(estimator.update(imu_sample(tick, 0.1, -0.09)))
        self.assertEqual(estimator.position_m, (0.0, 0.0))
        self.assertEqual(estimator.velocity_mps, (0.0, 0.0))
        self.assertEqual(estimator.stationary_counts, (4, 4))

    def test_three_stationary_samples_reset_only_that_axis_velocity(self):
        estimator = LegacyInertialEstimator()
        for tick in (0, 100, 200):
            estimator.update(imu_sample(tick, 1.0, 1.0))
        self.assertGreater(estimator.velocity_mps[0], 0.0)

        estimator.update(imu_sample(300, 0.0, 1.0))
        estimator.update(imu_sample(400, 0.0, 1.0))
        estimator.update(imu_sample(500, 0.0, 1.0))
        self.assertEqual(estimator.velocity_mps[0], 0.0)
        self.assertGreater(estimator.velocity_mps[1], 0.0)
        stationary_position = estimator.position_m[0]
        estimator.update(imu_sample(600, 0.0, 1.0))
        self.assertEqual(estimator.position_m[0], stationary_position)

    def test_missing_or_wrong_frame_is_not_integrated(self):
        estimator = LegacyInertialEstimator()
        self.assertFalse(estimator.update({"sample_time_fine": 0}))
        self.assertFalse(estimator.update({**imu_sample(0, 1.0), "free_acc_frame": "sensor_fixed"}))
        self.assertEqual(estimator.samples, 0)

    def test_large_device_time_gap_resets_velocity(self):
        estimator = LegacyInertialEstimator()
        estimator.update(imu_sample(0, 1.0))
        estimator.update(imu_sample(100, 1.0))
        position_before_gap = estimator.position_m
        estimator.update(imu_sample(1000, 1.0))
        self.assertEqual(estimator.velocity_mps, (0.0, 0.0))
        self.assertEqual(estimator.position_m, position_before_gap)

    def test_invalid_or_repeated_device_clock_is_not_integrated(self):
        estimator = LegacyInertialEstimator()
        self.assertTrue(estimator.update(imu_sample(100, 1.0)))
        self.assertFalse(estimator.update(imu_sample(100, 1.0)))
        self.assertFalse(estimator.update(imu_sample(2**32 + 200, 1.0)))
        self.assertEqual(estimator.samples, 1)
        self.assertEqual(estimator.velocity_mps, (0.0, 0.0))

    def test_genuine_32_bit_device_clock_wrap_is_accepted(self):
        estimator = LegacyInertialEstimator()
        estimator.update(imu_sample(0xFFFFFFCE, 1.0))
        self.assertTrue(estimator.update(imu_sample(50, 1.0)))
        self.assertGreater(estimator.velocity_mps[0], 0.0)

    def test_parser_keeps_acceleration_without_changing_yaw(self):
        packet = {
            "stream_version": 1,
            "yaw": 12.5,
            "host_read_ns": 1_000_000_000,
            "imu_tx_ns": 1_000_000_001,
            "q_w": 1.0, "q_x": 0.0, "q_y": 0.0, "q_z": 0.0,
            **imu_sample(100, 0.25, -0.02),
        }
        parsed = parse_imu_line(json.dumps(packet).encode())
        self.assertEqual(parsed["yaw_deg"], 12.5)
        estimator = LegacyInertialEstimator()
        self.assertTrue(estimator.update(parsed))

    def test_armed_control_still_sends_faro_yaw_move_with_bad_acceleration(self):
        clock = [10.0]
        step = [-1]
        sensor, faro, listener = Mock(), Mock(), Mock()
        listener.accept.return_value = (faro, ("127.0.0.1", 12345))
        selector = Mock()

        def select(timeout):
            step[0] += 1
            if step[0] > 1:
                raise KeyboardInterrupt
            clock[0] += 0.21
            events = []
            if step[0] == 0:
                events.append((SimpleNamespace(fileobj=listener, data="faro_listener"), 1))
            return events + [
                (SimpleNamespace(fileobj=sensor, data="imu"), 1),
                (SimpleNamespace(fileobj=faro, data="faro"), 1),
            ]

        def sample(channel, buffer, stream, mode, on_imu_sample=None):
            stamp = time.time_ns()
            if stream == "imu":
                value = {
                    "yaw_deg": 0.0 if step[0] == 0 else -1.0,
                    "source_time_ns": stamp,
                    **imu_sample(step[0] * 100, "invalid"),
                }
                on_imu_sample(value)
                return value, clock[0]
            return {
                "azimuth_deg": 0.0,
                "distance_mm": 300.0,
                "zenith_deg": 90.0,
                "source_time_ns": stamp,
            }, clock[0]

        selector.select.side_effect = select
        output = io.StringIO()
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(sys, "argv", ["faro_yaw_follow_v2.py", "--arm"]))
            args = follow.parse_args()
            stack.enter_context(contextlib.redirect_stdout(output))
            stack.enter_context(patch.object(follow.time, "monotonic", side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(follow, "open_faro_listener", return_value=listener))
            stack.enter_context(patch.object(follow, "open_remote_sensor_connection",
                                             return_value=Mock(sensor_socket=sensor)))
            stack.enter_context(patch.object(follow.serial, "Serial"))
            stack.enter_context(patch.object(follow, "create_follow_selector", return_value=selector))
            stack.enter_context(patch.object(follow, "YawTelemetryPublisher"))
            stack.enter_context(patch.object(follow, "drain_latest_sample", side_effect=sample))
            stack.enter_context(patch.object(follow, "read_motor_position", side_effect=[100.0, 100.0]))
            send = stack.enter_context(patch.object(follow, "send_position_step", return_value=True))
            stop = stack.enter_context(patch.object(follow, "send_soft_stop"))
            result = follow.run(args)

        self.assertEqual(result, 0, output.getvalue())
        self.assertEqual(send.call_count, 1, output.getvalue())
        self.assertEqual(send.call_args.args[1], 1.0)
        self.assertEqual(stop.call_count, 1)


if __name__ == "__main__":
    unittest.main()

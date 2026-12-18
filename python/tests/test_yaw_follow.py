import sys
import unittest
from unittest.mock import patch

from yaw_follow import (
    parse_args,
    quantize_angle_increment,
    relative_target_delta,
    target_angle,
)


class YawFollowControlTests(unittest.TestCase):
    def test_positive_yaw_change_commands_opposite_relative_motor_step(self):
        initial_target = target_angle(300.0, 0.0, 0.0)
        target_after_positive_yaw = target_angle(300.0, 0.0, 10.0)

        self.assertAlmostEqual(
            relative_target_delta(target_after_positive_yaw, initial_target), -10.0
        )

    def test_negative_yaw_change_commands_positive_relative_motor_step(self):
        initial_target = target_angle(300.0, 0.0, 0.0)
        target_after_negative_yaw = target_angle(300.0, 0.0, -10.0)

        self.assertAlmostEqual(
            relative_target_delta(target_after_negative_yaw, initial_target), 10.0
        )

    def test_shortest_relative_step_wraps_across_angle_boundary(self):
        self.assertAlmostEqual(relative_target_delta(179.0, -179.0), -2.0)

    def test_defaults_to_fine_increment_and_bounded_follow_motion(self):
        with patch.object(sys, "argv", ["yaw_follow.py"]):
            args = parse_args()

        self.assertEqual(args.command_period, 0.1)
        self.assertEqual(args.angle_deadband, 0.01)
        self.assertEqual(args.max_angle_step, 10.0)
        self.assertEqual(args.follow_speed_dps, 180)

    def test_rejects_angle_step_above_10_degrees(self):
        with patch.object(sys, "argv", ["yaw_follow.py", "--max-angle-step", "10.01"]):
            with self.assertRaises(SystemExit):
                parse_args()

    def test_rejects_follow_speed_above_180_dps(self):
        with patch.object(sys, "argv", ["yaw_follow.py", "--follow-speed-dps", "181"]):
            with self.assertRaises(SystemExit):
                parse_args()

    def test_increment_rounds_to_centidegree_resolution(self):
        self.assertAlmostEqual(quantize_angle_increment(0.056), 0.06)
        self.assertAlmostEqual(quantize_angle_increment(-0.056), -0.06)

    def test_sub_resolution_increment_rounds_to_zero(self):
        self.assertEqual(quantize_angle_increment(0.004), 0.0)
        self.assertAlmostEqual(quantize_angle_increment(0.005), 0.01)


if __name__ == "__main__":
    unittest.main()

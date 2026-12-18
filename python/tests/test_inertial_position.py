import unittest

from xsens.inertial_position import enu_to_startup_xy, integrate_xy, sample_interval


class InertialPositionTests(unittest.TestCase):
    def test_enu_vector_is_rotated_into_startup_xy(self):
        x, y, z = enu_to_startup_xy((0.0, 1.0, 0.0), 0.0)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 1.0)
        self.assertAlmostEqual(z, 0.0)

        x, y, z = enu_to_startup_xy((1.0, 0.0, 0.0), 1.5707963267948966)
        self.assertAlmostEqual(x, 0.0, places=7)
        self.assertAlmostEqual(y, -1.0)
        self.assertAlmostEqual(z, 0.0)

    def test_integrates_constant_acceleration(self):
        position, velocity = integrate_xy((0.0, 0.0), (0.0, 0.0), (1.0, 0.0), (1.0, 0.0), 0.1)
        self.assertAlmostEqual(position[0], 0.005)
        self.assertAlmostEqual(velocity[0], 0.1)

    def test_device_clock_wrap(self):
        dt = sample_interval(9, 0xFFFFFFF0)
        self.assertAlmostEqual(dt, 0.0025)

    def test_uses_device_clock_elapsed_time_across_missing_samples(self):
        dt = sample_interval(250, 0)
        self.assertAlmostEqual(dt, 0.025)

    def test_uses_device_clock_elapsed_time(self):
        dt = sample_interval(19_053_037, 19_052_912)
        self.assertAlmostEqual(dt, 0.0125)

    def test_rejects_unreasonable_device_clock_interval(self):
        with self.assertRaisesRegex(ValueError, "SampleTimeFine interval"):
            sample_interval(600, 0)


if __name__ == "__main__":
    unittest.main()

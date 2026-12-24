import unittest

from simtofly_precision_landing.coordinate_frames import (
    compute_target_distance,
    prepare_mavros_body_frd_raw_pose,
)


class MavrosRawFrameTests(unittest.TestCase):
    def test_body_frd_raw_keeps_base_link_flu_position(self):
        position, _ = prepare_mavros_body_frd_raw_pose(
            (1.0, 2.0, -3.0), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(position, (1.0, 2.0, -3.0))

    def test_quaternion_is_normalized_without_basis_conversion(self):
        _, quaternion = prepare_mavros_body_frd_raw_pose(
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 2.0))
        self.assertEqual(quaternion, (0.0, 0.0, 0.0, 1.0))

    def test_zero_quaternion_rejected(self):
        with self.assertRaises(ValueError):
            prepare_mavros_body_frd_raw_pose(
                (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))

    def test_non_finite_position_rejected(self):
        with self.assertRaises(ValueError):
            prepare_mavros_body_frd_raw_pose(
                (float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))

    def test_target_distance_is_three_dimensional_euclidean_range(self):
        self.assertAlmostEqual(compute_target_distance((1.0, 2.0, -2.0)), 3.0)

    def test_target_distance_rejects_zero_vector(self):
        with self.assertRaises(ValueError):
            compute_target_distance((0.0, 0.0, 0.0))

    def test_target_distance_rejects_non_finite_values(self):
        for value in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    compute_target_distance((value, 0.0, 1.0))

    def test_target_distance_requires_xyz(self):
        with self.assertRaises(ValueError):
            compute_target_distance((1.0, 2.0))


if __name__ == "__main__":
    unittest.main()

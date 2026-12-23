import math
import unittest

from simtofly_precision_landing.coordinate_frames import (
    flu_to_frd_position, flu_to_frd_quaternion, flu_to_frd_pose,
)


class CoordinateFrameTests(unittest.TestCase):
    def test_flu_position_to_frd(self):
        self.assertEqual(flu_to_frd_position((1.0, 2.0, -3.0)), (1.0, -2.0, 3.0))

    def test_identity_orientation_remains_identity(self):
        self.assertEqual(flu_to_frd_quaternion((0.0, 0.0, 0.0, 1.0)),
                         (0.0, 0.0, 0.0, 1.0))

    def test_quaternion_is_normalized(self):
        result = flu_to_frd_quaternion((0.0, 0.0, 0.0, 2.0))
        self.assertAlmostEqual(math.sqrt(sum(v*v for v in result)), 1.0)

    def test_zero_quaternion_rejected(self):
        with self.assertRaises(ValueError):
            flu_to_frd_quaternion((0.0, 0.0, 0.0, 0.0))

    def test_pose_conversion(self):
        position, orientation = flu_to_frd_pose((0.2, -0.1, -2.0), (0, 0, 0, 1))
        self.assertEqual(position, (0.2, 0.1, 2.0))
        self.assertEqual(orientation, (0.0, 0.0, 0.0, 1.0))


if __name__ == "__main__":
    unittest.main()

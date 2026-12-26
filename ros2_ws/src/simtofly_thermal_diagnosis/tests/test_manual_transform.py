import unittest

from simtofly_thermal_diagnosis.registration.manual_transform import (
    detection_age_ms,
    transform_bbox_xyxy,
)


class ManualTransformTests(unittest.TestCase):
    def test_same_size_identity_without_margin(self):
        box = transform_bbox_xyxy(
            (100, 80, 200, 180), (480, 640), (480, 640),
            roi_margin_percent=0,
        )
        self.assertEqual(box, (100, 80, 200, 180))

    def test_different_image_sizes_scale_coordinates(self):
        box = transform_bbox_xyxy(
            (100, 50, 200, 150), (480, 640), (240, 320),
            roi_margin_percent=0,
        )
        self.assertEqual(box, (50, 25, 100, 75))

    def test_offset_moves_roi(self):
        base = transform_bbox_xyxy(
            (100, 80, 200, 180), (480, 640), (480, 640),
            roi_margin_percent=0,
        )
        shifted = transform_bbox_xyxy(
            (100, 80, 200, 180), (480, 640), (480, 640),
            offset_x_px=10, offset_y_px=-5, roi_margin_percent=0,
        )
        self.assertEqual(shifted, (base[0] + 10, base[1] - 5,
                                   base[2] + 10, base[3] - 5))

    def test_margin_expands_roi(self):
        tight = transform_bbox_xyxy(
            (100, 100, 200, 200), (480, 640), (480, 640),
            roi_margin_percent=0,
        )
        expanded = transform_bbox_xyxy(
            (100, 100, 200, 200), (480, 640), (480, 640),
            roi_margin_percent=10,
        )
        self.assertLess(expanded[0], tight[0])
        self.assertLess(expanded[1], tight[1])
        self.assertGreater(expanded[2], tight[2])
        self.assertGreater(expanded[3], tight[3])

    def test_clips_to_thermal_image(self):
        box = transform_bbox_xyxy(
            (0, 0, 100, 100), (480, 640), (240, 320),
            offset_x_px=-500, offset_y_px=-500, roi_margin_percent=0,
        )
        self.assertIsNone(box)

    def test_age_uses_capture_stamp(self):
        self.assertAlmostEqual(detection_age_ms(1_000_000_000, 1_250_000_000), 250.0)


if __name__ == "__main__":
    unittest.main()

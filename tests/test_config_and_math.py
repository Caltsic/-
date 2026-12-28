"""Unit tests for configuration, ISP alignment math, FPS timing, and sharpness metrics."""

from __future__ import annotations

import unittest

from tspi_cam.autofocus import evaluate_luma_metrics
from tspi_cam.config import (
    CameraConfig,
    ISP_STEP,
    SENSOR_MAX_HEIGHT,
    SENSOR_MAX_WIDTH,
    compute_zoom_crop,
    fps_to_vblank,
    parse_resolution,
    vblank_to_fps,
)


class TestResolutionAndCropMath(unittest.TestCase):
    def test_resolution_presets_and_alignment(self) -> None:
        self.assertEqual(parse_resolution("4k"), (3840, 2160))
        self.assertEqual(parse_resolution("1080p"), (1920, 1080))
        self.assertEqual(parse_resolution("720p"), (1280, 720))
        w, h = parse_resolution("1003x501")
        self.assertEqual(w % ISP_STEP, 0)
        self.assertEqual(h % ISP_STEP, 0)
        self.assertEqual(parse_resolution((9999, 9999)), (SENSOR_MAX_WIDTH, SENSOR_MAX_HEIGHT))
        self.assertEqual(parse_resolution((4, 4)), (32, 32))

    def test_invalid_resolution_raises(self) -> None:
        with self.assertRaises(ValueError):
            parse_resolution("invalid_mode")

    def test_zoom_crop_alignment_and_bounds(self) -> None:
        full = compute_zoom_crop(1.0)
        self.assertEqual((full.left, full.top, full.width, full.height), (0, 0, 3840, 2160))

        z2 = compute_zoom_crop(2.0, center_x=0.5, center_y=0.5)
        self.assertEqual((z2.left, z2.top, z2.width, z2.height), (960, 540 - (540 % 8), 1920, 1080))
        self.assertEqual(z2.left % ISP_STEP, 0)
        self.assertEqual(z2.top % ISP_STEP, 0)
        self.assertEqual(z2.width % ISP_STEP, 0)
        self.assertEqual(z2.height % ISP_STEP, 0)

        # Corner clamp should stay strictly inside sensor bounds
        corner = compute_zoom_crop(4.0, center_x=0.0, center_y=1.0)
        self.assertEqual(corner.left, 0)
        self.assertEqual(corner.top + corner.height, SENSOR_MAX_HEIGHT)
        self.assertGreaterEqual(corner.top, 0)

        # Explicit ROI
        roi_crop = compute_zoom_crop(roi=(0.25, 0.25, 0.5, 0.5))
        self.assertEqual(roi_crop.width, 1920)
        self.assertEqual(roi_crop.height, 1080)
        self.assertEqual(roi_crop.left % ISP_STEP, 0)
        self.assertEqual(roi_crop.top % ISP_STEP, 0)

    def test_zoom_out_of_range_raises(self) -> None:
        with self.assertRaises(ValueError):
            compute_zoom_crop(0.5)
        with self.assertRaises(ValueError):
            compute_zoom_crop(10.0)
        with self.assertRaises(ValueError):
            compute_zoom_crop(roi=(0.5, 0.5, 0.0, 0.5))

    def test_fps_vblank_roundtrip(self) -> None:
        vb30 = fps_to_vblank(30.0)
        self.assertEqual(vb30, 58)
        self.assertAlmostEqual(vblank_to_fps(vb30), 30.0, places=1)

        vb15 = fps_to_vblank(15.0)
        self.assertAlmostEqual(vblank_to_fps(vb15), 15.0, delta=0.2)

        vb5 = fps_to_vblank(5.0)
        self.assertAlmostEqual(vblank_to_fps(vb5), 5.0, delta=0.1)

    def test_camera_config_validation(self) -> None:
        cfg = CameraConfig(width=1921, height=1081, image_format="jpg", zoom=2.0).validated()
        self.assertEqual((cfg.width, cfg.height), (1920, 1080))
        self.assertEqual(cfg.image_format, "jpeg")
        with self.assertRaises(ValueError):
            CameraConfig(jpeg_quality=101).validated()
        with self.assertRaises(ValueError):
            CameraConfig(fps=60.0).validated()

    def test_sharpness_metric_distinguishes_focus(self) -> None:
        w, h = 160, 120
        # Flat blurred frame -> sharpness == 0
        flat_y = bytes([120] * (w * h))
        flat_uv = bytes([128] * (w * h // 2))
        luma_flat, sharp_flat = evaluate_luma_metrics(flat_y + flat_uv, w, h)
        self.assertAlmostEqual(luma_flat, 120.0, delta=1.0)
        self.assertEqual(sharp_flat, 0.0)

        # High-contrast alternating stripes -> high sharpness
        sharp_y = bytearray(w * h)
        for y in range(h):
            for x in range(w):
                sharp_y[y * w + x] = 220 if ((x // 2 + y // 2) % 2 == 0) else 20
        luma_sharp, sharp_hi = evaluate_luma_metrics(bytes(sharp_y) + flat_uv, w, h)
        self.assertGreater(sharp_hi, 5000.0)
        self.assertGreater(luma_sharp, 50.0)


if __name__ == "__main__":
    unittest.main()

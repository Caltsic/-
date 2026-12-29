"""Unit tests for configuration, ISP alignment math, discovery, MP4 probing, and sharpness metrics."""

from __future__ import annotations

import struct
import tempfile
import unittest
from pathlib import Path

from tspi_cam.autofocus import evaluate_luma_metrics
from tspi_cam.config import (
    CameraConfig,
    ExposureConfig,
    FocusConfig,
    ISP_STEP,
    SENSOR_MAX_HEIGHT,
    SENSOR_MAX_WIDTH,
    compute_zoom_crop,
    fps_to_vblank,
    parse_resolution,
    resolve_focus_position,
    vblank_to_fps,
)
from tspi_cam.discovery import is_rkaiq_running
from tspi_cam.encoder import _allow_mpp_jpeg, _atomic_write, encode_nv12_frame, probe_mp4_info, record_hardware_video
from tspi_cam.exceptions import EncoderError


def _mp4_box(box_type: bytes, payload: bytes) -> bytes:
    return struct.pack(">I4s", 8 + len(payload), box_type) + payload


def _mp4_box64(box_type: bytes, payload: bytes) -> bytes:
    return struct.pack(">I4sQ", 1, box_type, 16 + len(payload)) + payload


def _build_synthetic_mp4(
    width: int, height: int, fps: int, frames: int, *, include_64bit_mdat: bool = False
) -> bytes:
    timescale = fps * 1000
    delta = 1000
    dur = frames * delta
    hdlr = b"\x00" * 8 + b"vide" + b"\x00" * 12
    tkhd = bytearray(84)
    struct.pack_into(">II", tkhd, 76, width << 16, height << 16)
    mdhd = bytearray(24)
    struct.pack_into(">II", mdhd, 12, timescale, dur)
    stts = struct.pack(">IIII", 0, 1, frames, delta)
    stbl = _mp4_box(b"stts", stts)
    minf = _mp4_box(b"stbl", stbl)
    mdia = _mp4_box(b"mdhd", bytes(mdhd)) + _mp4_box(b"hdlr", hdlr) + _mp4_box(b"minf", minf)
    trak = _mp4_box(b"tkhd", bytes(tkhd)) + _mp4_box(b"mdia", mdia)
    moov = _mp4_box(b"trak", trak)
    mdat = _mp4_box64(b"mdat", b"\x00" * 4096) if include_64bit_mdat else _mp4_box(b"mdat", b"\x00" * 256)
    return _mp4_box(b"ftyp", b"isom\x00\x00\x02\x00isom") + mdat + _mp4_box(b"moov", moov)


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
        for bad in ("invalid_mode", "0x0", "-100x200", "1920x-10"):
            with self.assertRaises(ValueError):
                parse_resolution(bad)
        with self.assertRaises(ValueError):
            parse_resolution((0, 1080))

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

    def test_zoom_and_roi_out_of_range_raises(self) -> None:
        with self.assertRaises(ValueError):
            compute_zoom_crop(0.5)
        with self.assertRaises(ValueError):
            compute_zoom_crop(10.0)
        with self.assertRaises(ValueError):
            compute_zoom_crop(roi=(0.5, 0.5, 0.0, 0.5))
        with self.assertRaises(ValueError):
            compute_zoom_crop(roi=(0.9, 0.9, 0.5, 0.5))

    def test_fps_vblank_roundtrip(self) -> None:
        vb30 = fps_to_vblank(30.0)
        self.assertEqual(vb30, 58)
        self.assertAlmostEqual(vblank_to_fps(vb30), 30.0, places=1)

        vb15 = fps_to_vblank(15.0)
        self.assertAlmostEqual(vblank_to_fps(vb15), 15.0, delta=0.2)

        vb5 = fps_to_vblank(5.0)
        self.assertAlmostEqual(vblank_to_fps(vb5), 5.0, delta=0.1)

    def test_focus_preset_resolution_and_deep_config_validation(self) -> None:
        self.assertEqual(resolve_focus_position("macro"), 860)
        self.assertEqual(resolve_focus_position("INFINITY"), 0)
        self.assertEqual(resolve_focus_position("420"), 420)
        self.assertIsNone(resolve_focus_position(None))
        with self.assertRaises(ValueError):
            resolve_focus_position(1500)
        with self.assertRaises(ValueError):
            resolve_focus_position("unknown_preset")

        orig = CameraConfig(
            width=1921,
            height=1081,
            image_format="jpg",
            zoom=2.0,
            focus=FocusConfig(position="macro"),
        )
        val = orig.validated()
        self.assertEqual((val.width, val.height), (1920, 1080))
        self.assertEqual(val.image_format, "jpeg")
        self.assertEqual(val.focus.position, 860)
        # Mutating original nested dataclasses must NOT mutate validated copy
        orig.focus.max_pos = 100
        orig.exposure.hflip = True
        self.assertNotEqual(val.focus.max_pos, 100)
        self.assertFalse(val.exposure.hflip)

        with self.assertRaises(ValueError):
            CameraConfig(jpeg_quality=101).validated()
        with self.assertRaises(ValueError):
            CameraConfig(fps=60.0).validated()
        with self.assertRaises(ValueError):
            CameraConfig(image_format="bmp").validated()  # type: ignore[arg-type]
        with self.assertRaises(ValueError):
            CameraConfig(lock_timeout_sec=-1.0).validated()
        with self.assertRaises(ValueError):
            CameraConfig(focus=FocusConfig(min_pos=500, max_pos=100)).validated()
        with self.assertRaises(ValueError):
            CameraConfig(focus=FocusConfig(coarse_step=0)).validated()
        with self.assertRaises(ValueError):
            CameraConfig(exposure=ExposureConfig(exposure=9999)).validated()

    def test_sharpness_metric_distinguishes_focus(self) -> None:
        w, h = 160, 120
        flat_y = bytes([120] * (w * h))
        flat_uv = bytes([128] * (w * h // 2))
        luma_flat, sharp_flat = evaluate_luma_metrics(flat_y + flat_uv, w, h)
        self.assertAlmostEqual(luma_flat, 120.0, delta=1.0)
        self.assertEqual(sharp_flat, 0.0)

        sharp_y = bytearray(w * h)
        for y in range(h):
            for x in range(w):
                sharp_y[y * w + x] = 220 if ((x // 2 + y // 2) % 2 == 0) else 20
        luma_sharp, sharp_hi = evaluate_luma_metrics(bytes(sharp_y) + flat_uv, w, h)
        self.assertGreater(sharp_hi, 5000.0)
        self.assertGreater(luma_sharp, 50.0)

    def test_proc_rkaiq_discovery(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p1 = Path(td) / "123"
            p1.mkdir()
            (p1 / "comm").write_text("systemd\n", encoding="utf-8")
            self.assertFalse(is_rkaiq_running(td))

            p2 = Path(td) / "456"
            p2.mkdir()
            (p2 / "comm").write_text("rkaiq_3A_server\n", encoding="utf-8")
            self.assertTrue(is_rkaiq_running(td))

    def test_mp4_probe_and_atomic_write_special_paths(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            mp4 = Path(td) / "my clip ! (1).mp4"
            _atomic_write(mp4, _build_synthetic_mp4(1280, 720, 15, 30, include_64bit_mdat=True))
            info = probe_mp4_info(mp4)
            self.assertEqual(info["width"], 1280)
            self.assertEqual(info["height"], 720)
            self.assertEqual(info["frame_count"], 30)
            self.assertAlmostEqual(info["duration_sec"], 2.0, delta=0.05)
            self.assertAlmostEqual(info["fps"], 15.0, delta=0.1)

    def test_preview_dimensions_preserve_post_rotation_aspect(self) -> None:
        from tspi_cam.camera import IMX415Camera

        self.assertEqual(IMX415Camera.compute_preview_dimensions(3840, 2160, 0, 1280), (1280, 720))
        self.assertEqual(IMX415Camera.compute_preview_dimensions(3840, 2160, 180, 1280), (1280, 720))
        self.assertEqual(IMX415Camera.compute_preview_dimensions(3840, 2160, 90, 1280), (720, 1280))
        self.assertEqual(IMX415Camera.compute_preview_dimensions(3840, 2160, 270, 1280), (720, 1280))
        self.assertIsNone(IMX415Camera.compute_preview_dimensions(1280, 720, 0, 1280))
        self.assertIsNone(IMX415Camera.compute_preview_dimensions(1280, 720, 90, 1280))

    def test_record_hardware_video_rejects_unsafe_device(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            # Should reject metacharacter injection before spawning anything (even when gst exists)
            from unittest import mock

            with mock.patch("tspi_cam.encoder.shutil.which", return_value="/usr/bin/gst-launch-1.0"):
                with self.assertRaises(EncoderError):
                    record_hardware_video("/dev/video42 ! fakesink", Path(td) / "a.mp4", 640, 480, 15, 1.0)

    def test_allow_mpp_jpeg_defaults_off_and_sub_pipeline_skips_mpp(self) -> None:
        import os
        from unittest import mock

        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("TSPI_CAM_ALLOW_MPP_JPEG", None)
            self.assertFalse(_allow_mpp_jpeg())

            # Subprocess fallback MUST NOT invoke mppjpegenc even if installed, unless opted in;
            # and rotated downscale must scale BEFORE videoflip to pre-rotation dimensions.
            seen_pipelines: list[list[str]] = []

            def fake_run(pipeline: list[str], timeout_sec: float) -> tuple[int, str, str]:
                seen_pipelines.append(pipeline)
                out_arg = [tok for tok in pipeline if tok.startswith("location=")][-1]
                Path(out_arg.split("=", 1)[1]).write_bytes(b"\xff\xd8\xff\xd9")
                return 0, "", ""

            nv12 = bytes(32 * 16 * 3 // 2)
            with (
                mock.patch("tspi_cam.encoder._encode_nv12_via_gi", return_value=None),
                mock.patch("tspi_cam.encoder.shutil.which", return_value="/usr/bin/gst-launch-1.0"),
                mock.patch("tspi_cam.encoder._has_gst_element", return_value=True),
                mock.patch("tspi_cam.encoder._run_gst_subprocess", side_effect=fake_run),
            ):
                out = encode_nv12_frame(
                    nv12,
                    32,
                    16,
                    32,
                    output_format="jpeg",
                    rotation=90,
                    target_width=8,
                    target_height=16,
                )
            self.assertEqual(out, b"\xff\xd8\xff\xd9")
            self.assertEqual(len(seen_pipelines), 1)
            pipe = seen_pipelines[0]
            self.assertNotIn("mppjpegenc", pipe)
            self.assertIn("jpegenc", pipe)
            # Pre-rotation downscale: (target_height=16, target_width=8) before videoflip
            self.assertIn("video/x-raw,width=16,height=8", pipe)
            self.assertLess(pipe.index("videoscale"), pipe.index("videoflip"))

        with mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": "1"}):
            self.assertTrue(_allow_mpp_jpeg())
        with mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": "0"}):
            self.assertFalse(_allow_mpp_jpeg())


if __name__ == "__main__":
    unittest.main()

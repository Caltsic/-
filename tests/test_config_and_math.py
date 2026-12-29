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
    get_default_rotation,
    parse_resolution,
    resolve_focus_position,
    set_default_rotation,
    vblank_to_fps,
)
from tspi_cam.lock import _describe_lock_holder
from tspi_cam.discovery import is_rkaiq_running
from tspi_cam.encoder import (
    _allow_mpp_jpeg,
    _atomic_write,
    _encode_nv12_via_gi,
    encode_nv12_frame,
    probe_mp4_info,
    record_hardware_video,
)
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

        # Non-finite floats (NaN/Inf) and non-integer/bool numeric values must raise ValueError
        for bad_val in (float("nan"), float("inf"), float("-inf")):
            with self.assertRaises(ValueError):
                compute_zoom_crop(bad_val)
            with self.assertRaises(ValueError):
                fps_to_vblank(bad_val)
            with self.assertRaises(ValueError):
                CameraConfig(lock_timeout_sec=bad_val).validated()
            with self.assertRaises(ValueError):
                CameraConfig(exposure=ExposureConfig(ae_stable_delta=bad_val)).validated()
            with self.assertRaises(ValueError):
                CameraConfig(crop_roi=(bad_val, 0.0, 0.5, 0.5)).validated()
            with self.assertRaises(ValueError):
                ExposureConfig(exposure=bad_val).validated()  # type: ignore[arg-type]

        for bad_res in ([True, True], [None, 720], (1920.5, 1080)):
            with self.assertRaises(ValueError):
                parse_resolution(bad_res)  # type: ignore[arg-type]
        with self.assertRaises(ValueError):
            ExposureConfig(analogue_gain=True).validated()
        with self.assertRaises(ValueError):
            FocusConfig(min_pos=True).validated()

    def test_camera_config_from_mapping_strict_and_lenient(self) -> None:
        base = CameraConfig(
            width=1280,
            height=720,
            zoom=2.0,
            crop_roi=(0.1, 0.1, 0.5, 0.5),
            rotation=90,
            focus=FocusConfig(mode="manual", position=860),
            exposure=ExposureConfig(auto=False, exposure=500, analogue_gain=40),
        ).validated()
        # Lenient mode inherits omitted keys from base
        cfg_lenient = CameraConfig.from_mapping(
            {"zoom": None, "fps": None, "rotation": None, "focus_mode": None, "focus_pos": "macro"},
            base=base,
            strict=False,
        )
        self.assertEqual((cfg_lenient.width, cfg_lenient.height), (1280, 720))
        self.assertEqual(cfg_lenient.zoom, 2.0)
        self.assertEqual(cfg_lenient.rotation, 90)
        self.assertEqual(cfg_lenient.focus.mode, "manual")
        self.assertEqual(cfg_lenient.focus.position, 860)

        # Explicit None on nullable fields MUST clear base values (never hijack auto -> manual or leak ROI/AE)
        cfg_cleared = CameraConfig.from_mapping(
            {
                "focus_mode": "auto",
                "focus_pos": None,
                "crop_roi": None,
                "zoom": 1.0,
                "auto_exposure": True,
                "exposure": None,
                "analogue_gain": None,
            },
            base=base,
            strict=False,
        )
        self.assertEqual(cfg_cleared.focus.mode, "auto")
        self.assertIsNone(cfg_cleared.focus.position)
        self.assertIsNone(cfg_cleared.crop_roi)
        self.assertTrue(cfg_cleared.exposure.auto)
        self.assertIsNone(cfg_cleared.exposure.exposure)
        self.assertIsNone(cfg_cleared.exposure.analogue_gain)

        # Explicit focus_mode="auto" or "off" without focus_pos must not inherit stale base manual position
        for mode in ("auto", "off"):
            cfg_mode = CameraConfig.from_mapping({"focus_mode": mode}, base=base, strict=False)
            self.assertEqual(cfg_mode.focus.mode, mode)
            self.assertIsNone(cfg_mode.focus.position)

        # Strict mode rejects explicit None on numeric/enum fields, non-int floats, NaN, and half width/height
        for bad in (
            {"zoom": None},
            {"fps": float("nan")},
            {"rotation": 90.5},
            {"rotation": True},
            {"width": 1280},
            {"image_format": 123},
            {"crop_roi": [0.0, 0.0, float("inf"), 0.5]},
        ):
            with self.assertRaises(ValueError, msg=f"Expected ValueError for {bad!r}"):
                CameraConfig.from_mapping(bad, strict=True)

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
                for bad_dur in (True, None, float("nan"), float("inf"), 0.0):
                    with self.assertRaises(ValueError):
                        record_hardware_video("/dev/video42", Path(td) / "a.mp4", 640, 480, 15, bad_dur)  # type: ignore[arg-type]
                for bad_br in (True, float("inf"), 0):
                    with self.assertRaises(ValueError):
                        record_hardware_video("/dev/video42", Path(td) / "a.mp4", 640, 480, 15, 1.0, bitrate_kbps=bad_br)  # type: ignore[arg-type]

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

    def test_encoder_target_validation_upscale_optin_and_quality_clamping(self) -> None:
        import os
        from unittest import mock

        nv12 = bytes(32 * 16 * 3 // 2)
        for bad_w, bad_h in ((640, None), (None, 480), (0, 16), (16, -8), (True, 16)):
            with self.assertRaises(ValueError):
                encode_nv12_frame(nv12, 32, 16, 32, target_width=bad_w, target_height=bad_h)  # type: ignore[arg-type]

        seen: list[list[str]] = []

        def fake_run(pipeline: list[str], timeout_sec: float) -> tuple[int, str, str]:
            seen.append(pipeline)
            out_arg = [tok for tok in pipeline if tok.startswith("location=")][-1]
            Path(out_arg.split("=", 1)[1]).write_bytes(b"\xff\xd8\xff\xd9")
            return 0, "", ""

        with (
            mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": "0"}),
            mock.patch("tspi_cam.encoder._encode_nv12_via_gi", return_value=None),
            mock.patch("tspi_cam.encoder.shutil.which", return_value="/usr/bin/gst-launch-1.0"),
            mock.patch("tspi_cam.encoder._has_gst_element", return_value=True),
            mock.patch("tspi_cam.encoder._run_gst_subprocess", side_effect=fake_run),
        ):
            # Upscale with rotation=90: flip BEFORE videoscale using post-rotation dims (64x128); clamp quality
            encode_nv12_frame(
                nv12, 32, 16, 32, jpeg_quality=150, rotation=90, target_width=64, target_height=128
            )
            encode_nv12_frame(nv12, 32, 16, 32, jpeg_quality=0)

        p_up = seen[0]
        self.assertLess(p_up.index("videoflip"), p_up.index("videoscale"))
        self.assertIn("video/x-raw,width=64,height=128", p_up)
        self.assertIn("quality=100", p_up)
        self.assertIn("quality=1", seen[1])

        # Explicit opt-in uses mppjpegenc in subprocess fallback
        seen.clear()
        with (
            mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": "1"}),
            mock.patch("tspi_cam.encoder._encode_nv12_via_gi", return_value=None),
            mock.patch("tspi_cam.encoder.shutil.which", return_value="/usr/bin/gst-launch-1.0"),
            mock.patch("tspi_cam.encoder._has_gst_element", return_value=True),
            mock.patch("tspi_cam.encoder._run_gst_subprocess", side_effect=fake_run),
        ):
            encode_nv12_frame(nv12, 32, 16, 32, rotation=90, target_width=8, target_height=16)
        self.assertIn("mppjpegenc", seen[0])
        self.assertIn("rotation=90", seen[0])
        self.assertIn("width=8", seen[0])
        self.assertIn("height=16", seen[0])

    def test_encode_nv12_via_gi_mocked_ordering_optin_and_missing_scale_fallback(self) -> None:
        import os
        from unittest import mock

        class _FakeProp:
            def __init__(self, name: str) -> None:
                self.name = name

        class _FakeElement:
            def __init__(self, kind: str, name: str) -> None:
                self.kind = kind
                self.name = name
                self.props: dict[str, object] = {}

            def set_property(self, k: str, v: object) -> None:
                self.props[k] = v

            def list_properties(self) -> list[_FakeProp]:
                return [_FakeProp(n) for n in ("q-factor", "rotation", "width", "height")]

            def link(self, _other: object) -> bool:
                return True

            def emit(self, sig: str, *_args: object) -> object:
                if sig == "push-buffer":
                    return "OK"
                if sig == "try-pull-sample":
                    return _FakeSample()
                return None

        class _FakeInfo:
            data = b"\xff\xd8GI\xff\xd9"

        class _FakeBuf:
            def map(self, _flags: object) -> tuple[bool, _FakeInfo]:
                return True, _FakeInfo()

            def unmap(self, _info: object) -> None:
                pass

        class _FakeSample:
            def get_buffer(self) -> _FakeBuf:
                return _FakeBuf()

        def make_fake_gst(missing_kinds: set[str] | None = None):
            missing = missing_kinds or set()
            recorded_chains: list[list[_FakeElement]] = []

            class _FakePipeline:
                def __init__(self) -> None:
                    self.elems: list[_FakeElement] = []
                    recorded_chains.append(self.elems)

                def add(self, el: _FakeElement) -> None:
                    self.elems.append(el)

                def set_state(self, _st: object) -> str:
                    return "SUCCESS"

            class _FakeGst:
                SECOND = 1_000_000_000

                class Format:
                    TIME = "TIME"

                class State:
                    PLAYING = "PLAYING"
                    NULL = "NULL"

                class StateChangeReturn:
                    FAILURE = "FAILURE"

                class FlowReturn:
                    OK = "OK"

                class MapFlags:
                    READ = 1

                class Pipeline:
                    @staticmethod
                    def new(_name: str) -> _FakePipeline:
                        return _FakePipeline()

                class ElementFactory:
                    @staticmethod
                    def make(kind: str, name: str) -> _FakeElement | None:
                        if kind in missing:
                            return None
                        return _FakeElement(kind, name)

                class Caps:
                    @staticmethod
                    def from_string(s: str) -> str:
                        return s

                class Buffer:
                    @staticmethod
                    def new_wrapped(b: bytes) -> bytes:
                        return b

            return _FakeGst, recorded_chains

        nv12 = bytes(32 * 16 * 3 // 2)

        # 1) Default opts out of mppjpegenc; downscale rot=270 puts videoscale(pre_w=16,pre_h=8) before videoflip
        gst1, chains1 = make_fake_gst()
        with (
            mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": ""}),
            mock.patch("tspi_cam.encoder._get_gi_gst", return_value=gst1),
            mock.patch("tspi_cam.encoder._has_gst_element", return_value=True),
        ):
            out = _encode_nv12_via_gi(nv12, 32, 16, "jpeg", 88, 270, target_width=8, target_height=16)
        self.assertEqual(out, b"\xff\xd8GI\xff\xd9")
        kinds1 = [e.kind for e in chains1[0]]
        self.assertNotIn("mppjpegenc", kinds1)
        self.assertLess(kinds1.index("videoscale"), kinds1.index("videoflip"))
        scaps1 = next(e for e in chains1[0] if e.kind == "capsfilter")
        self.assertEqual(scaps1.props["caps"], "video/x-raw,width=16,height=8")

        # 2) Upscale rot=90 puts videoflip BEFORE videoscale(64x128)
        gst2, chains2 = make_fake_gst()
        with (
            mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": ""}),
            mock.patch("tspi_cam.encoder._get_gi_gst", return_value=gst2),
        ):
            out2 = _encode_nv12_via_gi(nv12, 32, 16, "jpeg", 88, 90, target_width=64, target_height=128)
        self.assertEqual(out2, b"\xff\xd8GI\xff\xd9")
        kinds2 = [e.kind for e in chains2[0]]
        self.assertLess(kinds2.index("videoflip"), kinds2.index("videoscale"))
        scaps2 = next(e for e in chains2[0] if e.kind == "capsfilter")
        self.assertEqual(scaps2.props["caps"], "video/x-raw,width=64,height=128")

        # 3) Missing videoscale MUST NOT silently return unscaled JPEG (must return None to fall back)
        gst3, _ = make_fake_gst(missing_kinds={"videoscale"})
        with (
            mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": ""}),
            mock.patch("tspi_cam.encoder._get_gi_gst", return_value=gst3),
        ):
            self.assertIsNone(_encode_nv12_via_gi(nv12, 32, 16, "jpeg", 88, 0, target_width=16, target_height=8))

        # 4) Explicit opt-in selects mppjpegenc first
        gst4, chains4 = make_fake_gst()
        with (
            mock.patch.dict(os.environ, {"TSPI_CAM_ALLOW_MPP_JPEG": "1"}),
            mock.patch("tspi_cam.encoder._get_gi_gst", return_value=gst4),
            mock.patch("tspi_cam.encoder._has_gst_element", return_value=True),
        ):
            out4 = _encode_nv12_via_gi(nv12, 32, 16, "jpeg", 85, 0)
        self.assertEqual(out4, b"\xff\xd8GI\xff\xd9")
        self.assertIn("mppjpegenc", [e.kind for e in chains4[0]])

    def test_inline_preview_quality_ladder_and_zero_cap(self) -> None:
        from unittest import mock

        from tspi_cam.camera import IMX415Camera
        from tspi_cam.v4l2_native import RawFrame

        class _FakeTopo:
            sensor_i2c_id = "5-0037"
            vcm_addr = None

        class _FakeStream:
            is_open = True

        def _run_snap(width: int, height: int, qual: int, max_inline: int, preview_sizes: dict[int, int]):
            cam = IMX415Camera(CameraConfig(width=width, height=height, jpeg_quality=qual, focus=FocusConfig(mode="off")))
            cam._stream = _FakeStream()  # type: ignore[assignment]
            cam.topology = _FakeTopo()  # type: ignore[assignment]
            frame = RawFrame(bytes(width * height * 3 // 2), width, height, width, 1, 1.0)
            tried_q: list[int] = []

            def fake_preview(_fr, rotation=0, max_width=1280, quality=78):
                tried_q.append(quality)
                return b"x" * preview_sizes[quality]

            with (
                mock.patch.object(cam, "_ensure_stream_config"),
                mock.patch.object(cam, "_ensure_subdev_settings"),
                mock.patch.object(cam, "_warmup_ae", return_value=(1, frame)),
                mock.patch("tspi_cam.camera.evaluate_luma_metrics", return_value=(100.0, 500.0)),
                mock.patch("tspi_cam.camera.encode_nv12_frame", return_value=b"F" * 300_000),
                mock.patch.object(IMX415Camera, "_encode_inline_preview", side_effect=fake_preview),
                mock.patch("tspi_cam.camera.read_sensor_runtime_status", return_value="active"),
            ):
                res = cam.snap(include_base64=True, max_inline_bytes=max_inline, inline_max_width=1280)
            return res, tried_q

        # 1) max_inline_bytes <= 0 skips preview encoding completely
        r0, q0 = _run_snap(3840, 2160, 90, 0, {78: 10, 60: 10, 45: 10})
        self.assertEqual(q0, [])
        self.assertEqual(r0.inline_image_mode, "omitted_too_large")
        self.assertIsNone(r0.base64_data)

        # 2) Quality ladder steps from 78 -> 60 when 78 exceeds cap
        r1, q1 = _run_snap(3840, 2160, 90, 150_000, {78: 165_000, 60: 110_000, 45: 70_000})
        self.assertEqual(q1, [78, 60])
        self.assertEqual(r1.inline_image_mode, "preview_downscaled")
        self.assertEqual(r1.inline_image_bytes, 110_000)

        # 3) Same-dimension JPEG skips q >= qual (78 skipped when qual=75)
        r2, q2 = _run_snap(1280, 720, 75, 150_000, {78: 250_000, 60: 140_000, 45: 90_000})
        self.assertEqual(q2, [60])
        self.assertEqual(r2.inline_image_mode, "preview_downscaled")

        # 4) All candidates too large -> omitted_too_large
        r3, q3 = _run_snap(3840, 2160, 90, 50_000, {78: 160_000, 60: 110_000, 45: 80_000})
        self.assertEqual(q3, [78, 60, 45])
        self.assertEqual(r3.inline_image_mode, "omitted_too_large")
        self.assertIsNone(r3.base64_data)

    def test_default_rotation_config_and_env_precedence(self) -> None:
        import json
        import os
        from unittest import mock

        with tempfile.TemporaryDirectory() as td:
            cfg_file = Path(td) / "tspi-cam" / "config.json"
            with mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": td}, clear=False):
                os.environ.pop("TSPI_CAM_DEFAULT_ROTATION", None)
                with mock.patch("tspi_cam.config.SYSTEM_CONFIG_PATH", Path(td) / "no_sys.json"):
                    self.assertEqual(get_default_rotation(), 0)
                    # Preserve arbitrary existing keys when updating default_rotation
                    cfg_file.parent.mkdir(parents=True, exist_ok=True)
                    cfg_file.write_text(json.dumps({"note": "keep"}), encoding="utf-8")
                    saved = set_default_rotation(90)
                    self.assertEqual(saved, cfg_file)
                    data = json.loads(cfg_file.read_text(encoding="utf-8"))
                    self.assertEqual(data["note"], "keep")
                    self.assertEqual(data["default_rotation"], 90)
                    self.assertEqual(get_default_rotation(), 90)

                    # Env var overrides saved config file
                    with mock.patch.dict(os.environ, {"TSPI_CAM_DEFAULT_ROTATION": "270"}):
                        self.assertEqual(get_default_rotation(), 270)

                    # Invalid rotation raises ValueError
                    for bad in (45, -90, True):
                        with self.assertRaises(ValueError):
                            set_default_rotation(bad)  # type: ignore[arg-type]

                    # Corrupt non-UTF-8 config bytes must not crash get/set_default_rotation
                    cfg_file.write_bytes(b"\xff\xfe\x00invalid-utf8")
                    self.assertEqual(get_default_rotation(), 0)
                    set_default_rotation(180)
                    self.assertEqual(get_default_rotation(), 180)

    def test_lock_holder_description_reads_proc_cmdline(self) -> None:
        from unittest import mock

        with tempfile.TemporaryDirectory() as td:
            pdir = Path(td) / "16447"
            pdir.mkdir()
            (pdir / "cmdline").write_bytes(b"python3\x00/usr/local/bin/tspi-cam-console\x00--port\x008080\x00")
            (pdir / "comm").write_text("python3\n", encoding="utf-8")

            pdir2 = Path(td) / "999"
            pdir2.mkdir()
            (pdir2 / "cmdline").write_bytes(b"python3\x00-u\x00-B\x00-W\x00ignore\x00-m\x00tspi_cam.cli\x00")

            pdir3 = Path(td) / "1001"
            pdir3.mkdir()
            (pdir3 / "cmdline").write_bytes(b"python3\x00-u\x00/usr/local/bin/tspi-cam-console\x00")

            orig_path = Path

            def fake_path(arg):
                if str(arg) == "/proc":
                    return orig_path(td)
                return orig_path(arg)

            with mock.patch("tspi_cam.lock.Path", side_effect=fake_path):
                self.assertEqual(_describe_lock_holder("16447"), "pid 16447 (tspi-cam-console)")
                self.assertEqual(_describe_lock_holder("999"), "pid 999 (tspi_cam.cli)")
                self.assertEqual(_describe_lock_holder("1001"), "pid 1001 (tspi-cam-console)")
                self.assertEqual(_describe_lock_holder("40404"), "pid 40404")
                self.assertEqual(_describe_lock_holder("\u0661\u0662"), "pid \u0661\u0662")
                self.assertEqual(_describe_lock_holder(""), "")


if __name__ == "__main__":
    unittest.main()

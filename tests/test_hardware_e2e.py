"""Real-hardware end-to-end integration tests for TaishanPi RK3576 + IMX415 + VCM 0x0c."""

from __future__ import annotations

import base64
import json
import math
import os
import signal
import socket
import stat
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

from tspi_cam import CameraConfig, CameraDaemon, DaemonClient, DaemonError, FocusConfig, IMX415Camera
from tspi_cam.discovery import read_sensor_runtime_status
from tspi_cam.encoder import probe_mp4_info
from tspi_cam.vcm import DW9714VCM

HAS_HARDWARE = Path("/dev/video-camera0").exists() or os.environ.get("TSPI_CAM_HARDWARE_TEST") == "1"


def _jpeg_dimensions(data: bytes) -> tuple[int, int]:
    """Parse JPEG SOF marker to extract actual encoded (width, height)."""
    if not data.startswith(b"\xff\xd8"):
        raise AssertionError("Not a JPEG stream")
    i = 2
    while i + 4 < len(data):
        if data[i] != 0xFF:
            i += 1
            continue
        while i < len(data) and data[i] == 0xFF:
            i += 1
        if i >= len(data):
            break
        marker = data[i]
        i += 1
        if marker in (0xD8, 0xD9, 0x01) or (0xD0 <= marker <= 0xD7):
            continue
        if i + 2 > len(data):
            break
        seg_len = struct.unpack(">H", data[i : i + 2])[0]
        if marker in (0xC0, 0xC1, 0xC2) and i + 7 <= len(data):
            h, w = struct.unpack(">HH", data[i + 3 : i + 7])
            return int(w), int(h)
        i += seg_len
    raise AssertionError("JPEG SOF marker not found")


def _read_vcm_hw_state() -> tuple[int, bool]:
    """Read live DW9714 I2C state directly from hardware without changing its state."""
    with DW9714VCM(bus=5, addr=0x0C, power_down_on_close=False) as vcm:
        st = vcm.read_state()
        return st.position, st.moving


def _gray_sample_stats(raw: bytes) -> tuple[int, int, float, float]:
    """Compute (min, max, mean, std) over ~10k evenly sampled GRAY8 pixels."""
    if not raw:
        return 0, 0, 0.0, 0.0
    step = max(1, len(raw) // 10000)
    pts = raw[::step]
    mn = min(pts)
    mx = max(pts)
    mean = sum(pts) / len(pts)
    std = math.sqrt(sum((p - mean) ** 2 for p in pts) / len(pts))
    return int(mn), int(mx), float(mean), float(std)


def _decode_image_stats(data: bytes, fmt: str = "jpeg") -> tuple[int, int, int, int, float, float]:
    """Decode JPEG/PNG via GStreamer and return (width, height, min, max, mean, std).

    Raises AssertionError if the compressed stream is corrupt/undecodable (e.g. RK3576
    mppjpegenc broken entropy streams that have valid headers yet fail jpegdec).
    """
    import gi  # type: ignore

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst  # type: ignore

    Gst.init(None)
    decoder = "pngdec" if fmt == "png" else "jpegdec"
    pipe = Gst.parse_launch(
        f"appsrc name=s format=time ! {decoder} ! videoconvert ! video/x-raw,format=GRAY8 ! appsink name=k sync=false"
    )
    try:
        src = pipe.get_by_name("s")
        sink = pipe.get_by_name("k")
        if pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise AssertionError(f"Failed to start {decoder} verification pipeline")
        src.emit("push-buffer", Gst.Buffer.new_wrapped(data))
        src.emit("end-of-stream")
        sample = sink.emit("try-pull-sample", 8 * Gst.SECOND)
        if sample is None:
            raise AssertionError(f"{decoder} failed to decode {fmt} payload ({len(data)} bytes)")
        caps = sample.get_caps().get_structure(0)
        ok_w, w = caps.get_int("width")
        ok_h, h = caps.get_int("height")
        if not (ok_w and ok_h):
            raise AssertionError(f"Decoded {fmt} sample missing width/height caps")
        buf = sample.get_buffer()
        ok_m, info = buf.map(Gst.MapFlags.READ)
        if not ok_m:
            raise AssertionError(f"Failed to map decoded {fmt} buffer")
        try:
            mn, mx, mean, std = _gray_sample_stats(bytes(info.data))
        finally:
            buf.unmap(info)
        return int(w), int(h), mn, mx, mean, std
    finally:
        pipe.set_state(Gst.State.NULL)


def _decode_mp4_frame_stats(mp4_path: Path) -> tuple[int, int, int, int, float, float]:
    """Decode the first video frame from an MP4 file and return (w, h, min, max, mean, std)."""
    import gi  # type: ignore

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst  # type: ignore

    Gst.init(None)
    pipe = Gst.parse_launch(
        "filesrc name=src ! decodebin ! videoconvert ! video/x-raw,format=GRAY8 ! appsink name=k sync=false max-buffers=1"
    )
    try:
        src = pipe.get_by_name("src")
        sink = pipe.get_by_name("k")
        src.set_property("location", str(mp4_path))
        if pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise AssertionError(f"Failed to start MP4 decode pipeline for {mp4_path}")
        sample = sink.emit("try-pull-sample", 10 * Gst.SECOND)
        if sample is None:
            raise AssertionError(f"Failed to decode any video frame from {mp4_path}")
        caps = sample.get_caps().get_structure(0)
        ok_w, w = caps.get_int("width")
        ok_h, h = caps.get_int("height")
        if not (ok_w and ok_h):
            raise AssertionError("Decoded MP4 sample missing width/height caps")
        buf = sample.get_buffer()
        ok_m, info = buf.map(Gst.MapFlags.READ)
        if not ok_m:
            raise AssertionError("Failed to map decoded MP4 frame buffer")
        try:
            mn, mx, mean, std = _gray_sample_stats(bytes(info.data))
        finally:
            buf.unmap(info)
        return int(w), int(h), mn, mx, mean, std
    finally:
        pipe.set_state(Gst.State.NULL)


@unittest.skipUnless(HAS_HARDWARE, "Requires RK3576 board with IMX415 MIPI-CSI camera")
class TestHardwareE2E(unittest.TestCase):
    def _assert_decoded_image_valid(
        self,
        data: bytes,
        expected_size: tuple[int, int],
        *,
        fmt: str = "jpeg",
        label: str = "image",
    ) -> None:
        w, h, mn, mx, mean, std = _decode_image_stats(data, fmt=fmt)
        self.assertEqual((w, h), expected_size, msg=f"{label}: decoded size {(w, h)} != {expected_size}")
        self.assertGreater(mx, mn, msg=f"{label}: decoded frame is flat constant gray (min=max={mn})")
        if mean >= 10.0:
            self.assertGreaterEqual(
                mx - mn,
                8,
                msg=f"{label}: suspiciously flat dynamic range (min={mn}, max={mx}, mean={mean:.1f}, std={std:.2f})",
            )
            self.assertGreaterEqual(
                std,
                1.0,
                msg=f"{label}: suspiciously low pixel variance (std={std:.2f}, mean={mean:.1f})",
            )

    def test_01_status_and_idle_power(self) -> None:
        st = IMX415Camera.hardware_status()
        self.assertIn("imx415", st["topology"]["sensor_name"])
        self.assertEqual(st["topology"]["vcm_addr"], 0x0C)
        self.assertTrue(st["topology"]["rkaiq_running"])
        self.assertEqual(st["topology"]["runtime_status"], "suspended")
        self.assertTrue(st["low_power_idle"])
        self.assertIsNotNone(st["vcm_state"])
        self.assertTrue(st["vcm_state"]["power_down"])
        self.assertEqual(st["vcm_state"]["coil_state"], "powered_down")
        pos, moving = _read_vcm_hw_state()
        self.assertEqual(pos, 0)
        self.assertFalse(moving)

    def test_02_capture_1080p_fast_af_and_4k_and_hw_powerdown(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_") as td:
            p_1080 = Path(td) / "af_1080p.jpg"
            r1 = IMX415Camera.quick_capture(
                p_1080,
                CameraConfig(width=1920, height=1080, focus=FocusConfig(mode="auto")),
            )
            data1 = p_1080.read_bytes()
            self.assertTrue(data1.startswith(b"\xff\xd8") and data1.endswith(b"\xff\xd9"))
            self._assert_decoded_image_valid(data1, (1920, 1080), fmt="jpeg", label="1080p_af")
            self.assertGreater(r1.size_bytes, 5000)
            self.assertIsNotNone(r1.focus)
            assert r1.focus is not None
            # AF latency budget <= 1.5s in normal scenes (<= 1.85s if dim contrast forces >6 steps).
            # In dim high-gain light (luma < 60), RKISP 3DNR temporal decay lowers raw Tenengrad
            # by ~10-16% over the first second even with a stationary lens.
            cold_budget_ms = 1500.0 if r1.focus.get("steps_evaluated", 0) <= 6 else 1850.0
            self.assertLessEqual(r1.focus["elapsed_ms"], cold_budget_ms, msg=f"AF too slow: {r1.focus}")
            peak = r1.focus.get("peak_sharpness", r1.focus["sharpness"])
            min_ratio = 0.85 if r1.luma_mean >= 60.0 else (0.78 if r1.luma_mean >= 20.0 else 0.70)
            if peak > 20.0:
                self.assertGreaterEqual(
                    r1.sharpness,
                    peak * min_ratio,
                    msg=f"Final sharpness {r1.sharpness} below {min_ratio*100:.0f}% of peak {peak}: {r1.focus}",
                )
            self.assertEqual(r1.sensor_power_after, "suspended")
            self.assertTrue(r1.vcm_powered_down)
            pos, moving = _read_vcm_hw_state()
            self.assertEqual((pos, moving), (0, False))

            # Warm macro (860) -> AF must settle downward spring return without poisoning pos=0.
            # Full-stroke 860->0 spring return physically adds ~750ms before Stage 1 can sample cleanly.
            with IMX415Camera(
                CameraConfig(width=1920, height=1080, focus=FocusConfig(mode="manual", position="macro"))
            ) as cam:
                cam.set_focus("macro")
                warm_af = cam.autofocus()
                # Full-stroke 860->0 return adds ~750ms; low-light scenes with shallow contrast
                # modulation may require a full 0..900 sweep (>8 steps) before Stage 2.
                warm_budget_ms = 2300.0 if warm_af.steps_evaluated <= 8 else 3200.0
                self.assertLessEqual(warm_af.elapsed_ms, warm_budget_ms, msg=f"Warm macro->AF too slow: {warm_af}")
                warm_peak = warm_af.peak_sharpness or warm_af.sharpness
                warm_ratio = 0.85 if warm_af.luma_mean >= 60.0 else (0.78 if warm_af.luma_mean >= 20.0 else 0.70)
                if warm_peak > 20.0:
                    self.assertGreaterEqual(
                        warm_af.sharpness,
                        warm_peak * warm_ratio,
                        msg=f"Warm macro->AF sharpness {warm_af.sharpness} < {warm_ratio*100:.0f}% of peak {warm_peak}: {warm_af}",
                    )
                # Ensure warm AF reached comparable sharpness to cold AF on the same static scene
                if r1.sharpness > 50.0 and r1.luma_mean >= 20.0:
                    self.assertGreaterEqual(
                        warm_af.sharpness,
                        r1.sharpness * 0.80,
                        msg=f"Warm macro->AF degraded vs cold AF ({warm_af.sharpness} vs {r1.sharpness}): {warm_af}",
                    )
            time.sleep(0.08)
            self.assertEqual(read_sensor_runtime_status("5-0037"), "suspended")
            self.assertEqual(_read_vcm_hw_state(), (0, False))

            p_4k = Path(td) / "full_4k.jpg"
            r2 = IMX415Camera.quick_capture(
                p_4k,
                CameraConfig(width=3840, height=2160, focus=FocusConfig(mode="manual", position="infinity")),
            )
            self.assertEqual((r2.width, r2.height), (3840, 2160))
            self.assertGreater(r2.size_bytes, 20000)
            self._assert_decoded_image_valid(p_4k.read_bytes(), (3840, 2160), fmt="jpeg", label="4k_infinity")
            self.assertEqual(r2.sensor_power_after, "suspended")
            self.assertTrue(r2.vcm_powered_down)

    def test_03_zoom_png_rotation_and_metacharacter_paths(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_zoom_") as td:
            p_jpg = Path(td) / "my shot ! (1) ; test.jpg"
            r_jpg = IMX415Camera.quick_capture(
                p_jpg,
                CameraConfig(width=1280, height=720, focus=FocusConfig(mode="off")),
            )
            jpg_bytes = p_jpg.read_bytes()
            self.assertTrue(p_jpg.exists() and jpg_bytes.startswith(b"\xff\xd8"))
            self._assert_decoded_image_valid(jpg_bytes, (1280, 720), fmt="jpeg", label="720p_metachar")
            self.assertEqual(r_jpg.sensor_power_after, "suspended")

            p_zoom = Path(td) / "zoom 2x ! (90deg).png"
            res = IMX415Camera.quick_capture(
                p_zoom,
                CameraConfig(
                    width=1280,
                    height=720,
                    zoom=2.0,
                    zoom_center_x=0.5,
                    zoom_center_y=0.5,
                    rotation=90,
                    image_format="png",
                    focus=FocusConfig(mode="off"),
                ),
            )
            png_bytes = p_zoom.read_bytes()
            self.assertTrue(png_bytes.startswith(b"\x89PNG\r\n\x1a\n"))
            self._assert_decoded_image_valid(png_bytes, (720, 1280), fmt="png", label="zoom2x_rot90_png")
            self.assertEqual((res.width, res.height), (720, 1280))
            self.assertEqual(res.crop_rect["width"], 1920)
            self.assertEqual(res.sensor_power_after, "suspended")

    def test_04_hardware_video_fps_and_metacharacter_paths(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_vid_") as td:
            for target_fps in (15.0, 30.0):
                mp4 = Path(td) / f"my clip ! ({int(target_fps)}fps).mp4"
                res = IMX415Camera(
                    CameraConfig(
                        width=1280,
                        height=720,
                        fps=target_fps,
                        zoom=1.5,
                        focus=FocusConfig(mode="off"),
                    )
                ).record_video(mp4, duration_sec=2.0, codec="h264", bitrate_kbps=4000)
                raw = mp4.read_bytes()
                self.assertIn(b"ftyp", raw[:32])
                self.assertGreater(res.size_bytes, 20000)
                self.assertEqual(res.sensor_power_after, "suspended")
                self.assertTrue(res.vcm_powered_down)
                meta = probe_mp4_info(mp4)
                self.assertEqual((meta["width"], meta["height"]), (1280, 720))
                self.assertAlmostEqual(meta["fps"], target_fps, delta=1.5)
                self.assertAlmostEqual(meta["duration_sec"], 2.0, delta=0.35)
                vw, vh, vmn, vmx, vmean, vstd = _decode_mp4_frame_stats(mp4)
                self.assertEqual((vw, vh), (1280, 720))
                self.assertGreater(vmx, vmn, msg=f"MP4 {target_fps}fps decoded frame is flat")
                if vmean >= 10.0:
                    self.assertGreaterEqual(vstd, 1.0, msg=f"MP4 {target_fps}fps low variance std={vstd:.2f}")

    def test_05_warm_daemon_freshness_speed_resilience_and_auto_sleep(self) -> None:
        sock = f"/tmp/tspi-test-daemon-{os.getpid()}.sock"
        daemon = CameraDaemon(socket_path=sock, idle_timeout_sec=2.5)
        th = threading.Thread(target=daemon.serve_forever, daemon=True)
        th.start()
        try:
            client = DaemonClient(sock)
            for _ in range(30):
                if client.is_available():
                    break
                time.sleep(0.1)
            self.assertTrue(client.is_available())

            # Verify socket permissions are 0o660 (never world-writable 0o666)
            mode = stat.S_IMODE(Path(sock).stat().st_mode)
            self.assertEqual(mode, 0o660)

            # Verify a second daemon refuses to clobber the live socket
            with self.assertRaises(DaemonError):
                CameraDaemon(socket_path=sock).serve_forever()

            with tempfile.TemporaryDirectory(prefix="tspi_e2e_d_") as td:
                r1 = client.call(
                    "capture",
                    {
                        "output_path": str(Path(td) / "d1.jpg"),
                        "resolution": "1080p",
                        "zoom": 2.0,
                        "rotation": 90,
                        "focus_mode": "off",
                        "close_after": False,
                    },
                )
                self.assertEqual((r1["width"], r1["height"]), (1080, 1920))
                self.assertTrue(r1["vcm_powered_down"])

                # Next shot without zoom/rotation must NOT inherit zoom=2.0/rotation=90!
                r2 = client.call(
                    "capture",
                    {
                        "output_path": str(Path(td) / "d2.jpg"),
                        "resolution": "1080p",
                        "focus_mode": "keep",
                        "close_after": False,
                    },
                )
                self.assertEqual((r2["width"], r2["height"]), (1920, 1080))
                self.assertEqual(r2["zoom"], 1.0)

                # Pause 1.1s -> warm shot must be fast (<300ms) AND return a genuinely fresh frame!
                time.sleep(1.1)
                st_mid = client.call("status")
                self.assertGreaterEqual(st_mid["daemon"]["idle_seconds"], 0.9)

                t0 = time.monotonic()
                r3 = client.call(
                    "capture",
                    {
                        "output_path": str(Path(td) / "d3.jpg"),
                        "resolution": "1080p",
                        "focus_mode": "keep",
                        "close_after": False,
                    },
                )
                dt_ms = (time.monotonic() - t0) * 1000.0
                self.assertGreater(r3["size_bytes"], 2000)
                self.assertLess(dt_ms, 300.0, msg=f"Warm 1080p shot too slow: {dt_ms:.1f}ms")
                self.assertGreaterEqual(
                    r3["frame_sequence"] - r2["frame_sequence"],
                    15,
                    msg="Warm capture returned stale V4L2 ring-buffer frame!",
                )
                self.assertGreaterEqual(r3["frame_timestamp_sec"] - r2["frame_timestamp_sec"], 0.8)

                # Abrupt client disconnect must NOT crash daemon
                abrupt = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                abrupt.connect(sock)
                abrupt.sendall(b'{"method":"ping"}\n')
                abrupt.close()
                time.sleep(0.05)
                self.assertTrue(client.is_available())

            # Wait past idle_timeout while polling status (polling MUST NOT reset idle timer!)
            time.sleep(1.4)
            _ = client.call("status")
            time.sleep(1.6)
            st = client.call("status")
            self.assertFalse(st["daemon"]["camera_open"])
            self.assertEqual(st["topology"]["runtime_status"], "suspended")

            # Leave VCM energized externally, then verify daemon `close` STILL powers it down!
            with DW9714VCM(bus=5, addr=0x0C, power_down_on_close=False) as vcm:
                vcm.move(400, settle_ms=20)
            off_res = client.call("close")
            self.assertTrue(off_res["vcm_powered_down"])
            pos, moving = _read_vcm_hw_state()
            self.assertEqual((pos, moving), (0, False))

            client.call("shutdown")
        finally:
            th.join(timeout=5.0)

    def test_06_sigterm_video_leaves_zero_idle_power_and_no_orphans(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_sig_") as td:
            out_mp4 = Path(td) / "aborted.mp4"
            proc = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "tspi_cam.cli",
                    "--no-daemon",
                    "video",
                    "-o",
                    str(out_mp4),
                    "--duration",
                    "10",
                    "--res",
                    "720p",
                    "--af",
                    "off",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            try:
                # Wait until IMX415 becomes active (recording started)
                for _ in range(40):
                    if read_sensor_runtime_status("5-0037") == "active":
                        break
                    time.sleep(0.1)
                proc.send_signal(signal.SIGTERM)
                proc.wait(timeout=8.0)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=3.0)
                if proc.stdout is not None:
                    proc.stdout.close()
                if proc.stderr is not None:
                    proc.stderr.close()

            time.sleep(0.25)
            self.assertEqual(read_sensor_runtime_status("5-0037"), "suspended")
            pos, moving = _read_vcm_hw_state()
            self.assertEqual((pos, moving), (0, False))
            # No incomplete mp4 left behind on aborted recording
            self.assertFalse(out_mp4.exists())

    def test_07_cli_default_path_mcp_guard_and_clean_stdout(self) -> None:
        cli = subprocess.run(
            [sys.executable, "-m", "tspi_cam.cli", "--no-daemon", "selftest", "--json"],
            capture_output=True,
            text=True,
            timeout=60,
        )
        self.assertEqual(cli.returncode, 0, msg=cli.stderr + cli.stdout)
        # Must be pure valid JSON (no librga stdout pollution!)
        payload = json.loads(cli.stdout)
        self.assertTrue(payload["all_passed"])

        # Capture without -o and without --base64 must auto-save to default path
        cap = subprocess.run(
            [sys.executable, "-m", "tspi_cam.cli", "--no-daemon", "capture", "--res", "720p", "--af", "off", "--json"],
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(cap.returncode, 0, msg=cap.stderr + cap.stdout)
        cap_json = json.loads(cap.stdout)
        self.assertIsNotNone(cap_json["path"])
        auto_file = Path(cap_json["path"])
        self.assertTrue(auto_file.exists() and auto_file.stat().st_size > 2000)
        auto_file.unlink(missing_ok=True)

        # MCP stdio round-trip including 4K capture with inline payload guard
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_mcp_") as td:
            out_4k = str(Path(td) / "mcp_4k.jpg")
            reqs = "\n".join(
                [
                    json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}}),
                    json.dumps({"jsonrpc": "2.0", "id": 2, "method": "tools/list"}),
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": 3,
                            "method": "tools/call",
                            "params": {"name": "camera_status", "arguments": {}},
                        }
                    ),
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": 4,
                            "method": "tools/call",
                            "params": {
                                "name": "camera_capture",
                                "arguments": {
                                    "output_path": out_4k,
                                    "resolution": "4k",
                                    "rotation": 90,
                                    "focus_mode": "off",
                                    "return_image": True,
                                    "max_inline_bytes": 150000,
                                    "inline_max_width": 1280,
                                },
                            },
                        }
                    ),
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": 5,
                            "method": "tools/call",
                            "params": {
                                "name": "camera_focus",
                                "arguments": {"mode": "manual", "focus_pos": "macro", "keep_warm": True},
                            },
                        }
                    ),
                    json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "id": 6,
                            "method": "tools/call",
                            "params": {
                                "name": "camera_capture",
                                "arguments": {
                                    "output_path": str(Path(td) / "mcp_warm_macro.jpg"),
                                    "resolution": "720p",
                                    "zoom": 2.0,
                                    "focus_mode": "keep",
                                    "return_image": False,
                                    "keep_warm": False,
                                },
                            },
                        }
                    ),
                ]
            ) + "\n"
            mcp = subprocess.run(
                [sys.executable, "-m", "tspi_cam.cli", "mcp"],
                input=reqs,
                capture_output=True,
                text=True,
                timeout=30,
            )
            self.assertEqual(mcp.returncode, 0, msg=mcp.stderr)
            lines = [json.loads(line) for line in mcp.stdout.strip().splitlines() if line.strip()]
            self.assertEqual(len(lines), 6)
            self.assertEqual(lines[0]["result"]["serverInfo"]["name"], "tspi-imx415-cam")
            self.assertIn("instructions", lines[0]["result"])
            self.assertEqual(len(lines[1]["result"]["tools"]), 6)
            status_json = json.loads(lines[2]["result"]["content"][0]["text"])
            self.assertEqual(status_json["topology"]["runtime_status"], "suspended")
            self.assertTrue(status_json["low_power_idle"])
            self.assertTrue(status_json["vcm_state"]["power_down"])

            cap_blocks = lines[3]["result"]["content"]
            cap_meta = json.loads(cap_blocks[0]["text"])
            self.assertEqual((cap_meta["width"], cap_meta["height"]), (2160, 3840))
            self.assertEqual(cap_meta["sensor_power_after"], "suspended")
            self.assertEqual(cap_meta["inline_image_mode"], "preview_downscaled")
            self.assertTrue(Path(out_4k).exists())
            full_4k_bytes = Path(out_4k).read_bytes()
            self.assertEqual(_jpeg_dimensions(full_4k_bytes), (2160, 3840))
            self._assert_decoded_image_valid(full_4k_bytes, (2160, 3840), fmt="jpeg", label="mcp_4k_rot90")
            self.assertLessEqual(cap_meta["inline_image_bytes"], 150000)
            # Decoded inline preview MUST preserve 9:16 portrait aspect (720x1280), never squashed!
            preview_bytes = base64.b64decode(cap_blocks[1]["data"])
            self.assertEqual(_jpeg_dimensions(preview_bytes), (720, 1280))
            self._assert_decoded_image_valid(preview_bytes, (720, 1280), fmt="jpeg", label="mcp_4k_rot90_preview")

            # In-process MCP warm session: camera_focus(macro, keep_warm=True) -> camera_capture(keep, keep_warm=False)
            foc_meta = json.loads(lines[4]["result"]["content"][0]["text"])
            self.assertEqual(foc_meta["position"], 860)
            self.assertTrue(foc_meta["warm_session"])
            warm_cap = json.loads(lines[5]["result"]["content"][0]["text"])
            self.assertEqual(warm_cap["focus"]["position"], 860)
            self.assertEqual(warm_cap["sensor_power_after"], "suspended")
            self.assertTrue(warm_cap["vcm_powered_down"])
            self._assert_decoded_image_valid(
                Path(warm_cap["path"]).read_bytes(), (1280, 720), fmt="jpeg", label="mcp_warm_macro_zoom2x"
            )
            self.assertEqual(read_sensor_runtime_status("5-0037"), "suspended")
            self.assertEqual(_read_vcm_hw_state(), (0, False))


if __name__ == "__main__":
    unittest.main()

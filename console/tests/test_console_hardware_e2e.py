"""Real-hardware E2E verification for the optional decoupled camera console on RK3576."""

from __future__ import annotations

import http.client
import json
import math
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path

from tspi_cam import DW9714VCM
from tspi_cam.discovery import read_sensor_runtime_status
from tspi_cam_console import create_console_server

HAS_HARDWARE = Path("/dev/video-camera0").exists() or os.environ.get("TSPI_CAM_HARDWARE_TEST") == "1"


def _read_vcm_hw_state() -> tuple[int, bool]:
    with DW9714VCM(bus=5, addr=0x0C, power_down_on_close=False) as vcm:
        st = vcm.read_state()
        return st.position, st.moving


def _parse_multipart_boundary(content_type: str) -> bytes:
    """Extract the RFC 2046 boundary delimiter (`--<boundary>\\r\\n`) from Content-Type."""
    for part in content_type.split(";")[1:]:
        part = part.strip()
        if part.lower().startswith("boundary="):
            raw = part.split("=", 1)[1].strip().strip('"')
            if not raw:
                break
            token = raw if raw.startswith("--") else f"--{raw}"
            return (token + "\r\n").encode("ascii")
    raise AssertionError(f"Missing multipart boundary in Content-Type: {content_type!r}")


def _extract_first_mjpeg_frame(buf: bytes, marker: bytes) -> bytes:
    """Parse HTTP multipart/x-mixed-replace framing (boundary, headers, exact Content-Length)."""
    start = buf.find(marker)
    if start < 0:
        raise AssertionError(f"MJPEG multipart boundary {marker!r} not found")
    hdr_start = start + len(marker)
    hdr_end = buf.find(b"\r\n\r\n", hdr_start)
    if hdr_end < 0:
        raise AssertionError("Incomplete MJPEG part headers")
    headers: dict[str, str] = {}
    for line in buf[hdr_start:hdr_end].decode("ascii", errors="strict").split("\r\n"):
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    if "image/jpeg" not in headers.get("content-type", "").lower():
        raise AssertionError(f"Unexpected MJPEG part Content-Type: {headers!r}")
    if "content-length" not in headers:
        raise AssertionError(f"Missing Content-Length header in MJPEG part: {headers!r}")
    clen = int(headers["content-length"])
    if clen <= 0:
        raise AssertionError(f"Invalid Content-Length: {clen}")
    body_start = hdr_end + 4
    body_end = body_start + clen
    if len(buf) < body_end:
        raise AssertionError(f"Truncated MJPEG body: have {len(buf) - body_start}, expected {clen}")
    payload = buf[body_start:body_end]
    if not (payload.startswith(b"\xff\xd8") and payload.endswith(b"\xff\xd9")):
        raise AssertionError("Multipart Content-Length slice is not a complete SOI..EOI JPEG")
    return payload


def _decode_jpeg_stats(data: bytes) -> tuple[int, int, int, int, float, float]:
    """Decode JPEG via GStreamer and return (width, height, min, max, mean, std)."""
    import gi  # type: ignore

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst  # type: ignore

    Gst.init(None)
    pipe = Gst.parse_launch(
        "appsrc name=s format=time ! jpegdec ! videoconvert ! video/x-raw,format=GRAY8 ! appsink name=k sync=false"
    )
    try:
        src = pipe.get_by_name("s")
        sink = pipe.get_by_name("k")
        if pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise AssertionError("Failed to start jpegdec pipeline")
        src.emit("push-buffer", Gst.Buffer.new_wrapped(data))
        src.emit("end-of-stream")
        sample = sink.emit("try-pull-sample", 8 * Gst.SECOND)
        if sample is None:
            raise AssertionError(f"jpegdec failed to decode console JPEG ({len(data)} bytes)")
        caps = sample.get_caps().get_structure(0)
        ok_w, w = caps.get_int("width")
        ok_h, h = caps.get_int("height")
        if not (ok_w and ok_h):
            raise AssertionError("Decoded JPEG missing width/height caps")
        buf = sample.get_buffer()
        ok_m, info = buf.map(Gst.MapFlags.READ)
        if not ok_m:
            raise AssertionError("Failed to map decoded JPEG buffer")
        try:
            raw = bytes(info.data)
        finally:
            buf.unmap(info)
        step = max(1, len(raw) // 10000)
        pts = raw[::step]
        mn, mx = min(pts), max(pts)
        mean = sum(pts) / len(pts)
        std = math.sqrt(sum((p - mean) ** 2 for p in pts) / len(pts))
        return int(w), int(h), int(mn), int(mx), float(mean), float(std)
    finally:
        pipe.set_state(Gst.State.NULL)


@unittest.skipUnless(HAS_HARDWARE, "Requires RK3576 board with IMX415 MIPI-CSI camera")
class TestConsoleHardwareE2E(unittest.TestCase):
    def setUp(self) -> None:
        self._td = tempfile.TemporaryDirectory(prefix="tspi_console_hw_")
        self.server = create_console_server(
            "127.0.0.1",
            0,
            media_dir=self._td.name,
            idle_timeout_sec=10.0,
            use_daemon=False,
        )
        self.port = self.server.server_address[1]
        self._thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        self._thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.server.backend.shutdown()
        self._thread.join(timeout=5.0)
        self._td.cleanup()

    def _req(
        self,
        method: str,
        path: str,
        payload: dict | None = None,
        headers: dict[str, str] | None = None,
    ) -> tuple[int, dict[str, str], bytes]:
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=30)
        try:
            hdrs = dict(headers or {})
            body = None
            if payload is not None:
                body = json.dumps(payload).encode("utf-8")
                hdrs["Content-Type"] = "application/json"
            conn.request(method, path, body=body, headers=hdrs)
            resp = conn.getresponse()
            data = resp.read()
            return resp.status, {k.lower(): v for k, v in resp.getheaders()}, data
        finally:
            conn.close()

    def test_01_status_does_not_wake_sensor(self) -> None:
        st, _, raw = self._req("GET", "/api/status")
        self.assertEqual(st, 200)
        data = json.loads(raw)["result"]
        self.assertEqual(data["topology"]["runtime_status"], "suspended")
        self.assertFalse(data["console"]["preview_active"])
        self.assertEqual(_read_vcm_hw_state(), (0, False))

    def test_02_on_demand_capture_and_media_download_suspends(self) -> None:
        st, _, raw = self._req(
            "POST",
            "/api/capture",
            {"resolution": "1080p", "zoom": 2.0, "focus_mode": "auto", "image_format": "jpeg"},
        )
        self.assertEqual(st, 200, msg=raw.decode("utf-8", errors="ignore"))
        res = json.loads(raw)["result"]
        self.assertEqual((res["width"], res["height"]), (1920, 1080))
        self.assertEqual(res["sensor_power_after"], "suspended")
        self.assertTrue(res["vcm_powered_down"])

        st_m, hdrs_m, jpeg = self._req("GET", res["media_url"])
        self.assertEqual(st_m, 200)
        self.assertIn("image/jpeg", hdrs_m["content-type"])
        self.assertTrue(jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9"))
        dw, dh, mn, mx, mean, std = _decode_jpeg_stats(jpeg)
        self.assertEqual((dw, dh), (1920, 1080))
        self.assertGreater(mx, mn, msg="Console captured JPEG decoded to flat gray")
        if mean >= 10.0:
            self.assertGreaterEqual(std, 1.0, msg=f"Console captured JPEG has low variance std={std:.2f}")
        self.assertEqual(_read_vcm_hw_state(), (0, False))

    def test_03_live_mjpeg_preview_and_auto_powerdown_on_disconnect(self) -> None:
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=15)
        resp = None
        try:
            conn.request("GET", "/api/stream.mjpg?resolution=720p&focus_mode=off")
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            content_type = resp.getheader("Content-Type", "")
            self.assertIn("multipart/x-mixed-replace", content_type)
            marker = _parse_multipart_boundary(content_type)

            # Read chunks until we receive at least 3 multipart boundary parts
            buf = bytearray()
            frames_seen = 0
            deadline = time.monotonic() + 8.0
            while frames_seen < 3 and time.monotonic() < deadline:
                chunk = resp.read(4096)
                if not chunk:
                    break
                buf.extend(chunk)
                frames_seen = buf.count(marker)
            self.assertGreaterEqual(frames_seen, 3, msg=f"Expected >=3 live MJPEG parts, saw {frames_seen}")
            # Parse multipart headers + exact Content-Length slice and decode pixels
            live_frame = _extract_first_mjpeg_frame(bytes(buf), marker)
            lw, lh, lmn, lmx, lmean, lstd = _decode_jpeg_stats(live_frame)
            self.assertEqual((lw, lh), (1280, 720))
            self.assertGreater(lmx, lmn, msg="Live MJPEG frame decoded to flat gray")
            if lmean >= 10.0:
                self.assertGreaterEqual(lstd, 1.0, msg=f"Live MJPEG frame has low variance std={lstd:.2f}")
        finally:
            if resp is not None:
                resp.close()
            conn.close()

        # Once client disconnects, backend MUST close camera immediately -> sensor suspended + VCM PD
        for _ in range(30):
            if read_sensor_runtime_status("5-0037") == "suspended":
                break
            time.sleep(0.1)
        self.assertEqual(read_sensor_runtime_status("5-0037"), "suspended")
        self.assertEqual(_read_vcm_hw_state(), (0, False))

    def test_04_video_recording_range_playback_and_power_off(self) -> None:
        st, _, raw = self._req(
            "POST",
            "/api/video",
            {"resolution": "720p", "fps": 15, "duration_sec": 1.5, "codec": "h264", "focus_mode": "off"},
        )
        self.assertEqual(st, 200, msg=raw.decode("utf-8", errors="ignore"))
        res = json.loads(raw)["result"]
        self.assertEqual(res["sensor_power_after"], "suspended")
        self.assertTrue(res["vcm_powered_down"])
        self.assertGreater(res["size_bytes"], 10000)

        # Verify HTTP 206 Range request for browser <video> playback
        st_r, _, head = self._req("GET", res["media_url"], headers={"Range": "bytes=0-63"})
        self.assertEqual(st_r, 206)
        self.assertEqual(len(head), 64)
        self.assertIn(b"ftyp", head[:32])

        st_off, _, raw_off = self._req("POST", "/api/off", {})
        self.assertEqual(st_off, 200)
        off_res = json.loads(raw_off)["result"]
        self.assertEqual(off_res["sensor_runtime_status"], "suspended")
        self.assertTrue(off_res["vcm_powered_down"])


if __name__ == "__main__":
    unittest.main()

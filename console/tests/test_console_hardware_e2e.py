"""Real-hardware E2E verification for the optional decoupled camera console on RK3576."""

from __future__ import annotations

import http.client
import json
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
        self.assertEqual(_read_vcm_hw_state(), (0, False))

    def test_03_live_mjpeg_preview_and_auto_powerdown_on_disconnect(self) -> None:
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=15)
        resp = None
        try:
            conn.request("GET", "/api/stream.mjpg?resolution=720p&focus_mode=off")
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            self.assertIn("multipart/x-mixed-replace", resp.getheader("Content-Type", ""))

            # Read chunks until we receive at least 3 complete JPEG SOI markers
            buf = bytearray()
            frames_seen = 0
            deadline = time.monotonic() + 8.0
            while frames_seen < 3 and time.monotonic() < deadline:
                chunk = resp.read(4096)
                if not chunk:
                    break
                buf.extend(chunk)
                frames_seen = buf.count(b"\xff\xd8")
            self.assertGreaterEqual(frames_seen, 3, msg=f"Expected >=3 live JPEG frames, saw {frames_seen}")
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

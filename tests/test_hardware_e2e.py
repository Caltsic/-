"""Real-hardware end-to-end integration tests for TaishanPi RK3576 + IMX415 + VCM 0x0c."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

from tspi_cam import CameraConfig, CameraDaemon, DaemonClient, FocusConfig, IMX415Camera

HAS_HARDWARE = Path("/dev/video-camera0").exists() or os.environ.get("TSPI_CAM_HARDWARE_TEST") == "1"


@unittest.skipUnless(HAS_HARDWARE, "Requires RK3576 board with IMX415 MIPI-CSI camera")
class TestHardwareE2E(unittest.TestCase):
    def test_01_status_and_idle_power(self) -> None:
        st = IMX415Camera.hardware_status()
        self.assertIn("imx415", st["topology"]["sensor_name"])
        self.assertEqual(st["topology"]["vcm_addr"], 0x0C)
        self.assertTrue(st["topology"]["rkaiq_running"])
        self.assertEqual(st["topology"]["runtime_status"], "suspended")

    def test_02_capture_4k_and_1080p_af_and_suspend(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_") as td:
            p_1080 = Path(td) / "af_1080p.jpg"
            r1 = IMX415Camera.quick_capture(
                p_1080,
                CameraConfig(width=1920, height=1080, focus=FocusConfig(mode="auto")),
            )
            data1 = p_1080.read_bytes()
            self.assertTrue(data1.startswith(b"\xff\xd8") and data1.endswith(b"\xff\xd9"))
            self.assertGreater(r1.size_bytes, 5000)
            self.assertIsNotNone(r1.focus)
            self.assertEqual(r1.sensor_power_after, "suspended")
            self.assertTrue(r1.vcm_powered_down)

            p_4k = Path(td) / "full_4k.jpg"
            r2 = IMX415Camera.quick_capture(
                p_4k,
                CameraConfig(width=3840, height=2160, focus=FocusConfig(mode="manual", position=0)),
            )
            self.assertEqual((r2.width, r2.height), (3840, 2160))
            self.assertGreater(r2.size_bytes, 20000)
            self.assertEqual(r2.sensor_power_after, "suspended")

    def test_03_zoom_png_and_rotation(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_zoom_") as td:
            p_zoom = Path(td) / "zoom2x_rot90.png"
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
            self.assertEqual((res.width, res.height), (720, 1280))
            self.assertEqual(res.crop_rect["width"], 1920)
            self.assertEqual(res.sensor_power_after, "suspended")

    def test_04_hardware_video_recording(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_e2e_vid_") as td:
            mp4 = Path(td) / "clip.mp4"
            res = IMX415Camera(
                CameraConfig(width=1280, height=720, fps=15.0, zoom=1.5, focus=FocusConfig(mode="off"))
            ).record_video(mp4, duration_sec=2.0, codec="h264", bitrate_kbps=4000)
            raw = mp4.read_bytes()
            self.assertIn(b"ftyp", raw[:32])
            self.assertGreater(res.size_bytes, 20000)
            self.assertEqual(res.sensor_power_after, "suspended")
            self.assertTrue(res.vcm_powered_down)

    def test_05_warm_daemon_fast_shot_and_auto_sleep(self) -> None:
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

            with tempfile.TemporaryDirectory(prefix="tspi_e2e_d_") as td:
                r1 = client.call(
                    "capture",
                    {"output_path": str(Path(td) / "d1.jpg"), "resolution": "720p", "focus_mode": "off", "close_after": False},
                )
                self.assertGreater(r1["size_bytes"], 2000)

                # Second shot while warm should be significantly faster
                t0 = time.monotonic()
                r2 = client.call(
                    "capture",
                    {"output_path": str(Path(td) / "d2.jpg"), "resolution": "720p", "focus_mode": "keep", "close_after": False},
                )
                dt_ms = (time.monotonic() - t0) * 1000.0
                self.assertGreater(r2["size_bytes"], 2000)
                self.assertLess(dt_ms, 1500.0)

            # Wait past idle_timeout -> camera should auto-close to suspended!
            time.sleep(3.5)
            st = client.call("status")
            self.assertFalse(st["daemon"]["camera_open"])
            self.assertEqual(st["topology"]["runtime_status"], "suspended")
            client.call("shutdown")
        finally:
            th.join(timeout=5.0)

    def test_06_cli_and_mcp_stdio(self) -> None:
        cli = subprocess.run(
            [sys.executable, "-m", "tspi_cam.cli", "selftest", "--json"],
            capture_output=True,
            text=True,
            timeout=60,
        )
        self.assertEqual(cli.returncode, 0, msg=cli.stderr + cli.stdout)
        payload = json.loads(cli.stdout)
        self.assertTrue(payload["all_passed"])

        # MCP stdio round-trip (initialize -> tools/list -> camera_status)
        reqs = "\n".join(
            [
                json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}}),
                json.dumps({"jsonrpc": "2.0", "id": 2, "method": "tools/list"}),
                json.dumps({"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "camera_status", "arguments": {}}}),
            ]
        ) + "\n"
        mcp = subprocess.run(
            [sys.executable, "-m", "tspi_cam.cli", "mcp"],
            input=reqs,
            capture_output=True,
            text=True,
            timeout=20,
        )
        self.assertEqual(mcp.returncode, 0, msg=mcp.stderr)
        lines = [json.loads(line) for line in mcp.stdout.strip().splitlines() if line.strip()]
        self.assertEqual(len(lines), 3)
        self.assertEqual(lines[0]["result"]["serverInfo"]["name"], "tspi-imx415-cam")
        self.assertEqual(len(lines[1]["result"]["tools"]), 4)
        status_json = json.loads(lines[2]["result"]["content"][0]["text"])
        self.assertEqual(status_json["topology"]["runtime_status"], "suspended")


if __name__ == "__main__":
    unittest.main()

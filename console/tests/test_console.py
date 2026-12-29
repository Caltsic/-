"""Unit, decoupling, security, HTTP API, MJPEG lifecycle, and watchdog tests for tspi_cam_console."""

from __future__ import annotations

import ast
import http.client
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from typing import Any
from unittest import mock

from tspi_cam_console.backend import CameraConsoleBackend, build_camera_config
from tspi_cam_console.server import MAX_JSON_BODY_BYTES, create_console_server

REPO_ROOT = Path(__file__).resolve().parents[2]
CORE_SRC_DIR = REPO_ROOT / "src" / "tspi_cam"
CONSOLE_SRC_DIR = REPO_ROOT / "console" / "src" / "tspi_cam_console"


class _FakeBackend:
    """Deterministic in-memory ConsoleBackendProtocol for unit testing HTTP/MJPEG/security layers."""

    def __init__(self, media_dir: Path) -> None:
        self.media_dir = media_dir
        self.media_dir.mkdir(parents=True, exist_ok=True)
        self.preview_open = False
        self.preview_acquires = 0
        self.preview_releases = 0
        self.power_off_calls = 0
        self.last_capture_params: dict[str, Any] | None = None
        self.last_focus_params: dict[str, Any] | None = None
        self.last_preview_config: dict[str, Any] | None = None
        self._frames_left = 3

    def get_status(self) -> dict[str, Any]:
        return {
            "topology": {"sensor_name": "m01_b_imx415 5-0037", "runtime_status": "suspended", "vcm_addr_hex": "0xc"},
            "vcm_state": {"position": 0, "power_down": False, "moving": False, "slew_code": 0},
            "low_power_idle": True,
            "console": {"preview_active": self.preview_open, "preview_clients": 0},
        }

    def capture(self, params: dict[str, Any]) -> dict[str, Any]:
        self.last_capture_params = dict(params)
        fname = "snap_mock.jpg"
        (self.media_dir / fname).write_bytes(b"\xff\xd8\xff\xe0MOCKJPEG\xff\xd9")
        return {
            "filename": fname,
            "media_url": f"/api/media/{fname}",
            "width": 1920,
            "height": 1080,
            "size_bytes": 14,
            "sensor_power_after": "suspended",
            "vcm_powered_down": True,
        }

    def focus(self, params: dict[str, Any]) -> dict[str, Any]:
        self.last_focus_params = dict(params)
        return {"mode": "auto", "position": 260, "sharpness": 512.0, "elapsed_ms": 820.0, "sweep_curve": []}

    def burst(self, params: dict[str, Any]) -> dict[str, Any]:
        fname = "burst_000.jpg"
        (self.media_dir / fname).write_bytes(b"\xff\xd8MOCK\xff\xd9")
        return {"count": 1, "frames": [{"filename": fname, "media_url": f"/api/media/{fname}"}]}

    def record_video(self, params: dict[str, Any]) -> dict[str, Any]:
        fname = "clip_mock.mp4"
        payload = b"\x00\x00\x00\x18ftypisom" + (b"A" * 200)
        (self.media_dir / fname).write_bytes(payload)
        return {
            "filename": fname,
            "media_url": f"/api/media/{fname}",
            "size_bytes": len(payload),
            "fps": 15.0,
            "actual_fps": 15.0,
            "sensor_power_after": "suspended",
            "vcm_powered_down": True,
        }

    def power_off(self) -> dict[str, Any]:
        self.power_off_calls += 1
        self.preview_open = False
        return {"sensor_runtime_status": "suspended", "vcm_powered_down": True, "low_power_idle": True}

    def acquire_preview(self, params: dict[str, Any]) -> None:
        self.preview_open = True
        self.preview_acquires += 1
        self._frames_left = 3

    def next_preview_frame(self) -> bytes | None:
        if not self.preview_open or self._frames_left <= 0:
            return None
        self._frames_left -= 1
        return b"\xff\xd8\xff\xe0FRAME\xff\xd9"

    def update_preview_config(self, params: dict[str, Any]) -> dict[str, Any]:
        self.last_preview_config = dict(params)
        return {"preview_active": self.preview_open, "config": params}

    def release_preview(self) -> None:
        self.preview_releases += 1
        self.preview_open = False

    def stop_preview(self) -> dict[str, Any]:
        self.preview_open = False
        return {"was_open": True, "sensor_runtime_status": "suspended", "vcm_powered_down": True}

    def list_media(self) -> list[dict[str, Any]]:
        out = []
        for p in sorted(self.media_dir.iterdir()):
            if p.is_file():
                out.append({"filename": p.name, "kind": "video" if p.suffix == ".mp4" else "image", "size_bytes": p.stat().st_size, "media_url": f"/api/media/{p.name}"})
        return out

    def resolve_media_file(self, filename: str) -> Path | None:
        if "/" in filename or "\\" in filename or ".." in filename or not filename:
            return None
        p = (self.media_dir / filename).resolve()
        if p.parent != self.media_dir.resolve() or not p.is_file():
            return None
        return p

    def shutdown(self) -> None:
        self.preview_open = False


class TestDecouplingContract(unittest.TestCase):
    """Guarantee strict zero-coupling so `console/` can be stripped or published independently."""

    def test_core_driver_has_zero_references_to_console(self) -> None:
        for py in CORE_SRC_DIR.rglob("*.py"):
            src = py.read_text(encoding="utf-8")
            self.assertNotIn("tspi_cam_console", src, msg=f"Core driver {py} must never reference console!")
        root_pyproject = (REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8")
        self.assertNotIn("tspi_cam_console", root_pyproject)
        self.assertNotIn("tspi-cam-console", root_pyproject)

    def test_console_never_accesses_private_tspi_cam_internals(self) -> None:
        forbidden_private_attrs = {
            "_stream",
            "_vcm",
            "_lock",
            "_warmup_ae",
            "_apply_subdev_settings",
            "_start_stream",
            "_ensure_stream_config",
            "_xioctl",
            "_fd",
            "_buffers",
        }
        for py in CONSOLE_SRC_DIR.rglob("*.py"):
            tree = ast.parse(py.read_text(encoding="utf-8"), filename=str(py))
            for node in ast.walk(tree):
                if isinstance(node, ast.Attribute):
                    self.assertNotIn(
                        node.attr,
                        forbidden_private_attrs,
                        msg=f"Console {py.name} accessed private core attribute '{node.attr}'",
                    )

    def test_build_camera_config_caps_preview_and_resolves_focus_presets(self) -> None:
        cfg_prev = build_camera_config({"resolution": "4k", "focus_mode": "auto", "focus_pos": "macro"}, preview_mode=True)
        self.assertEqual((cfg_prev.width, cfg_prev.height), (1920, 1080))
        self.assertEqual(cfg_prev.focus.mode, "manual")
        self.assertEqual(cfg_prev.focus.position, 860)

        cfg_full = build_camera_config({"resolution": "4k", "zoom": 2.0, "rotation": 90}, preview_mode=False)
        self.assertEqual((cfg_full.width, cfg_full.height), (3840, 2160))
        self.assertEqual(cfg_full.zoom, 2.0)
        self.assertEqual(cfg_full.rotation, 90)


class TestConsoleHTTPServer(unittest.TestCase):
    def setUp(self) -> None:
        self._td = tempfile.TemporaryDirectory(prefix="tspi_console_ut_")
        self.backend = _FakeBackend(Path(self._td.name))
        self.server = create_console_server("127.0.0.1", 0, backend=self.backend)
        self.port = self.server.server_address[1]
        self._thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        self._thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self._thread.join(timeout=3.0)
        self._td.cleanup()

    def _request(
        self,
        method: str,
        path: str,
        body: bytes | None = None,
        headers: dict[str, str] | None = None,
    ) -> tuple[int, dict[str, str], bytes]:
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        try:
            conn.request(method, path, body=body, headers=headers or {})
            resp = conn.getresponse()
            data = resp.read()
            return resp.status, {k.lower(): v for k, v in resp.getheaders()}, data
        finally:
            conn.close()

    def test_static_assets_and_status_api(self) -> None:
        st, hdrs, body = self._request("GET", "/")
        self.assertEqual(st, 200)
        self.assertIn("text/html", hdrs["content-type"])
        self.assertIn(b"TSPI", body)

        st_css, hdrs_css, _ = self._request("GET", "/static/style.css")
        self.assertEqual(st_css, 200)
        self.assertIn("text/css", hdrs_css["content-type"])

        st_js, hdrs_js, _ = self._request("GET", "/static/app.js")
        self.assertEqual(st_js, 200)
        self.assertIn("javascript", hdrs_js["content-type"])

        st_api, _, api_body = self._request("GET", "/api/status")
        self.assertEqual(st_api, 200)
        parsed = json.loads(api_body)
        self.assertTrue(parsed["ok"])
        self.assertEqual(parsed["result"]["topology"]["runtime_status"], "suspended")

    def test_capture_focus_video_range_and_off_endpoints(self) -> None:
        st, _, raw = self._request(
            "POST",
            "/api/capture",
            body=json.dumps({"resolution": "1080p", "zoom": 2.0}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st, 200)
        cap = json.loads(raw)["result"]
        self.assertEqual(cap["filename"], "snap_mock.jpg")
        self.assertEqual(self.backend.last_capture_params["zoom"], 2.0)

        # Download captured JPEG
        st_m, hdrs_m, img = self._request("GET", cap["media_url"])
        self.assertEqual(st_m, 200)
        self.assertTrue(img.startswith(b"\xff\xd8"))
        self.assertIn("image/jpeg", hdrs_m["content-type"])

        # Video + HTTP Range 206 Partial Content
        st_v, _, raw_v = self._request(
            "POST",
            "/api/video",
            body=json.dumps({"duration_sec": 2, "fps": 15}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st_v, 200)
        vid = json.loads(raw_v)["result"]

        st_r, hdrs_r, part = self._request("GET", vid["media_url"], headers={"Range": "bytes=0-15"})
        self.assertEqual(st_r, 206)
        self.assertEqual(len(part), 16)
        self.assertIn(b"ftyp", part)
        self.assertTrue(hdrs_r["content-range"].startswith("bytes 0-15/"))

        st_bad_r, _, _ = self._request("GET", vid["media_url"], headers={"Range": "bytes=999999-1000000"})
        self.assertEqual(st_bad_r, 416)

        # Focus + Power Off
        st_f, _, _ = self._request("POST", "/api/focus", body=b"{}", headers={"Content-Type": "application/json"})
        self.assertEqual(st_f, 200)
        st_off, _, _ = self._request("POST", "/api/off", body=b"{}", headers={"Content-Type": "application/json"})
        self.assertEqual(st_off, 200)
        self.assertEqual(self.backend.power_off_calls, 1)

    def test_mjpeg_stream_delivers_frames_and_releases_preview_on_close(self) -> None:
        st, hdrs, body = self._request("GET", "/api/stream.mjpg?resolution=720p&zoom=1.5")
        self.assertEqual(st, 200)
        self.assertIn("multipart/x-mixed-replace", hdrs["content-type"])
        self.assertEqual(body.count(b"\xff\xd8\xff\xe0FRAME\xff\xd9"), 3)
        self.assertEqual(self.backend.preview_acquires, 1)
        self.assertEqual(self.backend.preview_releases, 1)
        self.assertFalse(self.backend.preview_open)

    def test_security_csrf_path_traversal_and_oversized_body(self) -> None:
        # Cross-origin POST rejected with 403
        st_csrf, _, _ = self._request(
            "POST",
            "/api/off",
            body=b"{}",
            headers={"Content-Type": "application/json", "Origin": "http://evil.example:9999"},
        )
        self.assertEqual(st_csrf, 403)

        # Path traversal rejected with 404
        for bad_path in ("/api/media/../etc/passwd", "/api/media/..%2Fsecret.txt", "/api/media/nonexistent.jpg"):
            st_p, _, _ = self._request("GET", bad_path)
            self.assertEqual(st_p, 404)

        # Oversized body rejected with 413
        huge = b"{" + b" " * (MAX_JSON_BODY_BYTES + 10) + b"}"
        st_big, _, _ = self._request("POST", "/api/capture", body=huge, headers={"Content-Type": "application/json"})
        self.assertEqual(st_big, 413)

        # Non-object JSON rejected with 400
        st_arr, _, _ = self._request("POST", "/api/capture", body=b"[1,2,3]", headers={"Content-Type": "application/json"})
        self.assertEqual(st_arr, 400)


class TestTokenAuthAndAutoIdleWatchdog(unittest.TestCase):
    def test_token_authentication_enforced(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_console_auth_") as td:
            backend = _FakeBackend(Path(td))
            server = create_console_server("127.0.0.1", 0, backend=backend, auth_token="secret-42")
            port = server.server_address[1]
            th = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
            th.start()
            try:
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                try:
                    # /api/health stays accessible to discover auth_required
                    conn.request("GET", "/api/health")
                    r = conn.getresponse()
                    self.assertEqual(r.status, 200)
                    self.assertTrue(json.loads(r.read())["auth_required"])

                    # Missing token -> 401
                    conn.request("GET", "/api/status")
                    r2 = conn.getresponse()
                    r2.read()
                    self.assertEqual(r2.status, 401)

                    # Bearer token -> 200
                    conn.request("GET", "/api/status", headers={"Authorization": "Bearer secret-42"})
                    r3 = conn.getresponse()
                    r3.read()
                    self.assertEqual(r3.status, 200)

                    # Query token -> 200 (for <img>/<video> media elements)
                    conn.request("GET", "/api/status?token=secret-42")
                    r4 = conn.getresponse()
                    r4.read()
                    self.assertEqual(r4.status, 200)
                finally:
                    conn.close()
            finally:
                server.shutdown()
                server.server_close()
                th.join(timeout=3.0)

    def test_backend_idle_watchdog_closes_stale_preview_camera(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_console_wd_") as td:
            backend = CameraConsoleBackend(media_dir=td, idle_timeout_sec=3.0, use_daemon=False)
            try:
                fake_cam = mock.MagicMock()
                fake_cam.is_open = True
                with backend._mu:
                    backend._preview_cam = fake_cam
                    backend._preview_active = True
                    backend._preview_started_at = time.monotonic() - 10.0
                    backend._last_preview_activity = time.monotonic() - 10.0

                # Watchdog ticks every 1s and must auto-close idle preview camera
                for _ in range(25):
                    if fake_cam.close.called:
                        break
                    time.sleep(0.1)
                self.assertTrue(fake_cam.close.called)
            finally:
                backend.shutdown()


if __name__ == "__main__":
    unittest.main()

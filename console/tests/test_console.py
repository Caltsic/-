"""Unit, decoupling, security, HTTP API, MJPEG lifecycle, and watchdog tests for tspi_cam_console."""

from __future__ import annotations

import ast
import http.client
import json
import socket
import tempfile
import threading
import time
import unittest
from pathlib import Path
from typing import Any
from unittest import mock

import tspi_cam
import tspi_cam_console
from tspi_cam import CameraConfig, CameraError
from tspi_cam_console.backend import (
    CameraConsoleBackend,
    _coerce_int as _console_coerce_int,
    _daemon_params_from_config,
    build_camera_config,
)
from tspi_cam_console.server import MAX_JSON_BODY_BYTES, _parse_byte_range, create_console_server

CORE_SRC_DIR = Path(tspi_cam.__file__).resolve().parent
CONSOLE_SRC_DIR = Path(tspi_cam_console.__file__).resolve().parent
REPO_ROOT = Path(__file__).resolve().parents[2]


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
        self.last_stream_params: dict[str, Any] | None = None
        self._frames_left = 3
        self._sid = 0

    def get_status(self) -> dict[str, Any]:
        return {
            "topology": {"sensor_name": "m01_b_imx415 5-0037", "runtime_status": "suspended", "vcm_addr_hex": "0xc"},
            "vcm_state": {"position": 0, "power_down": False, "moving": False, "slew_code": 0},
            "low_power_idle": True,
            "console": {"preview_active": self.preview_open, "preview_clients": 0},
        }

    def capture(self, params: dict[str, Any]) -> dict[str, Any]:
        # Validate via real config parser so type-error coercion is tested end-to-end
        build_camera_config(params, preview_mode=False)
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
        build_camera_config(params, preview_mode=True)
        self.last_focus_params = dict(params)
        return {"mode": "auto", "position": 260, "sharpness": 512.0, "elapsed_ms": 820.0, "sweep_curve": []}

    def burst(self, params: dict[str, Any]) -> dict[str, Any]:
        build_camera_config(params, preview_mode=False)
        fname = "burst_000.jpg"
        (self.media_dir / fname).write_bytes(b"\xff\xd8MOCK\xff\xd9")
        return {"count": 1, "frames": [{"filename": fname, "media_url": f"/api/media/{fname}"}]}

    def record_video(self, params: dict[str, Any]) -> dict[str, Any]:
        build_camera_config(params, preview_mode=False)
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

    def acquire_preview(self, params: dict[str, Any]) -> int:
        build_camera_config(params, preview_mode=True)
        self.last_stream_params = dict(params)
        self.preview_open = True
        self.preview_acquires += 1
        self._frames_left = 3
        self._sid += 1
        return self._sid

    def next_preview_frame(self, session_id: int) -> bytes | None:
        if not self.preview_open or session_id != self._sid or self._frames_left <= 0:
            return None
        self._frames_left -= 1
        return b"\xff\xd8\xff\xe0FRAME\xff\xd9"

    def update_preview_config(self, params: dict[str, Any]) -> dict[str, Any]:
        build_camera_config(params, preview_mode=True)
        self.last_preview_config = dict(params)
        return {"preview_active": self.preview_open, "config": params}

    def release_preview(self, session_id: int) -> None:
        self.preview_releases += 1
        if session_id == self._sid:
            self.preview_open = False

    def stop_preview(self) -> dict[str, Any]:
        self.preview_open = False
        return {"was_open": True, "sensor_runtime_status": "suspended", "vcm_powered_down": True}

    def list_media(self) -> list[dict[str, Any]]:
        out = []
        for p in sorted(self.media_dir.iterdir()):
            if p.is_file():
                out.append(
                    {
                        "filename": p.name,
                        "kind": "video" if p.suffix == ".mp4" else "image",
                        "size_bytes": p.stat().st_size,
                        "media_url": f"/api/media/{p.name}",
                    }
                )
        return out

    def resolve_media_file(self, filename: str) -> Path | None:
        if "/" in filename or "\\" in filename or ".." in filename or not filename:
            return None
        p = (self.media_dir / filename).resolve()
        if p.parent != self.media_dir.resolve() or not p.is_file():
            return None
        return p

    def request_stop(self) -> None:
        self.preview_open = False

    def shutdown(self) -> None:
        self.preview_open = False


class TestDecouplingContract(unittest.TestCase):
    """Guarantee strict zero-coupling so `console/` can be stripped or published independently."""

    def test_core_driver_has_zero_references_to_console(self) -> None:
        core_files = list(CORE_SRC_DIR.rglob("*.py"))
        self.assertGreater(len(core_files), 5, msg=f"Expected core files under {CORE_SRC_DIR}")
        for py in core_files:
            src = py.read_text(encoding="utf-8")
            self.assertNotIn("tspi_cam_console", src, msg=f"Core driver {py} must never reference console!")
        root_pyproject = REPO_ROOT / "pyproject.toml"
        if root_pyproject.is_file():
            txt = root_pyproject.read_text(encoding="utf-8")
            self.assertNotIn("tspi_cam_console", txt)
            self.assertNotIn("tspi-cam-console", txt)

    def test_console_never_accesses_private_tspi_cam_internals(self) -> None:
        console_files = list(CONSOLE_SRC_DIR.rglob("*.py"))
        self.assertGreaterEqual(len(console_files), 4, msg=f"Expected console files under {CONSOLE_SRC_DIR}")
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
        for py in console_files:
            tree = ast.parse(py.read_text(encoding="utf-8"), filename=str(py))
            for node in ast.walk(tree):
                if isinstance(node, ast.Attribute):
                    self.assertNotIn(
                        node.attr,
                        forbidden_private_attrs,
                        msg=f"Console {py.name} accessed private core attribute '{node.attr}'",
                    )

    def test_build_camera_config_and_daemon_params_isolation(self) -> None:
        cfg_prev = build_camera_config({"resolution": "4k", "focus_mode": "auto", "focus_pos": "macro"}, preview_mode=True)
        self.assertEqual((cfg_prev.width, cfg_prev.height), (1920, 1080))
        self.assertEqual(cfg_prev.focus.mode, "manual")
        self.assertEqual(cfg_prev.focus.position, 860)

        cfg_full = build_camera_config({"resolution": "720p", "focus_mode": "off"}, preview_mode=False)
        d_params = _daemon_params_from_config(cfg_full, Path("/tmp/snap.jpg"))
        # Explicit full parameter map prevents warm daemon _session_base_config leakage (e.g. png/zoom/rot)
        self.assertEqual(d_params["image_format"], "jpeg")
        self.assertEqual(d_params["zoom"], 1.0)
        self.assertEqual(d_params["rotation"], 0)
        self.assertEqual((d_params["width"], d_params["height"]), (1280, 720))

        # Bad JSON field types must raise ValueError (-> HTTP 400), never TypeError/OverflowError (-> HTTP 500)
        for bad in ({"zoom": None}, {"crop_roi": 123}, {"rotation": "bad"}, {"fps": True}, {"zoom": float("nan")}):
            with self.assertRaises(ValueError):
                build_camera_config(bad)
        for bad_int in (3.7, float("inf"), float("nan"), True, None):
            with self.assertRaises(ValueError):
                _console_coerce_int(bad_int, "count")
        self.assertIsNone(_parse_byte_range("items=0-5", 100))

    def test_stop_preview_when_closed_reports_vcm_independently_of_sensor(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_console_stop_") as td:
            backend = CameraConsoleBackend(media_dir=td, idle_timeout_sec=10.0, use_daemon=False)
            try:
                fake_hw = {
                    "topology": {"runtime_status": "active", "vcm_addr": 0x0C},
                    "vcm_state": {"position": 0, "power_down": True, "moving": False, "slew_code": 0},
                    "low_power_idle": False,
                }
                with mock.patch("tspi_cam_console.backend.IMX415Camera.hardware_status", return_value=fake_hw):
                    res = backend.stop_preview()
                self.assertFalse(res["was_open"])
                self.assertEqual(res["sensor_runtime_status"], "active")
                self.assertTrue(res["vcm_powered_down"])
                self.assertFalse(res["low_power_idle"])
            finally:
                backend.shutdown()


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

    def test_static_assets_head_and_status_api(self) -> None:
        st, hdrs, body = self._request("GET", "/")
        self.assertEqual(st, 200)
        self.assertIn("text/html", hdrs["content-type"])
        self.assertIn(b"TSPI", body)

        st_head, _, head_body = self._request("HEAD", "/api/health")
        self.assertEqual(st_head, 200)
        self.assertEqual(head_body, b"")

        st_css, hdrs_css, css_body = self._request("GET", "/static/style.css")
        self.assertEqual(st_css, 200)
        self.assertIn("text/css", hdrs_css["content-type"])
        self.assertIn(b"[hidden]", css_body)
        self.assertIn(b"display: none !important", css_body)

        st_js, hdrs_js, _ = self._request("GET", "/static/app.js")
        self.assertEqual(st_js, 200)
        self.assertIn("javascript", hdrs_js["content-type"])

        st_api, _, api_body = self._request("GET", "/api/status")
        self.assertEqual(st_api, 200)
        parsed = json.loads(api_body)
        self.assertTrue(parsed["ok"])
        self.assertEqual(parsed["result"]["topology"]["runtime_status"], "suspended")

    def test_capture_focus_video_range_and_malformed_ranges(self) -> None:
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

        # HEAD + GET on captured JPEG
        st_hm, _, hm_body = self._request("HEAD", cap["media_url"])
        self.assertEqual(st_hm, 200)
        self.assertEqual(hm_body, b"")

        st_m, hdrs_m, img = self._request("GET", cap["media_url"])
        self.assertEqual(st_m, 200)
        self.assertTrue(img.startswith(b"\xff\xd8"))
        self.assertIn("image/jpeg", hdrs_m["content-type"])

        # Video + valid HTTP Range 206 Partial Content + malformed Ranges (must NEVER raise IndexError!)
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

        # Suffix range
        st_suf, _, suf_part = self._request("GET", vid["media_url"], headers={"Range": "bytes=-10"})
        self.assertEqual(st_suf, 206)
        self.assertEqual(len(suf_part), 10)

        # Malformed Range headers must return 416 cleanly
        for bad_range in ("bytes=10", "bytes=", "bytes=-", "bytes=-0", "bytes=999999-1000000", "bytes=10-5"):
            st_bad, hdrs_bad, _ = self._request("GET", vid["media_url"], headers={"Range": bad_range})
            self.assertEqual(st_bad, 416, msg=f"Range {bad_range!r} returned {st_bad}")
            self.assertIn("content-range", hdrs_bad)

        # Range on 0-byte file must return 416 bytes */0
        (self.backend.media_dir / "empty.mp4").write_bytes(b"")
        st_emp, hdrs_emp, _ = self._request("GET", "/api/media/empty.mp4", headers={"Range": "bytes=0-1"})
        self.assertEqual(st_emp, 416)
        self.assertEqual(hdrs_emp.get("content-range"), "bytes */0")

    def test_mjpeg_stream_delivers_frames_parses_focus_roi_and_releases_on_close(self) -> None:
        st, hdrs, body = self._request("GET", "/api/stream.mjpg?resolution=720p&zoom=1.5&focus_roi=0.1,0.2,0.4,0.4")
        self.assertEqual(st, 200)
        self.assertIn("multipart/x-mixed-replace", hdrs["content-type"])
        self.assertEqual(body.count(b"\xff\xd8\xff\xe0FRAME\xff\xd9"), 3)
        self.assertEqual(self.backend.last_stream_params["focus_roi"], [0.1, 0.2, 0.4, 0.4])
        self.assertEqual(self.backend.preview_acquires, 1)
        self.assertEqual(self.backend.preview_releases, 1)
        self.assertFalse(self.backend.preview_open)

    def test_security_csrf_null_origin_cross_site_stream_path_traversal_and_bad_types(self) -> None:
        # Cross-origin POST rejected with 403
        st_csrf, _, _ = self._request(
            "POST",
            "/api/off",
            body=b"{}",
            headers={"Content-Type": "application/json", "Origin": "http://evil.example:9999"},
        )
        self.assertEqual(st_csrf, 403)

        # Origin: null MUST be rejected (403) even with or without Host!
        st_null, _, _ = self._request(
            "POST",
            "/api/off",
            body=b"{}",
            headers={"Content-Type": "application/json", "Origin": "null"},
        )
        self.assertEqual(st_null, 403)

        # Raw HTTP/1.0 request with Origin: null and NO Host header MUST be rejected (403)!
        with socket.create_connection(("127.0.0.1", self.port), timeout=5) as s:
            s.sendall(b"POST /api/off HTTP/1.0\r\nOrigin: null\r\nContent-Length: 2\r\n\r\n{}")
            raw_resp = s.recv(4096)
        self.assertIn(b"403", raw_resp.splitlines()[0])

        # Cross-site Sec-Fetch-Site rejected on BOTH GET /api/status and GET /api/stream.mjpg
        st_xs1, _, _ = self._request("GET", "/api/status", headers={"Sec-Fetch-Site": "cross-site"})
        self.assertEqual(st_xs1, 403)
        st_xs2, _, _ = self._request("GET", "/api/stream.mjpg", headers={"Sec-Fetch-Site": "cross-site"})
        self.assertEqual(st_xs2, 403)

        # Cross-origin Referer on GET /api/stream.mjpg blocked (prevents evil <img> camera wake)
        st_ref, _, _ = self._request("GET", "/api/stream.mjpg", headers={"Referer": "http://evil.example/page.html"})
        self.assertEqual(st_ref, 403)

        # Transfer-Encoding rejected on POST (501)
        st_te, _, _ = self._request(
            "POST",
            "/api/capture",
            body=b"0\r\n\r\n",
            headers={"Transfer-Encoding": "chunked"},
        )
        self.assertEqual(st_te, 501)

        # Path traversal rejected with 404
        for bad_path in ("/api/media/../etc/passwd", "/api/media/..%2Fsecret.txt", "/api/media/nonexistent.jpg"):
            st_p, _, _ = self._request("GET", bad_path)
            self.assertEqual(st_p, 404)

        # Oversized body rejected with 413
        huge = b"{" + b" " * (MAX_JSON_BODY_BYTES + 10) + b"}"
        st_big, _, _ = self._request("POST", "/api/capture", body=huge, headers={"Content-Type": "application/json"})
        self.assertEqual(st_big, 413)

        # Bad JSON field types and non-finite JSON constants return 400 (never 500)
        for bad_body in (
            b"[1,2,3]",
            b'{"zoom": null}',
            b'{"crop_roi": 123}',
            b'{"zoom": Infinity}',
            b'{"fps": NaN}',
        ):
            st_bad, _, _ = self._request(
                "POST",
                "/api/capture",
                body=bad_body,
                headers={"Content-Type": "application/json"},
            )
            self.assertEqual(st_bad, 400)


class TestTokenAuthSessionIsolationAndWatchdog(unittest.TestCase):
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
                    conn.request("GET", "/api/health")
                    r = conn.getresponse()
                    self.assertEqual(r.status, 200)
                    self.assertTrue(json.loads(r.read())["auth_required"])

                    conn.request("GET", "/api/status")
                    r2 = conn.getresponse()
                    r2.read()
                    self.assertEqual(r2.status, 401)

                    conn.request("GET", "/api/status", headers={"Authorization": "Bearer secret-42"})
                    r3 = conn.getresponse()
                    r3.read()
                    self.assertEqual(r3.status, 200)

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

    def test_preview_session_ids_prevent_stale_release_and_post_shutdown_reopen(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_console_sid_") as td:
            backend = CameraConsoleBackend(media_dir=td, idle_timeout_sec=10.0, use_daemon=False)
            cams: list[mock.MagicMock] = []

            def _make_cam(cfg: CameraConfig) -> mock.MagicMock:
                m = mock.MagicMock()
                m.config = cfg
                m.is_open = True
                m.vcm_powered_down = True
                cams.append(m)
                return m

            try:
                with mock.patch("tspi_cam_console.backend.IMX415Camera", side_effect=_make_cam):
                    sid1 = backend.acquire_preview({"resolution": "720p", "focus_mode": "off"})
                    # Interrupt preview (simulating concurrent capture/stop_preview)
                    with backend._mu:
                        backend._stop_preview_locked()
                    self.assertTrue(cams[0].close.called)

                    # New client B acquires fresh preview camera cam1
                    sid2 = backend.acquire_preview({"resolution": "720p", "focus_mode": "off"})
                    self.assertNotEqual(sid1, sid2)
                    self.assertFalse(cams[1].close.called)

                    # Stale client A's finally calls release_preview(sid1) -> MUST NOT close cam1!
                    backend.release_preview(sid1)
                    self.assertFalse(cams[1].close.called)
                    self.assertIsNotNone(backend._preview_cam)

                    # Client B disconnects -> cam1 closes cleanly
                    backend.release_preview(sid2)
                    self.assertTrue(cams[1].close.called)
            finally:
                backend.shutdown()

            # After shutdown(), any attempt to reopen camera MUST fail cleanly
            with self.assertRaises(CameraError):
                backend.acquire_preview({"resolution": "720p", "focus_mode": "off"})
            with self.assertRaises(CameraError):
                backend.capture({"resolution": "720p", "focus_mode": "off"})

    def test_backend_idle_watchdog_closes_stale_preview_camera(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tspi_console_wd_") as td:
            backend = CameraConsoleBackend(media_dir=td, idle_timeout_sec=3.0, use_daemon=False)
            try:
                fake_cam = mock.MagicMock()
                fake_cam.is_open = True
                with backend._mu:
                    backend._preview_cam = fake_cam
                    backend._preview_sessions.add(1)
                    backend._preview_started_at = time.monotonic() - 10.0
                    backend._last_preview_activity = time.monotonic() - 10.0

                for _ in range(25):
                    if fake_cam.close.called:
                        break
                    time.sleep(0.1)
                self.assertTrue(fake_cam.close.called)
            finally:
                backend.shutdown()


if __name__ == "__main__":
    unittest.main()

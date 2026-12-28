"""Warm camera Unix-socket daemon with automatic idle sleep (instant wake, zero idle power)."""

from __future__ import annotations

import json
import os
import signal
import socket
import threading
import time
from pathlib import Path
from typing import Any

from .camera import IMX415Camera
from .config import CameraConfig, ExposureConfig, FocusConfig, parse_resolution
from .discovery import read_sensor_runtime_status
from .exceptions import DaemonError

DEFAULT_SOCKET_PATH = "/tmp/tspi-imx415-cam.sock"


def _config_from_params(params: dict[str, Any], base: CameraConfig | None = None) -> CameraConfig:
    cfg = base if base is not None else CameraConfig()
    w, h = cfg.width, cfg.height
    if "resolution" in params and params["resolution"]:
        w, h = parse_resolution(params["resolution"])
    if "width" in params and params["width"] is not None:
        w = int(params["width"])
    if "height" in params and params["height"] is not None:
        h = int(params["height"])

    roi_raw = params.get("crop_roi")
    crop_roi = tuple(float(x) for x in roi_raw) if roi_raw is not None else cfg.crop_roi

    focus_roi_raw = params.get("focus_roi")
    focus_roi = tuple(float(x) for x in focus_roi_raw) if focus_roi_raw is not None else cfg.focus.roi

    focus = FocusConfig(
        mode=params.get("focus_mode", cfg.focus.mode),
        position=params.get("focus_pos", cfg.focus.position),
        roi=focus_roi,  # type: ignore[arg-type]
    )
    exposure = ExposureConfig(
        auto=bool(params.get("auto_exposure", cfg.exposure.auto)),
        exposure=params.get("exposure", cfg.exposure.exposure),
        analogue_gain=params.get("analogue_gain", cfg.exposure.analogue_gain),
        hflip=bool(params.get("hflip", cfg.exposure.hflip)),
        vflip=bool(params.get("vflip", cfg.exposure.vflip)),
        warmup_frames=int(params.get("warmup_frames", cfg.exposure.warmup_frames)),
    )
    return CameraConfig(
        width=w,
        height=h,
        fps=float(params.get("fps", cfg.fps)),
        zoom=float(params.get("zoom", cfg.zoom)),
        zoom_center_x=float(params.get("zoom_center_x", cfg.zoom_center_x)),
        zoom_center_y=float(params.get("zoom_center_y", cfg.zoom_center_y)),
        crop_roi=crop_roi,  # type: ignore[arg-type]
        rotation=int(params.get("rotation", cfg.rotation)),  # type: ignore[arg-type]
        image_format=params.get("image_format", cfg.image_format),
        jpeg_quality=int(params.get("jpeg_quality", cfg.jpeg_quality)),
        focus=focus,
        exposure=exposure,
    ).validated()


class CameraDaemon:
    """Phone-camera style warm daemon: instant subsequent captures + auto-sleep on idle."""

    def __init__(
        self,
        socket_path: str = DEFAULT_SOCKET_PATH,
        idle_timeout_sec: float = 15.0,
    ) -> None:
        self.socket_path = socket_path
        self.idle_timeout_sec = max(1.0, float(idle_timeout_sec))
        self._cam = IMX415Camera()
        self._mu = threading.Lock()
        self._last_activity = 0.0
        self._stop_evt = threading.Event()
        self._sock: socket.socket | None = None

    def _sleep_camera_locked(self) -> dict[str, Any]:
        was_open = self._cam.is_open
        sensor_id = self._cam.topology.sensor_i2c_id if self._cam.topology else "5-0037"
        if was_open:
            self._cam.close()
            time.sleep(0.08)
        return {
            "was_open": was_open,
            "sensor_runtime_status": read_sensor_runtime_status(sensor_id),
            "vcm_powered_down": True,
        }

    def _watchdog_loop(self) -> None:
        while not self._stop_evt.wait(1.0):
            with self._mu:
                if self._cam.is_open and (time.monotonic() - self._last_activity) >= self.idle_timeout_sec:
                    self._sleep_camera_locked()

    def _handle_request(self, req: dict[str, Any]) -> dict[str, Any]:
        method = str(req.get("method", ""))
        params = req.get("params") or {}

        with self._mu:
            self._last_activity = time.monotonic()

            if method == "ping":
                return {
                    "ok": True,
                    "result": {
                        "daemon_pid": os.getpid(),
                        "camera_open": self._cam.is_open,
                        "idle_timeout_sec": self.idle_timeout_sec,
                    },
                }

            if method == "status":
                hw = IMX415Camera.hardware_status()
                hw["daemon"] = {
                    "running": True,
                    "pid": os.getpid(),
                    "camera_open": self._cam.is_open,
                    "idle_timeout_sec": self.idle_timeout_sec,
                    "idle_seconds": round(max(0.0, time.monotonic() - self._last_activity), 2)
                    if self._cam.is_open
                    else None,
                }
                return {"ok": True, "result": hw}

            if method in ("close", "sleep", "off"):
                return {"ok": True, "result": self._sleep_camera_locked()}

            if method == "shutdown":
                res = self._sleep_camera_locked()
                self._stop_evt.set()
                return {"ok": True, "result": {**res, "daemon_stopping": True}}

            if method == "open":
                self._cam.config = _config_from_params(params, self._cam.config)
                self._cam.open()
                return {
                    "ok": True,
                    "result": {
                        "camera_open": True,
                        "config": self._cam.config.as_dict(),
                    },
                }

            if method == "capture":
                cfg = _config_from_params(params, self._cam.config)
                self._cam.config = cfg
                if not self._cam.is_open:
                    self._cam.open()
                res = self._cam.snap(
                    output_path=params.get("output_path"),
                    image_format=params.get("image_format"),
                    jpeg_quality=params.get("jpeg_quality"),
                    rotation=params.get("rotation"),
                    focus_mode=params.get("focus_mode"),
                    focus_pos=params.get("focus_pos"),
                    include_base64=bool(params.get("include_base64", False)),
                    close_after=bool(params.get("close_after", False)),
                )
                self._last_activity = time.monotonic()
                return {"ok": True, "result": res.as_dict()}

            if method == "focus":
                if not self._cam.is_open:
                    self._cam.open()
                if "position" in params and params["position"] is not None:
                    fres = self._cam.set_focus(params["position"])
                else:
                    fres = self._cam.autofocus()
                self._last_activity = time.monotonic()
                return {"ok": True, "result": fres.as_dict()}

            if method == "video":
                cfg = _config_from_params(params, self._cam.config)
                self._cam.config = cfg
                if self._cam.is_open:
                    self._cam.close()
                vres = self._cam.record_video(
                    output_path=params["output_path"],
                    duration_sec=float(params.get("duration_sec", 5.0)),
                    codec=params.get("codec", "h264"),
                    bitrate_kbps=int(params.get("bitrate_kbps", 8000)),
                )
                return {"ok": True, "result": vres.as_dict()}

            return {"ok": False, "error": f"Unknown daemon method: {method}"}

    def serve_forever(self) -> None:
        sock_path = Path(self.socket_path)
        if sock_path.exists():
            sock_path.unlink()

        old_umask = os.umask(0)
        try:
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            srv.bind(self.socket_path)
            os.chmod(self.socket_path, 0o666)
            srv.listen(8)
            srv.settimeout(0.5)
            self._sock = srv
        finally:
            os.umask(old_umask)

        def _on_signal(signum, frame):
            self._stop_evt.set()

        try:
            if threading.current_thread() is threading.main_thread():
                signal.signal(signal.SIGINT, _on_signal)
                signal.signal(signal.SIGTERM, _on_signal)

            watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
            watchdog.start()

            while not self._stop_evt.is_set():
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break

                with conn:
                    conn.settimeout(60.0)
                    try:
                        chunks: list[bytes] = []
                        while True:
                            chunk = conn.recv(65536)
                            if not chunk:
                                break
                            chunks.append(chunk)
                            if b"\n" in chunk:
                                break
                        raw = b"".join(chunks).decode("utf-8").strip()
                        if not raw:
                            continue
                        req = json.loads(raw)
                        resp = self._handle_request(req)
                    except Exception as exc:
                        resp = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                    conn.sendall((json.dumps(resp, ensure_ascii=False) + "\n").encode("utf-8"))
        finally:
            with self._mu:
                self._sleep_camera_locked()
            if self._sock is not None:
                self._sock.close()
                self._sock = None
            if sock_path.exists():
                try:
                    sock_path.unlink()
                except OSError:
                    pass


class DaemonClient:
    """Thin client to query or trigger the warm CameraDaemon if running."""

    def __init__(self, socket_path: str = DEFAULT_SOCKET_PATH, timeout_sec: float = 60.0) -> None:
        self.socket_path = socket_path
        self.timeout_sec = timeout_sec

    def is_available(self) -> bool:
        if not Path(self.socket_path).exists():
            return False
        try:
            res = self.call("ping", timeout_sec=1.5)
            return bool(res.get("daemon_pid"))
        except Exception:
            return False

    def call(self, method: str, params: dict[str, Any] | None = None, timeout_sec: float | None = None) -> dict[str, Any]:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(timeout_sec or self.timeout_sec)
        try:
            sock.connect(self.socket_path)
            payload = json.dumps({"method": method, "params": params or {}}, ensure_ascii=False) + "\n"
            sock.sendall(payload.encode("utf-8"))
            chunks: list[bytes] = []
            while True:
                chunk = sock.recv(65536)
                if not chunk:
                    break
                chunks.append(chunk)
                if b"\n" in chunk:
                    break
            data = json.loads(b"".join(chunks).decode("utf-8"))
        except OSError as exc:
            raise DaemonError(f"Cannot reach camera daemon at {self.socket_path}: {exc}") from exc
        finally:
            sock.close()

        if not data.get("ok"):
            raise DaemonError(str(data.get("error", "Unknown daemon error")))
        return data["result"]

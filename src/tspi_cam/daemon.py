"""Warm camera Unix-socket daemon with automatic idle sleep (instant wake, zero idle power)."""

from __future__ import annotations

import errno
import json
import os
import signal
import socket
import threading
import time
from pathlib import Path
from typing import Any

from .camera import IMX415Camera
from .config import (
    CameraConfig,
    DEFAULT_RUNTIME_DIR,
    ExposureConfig,
    FocusConfig,
    get_default_rotation,
    parse_resolution,
    resolve_focus_position,
)
from .discovery import read_sensor_runtime_status
from .exceptions import DaemonError

MAX_REQUEST_BYTES = 1 * 1024 * 1024      # 1 MiB cap against unbounded request memory
MAX_RESPONSE_BYTES = 32 * 1024 * 1024    # 32 MiB cap for base64 image payloads
REQUEST_RECV_TIMEOUT_SEC = 5.0


def resolve_socket_path(custom_path: str | Path | None = None) -> str:
    """Resolve canonical daemon Unix socket path.

    Prefers `/run/tspi-cam/daemon.sock` (group-owned `root:video 2775`) when present,
    falling back to `/tmp/tspi-imx415-cam.sock` for ad-hoc user runs.
    """
    if custom_path is not None:
        return str(custom_path)
    preferred = DEFAULT_RUNTIME_DIR / "daemon.sock"
    if preferred.exists():
        return str(preferred)
    if DEFAULT_RUNTIME_DIR.is_dir() and os.access(DEFAULT_RUNTIME_DIR, os.W_OK | os.X_OK):
        return str(preferred)
    return "/tmp/tspi-imx415-cam.sock"


DEFAULT_SOCKET_PATH = resolve_socket_path()


def _config_from_params(params: dict[str, Any], base: CameraConfig | None = None) -> CameraConfig:
    """Build a fresh, validated per-request CameraConfig without mutating `base`."""
    cfg = (base if base is not None else CameraConfig()).validated()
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

    raw_focus_pos = params.get("focus_pos", cfg.focus.position)
    resolved_focus_pos = resolve_focus_position(raw_focus_pos)
    focus_mode = params.get("focus_mode", cfg.focus.mode)
    if resolved_focus_pos is not None and focus_mode == "auto":
        focus_mode = "manual"

    focus = FocusConfig(
        mode=focus_mode,
        position=resolved_focus_pos,
        roi=focus_roi,  # type: ignore[arg-type]
        min_pos=cfg.focus.min_pos,
        max_pos=cfg.focus.max_pos,
        coarse_step=cfg.focus.coarse_step,
        fine_step=cfg.focus.fine_step,
        settle_ms=cfg.focus.settle_ms,
        settle_frames=cfg.focus.settle_frames,
        early_stop_drops=cfg.focus.early_stop_drops,
        slew_code=cfg.focus.slew_code,
    )

    exposure_val = params.get("exposure", cfg.exposure.exposure)
    gain_val = params.get("analogue_gain", cfg.exposure.analogue_gain)
    if "auto_exposure" in params:
        auto_exp = bool(params["auto_exposure"])
    elif params.get("exposure") is not None or params.get("analogue_gain") is not None:
        auto_exp = False
    else:
        auto_exp = cfg.exposure.auto

    exposure = ExposureConfig(
        auto=auto_exp,
        exposure=exposure_val,
        analogue_gain=gain_val,
        hflip=bool(params.get("hflip", cfg.exposure.hflip)),
        vflip=bool(params.get("vflip", cfg.exposure.vflip)),
        warmup_frames=int(params.get("warmup_frames", cfg.exposure.warmup_frames)),
        min_warmup_frames=cfg.exposure.min_warmup_frames,
        max_warmup_frames=cfg.exposure.max_warmup_frames,
        ae_stable_delta=cfg.exposure.ae_stable_delta,
    )
    raw_rot = params.get("rotation")
    if isinstance(raw_rot, bool):
        raise ValueError(f"rotation must be 0, 90, 180, or 270, got {raw_rot!r}")
    if raw_rot is not None:
        eff_rotation = int(raw_rot)
    else:
        eff_rotation = int(get_default_rotation()) if base is None else int(cfg.rotation)

    return CameraConfig(
        width=w,
        height=h,
        fps=float(params.get("fps", cfg.fps)),
        zoom=float(params.get("zoom", cfg.zoom)),
        zoom_center_x=float(params.get("zoom_center_x", cfg.zoom_center_x)),
        zoom_center_y=float(params.get("zoom_center_y", cfg.zoom_center_y)),
        crop_roi=crop_roi,  # type: ignore[arg-type]
        rotation=eff_rotation,  # type: ignore[arg-type]
        image_format=params.get("image_format", cfg.image_format),
        jpeg_quality=int(params.get("jpeg_quality", cfg.jpeg_quality)),
        focus=focus,
        exposure=exposure,
    ).validated()


def _recv_line_bounded(sock: socket.socket, max_bytes: int) -> bytes:
    """Receive one newline-terminated message with strict upper byte bound."""
    buf = bytearray()
    while True:
        chunk = sock.recv(min(65536, max_bytes - len(buf) + 1))
        if not chunk:
            break
        nl = chunk.find(b"\n")
        if nl != -1:
            buf.extend(chunk[:nl])
            if len(buf) > max_bytes:
                raise DaemonError(f"Message exceeds {max_bytes} byte limit")
            return bytes(buf)
        buf.extend(chunk)
        if len(buf) > max_bytes:
            raise DaemonError(f"Message exceeds {max_bytes} byte limit")
    return bytes(buf)


def _probe_existing_socket(sock_path: Path) -> None:
    """Refuse to clobber a live daemon socket; only remove stale sockets on ECONNREFUSED."""
    if not sock_path.exists():
        return
    probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    probe.settimeout(0.5)
    try:
        probe.connect(str(sock_path))
    except OSError as exc:
        if exc.errno in (errno.ECONNREFUSED, errno.ENOENT):
            try:
                sock_path.unlink()
            except FileNotFoundError:
                pass
            return
        raise DaemonError(f"Socket path {sock_path} exists and is unusable: {exc}") from exc
    else:
        raise DaemonError(f"Another camera daemon is already listening on {sock_path}")
    finally:
        probe.close()


class CameraDaemon:
    """Phone-camera style warm daemon: instant subsequent captures + auto-sleep on idle."""

    def __init__(
        self,
        socket_path: str | None = None,
        idle_timeout_sec: float = 15.0,
    ) -> None:
        self.socket_path = resolve_socket_path(socket_path)
        self.idle_timeout_sec = max(1.0, float(idle_timeout_sec))
        self._session_base_config = CameraConfig().validated()
        self._cam = IMX415Camera(self._session_base_config)
        self._mu = threading.Lock()
        self._last_activity = 0.0
        self._stop_evt = threading.Event()
        self._sock: socket.socket | None = None

    def _sleep_camera_locked(self, force_vcm_pd: bool = True) -> dict[str, Any]:
        was_open = self._cam.is_open
        sensor_id = self._cam.topology.sensor_i2c_id if self._cam.topology else "5-0037"
        vcm_pd = False
        vcm_state: dict[str, Any] | None = None

        if was_open:
            self._cam.close()
            vcm_pd = self._cam.vcm_powered_down
            time.sleep(0.08)
            pm = read_sensor_runtime_status(sensor_id)
            return {
                "was_open": True,
                "sensor_runtime_status": pm,
                "vcm_powered_down": vcm_pd,
                "low_power_idle": pm == "suspended" and vcm_pd,
            }

        if force_vcm_pd:
            try:
                forced = IMX415Camera.force_power_off()
                return {
                    "was_open": False,
                    "sensor_runtime_status": forced["sensor_runtime_status"],
                    "vcm_powered_down": forced["vcm_powered_down"],
                    "vcm_state": forced.get("vcm_state"),
                    "low_power_idle": forced["low_power_idle"],
                }
            except Exception:
                pass

        pm = read_sensor_runtime_status(sensor_id)
        return {
            "was_open": False,
            "sensor_runtime_status": pm,
            "vcm_powered_down": vcm_pd,
            "vcm_state": vcm_state,
            "low_power_idle": pm == "suspended" and vcm_pd,
        }

    def _watchdog_loop(self) -> None:
        while not self._stop_evt.wait(0.5):
            with self._mu:
                if (
                    self._cam.is_open
                    and self._last_activity > 0.0
                    and (time.monotonic() - self._last_activity) >= self.idle_timeout_sec
                ):
                    self._sleep_camera_locked(force_vcm_pd=False)

    def _handle_request(self, req: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(req, dict):
            return {"ok": False, "error": "Request must be a JSON object"}
        method = str(req.get("method", ""))
        params = req.get("params") or {}
        if not isinstance(params, dict):
            return {"ok": False, "error": "Request 'params' must be a JSON object"}

        with self._mu:
            # Read-only and shutdown methods MUST NOT reset self._last_activity!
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
                idle_sec = (
                    round(max(0.0, time.monotonic() - self._last_activity), 2)
                    if (self._cam.is_open and self._last_activity > 0.0)
                    else None
                )
                hw["daemon"] = {
                    "running": True,
                    "pid": os.getpid(),
                    "camera_open": self._cam.is_open,
                    "idle_timeout_sec": self.idle_timeout_sec,
                    "idle_seconds": idle_sec,
                    "socket_path": self.socket_path,
                }
                return {"ok": True, "result": hw}

            if method in ("close", "sleep", "off"):
                return {"ok": True, "result": self._sleep_camera_locked(force_vcm_pd=True)}

            if method == "shutdown":
                res = self._sleep_camera_locked(force_vcm_pd=True)
                self._stop_evt.set()
                return {"ok": True, "result": {**res, "daemon_stopping": True}}

            # Active camera methods update _last_activity
            if method == "open":
                cfg = _config_from_params(params, CameraConfig())
                self._session_base_config = cfg
                self._cam.config = cfg
                self._cam.open()
                self._last_activity = time.monotonic()
                return {
                    "ok": True,
                    "result": {
                        "camera_open": True,
                        "config": self._cam.config.as_dict(),
                    },
                }

            if method == "capture":
                cfg = _config_from_params(params, self._session_base_config)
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
                    max_inline_bytes=params.get("max_inline_bytes"),
                    inline_max_width=int(params.get("inline_max_width", 1280)),
                    close_after=bool(params.get("close_after", False)),
                )
                if self._cam.is_open:
                    self._last_activity = time.monotonic()
                return {"ok": True, "result": res.as_dict()}

            if method == "burst":
                if not params.get("output_dir"):
                    return {"ok": False, "error": "burst requires 'output_dir'"}
                cfg = _config_from_params(params, self._session_base_config)
                self._cam.config = cfg
                close_after = bool(params.get("close_after", True))
                if not self._cam.is_open:
                    self._cam.open()
                frames = self._cam.capture_burst(
                    output_dir=str(params["output_dir"]),
                    count=int(params.get("count", 3)),
                    interval_ms=int(params.get("interval_ms", 200)),
                    prefix=str(params.get("prefix", "burst")),
                    close_after=close_after,
                )
                if self._cam.is_open:
                    self._last_activity = time.monotonic()
                return {
                    "ok": True,
                    "result": {
                        "count": len(frames),
                        "frames": [f.as_dict() for f in frames],
                    },
                }

            if method == "focus":
                cfg = _config_from_params(params, self._session_base_config)
                if "resolution" not in params and "width" not in params and not self._cam.is_open:
                    cfg.width, cfg.height = 1280, 720
                self._cam.config = cfg
                if not self._cam.is_open:
                    self._cam.open()
                target_pos = params.get("position", params.get("focus_pos"))
                if target_pos is not None:
                    fres = self._cam.set_focus(target_pos)
                else:
                    fres = self._cam.autofocus(cfg.focus)
                if bool(params.get("close_after", False)):
                    self._cam.close()
                else:
                    self._last_activity = time.monotonic()
                return {"ok": True, "result": fres.as_dict()}

            if method == "video":
                if not params.get("output_path"):
                    return {"ok": False, "error": "video requires 'output_path'"}
                cfg = _config_from_params(params, self._session_base_config)
                self._cam.config = cfg
                if self._cam.is_open:
                    self._cam.close()
                vres = self._cam.record_video(
                    output_path=str(params["output_path"]),
                    duration_sec=float(params.get("duration_sec", 5.0)),
                    codec=params.get("codec", "h264"),
                    bitrate_kbps=int(params.get("bitrate_kbps", 8000)),
                )
                return {"ok": True, "result": vres.as_dict()}

            return {"ok": False, "error": f"Unknown daemon method: {method}"}

    def serve_forever(self) -> None:
        sock_path = Path(self.socket_path)
        sock_path.parent.mkdir(parents=True, exist_ok=True)
        _probe_existing_socket(sock_path)

        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            srv.bind(self.socket_path)
            # Restrict socket to owner + group (e.g. lckfb:video), never world-writable 0o666
            os.chmod(self.socket_path, 0o660)
            srv.listen(8)
            srv.settimeout(0.5)
            self._sock = srv
        except BaseException:
            srv.close()
            raise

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
                    try:
                        conn.settimeout(REQUEST_RECV_TIMEOUT_SEC)
                        raw_bytes = _recv_line_bounded(conn, MAX_REQUEST_BYTES)
                        raw = raw_bytes.decode("utf-8").strip()
                        if not raw:
                            continue
                        req = json.loads(raw)
                        conn.settimeout(60.0)
                        resp = self._handle_request(req)
                    except Exception as exc:
                        resp = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}

                    try:
                        conn.sendall((json.dumps(resp, ensure_ascii=False) + "\n").encode("utf-8"))
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        # Client hung up or timed out before reading response; keep daemon alive
                        pass
        finally:
            with self._mu:
                self._sleep_camera_locked(force_vcm_pd=False)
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

    def __init__(self, socket_path: str | None = None, timeout_sec: float = 60.0) -> None:
        self.socket_path = resolve_socket_path(socket_path)
        self.timeout_sec = timeout_sec

    def is_available(self) -> bool:
        if not Path(self.socket_path).exists():
            return False
        try:
            res = self.call("ping", timeout_sec=1.5)
            return bool(res.get("daemon_pid"))
        except Exception:
            return False

    def call(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        timeout_sec: float | None = None,
    ) -> dict[str, Any]:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(timeout_sec or self.timeout_sec)
        try:
            sock.connect(self.socket_path)
            payload = json.dumps({"method": method, "params": params or {}}, ensure_ascii=False) + "\n"
            sock.sendall(payload.encode("utf-8"))
            raw_bytes = _recv_line_bounded(sock, MAX_RESPONSE_BYTES)
            if not raw_bytes:
                raise DaemonError("Camera daemon closed connection without a response")
            data = json.loads(raw_bytes.decode("utf-8"))
        except OSError as exc:
            raise DaemonError(f"Cannot reach camera daemon at {self.socket_path}: {exc}") from exc
        except json.JSONDecodeError as exc:
            raise DaemonError(f"Invalid JSON response from camera daemon: {exc}") from exc
        finally:
            sock.close()

        if not data.get("ok"):
            raise DaemonError(str(data.get("error", "Unknown daemon error")))
        return data["result"]

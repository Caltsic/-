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
    _coerce_finite_float,
    _coerce_int,
    get_default_rotation,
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


def _config_from_params(params: dict[str, Any], base: CameraConfig | None = None) -> CameraConfig:
    """Build a fresh, validated per-request CameraConfig without mutating `base`."""
    return CameraConfig.from_mapping(
        params,
        base=base,
        default_rotation=(int(get_default_rotation()) if base is None else None),
        strict=False,
    )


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


def _reject_nonfinite_json(token: str) -> Any:
    raise ValueError(f"Non-finite JSON constant not allowed: {token}")


class CameraDaemon:
    """Phone-camera style warm daemon: instant subsequent captures + auto-sleep on idle."""

    def __init__(
        self,
        socket_path: str | None = None,
        idle_timeout_sec: float = 15.0,
    ) -> None:
        self.socket_path = resolve_socket_path(socket_path)
        self.idle_timeout_sec = max(1.0, _coerce_finite_float(idle_timeout_sec, "idle_timeout_sec"))
        self._session_base_config = CameraConfig().validated()
        self._cam = IMX415Camera(self._session_base_config)
        self._mu = threading.Lock()
        self._last_activity = 0.0
        self._stop_evt = threading.Event()
        self._sock: socket.socket | None = None

    def _open_camera_locked(self) -> None:
        self._cam.open()
        self._last_activity = time.monotonic()

    def _cleanup_after_error_locked(self, was_open: bool, close_after: bool) -> None:
        if (not was_open or close_after) and self._cam.is_open:
            self._cam.close()
            self._last_activity = 0.0
        elif self._cam.is_open:
            self._last_activity = time.monotonic()

    def _sleep_camera_locked(self, force_vcm_pd: bool = True) -> dict[str, Any]:
        was_open = self._cam.is_open
        sensor_id = self._cam.topology.sensor_i2c_id if self._cam.topology else "5-0037"

        if was_open:
            self._cam.close()
            self._last_activity = 0.0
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
            "vcm_powered_down": False,
            "vcm_state": None,
            "low_power_idle": False,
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
                self._open_camera_locked()
                return {
                    "ok": True,
                    "result": {
                        "camera_open": True,
                        "config": self._cam.config.as_dict(),
                    },
                }

            if method == "capture":
                cfg = _config_from_params(params, self._session_base_config)
                raw_max_inline = params.get("max_inline_bytes")
                max_inline = (
                    _coerce_int(raw_max_inline, "max_inline_bytes")
                    if raw_max_inline is not None
                    else None
                )
                raw_inline_w = params.get("inline_max_width")
                inline_w = _coerce_int(raw_inline_w, "inline_max_width") if raw_inline_w is not None else 1280
                include_base64 = bool(params.get("include_base64", False))
                close_after = bool(params.get("close_after", False))
                was_open = self._cam.is_open
                self._cam.config = cfg
                try:
                    if not was_open:
                        self._open_camera_locked()
                    cap_res = self._cam.snap(
                        output_path=params.get("output_path"),
                        include_base64=include_base64,
                        max_inline_bytes=max_inline,
                        inline_max_width=inline_w,
                        close_after=close_after,
                    )
                except BaseException:
                    self._cleanup_after_error_locked(was_open, close_after)
                    raise
                self._last_activity = time.monotonic() if self._cam.is_open else 0.0
                return {"ok": True, "result": cap_res.as_dict()}

            if method == "burst":
                if not params.get("output_dir"):
                    return {"ok": False, "error": "burst requires 'output_dir'"}
                cfg = _config_from_params(params, self._session_base_config)
                close_after = bool(params.get("close_after", True))
                raw_count = params.get("count")
                count = _coerce_int(raw_count, "count") if raw_count is not None else 3
                if count < 1:
                    raise ValueError(f"count must be >= 1, got {count}")
                raw_interval = params.get("interval_ms")
                interval_ms = _coerce_int(raw_interval, "interval_ms") if raw_interval is not None else 200
                if interval_ms < 0:
                    raise ValueError(f"interval_ms must be >= 0, got {interval_ms}")
                was_open = self._cam.is_open
                self._cam.config = cfg
                try:
                    if not was_open:
                        self._open_camera_locked()
                    frames = self._cam.capture_burst(
                        output_dir=str(params["output_dir"]),
                        count=count,
                        interval_ms=interval_ms,
                        prefix=str(params.get("prefix", "burst")),
                        close_after=close_after,
                    )
                except BaseException:
                    self._cleanup_after_error_locked(was_open, close_after)
                    raise
                self._last_activity = time.monotonic() if self._cam.is_open else 0.0
                return {
                    "ok": True,
                    "result": {
                        "count": len(frames),
                        "frames": [f.as_dict() for f in frames],
                    },
                }

            if method == "focus":
                cfg = _config_from_params(params, self._session_base_config)
                target_pos_raw = params.get("position", params.get("focus_pos"))
                target_pos = resolve_focus_position(target_pos_raw) if target_pos_raw is not None else None
                close_after = bool(params.get("close_after", False))
                was_open = self._cam.is_open
                if "resolution" not in params and "width" not in params and not was_open:
                    cfg.width, cfg.height = 1280, 720
                self._cam.config = cfg
                try:
                    if not was_open:
                        self._open_camera_locked()
                    if target_pos is not None:
                        fres = self._cam.set_focus(target_pos)
                    else:
                        fres = self._cam.autofocus(cfg.focus)
                except BaseException:
                    self._cleanup_after_error_locked(was_open, close_after)
                    raise
                if close_after:
                    self._cam.close()
                    self._last_activity = 0.0
                elif self._cam.is_open:
                    self._last_activity = time.monotonic()
                return {"ok": True, "result": fres.as_dict()}

            if method == "video":
                if not params.get("output_path"):
                    return {"ok": False, "error": "video requires 'output_path'"}
                cfg = _config_from_params(params, self._session_base_config)
                raw_dur = params.get("duration_sec")
                duration_sec = _coerce_finite_float(raw_dur, "duration_sec") if raw_dur is not None else 5.0
                if duration_sec <= 0:
                    raise ValueError(f"duration_sec must be > 0, got {duration_sec!r}")
                raw_br = params.get("bitrate_kbps")
                bitrate_kbps = _coerce_int(raw_br, "bitrate_kbps") if raw_br is not None else 8000
                if bitrate_kbps <= 0:
                    raise ValueError(f"bitrate_kbps must be > 0, got {bitrate_kbps!r}")
                codec = params.get("codec", "h264")
                if not isinstance(codec, str) or codec not in ("h264", "h265"):
                    raise ValueError(f"codec must be 'h264' or 'h265', got {codec!r}")
                self._cam.config = cfg
                if self._cam.is_open:
                    self._cam.close()
                    self._last_activity = 0.0
                vres = self._cam.record_video(
                    output_path=str(params["output_path"]),
                    duration_sec=duration_sec,
                    codec=codec,  # type: ignore[arg-type]
                    bitrate_kbps=bitrate_kbps,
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
                        req = json.loads(raw, parse_constant=_reject_nonfinite_json)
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

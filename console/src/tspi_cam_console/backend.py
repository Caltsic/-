"""Decoupled camera backend adapter calling ONLY public `tspi_cam` APIs.

Zero-idle-power guarantee:
  - Opening the console or calling `get_status()` never wakes the IMX415 sensor.
  - On-demand captures, bursts, focus checks, and video recordings immediately power
    down the sensor (`suspended`) and VCM (`PD=1`) when complete.
  - Optional live MJPEG preview closes the camera immediately when the last viewer
    disconnects, when Stop/Power Off is clicked, when `idle_timeout_sec` expires,
    when `max_preview_sec` elapses, or on SIGINT/SIGTERM.
"""

from __future__ import annotations

import base64
import os
import re
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Protocol

from tspi_cam import (
    CameraConfig,
    DaemonClient,
    ExposureConfig,
    FOCUS_PRESETS,
    FocusConfig,
    IMX415Camera,
    RESOLUTION_PRESETS,
    parse_resolution,
)
from tspi_cam.config import resolve_focus_position

_SAFE_FILENAME_RE = re.compile(r"^[A-Za-z0-9._-]+$")
_ALLOWED_PREVIEW_MAX_WIDTH = 1920
_ALLOWED_PREVIEW_MAX_HEIGHT = 1080


class ConsoleBackendProtocol(Protocol):
    """Minimal backend interface enabling deterministic mock unit testing of the HTTP server."""

    media_dir: Path

    def get_status(self) -> dict[str, Any]: ...
    def capture(self, params: dict[str, Any]) -> dict[str, Any]: ...
    def focus(self, params: dict[str, Any]) -> dict[str, Any]: ...
    def burst(self, params: dict[str, Any]) -> dict[str, Any]: ...
    def record_video(self, params: dict[str, Any]) -> dict[str, Any]: ...
    def power_off(self) -> dict[str, Any]: ...
    def acquire_preview(self, params: dict[str, Any]) -> None: ...
    def next_preview_frame(self) -> bytes | None: ...
    def update_preview_config(self, params: dict[str, Any]) -> dict[str, Any]: ...
    def release_preview(self) -> None: ...
    def stop_preview(self) -> dict[str, Any]: ...
    def list_media(self) -> list[dict[str, Any]]: ...
    def resolve_media_file(self, filename: str) -> Path | None: ...
    def shutdown(self) -> None: ...


def _default_media_dir() -> Path:
    uid = os.getuid() if hasattr(os, "getuid") else 0
    return Path(tempfile.gettempdir()) / f"tspi-cam-console-media-{uid}"


def build_camera_config(params: dict[str, Any], *, preview_mode: bool = False) -> CameraConfig:
    """Build a validated public `CameraConfig` from JSON request parameters."""
    default_res = "720p" if preview_mode else "1080p"
    res_spec = params.get("resolution") or default_res
    w, h = parse_resolution(str(res_spec))
    if params.get("width") is not None and params.get("height") is not None:
        w, h = parse_resolution((int(params["width"]), int(params["height"])))

    if preview_mode:
        w = min(w, _ALLOWED_PREVIEW_MAX_WIDTH)
        h = min(h, _ALLOWED_PREVIEW_MAX_HEIGHT)

    roi_raw = params.get("crop_roi")
    crop_roi = tuple(float(x) for x in roi_raw) if roi_raw is not None else None

    focus_roi_raw = params.get("focus_roi")
    focus_roi = tuple(float(x) for x in focus_roi_raw) if focus_roi_raw is not None else (0.25, 0.25, 0.5, 0.5)

    focus_pos = resolve_focus_position(params.get("focus_pos"))
    focus_mode = str(params.get("focus_mode", "auto"))
    if focus_pos is not None and focus_mode == "auto":
        focus_mode = "manual"

    exp_val = params.get("exposure")
    gain_val = params.get("analogue_gain")
    if "auto_exposure" in params:
        auto_exp = bool(params["auto_exposure"])
    else:
        auto_exp = exp_val is None and gain_val is None

    fmt = "jpeg" if preview_mode else str(params.get("image_format", "jpeg"))
    quality = int(params.get("jpeg_quality", 78 if preview_mode else 90))

    return CameraConfig(
        width=w,
        height=h,
        fps=float(params.get("fps", 30.0)),
        zoom=float(params.get("zoom", 1.0)),
        zoom_center_x=float(params.get("zoom_center_x", 0.5)),
        zoom_center_y=float(params.get("zoom_center_y", 0.5)),
        crop_roi=crop_roi,  # type: ignore[arg-type]
        rotation=int(params.get("rotation", 0)),  # type: ignore[arg-type]
        image_format=fmt,  # type: ignore[arg-type]
        jpeg_quality=quality,
        focus=FocusConfig(
            mode=focus_mode,  # type: ignore[arg-type]
            position=focus_pos,
            roi=focus_roi,  # type: ignore[arg-type]
        ),
        exposure=ExposureConfig(
            auto=auto_exp,
            exposure=int(exp_val) if exp_val is not None else None,
            analogue_gain=int(gain_val) if gain_val is not None else None,
            hflip=bool(params.get("hflip", False)),
            vflip=bool(params.get("vflip", False)),
        ),
    ).validated()


class CameraConsoleBackend:
    """Thread-safe controller coordinating on-demand actions and auto-sleeping live preview."""

    def __init__(
        self,
        *,
        media_dir: str | Path | None = None,
        idle_timeout_sec: float = 30.0,
        max_preview_sec: float = 300.0,
        max_media_files: int = 40,
        socket_path: str | None = None,
        use_daemon: bool = True,
    ) -> None:
        self.media_dir = Path(media_dir) if media_dir is not None else _default_media_dir()
        self.media_dir.mkdir(parents=True, exist_ok=True)
        try:
            os.chmod(self.media_dir, 0o700)
        except OSError:
            pass

        self.idle_timeout_sec = max(3.0, float(idle_timeout_sec))
        self.max_preview_sec = max(0.0, float(max_preview_sec))
        self.max_media_files = max(5, int(max_media_files))
        self.socket_path = socket_path
        self.use_daemon = bool(use_daemon)

        self._mu = threading.RLock()
        self._preview_cam: IMX415Camera | None = None
        self._preview_active = False
        self._preview_clients = 0
        self._preview_started_at = 0.0
        self._last_preview_activity = 0.0
        self._preview_frame_count = 0
        self._preview_fps = 0.0
        self._last_frame_ts = 0.0
        self._stop_evt = threading.Event()

        self._watchdog = threading.Thread(target=self._watchdog_loop, name="console-pm-watchdog", daemon=True)
        self._watchdog.start()

    def _daemon_client(self) -> DaemonClient | None:
        if not self.use_daemon:
            return None
        client = DaemonClient(socket_path=self.socket_path)
        return client if client.is_available() else None

    def _prune_media_locked(self) -> None:
        try:
            files = [p for p in self.media_dir.iterdir() if p.is_file() and not p.name.startswith(".")]
        except OSError:
            return
        if len(files) <= self.max_media_files:
            return
        files.sort(key=lambda p: p.stat().st_mtime)
        for stale in files[: len(files) - self.max_media_files]:
            try:
                stale.unlink()
            except OSError:
                pass

    def _unique_media_name(self, prefix: str, ext: str) -> str:
        now = time.time()
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        ms = int((now % 1.0) * 1000)
        clean_ext = ext.lstrip(".").lower()
        return f"{prefix}_{stamp}_{ms:03d}.{clean_ext}"

    def _stop_preview_locked(self) -> bool:
        was_open = self._preview_cam is not None
        self._preview_active = False
        self._preview_clients = 0
        self._preview_fps = 0.0
        self._last_frame_ts = 0.0
        if self._preview_cam is not None:
            cam = self._preview_cam
            self._preview_cam = None
            try:
                cam.close()
            except Exception:
                pass
        return was_open

    def _watchdog_loop(self) -> None:
        while not self._stop_evt.wait(1.0):
            now = time.monotonic()
            with self._mu:
                if self._preview_cam is None:
                    continue
                idle_elapsed = now - self._last_preview_activity
                total_elapsed = now - self._preview_started_at
                idle_expired = idle_elapsed >= self.idle_timeout_sec
                max_expired = self.max_preview_sec > 0.0 and total_elapsed >= self.max_preview_sec
                if idle_expired or max_expired:
                    self._stop_preview_locked()

    # ---- Public console operations ----

    def get_status(self) -> dict[str, Any]:
        with self._mu:
            preview_open = self._preview_cam is not None and self._preview_cam.is_open
            preview_clients = self._preview_clients
            preview_fps = round(self._preview_fps, 1) if preview_open else 0.0
            preview_uptime = round(max(0.0, time.monotonic() - self._preview_started_at), 1) if preview_open else 0.0
            preview_cfg = self._preview_cam.config.as_dict() if preview_open and self._preview_cam else None

        daemon = self._daemon_client()
        if daemon is not None:
            hw = daemon.call("status")
        else:
            hw = IMX415Camera.hardware_status()
            hw["daemon"] = {"running": False}

        hw["console"] = {
            "preview_active": preview_open,
            "preview_clients": preview_clients,
            "preview_fps": preview_fps,
            "preview_uptime_sec": preview_uptime,
            "idle_timeout_sec": self.idle_timeout_sec,
            "max_preview_sec": self.max_preview_sec,
            "preview_config": preview_cfg,
            "media_count": len(self.list_media()),
            "presets": {
                "resolutions": sorted(RESOLUTION_PRESETS.keys()),
                "focus": dict(FOCUS_PRESETS),
            },
        }
        return hw

    def capture(self, params: dict[str, Any]) -> dict[str, Any]:
        cfg = build_camera_config(params, preview_mode=False)
        ext = "png" if cfg.image_format == "png" else ("nv12" if cfg.image_format == "nv12" else "jpg")
        filename = self._unique_media_name("snap", ext)
        out_path = self.media_dir / filename

        with self._mu:
            # Stop live preview cleanly before taking full-res on-demand photo (zero lock conflict)
            self._stop_preview_locked()
            daemon = self._daemon_client()
            if daemon is not None:
                d_params = dict(params)
                d_params["output_path"] = str(out_path)
                d_params["include_base64"] = False
                d_params["close_after"] = True
                result = daemon.call("capture", d_params)
            else:
                res = IMX415Camera(cfg).snap(
                    output_path=out_path,
                    focus_pos=cfg.focus.position,
                    include_base64=False,
                    close_after=True,
                )
                result = res.as_dict()
            self._prune_media_locked()

        result["filename"] = filename
        result["media_url"] = f"/api/media/{filename}"
        return result

    def focus(self, params: dict[str, Any]) -> dict[str, Any]:
        cfg = build_camera_config(params, preview_mode=True)
        target_pos = cfg.focus.position

        with self._mu:
            # If live preview is open, focus in-place so the viewfinder snaps sharp immediately
            if self._preview_cam is not None and self._preview_cam.is_open:
                self._preview_cam.config.focus = cfg.focus
                fres = (
                    self._preview_cam.set_focus(target_pos)
                    if target_pos is not None
                    else self._preview_cam.autofocus(cfg.focus)
                )
                self._last_preview_activity = time.monotonic()
                out = fres.as_dict()
                out["preview_active"] = True
                return out

            # One-shot focus when idle: always power down cleanly afterward
            daemon = self._daemon_client()
            if daemon is not None:
                try:
                    daemon.call("close")
                except Exception:
                    pass
            with IMX415Camera(cfg) as cam:
                fres = cam.set_focus(target_pos) if target_pos is not None else cam.autofocus(cfg.focus)
            out = fres.as_dict()
            out["preview_active"] = False
            out["vcm_powered_down"] = bool(cam.vcm_powered_down)
            return out

    def burst(self, params: dict[str, Any]) -> dict[str, Any]:
        cfg = build_camera_config(params, preview_mode=False)
        count = max(1, min(10, int(params.get("count", 3))))
        interval_ms = max(0, min(5000, int(params.get("interval_ms", 200))))
        prefix = f"burst_{time.strftime('%Y%m%d_%H%M%S')}"

        with self._mu:
            self._stop_preview_locked()
            daemon = self._daemon_client()
            if daemon is not None:
                try:
                    daemon.call("close")
                except Exception:
                    pass
            frames = IMX415Camera(cfg).capture_burst(
                output_dir=self.media_dir,
                count=count,
                interval_ms=interval_ms,
                prefix=prefix,
                close_after=True,
            )
            self._prune_media_locked()

        items: list[dict[str, Any]] = []
        for frame in frames:
            item = frame.as_dict()
            if frame.path:
                fname = Path(frame.path).name
                item["filename"] = fname
                item["media_url"] = f"/api/media/{fname}"
            items.append(item)
        return {"count": len(items), "frames": items}

    def record_video(self, params: dict[str, Any]) -> dict[str, Any]:
        cfg = build_camera_config(params, preview_mode=False)
        duration_sec = max(0.5, min(60.0, float(params.get("duration_sec", 3.0))))
        codec = str(params.get("codec", "h264"))
        if codec not in ("h264", "h265"):
            raise ValueError(f"Unsupported codec '{codec}'; expected 'h264' or 'h265'.")
        bitrate_kbps = max(500, min(50000, int(params.get("bitrate_kbps", 6000))))
        filename = self._unique_media_name("clip", "mp4")
        out_path = self.media_dir / filename

        with self._mu:
            self._stop_preview_locked()
            daemon = self._daemon_client()
            if daemon is not None:
                try:
                    daemon.call("close")
                except Exception:
                    pass
            res = IMX415Camera(cfg).record_video(
                output_path=out_path,
                duration_sec=duration_sec,
                codec=codec,  # type: ignore[arg-type]
                bitrate_kbps=bitrate_kbps,
            )
            self._prune_media_locked()

        out = res.as_dict()
        out["filename"] = filename
        out["media_url"] = f"/api/media/{filename}"
        return out

    def power_off(self) -> dict[str, Any]:
        with self._mu:
            preview_stopped = self._stop_preview_locked()
            daemon = self._daemon_client()
            if daemon is not None:
                res = daemon.call("close")
            else:
                res = IMX415Camera.force_power_off()
        res["preview_stopped"] = preview_stopped
        return res

    # ---- Live MJPEG preview lifecycle ----

    def acquire_preview(self, params: dict[str, Any]) -> None:
        cfg = build_camera_config(params, preview_mode=True)
        with self._mu:
            # Close warm daemon camera first if running so exclusive lock won't collide
            daemon = self._daemon_client()
            if daemon is not None:
                try:
                    daemon.call("close")
                except Exception:
                    pass

            if self._preview_cam is None or not self._preview_cam.is_open:
                cam = IMX415Camera(cfg)
                cam.open()
                try:
                    if cfg.focus.position is not None:
                        cam.set_focus(cfg.focus.position)
                    elif cfg.focus.mode == "auto":
                        cam.autofocus(cfg.focus)
                except Exception:
                    # Keep preview functional even if optional AF fails
                    pass
                self._preview_cam = cam
                now = time.monotonic()
                self._preview_started_at = now
                self._last_preview_activity = now
                self._preview_frame_count = 0
                self._preview_fps = 0.0
                self._last_frame_ts = 0.0

            self._preview_active = True
            self._preview_clients += 1
            self._last_preview_activity = time.monotonic()

    def next_preview_frame(self) -> bytes | None:
        with self._mu:
            if not self._preview_active or self._preview_cam is None or not self._preview_cam.is_open:
                return None
            res = self._preview_cam.snap(
                output_path=None,
                image_format="jpeg",
                focus_mode="keep",
                include_base64=True,
                close_after=False,
            )
            now = time.monotonic()
            self._last_preview_activity = now
            self._preview_frame_count += 1
            if self._last_frame_ts > 0.0:
                dt = now - self._last_frame_ts
                if dt > 0.0:
                    inst_fps = 1.0 / dt
                    self._preview_fps = inst_fps if self._preview_fps == 0.0 else (0.7 * self._preview_fps + 0.3 * inst_fps)
            self._last_frame_ts = now
            if not res.base64_data:
                return None
            return base64.b64decode(res.base64_data)

    def update_preview_config(self, params: dict[str, Any]) -> dict[str, Any]:
        cfg = build_camera_config(params, preview_mode=True)
        with self._mu:
            if self._preview_cam is None or not self._preview_cam.is_open:
                return {"preview_active": False, "config": cfg.as_dict()}
            cam = self._preview_cam
            if (cfg.width, cfg.height) != (cam.config.width, cam.config.height):
                cam.set_resolution((cfg.width, cfg.height))
            cam.set_zoom(
                zoom=cfg.zoom,
                center_x=cfg.zoom_center_x,
                center_y=cfg.zoom_center_y,
                roi=cfg.crop_roi,
            )
            cam.config.rotation = cfg.rotation
            cam.config.jpeg_quality = cfg.jpeg_quality
            cam.set_exposure(
                auto=cfg.exposure.auto,
                exposure=cfg.exposure.exposure,
                analogue_gain=cfg.exposure.analogue_gain,
                hflip=cfg.exposure.hflip,
                vflip=cfg.exposure.vflip,
            )
            cam.set_fps(cfg.fps)
            cam.config.focus = cfg.focus
            if cfg.focus.position is not None:
                cam.set_focus(cfg.focus.position)
            elif cfg.focus.mode == "off":
                cam.snap(output_path=None, focus_mode="off", include_base64=False, close_after=False)
            self._last_preview_activity = time.monotonic()
            return {"preview_active": True, "config": cam.config.as_dict()}

    def release_preview(self) -> None:
        with self._mu:
            self._preview_clients = max(0, self._preview_clients - 1)
            if self._preview_clients == 0:
                self._stop_preview_locked()

    def stop_preview(self) -> dict[str, Any]:
        with self._mu:
            was_open = self._stop_preview_locked()
        if was_open:
            time.sleep(0.08)
        st = IMX415Camera.force_power_off()
        return {"was_open": was_open, **st}

    # ---- Media gallery & safe path resolution ----

    def list_media(self) -> list[dict[str, Any]]:
        items: list[dict[str, Any]] = []
        try:
            entries = [p for p in self.media_dir.iterdir() if p.is_file() and not p.name.startswith(".")]
        except OSError:
            return []
        entries.sort(key=lambda p: p.stat().st_mtime, reverse=True)
        for p in entries[: self.max_media_files]:
            st = p.stat()
            ext = p.suffix.lower()
            kind = "video" if ext == ".mp4" else "image"
            items.append(
                {
                    "filename": p.name,
                    "kind": kind,
                    "size_bytes": st.st_size,
                    "mtime": st.st_mtime,
                    "media_url": f"/api/media/{p.name}",
                }
            )
        return items

    def resolve_media_file(self, filename: str) -> Path | None:
        if not filename or not _SAFE_FILENAME_RE.match(filename) or ".." in filename:
            return None
        base = self.media_dir.resolve()
        candidate = (base / filename).resolve()
        if candidate.parent != base or not candidate.is_file():
            return None
        return candidate

    def shutdown(self) -> None:
        self._stop_evt.set()
        with self._mu:
            self._stop_preview_locked()

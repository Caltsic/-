"""Zero-dependency MCP (Model Context Protocol, JSON-RPC 2.0 over stdio) server for on-board agents.

Designed for fast, reliable, low-context-overhead camera invocation by on-board AI agents
(`agy`, `codex`, etc.) in both intermittent (one-shot zero idle power) and continuous
multi-step (in-process auto-sleeping warm session or shared `tspi-cam-daemon`) workflows.
"""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

from .camera import IMX415Camera
from .config import (
    CameraConfig,
    ExposureConfig,
    FocusConfig,
    SENSOR_MAX_HEIGHT,
    SENSOR_MAX_WIDTH,
    get_default_rotation,
    parse_resolution,
    resolve_focus_position,
)
from .daemon import DaemonClient, resolve_socket_path
from .discovery import read_sensor_runtime_status

PROTOCOL_VERSION = "2024-11-05"
SERVER_INFO = {
    "name": "tspi-imx415-cam",
    "version": "0.3.0",
}

# 128 KiB default inline preview cap avoids the 1080p-larger-than-4K inversion while
# always saving full-resolution photos to `output_path`.
DEFAULT_MAX_INLINE_BYTES = 131_072
DEFAULT_INLINE_MAX_WIDTH = 1280
DEFAULT_MCP_IDLE_TIMEOUT_SEC = 15.0
DEFAULT_MCP_LOCK_TIMEOUT_SEC = 5.0

MCP_INSTRUCTIONS = (
    "TaishanPi RK3576 IMX415 8MP AF camera. "
    "1) Zero idle power is automatic: keep_warm=false (default) immediately suspends IMX415 "
    "and powers down VCM (check sensor_power_after & vcm_powered_down; no need to call "
    "camera_status/camera_power_off afterward). "
    "2) Rotation: if a photo looks sideways, pass rotation=90|180|270 clockwise directly to "
    "camera_capture/camera_burst/camera_record_video (never write PIL/cv2/gcc rotation scripts). "
    "3) Single-shot focus: pass focus_pos directly to camera_capture instead of calling camera_focus first. "
    "4) Multi-step vision (wide->zoom->detail or focus->capture): pass keep_warm=true on intermediate "
    "calls (focus_mode='keep' preserves focus) and keep_warm=false on the final call; idle sessions "
    "auto-sleep after 15s and on exit. "
    "5) Viewing images: clients that natively read MCP image blocks use return_image=true (default, "
    "<=128KiB preview); clients that offload MCP images to disk (e.g. agy) should pass "
    "return_image=false and read `path` directly."
)

TOOL_DEFINITIONS: list[dict[str, Any]] = [
    {
        "name": "camera_status",
        "description": "Non-waking status: topology, runtime PM, VCM power_down/coil_state, default_rotation, warm session.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "camera_capture",
        "description": (
            "Capture photo (saved full-res to output_path; auto-suspends sensor & VCM when keep_warm=false). "
            "Use rotation=0|90|180|270 if sideways; focus_pos for manual focus; keep_warm=true for multi-step calls."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_path": {"type": "string", "description": "Save path (default /tmp/tspi_cam_*.jpg)."},
                "resolution": {"type": "string", "description": "4k|2k|1080p|720p|480p or WxH (default 1080p)."},
                "zoom": {"type": "number", "description": "ISP crop zoom 1.0..8.0 (<=2x lossless at 1080p)."},
                "zoom_center_x": {"type": "number"},
                "zoom_center_y": {"type": "number"},
                "crop_roi": {"type": "array", "items": {"type": "number"}},
                "focus_mode": {"type": "string", "enum": ["auto", "manual", "keep", "off"]},
                "focus_pos": {"description": "0..1023 or infinity|far|mid|near|macro (implies manual)."},
                "focus_roi": {"type": "array", "items": {"type": "number"}},
                "fps": {"type": "number"},
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270], "description": "Clockwise deg (omit for config default)."},
                "hflip": {"type": "boolean"},
                "vflip": {"type": "boolean"},
                "auto_exposure": {"type": "boolean"},
                "exposure": {"type": "integer"},
                "analogue_gain": {"type": "integer"},
                "image_format": {"type": "string", "enum": ["jpeg", "png"]},
                "jpeg_quality": {"type": "integer"},
                "return_image": {"type": "boolean", "description": "Include MCP image preview (default true; set false if reading path via read_file)."},
                "max_inline_bytes": {"type": "integer", "description": "Inline preview byte cap (default 131072)."},
                "inline_max_width": {"type": "integer"},
                "keep_warm": {"type": "boolean", "description": "Keep warm for fast follow-up calls (auto-sleeps on idle)."},
                "include_focus_curve": {"type": "boolean"},
            },
        },
    },
    {
        "name": "camera_focus",
        "description": (
            "Run CDAF or move VCM (0..1023 or preset). Use keep_warm=true to hold focus for next camera_capture(focus_mode='keep'); "
            "for single shots pass focus_pos directly to camera_capture."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "mode": {"type": "string", "enum": ["auto", "manual"]},
                "focus_pos": {"description": "0..1023 or infinity|far|mid|near|macro."},
                "focus_roi": {"type": "array", "items": {"type": "number"}},
                "resolution": {"type": "string"},
                "keep_warm": {"type": "boolean"},
                "include_focus_curve": {"type": "boolean"},
            },
        },
    },
    {
        "name": "camera_burst",
        "description": "Capture rapid burst frames in one warm session, then auto-suspend unless keep_warm=true.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_dir": {"type": "string"},
                "count": {"type": "integer"},
                "interval_ms": {"type": "integer"},
                "prefix": {"type": "string"},
                "resolution": {"type": "string"},
                "zoom": {"type": "number"},
                "zoom_center_x": {"type": "number"},
                "zoom_center_y": {"type": "number"},
                "crop_roi": {"type": "array", "items": {"type": "number"}},
                "focus_mode": {"type": "string", "enum": ["auto", "manual", "keep", "off"]},
                "focus_pos": {"description": "0..1023 or preset."},
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270]},
                "image_format": {"type": "string", "enum": ["jpeg", "png"]},
                "jpeg_quality": {"type": "integer"},
                "keep_warm": {"type": "boolean"},
            },
        },
    },
    {
        "name": "camera_record_video",
        "description": "Record hardware H.264/H.265 MP4 clip, then immediately suspend sensor & VCM.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_path": {"type": "string", "description": "Output MP4 path."},
                "duration_sec": {"type": "number"},
                "resolution": {"type": "string"},
                "fps": {"type": "number"},
                "zoom": {"type": "number"},
                "zoom_center_x": {"type": "number"},
                "zoom_center_y": {"type": "number"},
                "crop_roi": {"type": "array", "items": {"type": "number"}},
                "codec": {"type": "string", "enum": ["h264", "h265"]},
                "bitrate_kbps": {"type": "integer"},
                "focus_mode": {"type": "string", "enum": ["auto", "manual", "off"]},
                "focus_pos": {"description": "0..1023 or preset."},
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270]},
                "hflip": {"type": "boolean"},
                "vflip": {"type": "boolean"},
            },
            "required": ["output_path"],
        },
    },
    {
        "name": "camera_power_off",
        "description": "Close warm session, suspend IMX415 sensor, and cut VCM coil current (PD=1).",
        "inputSchema": {"type": "object", "properties": {}},
    },
]


def _resolve_mcp_idle_timeout(idle_timeout_sec: float | None = None) -> float:
    if idle_timeout_sec is not None:
        val = float(idle_timeout_sec)
        if not math.isfinite(val):
            raise ValueError(f"idle_timeout_sec must be finite, got {idle_timeout_sec!r}")
        return max(1.0, min(120.0, val))
    env_val = os.environ.get("TSPI_CAM_MCP_IDLE_TIMEOUT", "").strip()
    if env_val:
        try:
            val = float(env_val)
            if math.isfinite(val):
                return max(1.0, min(120.0, val))
        except ValueError:
            pass
    return DEFAULT_MCP_IDLE_TIMEOUT_SEC


def _resolve_mcp_lock_timeout() -> float:
    env_val = os.environ.get("TSPI_CAM_MCP_LOCK_TIMEOUT", "").strip()
    if env_val:
        try:
            val = float(env_val)
            if math.isfinite(val):
                return max(0.5, min(60.0, val))
        except ValueError:
            pass
    return DEFAULT_MCP_LOCK_TIMEOUT_SEC


def _arg(args: dict[str, Any], key: str, default: Any) -> Any:
    """Fetch an optional MCP tool argument, treating explicit JSON `null` (`None`) as omitted."""
    val = args.get(key)
    return default if val is None else val


def _compact_json(data: Any) -> str:
    return json.dumps(data, ensure_ascii=False, separators=(",", ":"))


def _compact_focus(fdict: dict[str, Any] | None, *, include_curve: bool = False) -> dict[str, Any] | None:
    if not isinstance(fdict, dict):
        return fdict
    out = dict(fdict)
    if not include_curve:
        out.pop("sweep_curve", None)
    return out


def _compact_capture(
    res_dict: dict[str, Any],
    *,
    include_curve: bool = False,
    warm_idle_timeout: float | None = None,
) -> dict[str, Any]:
    """Strip low-value/redundant telemetry from MCP capture text to minimize token overhead."""
    out = dict(res_dict)
    out.pop("base64_data", None)
    out.pop("ae_warmup_frames", None)
    out.pop("frame_sequence", None)
    out.pop("frame_timestamp_sec", None)
    out.pop("timestamp", None)
    out.pop("inline_image_mime", None)

    crop = out.get("crop_rect")
    if (
        out.get("zoom", 1.0) == 1.0
        and isinstance(crop, dict)
        and crop.get("left") == 0
        and crop.get("top") == 0
        and crop.get("width") == SENSOR_MAX_WIDTH
        and crop.get("height") == SENSOR_MAX_HEIGHT
    ):
        out.pop("crop_rect", None)

    if isinstance(out.get("focus"), dict):
        out["focus"] = _compact_focus(out["focus"], include_curve=include_curve)

    if out.get("sensor_power_after") == "active" and warm_idle_timeout is not None:
        out["warm_session"] = True
        out["warm_idle_timeout_sec"] = warm_idle_timeout
    return out


def _compact_status(data: dict[str, Any]) -> dict[str, Any]:
    """Return concise, unambiguous hardware/PM/VCM/warm-session status for agents."""
    topo = data.get("topology") or {}
    slim_topo = {
        k: topo[k]
        for k in (
            "sensor_name",
            "video_device",
            "vcm_addr_hex",
            "rkaiq_running",
            "runtime_status",
        )
        if k in topo
    }
    out: dict[str, Any] = {
        "topology": slim_topo,
        "vcm_state": data.get("vcm_state"),
        "low_power_idle": data.get("low_power_idle"),
        "default_rotation": get_default_rotation(),
    }
    if "daemon" in data:
        out["daemon"] = data["daemon"]
    if "warm_session" in data:
        out["warm_session"] = data["warm_session"]
    return out


class MCPWarmSession:
    """In-process auto-sleeping warm camera manager for `tspi-cam mcp`.

    Enables fast multi-step agent vision (`keep_warm=true`, including holding focus between
    `camera_focus` and `camera_capture` and fast same-fd warm zoom) with zero permanent
    background daemon, while strictly guaranteeing zero idle power via an idle watchdog
    timer and unconditional cleanup on `keep_warm=false`, `camera_power_off`, EOF, or SIGTERM.
    """

    def __init__(self, idle_timeout_sec: float | None = None) -> None:
        self.idle_timeout_sec = _resolve_mcp_idle_timeout(idle_timeout_sec)
        self._mu = threading.RLock()
        self._cam: IMX415Camera | None = None
        self._last_activity: float = 0.0
        self._timer: threading.Timer | None = None
        self._timer_gen: int = 0
        self._closed: bool = False

    @property
    def is_open(self) -> bool:
        with self._mu:
            return self._cam is not None and self._cam.is_open

    def _cancel_timer_locked(self) -> None:
        self._timer_gen += 1
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None

    def _schedule_timer_locked(self, delay_sec: float) -> None:
        self._timer_gen += 1
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        if self._closed or self._cam is None or not self._cam.is_open:
            return
        gen = self._timer_gen
        t = threading.Timer(max(0.05, delay_sec), self._on_idle_timeout, args=(gen,))
        t.daemon = True
        t.start()
        self._timer = t

    def _arm_timer_locked(self) -> None:
        self._last_activity = time.monotonic()
        self._schedule_timer_locked(self.idle_timeout_sec)

    def _on_idle_timeout(self, gen: int) -> None:
        with self._mu:
            if gen != self._timer_gen or self._closed or self._cam is None or not self._cam.is_open:
                return
            remaining = self.idle_timeout_sec - (time.monotonic() - self._last_activity)
            if remaining > 0.05:
                self._schedule_timer_locked(remaining)
                return
            self._close_cam_locked()

    def _close_cam_locked(self) -> tuple[bool, bool, str]:
        """Close active camera session under lock; return (was_open, vcm_pd, sensor_pm)."""
        self._cancel_timer_locked()
        cam = self._cam
        self._cam = None
        if cam is None or not cam.is_open:
            return False, False, read_sensor_runtime_status("5-0037")
        sensor_id = cam.topology.sensor_i2c_id if cam.topology else "5-0037"
        cam.close()
        vcm_pd = cam.vcm_powered_down
        time.sleep(0.08)
        return True, vcm_pd, read_sensor_runtime_status(sensor_id)

    def close_if_open(self) -> bool:
        """Close only the in-process warm camera if open (no external I2C side effects)."""
        with self._mu:
            was_open, _, _ = self._close_cam_locked()
            return was_open

    def _acquire_cam_locked(self, cfg: CameraConfig) -> IMX415Camera:
        if self._closed:
            raise RuntimeError("MCPWarmSession is closed")
        if self._cam is None or not self._cam.is_open:
            self._cam = IMX415Camera(cfg)
            self._cam.open()
        else:
            self._cam.config = cfg.validated()
        return self._cam

    def status_dict(self) -> dict[str, Any]:
        with self._mu:
            cam_open = self._cam is not None and self._cam.is_open
            idle_sec = (
                round(max(0.0, time.monotonic() - self._last_activity), 2)
                if (cam_open and self._last_activity > 0.0)
                else 0.0
            )
            return {
                "mode": "in_process_mcp",
                "camera_open": cam_open,
                "idle_timeout_sec": self.idle_timeout_sec,
                "idle_seconds": idle_sec,
            }

    def capture(
        self,
        cfg: CameraConfig,
        *,
        output_path: str,
        focus_pos: int | None,
        return_image: bool,
        max_inline_bytes: int,
        inline_max_width: int,
        keep_warm: bool,
    ) -> dict[str, Any]:
        with self._mu:
            self._cancel_timer_locked()
            try:
                cam = self._acquire_cam_locked(cfg)
                res = cam.snap(
                    output_path=output_path,
                    focus_pos=focus_pos,
                    include_base64=return_image,
                    max_inline_bytes=max_inline_bytes if return_image else None,
                    inline_max_width=inline_max_width,
                    close_after=not keep_warm,
                )
                if keep_warm and cam.is_open:
                    self._arm_timer_locked()
                else:
                    self._cam = None
                return res.as_dict()
            except BaseException:
                self._close_cam_locked()
                raise

    def focus(
        self,
        cfg: CameraConfig,
        *,
        focus_pos: int | None,
        keep_warm: bool,
    ) -> dict[str, Any]:
        with self._mu:
            self._cancel_timer_locked()
            try:
                cam = self._acquire_cam_locked(cfg)
                fres = cam.set_focus(focus_pos) if focus_pos is not None else cam.autofocus(cfg.focus)
                res_dict = fres.as_dict()
                if keep_warm and cam.is_open:
                    self._arm_timer_locked()
                    res_dict["sensor_power_after"] = "active"
                    res_dict["vcm_powered_down"] = False
                    res_dict["warm_session"] = True
                    res_dict["warm_idle_timeout_sec"] = self.idle_timeout_sec
                else:
                    _, vcm_pd, pm = self._close_cam_locked()
                    res_dict["sensor_power_after"] = pm
                    res_dict["vcm_powered_down"] = vcm_pd
                return res_dict
            except BaseException:
                self._close_cam_locked()
                raise

    def burst(
        self,
        cfg: CameraConfig,
        *,
        output_dir: str,
        count: int,
        interval_ms: int,
        prefix: str,
        keep_warm: bool,
    ) -> dict[str, Any]:
        with self._mu:
            self._cancel_timer_locked()
            try:
                cam = self._acquire_cam_locked(cfg)
                frames = cam.capture_burst(
                    output_dir=output_dir,
                    count=count,
                    interval_ms=interval_ms,
                    prefix=prefix,
                    close_after=not keep_warm,
                )
                if keep_warm and cam.is_open:
                    self._arm_timer_locked()
                    return {
                        "count": len(frames),
                        "frames": [f.as_dict() for f in frames],
                        "warm_session": True,
                        "warm_idle_timeout_sec": self.idle_timeout_sec,
                    }
                self._cam = None
                return {"count": len(frames), "frames": [f.as_dict() for f in frames]}
            except BaseException:
                self._close_cam_locked()
                raise

    def record_video(
        self,
        cfg: CameraConfig,
        *,
        output_path: str,
        duration_sec: float,
        codec: str,
        bitrate_kbps: int,
    ) -> dict[str, Any]:
        with self._mu:
            # Release warm session before spawning MPP video pipeline on /dev/video42
            self._close_cam_locked()
            res = IMX415Camera(cfg).record_video(
                output_path=output_path,
                duration_sec=duration_sec,
                codec=codec,  # type: ignore[arg-type]
                bitrate_kbps=bitrate_kbps,
            )
            return res.as_dict()

    def power_off(self) -> dict[str, Any]:
        with self._mu:
            was_open, _, _ = self._close_cam_locked()
            forced = IMX415Camera.force_power_off()
            forced["was_open"] = was_open
            return forced

    def close(self) -> None:
        with self._mu:
            self._closed = True
            self._close_cam_locked()


def _effective_mcp_rotation(args: dict[str, Any]) -> int:
    raw = args.get("rotation")
    if raw is None:
        return int(get_default_rotation())
    if isinstance(raw, bool):
        raise ValueError(f"rotation must be 0, 90, 180, or 270, got {raw!r}")
    return int(raw)


def _build_direct_config(args: dict[str, Any], default_res: str = "1080p") -> tuple[CameraConfig, int | None]:
    w, h = parse_resolution(str(_arg(args, "resolution", default_res)))
    roi_raw = args.get("crop_roi")
    crop_roi = tuple(float(x) for x in roi_raw) if roi_raw else None
    focus_roi_raw = args.get("focus_roi")
    focus_roi = tuple(float(x) for x in focus_roi_raw) if focus_roi_raw else (0.25, 0.25, 0.5, 0.5)

    focus_pos = resolve_focus_position(args.get("focus_pos"))
    focus_mode = str(_arg(args, "focus_mode", _arg(args, "mode", "auto")))
    if focus_pos is not None and focus_mode == "auto":
        focus_mode = "manual"

    exp_val = args.get("exposure")
    gain_val = args.get("analogue_gain")
    if args.get("auto_exposure") is not None:
        auto_exp = bool(args["auto_exposure"])
    else:
        auto_exp = exp_val is None and gain_val is None

    cfg = CameraConfig(
        width=w,
        height=h,
        fps=float(_arg(args, "fps", 30.0)),
        zoom=float(_arg(args, "zoom", 1.0)),
        zoom_center_x=float(_arg(args, "zoom_center_x", 0.5)),
        zoom_center_y=float(_arg(args, "zoom_center_y", 0.5)),
        crop_roi=crop_roi,  # type: ignore[arg-type]
        rotation=_effective_mcp_rotation(args),  # type: ignore[arg-type]
        image_format=str(_arg(args, "image_format", "jpeg")),  # type: ignore[arg-type]
        jpeg_quality=int(_arg(args, "jpeg_quality", 90)),
        focus=FocusConfig(
            mode=focus_mode,  # type: ignore[arg-type]
            position=focus_pos,
            roi=focus_roi,  # type: ignore[arg-type]
        ),
        exposure=ExposureConfig(
            auto=auto_exp,
            exposure=exp_val,
            analogue_gain=gain_val,
            hflip=bool(_arg(args, "hflip", False)),
            vflip=bool(_arg(args, "vflip", False)),
        ),
        lock_timeout_sec=_resolve_mcp_lock_timeout(),
    ).validated()
    return cfg, focus_pos


def _execute_tool(
    name: str,
    args: dict[str, Any],
    socket_path: str | None = None,
    session: MCPWarmSession | None = None,
) -> dict[str, Any]:
    client = DaemonClient(socket_path=resolve_socket_path(socket_path))
    use_daemon = client.is_available()

    if name == "camera_status":
        data = client.call("status") if use_daemon else IMX415Camera.hardware_status()
        if not use_daemon and session is not None:
            data["warm_session"] = session.status_dict()
        return {"content": [{"type": "text", "text": _compact_json(_compact_status(data))}]}

    if name == "camera_power_off":
        if use_daemon:
            if session is not None:
                session.close_if_open()
            data = client.call("close")
        elif session is not None:
            data = session.power_off()
        else:
            data = IMX415Camera.force_power_off()
        return {"content": [{"type": "text", "text": _compact_json(data)}]}

    if name == "camera_capture":
        fmt = str(_arg(args, "image_format", "jpeg"))
        ext = "png" if fmt == "png" else "jpg"
        out_path = _arg(args, "output_path", "")
        if not out_path:
            out_path = str(Path(tempfile.gettempdir()) / f"tspi_cam_{int(time.time() * 1000)}.{ext}")

        return_image = bool(_arg(args, "return_image", True))
        max_inline_bytes = int(_arg(args, "max_inline_bytes", DEFAULT_MAX_INLINE_BYTES))
        inline_max_width = int(_arg(args, "inline_max_width", DEFAULT_INLINE_MAX_WIDTH))
        keep_warm = bool(_arg(args, "keep_warm", False))
        include_curve = bool(_arg(args, "include_focus_curve", False))

        warm_timeout: float | None = None
        if use_daemon:
            if session is not None:
                session.close_if_open()
            focus_pos = resolve_focus_position(args.get("focus_pos"))
            focus_mode = str(_arg(args, "focus_mode", "auto"))
            if focus_pos is not None and focus_mode == "auto":
                focus_mode = "manual"
            params = {k: v for k, v in args.items() if v is not None}
            params["rotation"] = _effective_mcp_rotation(args)
            params["focus_mode"] = focus_mode
            params["focus_pos"] = focus_pos
            params["output_path"] = out_path
            params["include_base64"] = return_image
            params["max_inline_bytes"] = max_inline_bytes
            params["inline_max_width"] = inline_max_width
            params["close_after"] = not keep_warm
            res_dict = client.call("capture", params)
            if keep_warm and res_dict.get("sensor_power_after") == "active":
                res_dict["warm_session"] = True
        elif session is not None:
            cfg, focus_pos = _build_direct_config(args)
            res_dict = session.capture(
                cfg,
                output_path=out_path,
                focus_pos=focus_pos,
                return_image=return_image,
                max_inline_bytes=max_inline_bytes,
                inline_max_width=inline_max_width,
                keep_warm=keep_warm,
            )
            warm_timeout = session.idle_timeout_sec if keep_warm else None
        else:
            cfg, focus_pos = _build_direct_config(args)
            cam = IMX415Camera(cfg)
            res = cam.snap(
                output_path=out_path,
                focus_pos=focus_pos,
                include_base64=return_image,
                max_inline_bytes=max_inline_bytes if return_image else None,
                inline_max_width=inline_max_width,
                close_after=True,
            )
            res_dict = res.as_dict()

        b64 = res_dict.pop("base64_data", None)
        inline_mime = res_dict.get("inline_image_mime")
        compact_meta = _compact_capture(
            res_dict,
            include_curve=include_curve,
            warm_idle_timeout=warm_timeout,
        )
        content: list[dict[str, Any]] = [
            {"type": "text", "text": _compact_json(compact_meta)}
        ]
        if return_image and b64:
            mime = inline_mime or ("image/png" if res_dict.get("image_format") == "png" else "image/jpeg")
            content.append({"type": "image", "data": b64, "mimeType": mime})
        return {"content": content}

    if name == "camera_focus":
        keep_warm = bool(_arg(args, "keep_warm", False))
        include_curve = bool(_arg(args, "include_focus_curve", False))
        focus_pos = resolve_focus_position(args.get("focus_pos"))
        if use_daemon:
            if session is not None:
                session.close_if_open()
            params = {
                "resolution": _arg(args, "resolution", "720p"),
                "focus_mode": "manual" if focus_pos is not None else _arg(args, "mode", "auto"),
                "position": focus_pos,
                "focus_roi": args.get("focus_roi"),
                "close_after": not keep_warm,
            }
            res_dict = client.call("focus", params)
            if keep_warm:
                res_dict.setdefault("warm_session", True)
        elif session is not None:
            cfg, resolved_pos = _build_direct_config(args, default_res="720p")
            res_dict = session.focus(cfg, focus_pos=resolved_pos, keep_warm=keep_warm)
        else:
            cfg, resolved_pos = _build_direct_config(args, default_res="720p")
            with IMX415Camera(cfg) as cam:
                fres = cam.set_focus(resolved_pos) if resolved_pos is not None else cam.autofocus(cfg.focus)
                sensor_id = cam.topology.sensor_i2c_id if cam.topology else "5-0037"
            vcm_pd = cam.vcm_powered_down
            time.sleep(0.08)
            res_dict = fres.as_dict()
            res_dict["vcm_powered_down"] = vcm_pd
            res_dict["sensor_power_after"] = read_sensor_runtime_status(sensor_id)
        compact_focus = _compact_focus(res_dict, include_curve=include_curve)
        return {"content": [{"type": "text", "text": _compact_json(compact_focus)}]}

    if name == "camera_burst":
        out_dir = _arg(args, "output_dir", "") or str(
            Path(tempfile.gettempdir()) / f"tspi_cam_burst_{int(time.time() * 1000)}"
        )
        count = int(_arg(args, "count", 3))
        interval_ms = int(_arg(args, "interval_ms", 200))
        prefix = str(_arg(args, "prefix", "burst"))
        keep_warm = bool(_arg(args, "keep_warm", False))

        if use_daemon:
            if session is not None:
                session.close_if_open()
            focus_pos = resolve_focus_position(args.get("focus_pos"))
            focus_mode = str(_arg(args, "focus_mode", "auto"))
            if focus_pos is not None and focus_mode == "auto":
                focus_mode = "manual"
            params = {k: v for k, v in args.items() if v is not None}
            params.update(
                {
                    "rotation": _effective_mcp_rotation(args),
                    "focus_mode": focus_mode,
                    "focus_pos": focus_pos,
                    "output_dir": out_dir,
                    "count": count,
                    "interval_ms": interval_ms,
                    "prefix": prefix,
                    "close_after": not keep_warm,
                }
            )
            timeout = max(60.0, count * (max(0, interval_ms) / 1000.0 + 2.0) + 20.0)
            res_dict = client.call("burst", params, timeout_sec=timeout)
            if keep_warm:
                res_dict.setdefault("warm_session", True)
        elif session is not None:
            cfg, _ = _build_direct_config(args)
            res_dict = session.burst(
                cfg,
                output_dir=out_dir,
                count=count,
                interval_ms=interval_ms,
                prefix=prefix,
                keep_warm=keep_warm,
            )
        else:
            cfg, _ = _build_direct_config(args)
            frames = IMX415Camera(cfg).capture_burst(
                output_dir=out_dir,
                count=count,
                interval_ms=interval_ms,
                prefix=prefix,
                close_after=True,
            )
            res_dict = {"count": len(frames), "frames": [f.as_dict() for f in frames]}

        compact_frames = [
            _compact_capture(f, include_curve=False)
            for f in (res_dict.get("frames") or [])
            if isinstance(f, dict)
        ]
        payload: dict[str, Any] = {
            "count": res_dict.get("count", len(compact_frames)),
            "frames": compact_frames,
        }
        if res_dict.get("warm_session"):
            payload["warm_session"] = True
            if "warm_idle_timeout_sec" in res_dict:
                payload["warm_idle_timeout_sec"] = res_dict["warm_idle_timeout_sec"]
        return {"content": [{"type": "text", "text": _compact_json(payload)}]}

    if name == "camera_record_video":
        out_video = _arg(args, "output_path", "")
        if not out_video:
            raise ValueError("camera_record_video requires 'output_path'")
        duration_sec = float(_arg(args, "duration_sec", 5.0))
        focus_pos = resolve_focus_position(args.get("focus_pos"))
        focus_mode = str(_arg(args, "focus_mode", "auto"))
        if focus_pos is not None and focus_mode == "auto":
            focus_mode = "manual"

        if use_daemon:
            if session is not None:
                session.close_if_open()
            params = {k: v for k, v in args.items() if v is not None}
            params["output_path"] = str(out_video)
            params["rotation"] = _effective_mcp_rotation(args)
            params["focus_mode"] = focus_mode
            params["focus_pos"] = focus_pos
            timeout = max(60.0, duration_sec * 3.0 + 30.0)
            res_dict = client.call("video", params, timeout_sec=timeout)
        elif session is not None:
            cfg, _ = _build_direct_config(
                {**args, "focus_mode": focus_mode, "focus_pos": focus_pos}
            )
            res_dict = session.record_video(
                cfg,
                output_path=str(out_video),
                duration_sec=duration_sec,
                codec=str(_arg(args, "codec", "h264")),
                bitrate_kbps=int(_arg(args, "bitrate_kbps", 8000)),
            )
        else:
            cfg, _ = _build_direct_config(
                {**args, "focus_mode": focus_mode, "focus_pos": focus_pos}
            )
            res = IMX415Camera(cfg).record_video(
                output_path=str(out_video),
                duration_sec=duration_sec,
                codec=str(_arg(args, "codec", "h264")),  # type: ignore[arg-type]
                bitrate_kbps=int(_arg(args, "bitrate_kbps", 8000)),
            )
            res_dict = res.as_dict()
        if isinstance(res_dict.get("focus"), dict):
            res_dict["focus"] = _compact_focus(res_dict["focus"], include_curve=False)
        return {"content": [{"type": "text", "text": _compact_json(res_dict)}]}

    raise ValueError(f"Unknown MCP tool: {name}")


def handle_jsonrpc_message(
    msg: Any,
    socket_path: str | None = None,
    *,
    session: MCPWarmSession | None = None,
) -> dict[str, Any] | None:
    """Process one JSON-RPC 2.0 MCP message and return a response dict (or None for notifications)."""
    if not isinstance(msg, dict):
        return {
            "jsonrpc": "2.0",
            "id": None,
            "error": {"code": -32600, "message": "Invalid Request: expected a JSON object"},
        }

    msg_id = msg.get("id")
    method = msg.get("method", "")
    raw_params = msg.get("params")

    if method == "notifications/initialized" or msg_id is None:
        return None

    if raw_params is not None and not isinstance(raw_params, dict):
        return {
            "jsonrpc": "2.0",
            "id": msg_id,
            "error": {"code": -32602, "message": "Invalid params: expected a JSON object"},
        }
    params: dict[str, Any] = raw_params or {}

    if method == "initialize":
        return {
            "jsonrpc": "2.0",
            "id": msg_id,
            "result": {
                "protocolVersion": PROTOCOL_VERSION,
                "capabilities": {"tools": {}},
                "serverInfo": SERVER_INFO,
                "instructions": MCP_INSTRUCTIONS,
            },
        }

    if method == "ping":
        return {"jsonrpc": "2.0", "id": msg_id, "result": {}}

    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": msg_id, "result": {"tools": TOOL_DEFINITIONS}}

    if method == "tools/call":
        tool_name = str(params.get("name", ""))
        tool_args = params.get("arguments")
        if tool_args is None:
            tool_args = {}
        if not isinstance(tool_args, dict):
            return {
                "jsonrpc": "2.0",
                "id": msg_id,
                "error": {"code": -32602, "message": "Invalid params: tool 'arguments' must be an object"},
            }
        try:
            result = _execute_tool(tool_name, tool_args, socket_path=socket_path, session=session)
            return {"jsonrpc": "2.0", "id": msg_id, "result": result}
        except Exception as exc:
            return {
                "jsonrpc": "2.0",
                "id": msg_id,
                "result": {
                    "isError": True,
                    "content": [{"type": "text", "text": f"{type(exc).__name__}: {exc}"}],
                },
            }

    return {
        "jsonrpc": "2.0",
        "id": msg_id,
        "error": {"code": -32601, "message": f"Method not found: {method}"},
    }


def serve_stdio(
    socket_path: str | None = None,
    *,
    idle_timeout_sec: float | None = None,
) -> None:
    """Run MCP server over newline-delimited JSON-RPC stdio with isolated protocol stdout.

    Duplicates fd 1 to a private stream and redirects fd 1 -> fd 2 (stderr) so native C
    libraries (e.g. Rockchip librga/libmpp/GStreamer) can never corrupt JSON-RPC framing.
    Manages an in-process `MCPWarmSession` whose watchdog and `finally:` block strictly
    guarantee zero idle power on idle timeout, stdin EOF, or SIGTERM.
    """
    proto_out = sys.stdout
    saved_stdout_fd = -1
    if os.name == "posix":
        try:
            sys.stdout.flush()
            saved_stdout_fd = os.dup(1)
            os.dup2(2, 1)
            proto_out = os.fdopen(saved_stdout_fd, "w", encoding="utf-8", buffering=1)
        except OSError:
            if saved_stdout_fd >= 0:
                try:
                    os.close(saved_stdout_fd)
                except OSError:
                    pass
                saved_stdout_fd = -1
            proto_out = sys.stdout

    session = MCPWarmSession(idle_timeout_sec=idle_timeout_sec)
    try:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError as exc:
                err = {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": -32700, "message": f"Parse error: {exc}"},
                }
                proto_out.write(_compact_json(err) + "\n")
                proto_out.flush()
                continue

            resp = handle_jsonrpc_message(msg, socket_path=socket_path, session=session)
            if resp is not None:
                proto_out.write(_compact_json(resp) + "\n")
                proto_out.flush()
    finally:
        try:
            session.close()
        finally:
            if saved_stdout_fd >= 0:
                try:
                    proto_out.flush()
                    os.dup2(saved_stdout_fd, 1)
                except OSError:
                    pass
                try:
                    proto_out.close()
                except OSError:
                    pass

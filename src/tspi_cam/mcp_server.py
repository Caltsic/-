"""Zero-dependency MCP (Model Context Protocol, JSON-RPC 2.0 over stdio) server for on-board agents."""

from __future__ import annotations

import json
import os
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from .camera import IMX415Camera
from .config import (
    CameraConfig,
    ExposureConfig,
    FocusConfig,
    parse_resolution,
    resolve_focus_position,
)
from .daemon import DaemonClient, resolve_socket_path

PROTOCOL_VERSION = "2024-11-05"
SERVER_INFO = {
    "name": "tspi-imx415-cam",
    "version": "0.2.0",
}

DEFAULT_MAX_INLINE_BYTES = 524_288   # 512 KiB safe inline base64 cap for LLM contexts
DEFAULT_INLINE_MAX_WIDTH = 1280

TOOL_DEFINITIONS: list[dict[str, Any]] = [
    {
        "name": "camera_status",
        "description": (
            "Inspect TaishanPi RK3576 IMX415 camera status without waking the sensor: "
            "hardware topology, runtime PM state ('suspended' vs 'active'), VCM AF availability, "
            "rkaiq 3A status, and warm-daemon state."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {},
        },
    },
    {
        "name": "camera_capture",
        "description": (
            "Wake the IMX415 camera on demand, optionally run autofocus and hardware ISP digital zoom, "
            "capture a JPEG/PNG photo saved at full resolution to output_path, and immediately power down "
            "the sensor and VCM coil to zero idle power (unless keep_warm=true while daemon is active). "
            "Large captures (e.g. 4K or PNG > max_inline_bytes) automatically send a crisp hardware-downscaled "
            "JPEG preview inline so agent context windows are never overwhelmed."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_path": {
                    "type": "string",
                    "description": "Destination image path. If omitted, saves to a temporary file under /tmp.",
                },
                "resolution": {
                    "type": "string",
                    "description": "Resolution preset ('4k', '2k', '1080p', '720p', '480p') or 'WxH'. Default '1080p'.",
                    "default": "1080p",
                },
                "zoom": {
                    "type": "number",
                    "minimum": 1.0,
                    "maximum": 8.0,
                    "description": "Hardware ISP digital zoom factor (1.0 - 8.0). At 1080p, up to 2.0x is lossless.",
                    "default": 1.0,
                },
                "zoom_center_x": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.5},
                "zoom_center_y": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.5},
                "crop_roi": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 4,
                    "maxItems": 4,
                    "description": "Optional explicit normalized ISP crop [x, y, w, h] in 0..1.",
                },
                "focus_mode": {
                    "type": "string",
                    "enum": ["auto", "manual", "keep", "off"],
                    "default": "auto",
                },
                "focus_pos": {
                    "description": "Manual VCM focus DAC position (0..1023) or preset ('infinity', 'far', 'mid', 'near', 'macro').",
                },
                "focus_roi": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 4,
                    "maxItems": 4,
                    "description": "Optional normalized AF sharpness ROI [x, y, w, h] in 0..1.",
                },
                "fps": {"type": "number", "minimum": 1.0, "maximum": 30.0, "default": 30.0},
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270], "default": 0},
                "hflip": {"type": "boolean", "default": False},
                "vflip": {"type": "boolean", "default": False},
                "auto_exposure": {"type": "boolean", "default": True},
                "exposure": {"type": "integer", "minimum": 4, "maximum": 2242},
                "analogue_gain": {"type": "integer", "minimum": 0, "maximum": 240},
                "image_format": {"type": "string", "enum": ["jpeg", "png"], "default": "jpeg"},
                "jpeg_quality": {"type": "integer", "minimum": 1, "maximum": 100, "default": 90},
                "return_image": {
                    "type": "boolean",
                    "description": "When true, include a context-safe MCP base64 image block so multimodal agents can view it directly.",
                    "default": True,
                },
                "max_inline_bytes": {
                    "type": "integer",
                    "minimum": 16384,
                    "maximum": 8388608,
                    "description": "Maximum inline image payload size in bytes before automatically downscaling preview (default 524288).",
                    "default": DEFAULT_MAX_INLINE_BYTES,
                },
                "inline_max_width": {
                    "type": "integer",
                    "minimum": 320,
                    "maximum": 3840,
                    "description": "Maximum pixel width for downscaled inline preview JPEG (default 1280).",
                    "default": DEFAULT_INLINE_MAX_WIDTH,
                },
                "keep_warm": {
                    "type": "boolean",
                    "description": "If the warm daemon is running, keep sensor warm until idle timeout instead of closing immediately.",
                    "default": False,
                },
            },
        },
    },
    {
        "name": "camera_focus",
        "description": (
            "Run contrast-detection autofocus (CDAF) or move the DW9714 VCM lens to a specific DAC position "
            "(0..1023) or named preset ('infinity', 'far', 'mid', 'near', 'macro'). Powers down cleanly unless keep_warm=true."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "mode": {"type": "string", "enum": ["auto", "manual"], "default": "auto"},
                "focus_pos": {
                    "description": "Optional manual VCM DAC position (0..1023) or preset ('infinity', 'far', 'mid', 'near', 'macro').",
                },
                "focus_roi": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 4,
                    "maxItems": 4,
                    "description": "Optional normalized AF sharpness ROI [x, y, w, h] in 0..1.",
                },
                "resolution": {"type": "string", "default": "720p"},
                "keep_warm": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "camera_burst",
        "description": (
            "Capture a rapid burst of fresh frames in a single warm session (focusing once on the first shot "
            "for high burst speed) and immediately power down to zero idle power afterward."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_dir": {
                    "type": "string",
                    "description": "Directory for burst frames. If omitted, saves to a fresh directory under /tmp.",
                },
                "count": {"type": "integer", "minimum": 1, "maximum": 30, "default": 3},
                "interval_ms": {"type": "integer", "minimum": 0, "maximum": 10000, "default": 200},
                "prefix": {"type": "string", "default": "burst"},
                "resolution": {"type": "string", "default": "1080p"},
                "zoom": {"type": "number", "minimum": 1.0, "maximum": 8.0, "default": 1.0},
                "zoom_center_x": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.5},
                "zoom_center_y": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.5},
                "crop_roi": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 4,
                    "maxItems": 4,
                },
                "focus_mode": {"type": "string", "enum": ["auto", "manual", "keep", "off"], "default": "auto"},
                "focus_pos": {
                    "description": "Manual VCM DAC position (0..1023) or preset.",
                },
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270], "default": 0},
                "image_format": {"type": "string", "enum": ["jpeg", "png"], "default": "jpeg"},
                "jpeg_quality": {"type": "integer", "minimum": 1, "maximum": 100, "default": 90},
                "keep_warm": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "camera_record_video",
        "description": (
            "Record a hardware-accelerated H.264/H.265 MP4 video clip from the IMX415 camera "
            "with configurable resolution, FPS, zoom/ROI, orientation, and pre-focus, then immediately power down."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_path": {"type": "string", "description": "Output MP4 file path."},
                "duration_sec": {"type": "number", "minimum": 0.5, "maximum": 300.0, "default": 5.0},
                "resolution": {"type": "string", "default": "1080p"},
                "fps": {"type": "number", "minimum": 1.0, "maximum": 30.0, "default": 30.0},
                "zoom": {"type": "number", "minimum": 1.0, "maximum": 8.0, "default": 1.0},
                "zoom_center_x": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.5},
                "zoom_center_y": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.5},
                "crop_roi": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 4,
                    "maxItems": 4,
                },
                "codec": {"type": "string", "enum": ["h264", "h265"], "default": "h264"},
                "bitrate_kbps": {"type": "integer", "minimum": 500, "maximum": 50000, "default": 8000},
                "focus_mode": {"type": "string", "enum": ["auto", "manual", "off"], "default": "auto"},
                "focus_pos": {
                    "description": "Manual VCM DAC position (0..1023) or preset ('infinity', 'far', 'mid', 'near', 'macro').",
                },
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270], "default": 0},
                "hflip": {"type": "boolean", "default": False},
                "vflip": {"type": "boolean", "default": False},
            },
            "required": ["output_path"],
        },
    },
    {
        "name": "camera_power_off",
        "description": "Immediately close any warm camera session, suspend IMX415 sensor, and cut VCM AF coil current (PD=1).",
        "inputSchema": {
            "type": "object",
            "properties": {},
        },
    },
]


def _build_direct_config(args: dict[str, Any], default_res: str = "1080p") -> tuple[CameraConfig, int | None]:
    w, h = parse_resolution(str(args.get("resolution", default_res)))
    roi_raw = args.get("crop_roi")
    crop_roi = tuple(float(x) for x in roi_raw) if roi_raw else None
    focus_roi_raw = args.get("focus_roi")
    focus_roi = tuple(float(x) for x in focus_roi_raw) if focus_roi_raw else (0.25, 0.25, 0.5, 0.5)

    focus_pos = resolve_focus_position(args.get("focus_pos"))
    focus_mode = str(args.get("focus_mode", args.get("mode", "auto")))
    if focus_pos is not None and focus_mode == "auto":
        focus_mode = "manual"

    exp_val = args.get("exposure")
    gain_val = args.get("analogue_gain")
    if "auto_exposure" in args:
        auto_exp = bool(args["auto_exposure"])
    else:
        auto_exp = exp_val is None and gain_val is None

    cfg = CameraConfig(
        width=w,
        height=h,
        fps=float(args.get("fps", 30.0)),
        zoom=float(args.get("zoom", 1.0)),
        zoom_center_x=float(args.get("zoom_center_x", 0.5)),
        zoom_center_y=float(args.get("zoom_center_y", 0.5)),
        crop_roi=crop_roi,  # type: ignore[arg-type]
        rotation=int(args.get("rotation", 0)),  # type: ignore[arg-type]
        image_format=str(args.get("image_format", "jpeg")),  # type: ignore[arg-type]
        jpeg_quality=int(args.get("jpeg_quality", 90)),
        focus=FocusConfig(
            mode=focus_mode,  # type: ignore[arg-type]
            position=focus_pos,
            roi=focus_roi,  # type: ignore[arg-type]
        ),
        exposure=ExposureConfig(
            auto=auto_exp,
            exposure=exp_val,
            analogue_gain=gain_val,
            hflip=bool(args.get("hflip", False)),
            vflip=bool(args.get("vflip", False)),
        ),
    ).validated()
    return cfg, focus_pos


def _execute_tool(name: str, args: dict[str, Any], socket_path: str | None = None) -> dict[str, Any]:
    client = DaemonClient(socket_path=resolve_socket_path(socket_path))
    use_daemon = client.is_available()

    if name == "camera_status":
        data = client.call("status") if use_daemon else IMX415Camera.hardware_status()
        return {"content": [{"type": "text", "text": json.dumps(data, ensure_ascii=False, indent=2)}]}

    if name == "camera_power_off":
        data = client.call("close") if use_daemon else IMX415Camera.force_power_off()
        return {"content": [{"type": "text", "text": json.dumps(data, ensure_ascii=False, indent=2)}]}

    if name == "camera_capture":
        fmt = str(args.get("image_format", "jpeg"))
        ext = "png" if fmt == "png" else "jpg"
        out_path = args.get("output_path")
        if not out_path:
            out_path = str(Path(tempfile.gettempdir()) / f"tspi_cam_{int(time.time() * 1000)}.{ext}")

        return_image = bool(args.get("return_image", True))
        max_inline_bytes = int(args.get("max_inline_bytes", DEFAULT_MAX_INLINE_BYTES))
        inline_max_width = int(args.get("inline_max_width", DEFAULT_INLINE_MAX_WIDTH))
        keep_warm = bool(args.get("keep_warm", False))

        if use_daemon:
            focus_pos = resolve_focus_position(args.get("focus_pos"))
            focus_mode = str(args.get("focus_mode", "auto"))
            if focus_pos is not None and focus_mode == "auto":
                focus_mode = "manual"
            params = dict(args)
            params["focus_mode"] = focus_mode
            params["focus_pos"] = focus_pos
            params["output_path"] = out_path
            params["include_base64"] = return_image
            params["max_inline_bytes"] = max_inline_bytes
            params["inline_max_width"] = inline_max_width
            params["close_after"] = not keep_warm
            res_dict = client.call("capture", params)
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
        content: list[dict[str, Any]] = [
            {"type": "text", "text": json.dumps(res_dict, ensure_ascii=False, indent=2)}
        ]
        if return_image and b64:
            mime = inline_mime or ("image/png" if res_dict.get("image_format") == "png" else "image/jpeg")
            content.append({"type": "image", "data": b64, "mimeType": mime})
        return {"content": content}

    if name == "camera_focus":
        keep_warm = bool(args.get("keep_warm", False))
        focus_pos = resolve_focus_position(args.get("focus_pos"))
        if use_daemon:
            params = {
                "resolution": args.get("resolution", "720p"),
                "focus_mode": "manual" if focus_pos is not None else args.get("mode", "auto"),
                "position": focus_pos,
                "focus_roi": args.get("focus_roi"),
                "close_after": not keep_warm,
            }
            res_dict = client.call("focus", params)
        else:
            cfg, resolved_pos = _build_direct_config(args, default_res="720p")
            with IMX415Camera(cfg) as cam:
                fres = cam.set_focus(resolved_pos) if resolved_pos is not None else cam.autofocus(cfg.focus)
            res_dict = fres.as_dict()
        return {"content": [{"type": "text", "text": json.dumps(res_dict, ensure_ascii=False, indent=2)}]}

    if name == "camera_burst":
        out_dir = args.get("output_dir") or str(
            Path(tempfile.gettempdir()) / f"tspi_cam_burst_{int(time.time() * 1000)}"
        )
        count = int(args.get("count", 3))
        interval_ms = int(args.get("interval_ms", 200))
        prefix = str(args.get("prefix", "burst"))
        keep_warm = bool(args.get("keep_warm", False))

        if use_daemon:
            focus_pos = resolve_focus_position(args.get("focus_pos"))
            focus_mode = str(args.get("focus_mode", "auto"))
            if focus_pos is not None and focus_mode == "auto":
                focus_mode = "manual"
            params = dict(args)
            params.update(
                {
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
        return {"content": [{"type": "text", "text": json.dumps(res_dict, ensure_ascii=False, indent=2)}]}

    if name == "camera_record_video":
        if not args.get("output_path"):
            raise ValueError("camera_record_video requires 'output_path'")
        duration_sec = float(args.get("duration_sec", 5.0))
        focus_pos = resolve_focus_position(args.get("focus_pos"))
        focus_mode = str(args.get("focus_mode", "auto"))
        if focus_pos is not None and focus_mode == "auto":
            focus_mode = "manual"

        if use_daemon:
            params = dict(args)
            params["focus_mode"] = focus_mode
            params["focus_pos"] = focus_pos
            timeout = max(60.0, duration_sec * 3.0 + 30.0)
            res_dict = client.call("video", params, timeout_sec=timeout)
        else:
            cfg, _ = _build_direct_config(
                {**args, "focus_mode": focus_mode, "focus_pos": focus_pos}
            )
            res = IMX415Camera(cfg).record_video(
                output_path=str(args["output_path"]),
                duration_sec=duration_sec,
                codec=str(args.get("codec", "h264")),  # type: ignore[arg-type]
                bitrate_kbps=int(args.get("bitrate_kbps", 8000)),
            )
            res_dict = res.as_dict()
        return {"content": [{"type": "text", "text": json.dumps(res_dict, ensure_ascii=False, indent=2)}]}

    raise ValueError(f"Unknown MCP tool: {name}")


def handle_jsonrpc_message(
    msg: Any, socket_path: str | None = None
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
            result = _execute_tool(tool_name, tool_args, socket_path=socket_path)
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


def serve_stdio(socket_path: str | None = None) -> None:
    """Run MCP server over newline-delimited JSON-RPC stdio with isolated protocol stdout.

    Duplicates fd 1 to a private stream and redirects fd 1 -> fd 2 (stderr) so native C
    libraries (e.g. Rockchip librga/libmpp/GStreamer) can never corrupt JSON-RPC framing.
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
                proto_out.write(json.dumps(err, ensure_ascii=False) + "\n")
                proto_out.flush()
                continue

            resp = handle_jsonrpc_message(msg, socket_path=socket_path)
            if resp is not None:
                proto_out.write(json.dumps(resp, ensure_ascii=False) + "\n")
                proto_out.flush()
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

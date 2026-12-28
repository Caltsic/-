"""Zero-dependency MCP (Model Context Protocol, JSON-RPC 2.0 over stdio) server for on-board agents."""

from __future__ import annotations

import json
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from .camera import IMX415Camera
from .config import CameraConfig, ExposureConfig, FocusConfig, parse_resolution
from .daemon import DEFAULT_SOCKET_PATH, DaemonClient

PROTOCOL_VERSION = "2024-11-05"
SERVER_INFO = {
    "name": "tspi-imx415-cam",
    "version": "0.1.0",
}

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
            "capture a JPEG/PNG photo, and immediately power down the sensor and VCM coil to zero idle power "
            "(unless keep_warm=true while daemon is active)."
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
                    "description": "When true, include an MCP base64 image block so multimodal agents can view it directly.",
                    "default": True,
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
        "name": "camera_record_video",
        "description": (
            "Record a hardware-accelerated H.264/H.265 MP4 video clip from the IMX415 camera "
            "with configurable resolution, FPS, zoom, and pre-focus, then immediately power down."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "output_path": {"type": "string", "description": "Output MP4 file path."},
                "duration_sec": {"type": "number", "minimum": 0.5, "maximum": 300.0, "default": 5.0},
                "resolution": {"type": "string", "default": "1080p"},
                "fps": {"type": "number", "minimum": 1.0, "maximum": 30.0, "default": 30.0},
                "zoom": {"type": "number", "minimum": 1.0, "maximum": 8.0, "default": 1.0},
                "codec": {"type": "string", "enum": ["h264", "h265"], "default": "h264"},
                "bitrate_kbps": {"type": "integer", "minimum": 500, "maximum": 50000, "default": 8000},
                "focus_mode": {"type": "string", "enum": ["auto", "manual", "off"], "default": "auto"},
                "focus_pos": {"type": "integer", "minimum": 0, "maximum": 1023},
                "rotation": {"type": "integer", "enum": [0, 90, 180, 270], "default": 0},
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


def _execute_tool(name: str, args: dict[str, Any], socket_path: str = DEFAULT_SOCKET_PATH) -> dict[str, Any]:
    client = DaemonClient(socket_path=socket_path)
    use_daemon = client.is_available()

    if name == "camera_status":
        data = client.call("status") if use_daemon else IMX415Camera.hardware_status()
        return {"content": [{"type": "text", "text": json.dumps(data, ensure_ascii=False, indent=2)}]}

    if name == "camera_power_off":
        if use_daemon:
            data = client.call("close")
        else:
            data = IMX415Camera.force_power_off()
        return {"content": [{"type": "text", "text": json.dumps(data, ensure_ascii=False, indent=2)}]}

    if name == "camera_capture":
        fmt = str(args.get("image_format", "jpeg"))
        ext = "png" if fmt == "png" else "jpg"
        out_path = args.get("output_path")
        if not out_path:
            out_path = str(Path(tempfile.gettempdir()) / f"tspi_cam_{int(time.time() * 1000)}.{ext}")

        return_image = bool(args.get("return_image", True))
        keep_warm = bool(args.get("keep_warm", False))

        if use_daemon:
            params = dict(args)
            params["output_path"] = out_path
            params["include_base64"] = return_image
            params["close_after"] = not keep_warm
            res_dict = client.call("capture", params)
        else:
            w, h = parse_resolution(str(args.get("resolution", "1080p")))
            roi_raw = args.get("crop_roi")
            crop_roi = tuple(float(x) for x in roi_raw) if roi_raw else None
            focus_pos = args.get("focus_pos")
            focus_mode = str(args.get("focus_mode", "auto"))
            if focus_pos is not None and focus_mode == "auto":
                focus_mode = "manual"

            cfg = CameraConfig(
                width=w,
                height=h,
                fps=float(args.get("fps", 30.0)),
                zoom=float(args.get("zoom", 1.0)),
                zoom_center_x=float(args.get("zoom_center_x", 0.5)),
                zoom_center_y=float(args.get("zoom_center_y", 0.5)),
                crop_roi=crop_roi,  # type: ignore[arg-type]
                rotation=int(args.get("rotation", 0)),  # type: ignore[arg-type]
                image_format=fmt,  # type: ignore[arg-type]
                jpeg_quality=int(args.get("jpeg_quality", 90)),
                focus=FocusConfig(
                    mode=focus_mode,  # type: ignore[arg-type]
                    position=None if isinstance(focus_pos, str) else focus_pos,
                ),
                exposure=ExposureConfig(
                    auto=bool(args.get("auto_exposure", True)),
                    exposure=args.get("exposure"),
                    analogue_gain=args.get("analogue_gain"),
                    hflip=bool(args.get("hflip", False)),
                    vflip=bool(args.get("vflip", False)),
                ),
            )
            cam = IMX415Camera(cfg)
            res = cam.snap(
                output_path=out_path,
                focus_pos=focus_pos,
                include_base64=return_image,
                close_after=True,
            )
            res_dict = res.as_dict()

        b64 = res_dict.pop("base64_data", None)
        content: list[dict[str, Any]] = [
            {"type": "text", "text": json.dumps(res_dict, ensure_ascii=False, indent=2)}
        ]
        if return_image and b64:
            mime = "image/png" if res_dict.get("image_format") == "png" else "image/jpeg"
            content.append({"type": "image", "data": b64, "mimeType": mime})
        return {"content": content}

    if name == "camera_record_video":
        w, h = parse_resolution(str(args.get("resolution", "1080p")))
        cfg = CameraConfig(
            width=w,
            height=h,
            fps=float(args.get("fps", 30.0)),
            zoom=float(args.get("zoom", 1.0)),
            rotation=int(args.get("rotation", 0)),  # type: ignore[arg-type]
            focus=FocusConfig(
                mode=str(args.get("focus_mode", "auto")),  # type: ignore[arg-type]
                position=args.get("focus_pos"),
            ),
        )
        if use_daemon:
            res_dict = client.call("video", args)
        else:
            res = IMX415Camera(cfg).record_video(
                output_path=str(args["output_path"]),
                duration_sec=float(args.get("duration_sec", 5.0)),
                codec=str(args.get("codec", "h264")),  # type: ignore[arg-type]
                bitrate_kbps=int(args.get("bitrate_kbps", 8000)),
            )
            res_dict = res.as_dict()
        return {"content": [{"type": "text", "text": json.dumps(res_dict, ensure_ascii=False, indent=2)}]}

    raise ValueError(f"Unknown MCP tool: {name}")


def handle_jsonrpc_message(
    msg: dict[str, Any], socket_path: str = DEFAULT_SOCKET_PATH
) -> dict[str, Any] | None:
    """Process one JSON-RPC 2.0 MCP message and return a response dict (or None for notifications)."""
    msg_id = msg.get("id")
    method = msg.get("method", "")
    params = msg.get("params") or {}

    if method == "notifications/initialized" or msg_id is None:
        return None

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
        tool_args = params.get("arguments") or {}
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


def serve_stdio(socket_path: str = DEFAULT_SOCKET_PATH) -> None:
    """Run MCP server over newline-delimited JSON-RPC stdio."""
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
            sys.stdout.write(json.dumps(err, ensure_ascii=False) + "\n")
            sys.stdout.flush()
            continue

        resp = handle_jsonrpc_message(msg, socket_path=socket_path)
        if resp is not None:
            sys.stdout.write(json.dumps(resp, ensure_ascii=False) + "\n")
            sys.stdout.flush()

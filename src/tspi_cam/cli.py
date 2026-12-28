"""Agent-friendly CLI (`tspi-cam`) for TaishanPi RK3576 IMX415 camera."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from .camera import IMX415Camera
from .config import (
    CameraConfig,
    ExposureConfig,
    FOCUS_PRESETS,
    FocusConfig,
    RESOLUTION_PRESETS,
    parse_resolution,
)
from .daemon import CameraDaemon, DEFAULT_SOCKET_PATH, DaemonClient
from .mcp_server import serve_stdio


def _parse_center(val: str) -> tuple[float, float]:
    parts = [p.strip() for p in val.split(",")]
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("center must be 'cx,cy' in 0.0..1.0 (e.g. 0.5,0.5)")
    return float(parts[0]), float(parts[1])


def _parse_roi(val: str) -> tuple[float, float, float, float]:
    parts = [p.strip() for p in val.split(",")]
    if len(parts) != 4:
        raise argparse.ArgumentTypeError("roi must be 'x,y,w,h' in 0.0..1.0 (e.g. 0.25,0.25,0.5,0.5)")
    return float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])


def _parse_focus_pos(val: str | None) -> int | str | None:
    if val is None:
        return None
    low = val.strip().lower()
    if low in FOCUS_PRESETS:
        return low
    return int(low)


def _emit(data: Any, as_json: bool) -> None:
    if as_json:
        print(json.dumps(data, ensure_ascii=False, indent=2))
    else:
        if isinstance(data, dict):
            for k, v in data.items():
                if isinstance(v, (dict, list)):
                    print(f"{k}: {json.dumps(v, ensure_ascii=False)}")
                else:
                    print(f"{k}: {v}")
        else:
            print(data)


def _add_common_capture_args(p: argparse.ArgumentParser) -> None:
    p.add_argument(
        "--res", "--resolution", dest="resolution", default="1080p",
        help=f"Resolution preset ({', '.join(sorted(RESOLUTION_PRESETS))}) or WxH. Default: 1080p",
    )
    p.add_argument("--zoom", type=float, default=1.0, help="Hardware ISP digital zoom 1.0..8.0")
    p.add_argument("--center", type=_parse_center, default=(0.5, 0.5), help="Zoom center cx,cy (0..1)")
    p.add_argument("--roi", type=_parse_roi, default=None, help="Explicit normalized crop x,y,w,h (0..1)")
    p.add_argument("--fps", type=float, default=30.0, help="Target FPS (1..30)")
    p.add_argument("--rotation", type=int, choices=[0, 90, 180, 270], default=0, help="Output rotation degrees")
    p.add_argument("--af", "--focus-mode", dest="focus_mode", choices=["auto", "manual", "keep", "off"], default="auto")
    p.add_argument(
        "--focus-pos", default=None,
        help=f"Manual VCM DAC position 0..1023 or preset ({', '.join(FOCUS_PRESETS)})",
    )
    p.add_argument("--focus-roi", type=_parse_roi, default=(0.25, 0.25, 0.5, 0.5), help="AF sharpness ROI x,y,w,h")
    p.add_argument("--hflip", action="store_true", help="Horizontal flip on IMX415 sensor")
    p.add_argument("--vflip", action="store_true", help="Vertical flip on IMX415 sensor")
    p.add_argument("--exposure", type=int, default=None, help="Manual exposure lines (4..2242); implies manual AE")
    p.add_argument("--gain", type=int, default=None, help="Manual analogue gain (0..240); implies manual AE")
    p.add_argument("--warmup", type=int, default=12, help="Max AE warmup frames")
    p.add_argument("--format", dest="image_format", choices=["jpeg", "jpg", "png", "nv12"], default="jpeg")
    p.add_argument("--quality", type=int, default=90, help="JPEG quality 1..100")


def _build_config_from_args(args: argparse.Namespace) -> CameraConfig:
    w, h = parse_resolution(args.resolution)
    focus_pos = _parse_focus_pos(getattr(args, "focus_pos", None))
    focus_mode = args.focus_mode
    if focus_pos is not None and focus_mode == "auto":
        focus_mode = "manual"
    auto_exp = args.exposure is None and args.gain is None
    return CameraConfig(
        width=w,
        height=h,
        fps=args.fps,
        zoom=args.zoom,
        zoom_center_x=args.center[0],
        zoom_center_y=args.center[1],
        crop_roi=args.roi,
        rotation=args.rotation,
        image_format=getattr(args, "image_format", "jpeg"),
        jpeg_quality=getattr(args, "quality", 90),
        focus=FocusConfig(
            mode=focus_mode,
            position=focus_pos if isinstance(focus_pos, int) else None,
            roi=getattr(args, "focus_roi", (0.25, 0.25, 0.5, 0.5)),
        ),
        exposure=ExposureConfig(
            auto=auto_exp,
            exposure=args.exposure,
            analogue_gain=args.gain,
            hflip=args.hflip,
            vflip=args.vflip,
            warmup_frames=args.warmup,
        ),
    )


def _cmd_status(args: argparse.Namespace) -> int:
    client = DaemonClient(args.socket)
    if not args.no_daemon and client.is_available():
        data = client.call("status")
    else:
        data = IMX415Camera.hardware_status()
        data["daemon"] = {"running": False}
    _emit(data, args.json)
    return 0


def _cmd_capture(args: argparse.Namespace) -> int:
    focus_pos = _parse_focus_pos(args.focus_pos)
    client = DaemonClient(args.socket)
    if not args.no_daemon and client.is_available():
        params = {
            "output_path": args.output,
            "resolution": args.resolution,
            "zoom": args.zoom,
            "zoom_center_x": args.center[0],
            "zoom_center_y": args.center[1],
            "crop_roi": list(args.roi) if args.roi else None,
            "fps": args.fps,
            "rotation": args.rotation,
            "focus_mode": "manual" if (focus_pos is not None and args.focus_mode == "auto") else args.focus_mode,
            "focus_pos": focus_pos,
            "focus_roi": list(args.focus_roi),
            "hflip": args.hflip,
            "vflip": args.vflip,
            "auto_exposure": args.exposure is None and args.gain is None,
            "exposure": args.exposure,
            "analogue_gain": args.gain,
            "warmup_frames": args.warmup,
            "image_format": args.image_format,
            "jpeg_quality": args.quality,
            "include_base64": args.base64,
            "close_after": not args.keep_warm,
        }
        res = client.call("capture", params)
        _emit(res, args.json)
        return 0

    cfg = _build_config_from_args(args)
    cam = IMX415Camera(cfg)
    res = cam.snap(
        output_path=args.output,
        focus_pos=focus_pos,
        include_base64=args.base64,
        close_after=True,
    )
    _emit(res.as_dict(), args.json)
    return 0


def _cmd_burst(args: argparse.Namespace) -> int:
    cfg = _build_config_from_args(args)
    cam = IMX415Camera(cfg)
    results = cam.capture_burst(
        output_dir=args.dir,
        count=args.count,
        interval_ms=args.interval_ms,
        prefix=args.prefix,
        close_after=True,
    )
    _emit({"count": len(results), "frames": [r.as_dict() for r in results]}, args.json)
    return 0


def _cmd_video(args: argparse.Namespace) -> int:
    w, h = parse_resolution(args.resolution)
    focus_pos = _parse_focus_pos(args.focus_pos)
    focus_mode = "manual" if (focus_pos is not None and args.focus_mode == "auto") else args.focus_mode
    cfg = CameraConfig(
        width=w,
        height=h,
        fps=args.fps,
        zoom=args.zoom,
        zoom_center_x=args.center[0],
        zoom_center_y=args.center[1],
        crop_roi=args.roi,
        rotation=args.rotation,
        focus=FocusConfig(
            mode=focus_mode,
            position=focus_pos if isinstance(focus_pos, int) else FOCUS_PRESETS.get(str(focus_pos)),
        ),
        exposure=ExposureConfig(hflip=args.hflip, vflip=args.vflip),
    )
    res = IMX415Camera(cfg).record_video(
        output_path=args.output,
        duration_sec=args.duration,
        codec=args.codec,
        bitrate_kbps=args.bitrate,
    )
    _emit(res.as_dict(), args.json)
    return 0


def _cmd_focus(args: argparse.Namespace) -> int:
    pos = _parse_focus_pos(args.pos)
    cfg = CameraConfig(
        width=1280,
        height=720,
        power_down_vcm_on_close=args.power_down,
        focus=FocusConfig(
            mode="manual" if pos is not None else args.mode,
            position=pos if isinstance(pos, int) else None,
        ),
    )
    with IMX415Camera(cfg) as cam:
        if pos is not None:
            res = cam.set_focus(pos)
        else:
            res = cam.autofocus()
    _emit(res.as_dict(), args.json)
    return 0


def _cmd_off(args: argparse.Namespace) -> int:
    client = DaemonClient(args.socket)
    if client.is_available():
        res = client.call("close")
    else:
        res = IMX415Camera.force_power_off()
    _emit(res, args.json)
    return 0


def _cmd_daemon(args: argparse.Namespace) -> int:
    daemon = CameraDaemon(socket_path=args.socket, idle_timeout_sec=args.idle_timeout)
    daemon.serve_forever()
    return 0


def _cmd_daemon_stop(args: argparse.Namespace) -> int:
    client = DaemonClient(args.socket)
    if not client.is_available():
        _emit({"stopped": False, "message": "Daemon not running"}, args.json)
        return 0
    res = client.call("shutdown")
    _emit(res, args.json)
    return 0


def _cmd_selftest(args: argparse.Namespace) -> int:
    t0 = time.monotonic()
    checks: dict[str, Any] = {}
    status_before = IMX415Camera.hardware_status()
    checks["topology_ok"] = bool(status_before["topology"]["video_device"])
    checks["vcm_present"] = status_before["topology"]["vcm_addr"] is not None
    checks["rkaiq_running"] = status_before["topology"]["rkaiq_running"]
    checks["pm_before"] = status_before["topology"]["runtime_status"]

    with tempfile.TemporaryDirectory(prefix="tspi_cam_selftest_") as td:
        p1 = Path(td) / "test_1080p_af.jpg"
        r1 = IMX415Camera.quick_capture(
            output_path=p1,
            config=CameraConfig(width=1920, height=1080, focus=FocusConfig(mode="auto")),
        )
        checks["capture_1080p_af"] = {
            "ok": p1.exists() and r1.size_bytes > 1000,
            "size_bytes": r1.size_bytes,
            "focus_pos": r1.focus["position"] if r1.focus else None,
            "sharpness": r1.sharpness,
            "luma_mean": r1.luma_mean,
            "capture_ms": r1.capture_ms,
            "pm_after": r1.sensor_power_after,
            "vcm_powered_down": r1.vcm_powered_down,
        }

        p2 = Path(td) / "test_zoom2x.jpg"
        r2 = IMX415Camera.quick_capture(
            output_path=p2,
            config=CameraConfig(width=1280, height=720, zoom=2.0, focus=FocusConfig(mode="keep")),
        )
        checks["capture_zoom2x"] = {
            "ok": p2.exists() and r2.size_bytes > 1000 and r2.crop_rect["width"] == 1920,
            "size_bytes": r2.size_bytes,
            "crop_rect": r2.crop_rect,
            "capture_ms": r2.capture_ms,
            "pm_after": r2.sensor_power_after,
        }

    checks["all_passed"] = (
        checks["topology_ok"]
        and checks["capture_1080p_af"]["ok"]
        and checks["capture_zoom2x"]["ok"]
        and checks["capture_zoom2x"]["pm_after"] == "suspended"
    )
    checks["total_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
    _emit(checks, args.json)
    return 0 if checks["all_passed"] else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="tspi-cam",
        description="TaishanPi RK3576 IMX415 on-demand low-power autofocus camera CLI & MCP server",
    )
    parser.add_argument("--socket", default=DEFAULT_SOCKET_PATH, help="Warm daemon Unix socket path")
    parser.add_argument("--no-daemon", action="store_true", help="Bypass warm daemon and talk directly to hardware")
    sub = parser.add_subparsers(dest="command", required=True)

    p_st = sub.add_parser("status", help="Inspect camera hardware, runtime PM power state, VCM, and daemon")
    p_st.add_argument("--json", action="store_true")
    p_st.set_defaults(func=_cmd_status)

    p_cap = sub.add_parser("capture", help="Wake camera, focus, capture photo, and immediately power down")
    p_cap.add_argument("-o", "--output", default=None, help="Output image path (optional if using --base64)")
    _add_common_capture_args(p_cap)
    p_cap.add_argument("--base64", action="store_true", help="Include base64-encoded image in JSON output")
    p_cap.add_argument("--keep-warm", action="store_true", help="Keep warm daemon session open until idle timeout")
    p_cap.add_argument("--json", action="store_true")
    p_cap.set_defaults(func=_cmd_capture)

    p_burst = sub.add_parser("burst", help="Capture multiple rapid frames in one warm session, then power down")
    p_burst.add_argument("--dir", required=True, help="Output directory")
    p_burst.add_argument("--count", type=int, default=3, help="Number of frames")
    p_burst.add_argument("--interval-ms", type=int, default=200, help="Delay between shots in ms")
    p_burst.add_argument("--prefix", default="burst", help="Filename prefix")
    _add_common_capture_args(p_burst)
    p_burst.add_argument("--json", action="store_true")
    p_burst.set_defaults(func=_cmd_burst)

    p_vid = sub.add_parser("video", help="Record hardware H.264/H.265 MP4 clip, then power down")
    p_vid.add_argument("-o", "--output", required=True, help="Output MP4 path")
    p_vid.add_argument("--duration", type=float, default=5.0, help="Duration in seconds")
    p_vid.add_argument("--res", "--resolution", dest="resolution", default="1080p")
    p_vid.add_argument("--fps", type=float, default=30.0)
    p_vid.add_argument("--zoom", type=float, default=1.0)
    p_vid.add_argument("--center", type=_parse_center, default=(0.5, 0.5))
    p_vid.add_argument("--roi", type=_parse_roi, default=None)
    p_vid.add_argument("--rotation", type=int, choices=[0, 90, 180, 270], default=0)
    p_vid.add_argument("--codec", choices=["h264", "h265"], default="h264")
    p_vid.add_argument("--bitrate", type=int, default=8000, help="Bitrate in kbps")
    p_vid.add_argument("--af", "--focus-mode", dest="focus_mode", choices=["auto", "manual", "off"], default="auto")
    p_vid.add_argument("--focus-pos", default=None)
    p_vid.add_argument("--hflip", action="store_true")
    p_vid.add_argument("--vflip", action="store_true")
    p_vid.add_argument("--json", action="store_true")
    p_vid.set_defaults(func=_cmd_video)

    p_foc = sub.add_parser("focus", help="Run autofocus sweep or move VCM lens to manual position/preset")
    p_foc.add_argument("--mode", choices=["auto", "manual"], default="auto")
    p_foc.add_argument("--pos", default=None, help="DAC position 0..1023 or preset (infinity/far/mid/near/macro)")
    p_foc.add_argument("--power-down", action="store_true", default=True, help="Power down VCM coil on exit (default true)")
    p_foc.add_argument("--no-power-down", dest="power_down", action="store_false", help="Hold VCM focus position after exit")
    p_foc.add_argument("--json", action="store_true")
    p_foc.set_defaults(func=_cmd_focus)

    p_off = sub.add_parser("off", help="Immediately close camera, suspend IMX415, and power down VCM coil")
    p_off.add_argument("--json", action="store_true")
    p_off.set_defaults(func=_cmd_off)

    p_d = sub.add_parser("daemon", help="Run warm Unix-socket camera daemon with automatic idle sleep")
    p_d.add_argument("--idle-timeout", type=float, default=15.0, help="Auto-close sensor after N idle seconds")
    p_d.set_defaults(func=_cmd_daemon)

    p_ds = sub.add_parser("daemon-stop", help="Stop running warm camera daemon cleanly")
    p_ds.add_argument("--json", action="store_true")
    p_ds.set_defaults(func=_cmd_daemon_stop)

    p_mcp = sub.add_parser("mcp", help="Run Model Context Protocol (MCP) stdio server for on-board AI agents")
    p_mcp.set_defaults(func=lambda a: (serve_stdio(a.socket), 0)[1])

    p_stf = sub.add_parser("selftest", help="Run live hardware self-test (AF, 1080p, 2x zoom, PM suspend)")
    p_stf.add_argument("--json", action="store_true")
    p_stf.set_defaults(func=_cmd_selftest)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except Exception as exc:
        if getattr(args, "json", False):
            print(json.dumps({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, ensure_ascii=False))
        else:
            print(f"Error: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

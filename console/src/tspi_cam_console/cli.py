"""CLI entrypoint (`tspi-cam-console`) for the optional IMX415 lightweight web console."""

from __future__ import annotations

import argparse
import os
import signal
import sys
import threading

from .server import create_console_server


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="tspi-cam-console",
        description="Optional lightweight visual web console for TaishanPi RK3576 IMX415 camera",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Bind address (default: 127.0.0.1 for safe localhost/ADB-forward; use 0.0.0.0 for LAN)",
    )
    parser.add_argument("--port", type=int, default=8080, help="HTTP listen port (default: 8080)")
    parser.add_argument(
        "--idle-timeout",
        type=float,
        default=30.0,
        help="Auto-close live preview camera after N idle seconds (default: 30)",
    )
    parser.add_argument(
        "--max-preview-sec",
        type=float,
        default=300.0,
        help="Maximum continuous live preview duration before auto-sleep (0 = unlimited, default: 300)",
    )
    parser.add_argument(
        "--media-dir",
        default=None,
        help="Directory for temporary console captures/videos (default: /tmp/tspi-cam-console-media-<uid>)",
    )
    parser.add_argument(
        "--token",
        default=os.environ.get("TSPI_CAM_CONSOLE_TOKEN") or None,
        help="Optional access token (or set TSPI_CAM_CONSOLE_TOKEN env var)",
    )
    parser.add_argument(
        "--socket",
        default=None,
        help="Optional warm camera daemon Unix socket path",
    )
    parser.add_argument(
        "--no-daemon",
        action="store_true",
        help="Talk directly to IMX415Camera rather than routing through warm daemon",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.host not in ("127.0.0.1", "localhost", "::1") and not args.token:
        print(
            f"[WARNING] Binding camera console to {args.host}:{args.port} without --token. "
            "Prefer 127.0.0.1 with SSH/ADB port-forwarding or pass --token on shared networks.",
            file=sys.stderr,
        )

    server = create_console_server(
        host=args.host,
        port=args.port,
        auth_token=args.token,
        media_dir=args.media_dir,
        idle_timeout_sec=args.idle_timeout,
        max_preview_sec=args.max_preview_sec,
        socket_path=args.socket,
        use_daemon=not args.no_daemon,
    )

    shutdown_started = threading.Event()

    def _trigger_shutdown(signum, frame) -> None:
        if shutdown_started.is_set():
            return
        shutdown_started.set()
        # Lock-free stop signal breaks active MJPEG loops immediately before server.shutdown()
        server.backend.request_stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGINT, _trigger_shutdown)
        if hasattr(signal, "SIGTERM"):
            signal.signal(signal.SIGTERM, _trigger_shutdown)

    bound_host, bound_port = server.server_address[:2]
    host_str = bound_host.decode("utf-8", errors="replace") if isinstance(bound_host, bytes) else str(bound_host)
    print(
        f"IMX415 Visual Console listening on http://{host_str}:{bound_port} "
        f"(zero idle power; preview auto-sleep={args.idle_timeout:.0f}s)",
        flush=True,
    )
    try:
        server.serve_forever(poll_interval=0.4)
    finally:
        server.server_close()
        server.backend.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

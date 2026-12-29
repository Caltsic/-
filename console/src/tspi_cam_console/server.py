"""Pure-stdlib lightweight HTTP + MJPEG server for the optional IMX415 camera console."""

from __future__ import annotations

import hmac
import json
import mimetypes
import select
import socket
import sys
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

from tspi_cam import CameraError, DeviceBusyError

from .backend import CameraConsoleBackend, ConsoleBackendProtocol

MAX_JSON_BODY_BYTES = 64 * 1024  # 64 KiB cap on API JSON bodies
REQUEST_TIMEOUT_SEC = 15.0       # Mitigate slowloris / idle Keep-Alive worker exhaustion
MJPEG_BOUNDARY = "tspi-cam-frame"
STATIC_DIR = Path(__file__).resolve().parent / "static"

_STATIC_ALLOWLIST: dict[str, tuple[str, str]] = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/static/style.css": ("style.css", "text/css; charset=utf-8"),
    "/static/app.js": ("app.js", "application/javascript; charset=utf-8"),
}


class CameraConsoleServer(ThreadingHTTPServer):
    """Multi-threaded HTTP server holding a decoupled camera backend and optional bearer token."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        server_address: tuple[str, int],
        backend: ConsoleBackendProtocol,
        *,
        auth_token: str | None = None,
    ) -> None:
        self.backend = backend
        self.auth_token = auth_token or None
        super().__init__(server_address, _ConsoleRequestHandler)

    def handle_error(self, request: Any, client_address: Any) -> None:
        exc = sys.exc_info()[1]
        if isinstance(exc, (BrokenPipeError, ConnectionResetError, TimeoutError, socket.timeout)):
            return
        super().handle_error(request, client_address)


def _client_disconnected(sock: socket.socket) -> bool:
    """Non-blocking check whether a stream client closed/reset its TCP socket."""
    try:
        rlist, _, _ = select.select([sock], [], [], 0.0)
        if not rlist:
            return False
        peek = sock.recv(1, socket.MSG_PEEK)
        return len(peek) == 0
    except (BlockingIOError, InterruptedError):
        return False
    except OSError:
        return True


def _normalize_host_netloc(netloc: str, scheme: str = "http") -> str | None:
    """Normalize host[:port] stripping default port (:80/:443); return None if invalid."""
    raw = netloc.strip().lower()
    if not raw or any(ch.isspace() for ch in raw):
        return None
    if raw.startswith("["):
        # IPv6 literal: [::1] or [::1]:8080
        end = raw.find("]")
        if end == -1:
            return None
        host = raw[: end + 1]
        rest = raw[end + 1 :]
        if not rest:
            port = None
        elif rest.startswith(":"):
            port = rest[1:]
        else:
            return None
    elif ":" in raw:
        host, port = raw.rsplit(":", 1)
    else:
        host, port = raw, None

    if not host:
        return None
    if port is not None:
        if not port.isdigit():
            return None
        if (scheme == "http" and port == "80") or (scheme == "https" and port == "443"):
            port = None
    return f"{host}:{port}" if port is not None else host


def _parse_http_origin_host(url_value: str) -> str | None:
    """Extract normalized host[:port] from an http(s) Origin or Referer header; rejects 'null'."""
    parsed = urlparse(url_value.strip())
    if parsed.scheme.lower() not in ("http", "https") or not parsed.netloc:
        return None
    return _normalize_host_netloc(parsed.netloc, parsed.scheme.lower())


def _parse_byte_range(range_hdr: str, total: int) -> tuple[int, int] | None:
    """Parse a single RFC 7233 `bytes=...` Range header against `total`; return None if unsatisfiable."""
    if total <= 0 or not range_hdr.startswith("bytes="):
        return None
    spec = range_hdr[6:].split(",", 1)[0].strip()
    parts = spec.split("-")
    if len(parts) != 2 or (not parts[0] and not parts[1]):
        return None
    try:
        if parts[0]:
            start = int(parts[0])
            end = int(parts[1]) if parts[1] else (total - 1)
        else:
            suffix = int(parts[1])
            if suffix <= 0:
                return None
            start = max(0, total - suffix)
            end = total - 1
    except ValueError:
        return None
    if start < 0 or start >= total or end < start:
        return None
    return start, min(end, total - 1)


class _ConsoleRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = REQUEST_TIMEOUT_SEC
    server: CameraConsoleServer  # type: ignore[assignment]

    def log_message(self, format: str, *args: Any) -> None:
        return

    def _send_json(
        self,
        payload: dict[str, Any],
        status: int = HTTPStatus.OK,
        *,
        close_conn: bool = False,
        head_only: bool = False,
    ) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        if close_conn:
            self.close_connection = True
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            if close_conn:
                self.send_header("Connection", "close")
            self.end_headers()
            if not head_only:
                self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def _send_bytes(
        self,
        data: bytes,
        content_type: str,
        status: int = HTTPStatus.OK,
        *,
        cache_control: str = "no-cache",
        head_only: bool = False,
    ) -> None:
        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", cache_control)
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            if not head_only:
                self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def _check_auth(self, query: dict[str, list[str]]) -> bool:
        expected = self.server.auth_token
        if not expected:
            return True
        provided = ""
        auth_hdr = self.headers.get("Authorization", "")
        if auth_hdr.lower().startswith("bearer "):
            provided = auth_hdr[7:].strip()
        if not provided:
            provided = self.headers.get("X-Console-Token", "").strip()
        if not provided and "token" in query and query["token"]:
            provided = query["token"][0]
        if not provided or not hmac.compare_digest(provided, expected):
            self._send_json(
                {"ok": False, "error": "Unauthorized: invalid or missing console token"},
                HTTPStatus.UNAUTHORIZED,
            )
            return False
        return True

    def _check_cross_site(self, *, enforce_origin_headers: bool) -> bool:
        """Defend against browser CSRF and cross-site `<img src='/api/stream.mjpg'>` camera wake."""
        fetch_site = (self.headers.get("Sec-Fetch-Site") or "").strip().lower()
        if fetch_site == "cross-site":
            self._send_json(
                {"ok": False, "error": "Forbidden cross-site browser request"},
                HTTPStatus.FORBIDDEN,
                close_conn=True,
            )
            return False

        if not enforce_origin_headers:
            return True

        origin = (self.headers.get("Origin") or "").strip()
        referer = (self.headers.get("Referer") or "").strip()
        if not origin and not referer:
            return True

        req_host = _normalize_host_netloc(self.headers.get("Host") or "")
        if not req_host:
            self._send_json(
                {"ok": False, "error": "Forbidden: missing or invalid Host header"},
                HTTPStatus.FORBIDDEN,
                close_conn=True,
            )
            return False

        if origin:
            origin_host = _parse_http_origin_host(origin)
            if not origin_host or origin_host != req_host:
                self._send_json(
                    {"ok": False, "error": f"Forbidden cross-origin request from {origin!r}"},
                    HTTPStatus.FORBIDDEN,
                    close_conn=True,
                )
                return False
            return True

        ref_host = _parse_http_origin_host(referer)
        if not ref_host or ref_host != req_host:
            self._send_json(
                {"ok": False, "error": f"Forbidden cross-origin referer {referer!r}"},
                HTTPStatus.FORBIDDEN,
                close_conn=True,
            )
            return False
        return True

    def _read_json_body(self) -> dict[str, Any] | None:
        if self.headers.get("Transfer-Encoding"):
            self._send_json(
                {"ok": False, "error": "Transfer-Encoding is not supported on console API"},
                HTTPStatus.NOT_IMPLEMENTED,
                close_conn=True,
            )
            return None

        raw_len = self.headers.get("Content-Length", "0").strip()
        try:
            length = int(raw_len)
        except ValueError:
            self._send_json(
                {"ok": False, "error": "Invalid Content-Length header"},
                HTTPStatus.BAD_REQUEST,
                close_conn=True,
            )
            return None
        if length < 0 or length > MAX_JSON_BODY_BYTES:
            self._send_json(
                {"ok": False, "error": f"Request body exceeds {MAX_JSON_BODY_BYTES} byte limit"},
                HTTPStatus.REQUEST_ENTITY_TOO_LARGE,
                close_conn=True,
            )
            return None
        if length == 0:
            return {}
        raw = self.rfile.read(length)
        try:
            def _reject_nonfinite(token: str) -> Any:
                raise ValueError(f"Non-finite JSON constant not allowed: {token}")

            parsed = json.loads(raw.decode("utf-8"), parse_constant=_reject_nonfinite)
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
            self._send_json({"ok": False, "error": f"Malformed JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
            return None
        if not isinstance(parsed, dict):
            self._send_json({"ok": False, "error": "JSON body must be an object"}, HTTPStatus.BAD_REQUEST)
            return None
        return parsed

    def _send_range_not_satisfiable(self, total: int) -> None:
        try:
            self.send_response(HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE)
            self.send_header("Content-Range", f"bytes */{total}")
            self.send_header("Content-Length", "0")
            self.end_headers()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def _serve_media(self, filename: str, *, head_only: bool = False) -> None:
        media_path = self.server.backend.resolve_media_file(filename)
        if media_path is None:
            self._send_json({"ok": False, "error": "Media file not found"}, HTTPStatus.NOT_FOUND, head_only=head_only)
            return

        try:
            total = media_path.stat().st_size
        except OSError:
            self._send_json({"ok": False, "error": "Media file no longer available"}, HTTPStatus.NOT_FOUND, head_only=head_only)
            return

        ctype, _ = mimetypes.guess_type(str(media_path))
        if not ctype:
            ctype = "application/octet-stream"
        range_hdr = self.headers.get("Range")

        start = 0
        end = max(0, total - 1)
        status = HTTPStatus.OK

        if range_hdr and range_hdr.startswith("bytes="):
            parsed_range = _parse_byte_range(range_hdr, total)
            if parsed_range is None:
                self._send_range_not_satisfiable(total)
                return
            start, end = parsed_range
            status = HTTPStatus.PARTIAL_CONTENT

        length = max(0, end - start + 1) if total > 0 else 0
        try:
            fh = media_path.open("rb") if (length > 0 and not head_only) else None
        except OSError:
            self._send_json({"ok": False, "error": "Media file no longer available"}, HTTPStatus.NOT_FOUND, head_only=head_only)
            return

        try:
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Content-Length", str(length))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            if status == HTTPStatus.PARTIAL_CONTENT:
                self.send_header("Content-Range", f"bytes {start}-{end}/{total}")
            self.end_headers()

            if fh is not None:
                fh.seek(start)
                remaining = length
                while remaining > 0:
                    chunk = fh.read(min(65536, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            if fh is not None:
                fh.close()

    def _parse_stream_params(self, query: dict[str, list[str]]) -> dict[str, Any]:
        params: dict[str, Any] = {}
        for key in ("resolution", "focus_mode", "focus_pos"):
            if key in query and query[key]:
                params[key] = query[key][0]
        for key in ("zoom", "zoom_center_x", "zoom_center_y", "fps"):
            if key in query and query[key]:
                try:
                    params[key] = float(query[key][0])
                except ValueError as exc:
                    raise ValueError(f"Invalid numeric query parameter '{key}'") from exc
        for key in ("rotation", "jpeg_quality", "exposure", "analogue_gain"):
            if key in query and query[key]:
                try:
                    params[key] = int(query[key][0])
                except ValueError as exc:
                    raise ValueError(f"Invalid integer query parameter '{key}'") from exc
        for key in ("hflip", "vflip", "auto_exposure"):
            if key in query and query[key]:
                params[key] = query[key][0].lower() in ("1", "true", "yes")
        if "focus_roi" in query and query["focus_roi"]:
            parts = [p.strip() for p in query["focus_roi"][0].split(",")]
            if len(parts) != 4:
                raise ValueError("Query parameter 'focus_roi' must be 'x,y,w,h'")
            params["focus_roi"] = [float(p) for p in parts]
        return params

    def _serve_mjpeg_stream(self, query: dict[str, list[str]]) -> None:
        if not self._check_cross_site(enforce_origin_headers=True):
            return
        try:
            params = self._parse_stream_params(query)
            session_id = self.server.backend.acquire_preview(params)
        except DeviceBusyError as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.CONFLICT, close_conn=True)
            return
        except ValueError as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST, close_conn=True)
            return
        except CameraError as exc:
            self._send_json(
                {"ok": False, "error": f"{type(exc).__name__}: {exc}"},
                HTTPStatus.INTERNAL_SERVER_ERROR,
                close_conn=True,
            )
            return

        try:
            self.close_connection = True
            self.connection.settimeout(5.0)
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY}")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()

            while not _client_disconnected(self.connection):
                frame = self.server.backend.next_preview_frame(session_id)
                if frame is None or _client_disconnected(self.connection):
                    break
                header = (
                    f"--{MJPEG_BOUNDARY}\r\n"
                    f"Content-Type: image/jpeg\r\n"
                    f"Content-Length: {len(frame)}\r\n\r\n"
                ).encode("ascii")
                self.wfile.write(header)
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
                time.sleep(0.01)
        except (BrokenPipeError, ConnectionResetError, socket.timeout, OSError):
            pass
        finally:
            self.server.backend.release_preview(session_id)

    def _handle_get_or_head(self, *, head_only: bool) -> None:
        parsed = urlparse(self.path)
        route = parsed.path
        query = parse_qs(parsed.query)

        if route in _STATIC_ALLOWLIST:
            fname, ctype = _STATIC_ALLOWLIST[route]
            asset = STATIC_DIR / fname
            if not asset.is_file():
                self._send_json(
                    {"ok": False, "error": f"Missing console asset: {fname}"},
                    HTTPStatus.NOT_FOUND,
                    head_only=head_only,
                )
                return
            self._send_bytes(asset.read_bytes(), ctype, cache_control="no-cache", head_only=head_only)
            return

        if route == "/api/health":
            self._send_json({"ok": True, "auth_required": bool(self.server.auth_token)}, head_only=head_only)
            return

        if route.startswith("/api/"):
            if not self._check_cross_site(enforce_origin_headers=False):
                return
            if not self._check_auth(query):
                return

        if route == "/api/status":
            try:
                self._send_json({"ok": True, "result": self.server.backend.get_status()}, head_only=head_only)
            except Exception as exc:
                self._send_json(
                    {"ok": False, "error": f"{type(exc).__name__}: {exc}"},
                    HTTPStatus.INTERNAL_SERVER_ERROR,
                    head_only=head_only,
                )
            return

        if route == "/api/media":
            self._send_json({"ok": True, "result": {"items": self.server.backend.list_media()}}, head_only=head_only)
            return

        if route.startswith("/api/media/"):
            filename = route[len("/api/media/") :]
            self._serve_media(filename, head_only=head_only)
            return

        if route == "/api/stream.mjpg":
            if head_only:
                self._send_json({"ok": False, "error": "HEAD not supported on live stream"}, HTTPStatus.METHOD_NOT_ALLOWED, head_only=True)
                return
            self._serve_mjpeg_stream(query)
            return

        self._send_json({"ok": False, "error": f"Unknown route: {route}"}, HTTPStatus.NOT_FOUND, head_only=head_only)

    def do_GET(self) -> None:
        self._handle_get_or_head(head_only=False)

    def do_HEAD(self) -> None:
        self._handle_get_or_head(head_only=True)

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        route = parsed.path
        query = parse_qs(parsed.query)

        if not self._check_cross_site(enforce_origin_headers=True):
            return
        if not self._check_auth(query):
            return

        body = self._read_json_body()
        if body is None:
            return

        try:
            if route == "/api/capture":
                res = self.server.backend.capture(body)
            elif route == "/api/focus":
                res = self.server.backend.focus(body)
            elif route == "/api/burst":
                res = self.server.backend.burst(body)
            elif route == "/api/video":
                res = self.server.backend.record_video(body)
            elif route == "/api/preview/config":
                res = self.server.backend.update_preview_config(body)
            elif route == "/api/preview/stop":
                res = self.server.backend.stop_preview()
            elif route == "/api/off":
                res = self.server.backend.power_off()
            else:
                self._send_json({"ok": False, "error": f"Unknown POST route: {route}"}, HTTPStatus.NOT_FOUND)
                return
            self._send_json({"ok": True, "result": res})
        except DeviceBusyError as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.CONFLICT)
        except ValueError as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
        except Exception as exc:
            self._send_json({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, HTTPStatus.INTERNAL_SERVER_ERROR)


def create_console_server(
    host: str = "127.0.0.1",
    port: int = 8080,
    *,
    backend: ConsoleBackendProtocol | None = None,
    auth_token: str | None = None,
    media_dir: str | Path | None = None,
    idle_timeout_sec: float = 30.0,
    max_preview_sec: float = 300.0,
    socket_path: str | None = None,
    use_daemon: bool = True,
) -> CameraConsoleServer:
    """Create a configured `CameraConsoleServer` ready for `serve_forever()`."""
    eff_backend = backend or CameraConsoleBackend(
        media_dir=media_dir,
        idle_timeout_sec=idle_timeout_sec,
        max_preview_sec=max_preview_sec,
        socket_path=socket_path,
        use_daemon=use_daemon,
    )
    return CameraConsoleServer((host, int(port)), eff_backend, auth_token=auth_token)

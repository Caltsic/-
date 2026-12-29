"""Image (JPEG/PNG) and Rockchip MPP hardware H.264/H.265 video encoder.

Features:
  - Fast in-process PyGObject (`gi.repository.Gst`) JPEG/PNG encoding using
    `videoconvert ! jpegenc` (~33ms 720p / ~68ms 1080p / ~128ms 4K; ~40ms rotated 4K
    preview via pre-rotation downscaling) with zero temp files and zero subprocess fork
    overhead. Rockchip's `mppjpegenc` on RK3576 Debian 12 emits valid JPEG headers with
    corrupt entropy streams (undecodable by `jpegdec` and rendered solid gray in browsers),
    so it is disabled by default unless explicitly opted in via `TSPI_CAM_ALLOW_MPP_JPEG=1`.
  - C-level stdout redirection around native GStreamer/Rockchip calls so library banners
    (e.g. `rga_api version ...`) never pollute CLI `--json` or MCP JSON-RPC stdout.
  - Safe `gst-launch-1.0` fallback using sanitized temp paths (immune to spaces, quotes,
    and GStreamer metacharacters in user output paths) and Popen process termination on
    `BaseException`/timeout (zero orphaned processes holding `/dev/video42`).
  - Hardware H.264/H.265 MP4 video recording (`mpph264enc` / `mpph265enc`).
  - Pure-Python MP4 box parser (`probe_mp4_info`) for verifying actual container FPS,
    duration, frame count, and dimensions.
"""

from __future__ import annotations

import contextlib
import ctypes
import errno
import functools
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
from pathlib import Path
from typing import Any, Iterator

from .config import CropRect, ImageFormat, Rotation, VideoCodec
from .exceptions import EncoderError
from .v4l2_native import set_video_crop

_VIDEO_DEV_RE = re.compile(r"^/dev/[A-Za-z0-9_.-]+$")
_GI_LOCK = threading.Lock()
_GI_GST: Any = None
_GI_CHECKED: bool = False
_LIBC: Any = None
if os.name == "posix":
    try:
        _LIBC = ctypes.CDLL(None)
    except OSError:
        _LIBC = None


def _flush_native_stdio() -> None:
    try:
        sys.stdout.flush()
    except Exception:
        pass
    if _LIBC is not None:
        try:
            _LIBC.fflush(None)
        except Exception:
            pass


@contextlib.contextmanager
def _suppress_native_stdout() -> Iterator[None]:
    """Temporarily redirect C file descriptor 1 to /dev/null (thread-safe via _GI_LOCK).

    Rockchip's `librga` calls C `printf("rga_api version ...")` on first init. When stdout
    is a pipe, glibc block-buffers stdout, so we MUST call `libc.fflush(None)` both BEFORE
    redirecting and BEFORE restoring fd 1 so buffered C banners flush into /dev/null rather
    than leaking into `--json` CLI output or MCP stdio JSON-RPC streams at process exit.
    """
    devnull_fd = -1
    saved_fd = -1
    try:
        try:
            _flush_native_stdio()
            saved_fd = os.dup(1)
            devnull_fd = os.open(os.devnull, os.O_WRONLY)
            os.dup2(devnull_fd, 1)
        except OSError:
            pass
        yield
    finally:
        if saved_fd >= 0:
            try:
                _flush_native_stdio()
                os.dup2(saved_fd, 1)
            except OSError:
                pass
            try:
                os.close(saved_fd)
            except OSError:
                pass
        if devnull_fd >= 0:
            try:
                os.close(devnull_fd)
            except OSError:
                pass


def _get_gi_gst() -> Any | None:
    """Lazily initialize PyGObject GStreamer 1.0 if installed."""
    global _GI_GST, _GI_CHECKED
    if _GI_CHECKED:
        return _GI_GST
    with _GI_LOCK:
        if _GI_CHECKED:
            return _GI_GST
        try:
            with _suppress_native_stdout():
                import gi  # type: ignore

                gi.require_version("Gst", "1.0")
                from gi.repository import Gst  # type: ignore

                Gst.init(None)
                _GI_GST = Gst
        except Exception:
            _GI_GST = None
        _GI_CHECKED = True
    return _GI_GST


def _allow_mpp_jpeg() -> bool:
    """Return True only when explicitly opted into Rockchip `mppjpegenc`.

    Empirically on RK3576 Debian 12 (`gst-rockchip`), `mppjpegenc` emits JPEG files with
    valid SOI/SOF headers whose entropy streams fail `jpegdec` decoding and render solid
    gray in browsers. In-process `gi` `videoconvert ! jpegenc` is pixel-accurate and fast
    (~33ms 720p, ~68ms 1080p, ~128ms 4K), so it is used by default.
    """
    return os.environ.get("TSPI_CAM_ALLOW_MPP_JPEG", "").strip().lower() in ("1", "true", "yes")


def _validate_target_size(
    target_width: int | None,
    target_height: int | None,
) -> tuple[int, int] | None:
    """Validate optional post-rotation target resize dimensions."""
    if target_width is None and target_height is None:
        return None
    if target_width is None or target_height is None:
        raise ValueError("target_width and target_height must both be provided together.")
    if isinstance(target_width, bool) or isinstance(target_height, bool):
        raise ValueError(
            f"target_width and target_height must be positive integers, got ({target_width!r}, {target_height!r})."
        )
    tw, th = int(target_width), int(target_height)
    if tw <= 0 or th <= 0:
        raise ValueError(f"target_width and target_height must be > 0, got ({tw}, {th}).")
    return tw, th


@functools.lru_cache(maxsize=32)
def _has_gst_element(name: str) -> bool:
    Gst = _get_gi_gst()
    if Gst is not None:
        return Gst.ElementFactory.find(name) is not None
    if not shutil.which("gst-inspect-1.0"):
        return False
    try:
        res = subprocess.run(
            ["gst-inspect-1.0", name],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )
        return res.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def _repack_nv12(data: bytes, width: int, height: int, bytesperline: int) -> bytes:
    """Strip row padding if bytesperline > width so GStreamer receives tightly packed NV12."""
    expected = (width * height * 3) // 2
    if bytesperline <= width and len(data) >= expected:
        return data[:expected]

    uv_height = height // 2
    y_rows = [data[r * bytesperline : r * bytesperline + width] for r in range(height)]
    uv_base = bytesperline * height
    uv_rows = [
        data[uv_base + r * bytesperline : uv_base + r * bytesperline + width]
        for r in range(uv_height)
    ]
    return b"".join(y_rows) + b"".join(uv_rows)


def _rotation_to_videoflip(rotation: Rotation) -> str | None:
    return {
        0: None,
        90: "clockwise",
        180: "rotate-180",
        270: "counterclockwise",
    }.get(rotation)


def _safe_gst_tmpdir(prefix: str) -> tempfile.TemporaryDirectory[str]:
    """Create a temp directory whose path is guaranteed free of spaces/GStreamer metacharacters."""
    base = "/tmp" if os.name == "posix" and Path("/tmp").is_dir() else None
    td = tempfile.TemporaryDirectory(prefix=prefix, dir=base)
    return td


def _run_gst_subprocess(pipeline: list[str], timeout_sec: float) -> tuple[int, str, str]:
    """Run a gst-launch-1.0 command with guaranteed termination on timeout or BaseException."""
    proc = subprocess.Popen(
        pipeline,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        stdout, stderr = proc.communicate(timeout=timeout_sec)
        return proc.returncode, stdout, stderr
    except BaseException:
        try:
            proc.terminate()
            proc.wait(timeout=2.0)
        except Exception:
            try:
                proc.kill()
                proc.wait(timeout=2.0)
            except Exception:
                pass
        raise


def _encode_nv12_via_gi(
    packed: bytes,
    width: int,
    height: int,
    fmt: str,
    jpeg_quality: int,
    rotation: Rotation,
    target_width: int | None = None,
    target_height: int | None = None,
) -> bytes | None:
    """In-process PyGObject GStreamer fast path (zero temp files, zero fork latency)."""
    target_dims = _validate_target_size(target_width, target_height)
    Gst = _get_gi_gst()
    if Gst is None:
        return None

    with _GI_LOCK:
        with _suppress_native_stdout():
            attempts: list[str]
            if fmt == "jpeg":
                attempts = (
                    ["mppjpegenc", "jpegenc"]
                    if (_allow_mpp_jpeg() and _has_gst_element("mppjpegenc"))
                    else ["jpegenc"]
                )
            elif fmt == "png":
                attempts = ["pngenc"]
            else:
                raise EncoderError(f"Unsupported image format: {fmt}")

            last_err = ""
            for enc_kind in attempts:
                pipe = Gst.Pipeline.new("tspi-enc")
                try:
                    src = Gst.ElementFactory.make("appsrc", "src")
                    sink = Gst.ElementFactory.make("appsink", "sink")
                    if src is None or sink is None:
                        return None
                    caps = Gst.Caps.from_string(
                        f"video/x-raw,format=NV12,width={width},height={height},framerate=1/1"
                    )
                    src.set_property("caps", caps)
                    src.set_property("format", Gst.Format.TIME)
                    src.set_property("is-live", False)
                    sink.set_property("sync", False)
                    sink.set_property("max-buffers", 1)

                    chain: list[Any] = [src]
                    flip_method = _rotation_to_videoflip(rotation)

                    if enc_kind == "mppjpegenc":
                        enc = Gst.ElementFactory.make("mppjpegenc", "enc")
                        if enc is None:
                            continue
                        props = {p.name for p in enc.list_properties()}
                        qfactor = max(1, min(99, int(jpeg_quality)))
                        if "q-factor" in props:
                            enc.set_property("q-factor", qfactor)
                        if rotation and "rotation" in props:
                            enc.set_property("rotation", int(rotation))
                        elif flip_method:
                            vf = Gst.ElementFactory.make("videoflip", "flip")
                            if vf is not None:
                                vf.set_property("method", flip_method)
                                chain.append(vf)
                        if target_dims is not None:
                            if "width" in props and "height" in props:
                                enc.set_property("width", target_dims[0])
                                enc.set_property("height", target_dims[1])
                            else:
                                last_err = "mppjpegenc lacks width/height resize properties"
                                continue
                        chain.append(enc)
                    elif enc_kind == "jpegenc":
                        tw, th = target_dims if target_dims is not None else (0, 0)
                        scale_before_flip = bool(tw and th and (tw * th <= width * height))
                        if scale_before_flip:
                            pre_w, pre_h = (th, tw) if rotation in (90, 270) else (tw, th)
                            vs = Gst.ElementFactory.make("videoscale", "scale")
                            cf = Gst.ElementFactory.make("capsfilter", "scaps")
                            if vs is None or cf is None:
                                last_err = "Failed to create videoscale/capsfilter for jpegenc downscale"
                                continue
                            cf.set_property(
                                "caps",
                                Gst.Caps.from_string(
                                    f"video/x-raw,width={pre_w},height={pre_h}"
                                ),
                            )
                            chain.extend([vs, cf])
                        if flip_method:
                            vf = Gst.ElementFactory.make("videoflip", "flip")
                            if vf is None:
                                last_err = "Failed to create videoflip for jpegenc"
                                continue
                            vf.set_property("method", flip_method)
                            chain.append(vf)
                        if tw and th and not scale_before_flip:
                            vs = Gst.ElementFactory.make("videoscale", "scale")
                            cf = Gst.ElementFactory.make("capsfilter", "scaps")
                            if vs is None or cf is None:
                                last_err = "Failed to create videoscale/capsfilter for jpegenc upscale"
                                continue
                            cf.set_property(
                                "caps",
                                Gst.Caps.from_string(
                                    f"video/x-raw,width={tw},height={th}"
                                ),
                            )
                            chain.extend([vs, cf])
                        vc = Gst.ElementFactory.make("videoconvert", "vc")
                        enc = Gst.ElementFactory.make("jpegenc", "enc")
                        if vc is None or enc is None:
                            last_err = "Failed to create videoconvert/jpegenc"
                            continue
                        enc.set_property("quality", max(1, min(100, int(jpeg_quality))))
                        chain.extend([vc, enc])
                    else:  # pngenc
                        if flip_method:
                            vf = Gst.ElementFactory.make("videoflip", "flip")
                            if vf is None:
                                continue
                            vf.set_property("method", flip_method)
                            chain.append(vf)
                        vc = Gst.ElementFactory.make("videoconvert", "vc")
                        enc = Gst.ElementFactory.make("pngenc", "enc")
                        if vc is None or enc is None:
                            continue
                        chain.extend([vc, enc])

                    chain.append(sink)
                    for el in chain:
                        pipe.add(el)
                    linked = all(chain[i].link(chain[i + 1]) for i in range(len(chain) - 1))
                    if not linked:
                        last_err = f"Failed to link gi pipeline for {enc_kind}"
                        continue

                    ret = pipe.set_state(Gst.State.PLAYING)
                    if ret == Gst.StateChangeReturn.FAILURE:
                        last_err = f"Failed to set PLAYING for {enc_kind}"
                        continue

                    gbuf = Gst.Buffer.new_wrapped(packed)
                    flow = src.emit("push-buffer", gbuf)
                    if flow != Gst.FlowReturn.OK:
                        last_err = f"appsrc push-buffer returned {flow}"
                        continue
                    src.emit("end-of-stream")

                    sample = sink.emit("try-pull-sample", 10 * Gst.SECOND)
                    if sample is None:
                        last_err = f"appsink timed out waiting for {enc_kind}"
                        continue
                    out_buf = sample.get_buffer()
                    ok, info = out_buf.map(Gst.MapFlags.READ)
                    if not ok:
                        last_err = f"Failed to map output buffer for {enc_kind}"
                        continue
                    try:
                        encoded = bytes(info.data)
                    finally:
                        out_buf.unmap(info)

                    if encoded:
                        return encoded
                except Exception as exc:
                    last_err = f"{enc_kind}: {exc}"
                finally:
                    try:
                        pipe.set_state(Gst.State.NULL)
                    except Exception:
                        pass
            if last_err:
                return None
    return None


def encode_nv12_frame(
    nv12_data: bytes,
    width: int,
    height: int,
    bytesperline: int,
    output_format: ImageFormat = "jpeg",
    jpeg_quality: int = 90,
    rotation: Rotation = 0,
    output_path: str | Path | None = None,
    *,
    target_width: int | None = None,
    target_height: int | None = None,
) -> bytes:
    """Encode an NV12 frame into JPEG, PNG, or raw NV12.

    Prefers the zero-temp-file in-process PyGObject GStreamer path (`videoconvert ! jpegenc`
    by default, ~33ms 720p / ~68ms 1080p / ~128ms 4K), falling back transparently to a
    path-safe `gst-launch-1.0` subprocess. If `output_path` is provided, writes atomically
    to `output_path` and returns bytes.
    """
    fmt = "jpeg" if output_format == "jpg" else output_format
    target_dims = _validate_target_size(target_width, target_height)
    packed = _repack_nv12(nv12_data, width, height, bytesperline)

    if fmt == "nv12":
        if rotation != 0:
            raise EncoderError("Rotation is not supported for raw 'nv12' output format.")
        if output_path is not None:
            _atomic_write(Path(output_path), packed)
        return packed

    if fmt not in ("jpeg", "png"):
        raise EncoderError(f"Unsupported image format: {output_format}")

    # Fast in-process PyGObject path
    encoded = _encode_nv12_via_gi(
        packed=packed,
        width=width,
        height=height,
        fmt=fmt,
        jpeg_quality=jpeg_quality,
        rotation=rotation,
        target_width=target_width,
        target_height=target_height,
    )

    if encoded is None:
        if not shutil.which("gst-launch-1.0"):
            raise EncoderError("Neither PyGObject GStreamer nor gst-launch-1.0 is available.")

        flip_method = _rotation_to_videoflip(rotation)
        qfactor = max(1, min(99, int(jpeg_quality)))
        q_sw = max(1, min(100, int(jpeg_quality)))

        with _safe_gst_tmpdir("tspi_cam_enc_") as tmpdir:
            raw_in = Path(tmpdir) / "frame.nv12"
            enc_out = Path(tmpdir) / f"frame.{fmt}"
            raw_in.write_bytes(packed)

            def _build_sub_pipeline(use_mpp: bool) -> list[str]:
                pipe: list[str] = [
                    "gst-launch-1.0",
                    "-q",
                    "filesrc",
                    f"location={raw_in}",
                    "!",
                    "rawvideoparse",
                    "format=nv12",
                    f"width={width}",
                    f"height={height}",
                    "framerate=1/1",
                ]
                if fmt == "jpeg" and use_mpp:
                    mpp_args = ["!", "mppjpegenc", f"q-factor={qfactor}"]
                    if rotation:
                        mpp_args.append(f"rotation={int(rotation)}")
                    if target_dims is not None:
                        mpp_args.extend([f"width={target_dims[0]}", f"height={target_dims[1]}"])
                    pipe += mpp_args
                else:
                    tw, th = target_dims if (fmt == "jpeg" and target_dims is not None) else (0, 0)
                    scale_before_flip = bool(tw and th and (tw * th <= width * height))
                    if scale_before_flip:
                        pre_w, pre_h = (th, tw) if rotation in (90, 270) else (tw, th)
                        pipe += [
                            "!",
                            "videoscale",
                            "!",
                            f"video/x-raw,width={pre_w},height={pre_h}",
                        ]
                    if flip_method:
                        pipe += ["!", "videoflip", f"method={flip_method}"]
                    if fmt == "jpeg":
                        if tw and th and not scale_before_flip:
                            pipe += [
                                "!",
                                "videoscale",
                                "!",
                                f"video/x-raw,width={tw},height={th}",
                            ]
                        pipe += ["!", "videoconvert", "!", "jpegenc", f"quality={q_sw}"]
                    else:
                        pipe += ["!", "videoconvert", "!", "pngenc"]
                pipe += ["!", "filesink", f"location={enc_out}"]
                return pipe

            use_mpp = fmt == "jpeg" and _allow_mpp_jpeg() and _has_gst_element("mppjpegenc")
            rc1, _, err1 = _run_gst_subprocess(_build_sub_pipeline(use_mpp), timeout_sec=20.0)
            if rc1 != 0 or not enc_out.exists() or enc_out.stat().st_size == 0:
                if use_mpp:
                    if enc_out.exists():
                        enc_out.unlink()
                    rc2, _, err2 = _run_gst_subprocess(_build_sub_pipeline(False), timeout_sec=25.0)
                    if rc2 != 0 or not enc_out.exists() or enc_out.stat().st_size == 0:
                        raise EncoderError(
                            f"Both mppjpegenc and software jpegenc failed: {err1.strip()} | {err2.strip()}"
                        )
                else:
                    raise EncoderError(f"GStreamer {fmt} encode failed (rc={rc1}): {err1.strip()}")

            encoded = enc_out.read_bytes()

    if output_path is not None:
        _atomic_write(Path(output_path), encoded)
    return encoded


def record_hardware_video(
    video_device: str,
    output_path: str | Path,
    width: int,
    height: int,
    fps: float,
    duration_sec: float,
    codec: VideoCodec = "h264",
    bitrate_kbps: int = 8000,
    rotation: Rotation = 0,
    crop: CropRect | None = None,
) -> int:
    """Record hardware-encoded H.264/H.265 MP4 clip directly from RKISP via Rockchip MPP.

    Safety guarantees:
      - Applies ISP hardware crop via native `VIDIOC_S_SELECTION` ioctl (no `v4l2-ctl`).
      - Validates `video_device` against path/pipeline injection.
      - Records to a sanitized temporary MP4 inside `/tmp` (immune to spaces, quotes,
        `!`, `=`, `(`, `)`, `;` in `output_path`) and atomically moves to `output_path`
        only on clean completion.
      - Terminates `gst-launch-1.0` cleanly on `BaseException`/timeout (zero orphans).
    """
    if not shutil.which("gst-launch-1.0"):
        raise EncoderError("gst-launch-1.0 not found; cannot record video.")
    if duration_sec <= 0:
        raise ValueError("duration_sec must be > 0")
    if not _VIDEO_DEV_RE.match(video_device) or ".." in video_device:
        raise EncoderError(f"Unsafe V4L2 device path rejected: {video_device!r}")

    out_file = Path(output_path)
    out_file.parent.mkdir(parents=True, exist_ok=True)

    # Apply hardware ISP crop via native ioctl (fails loudly on error)
    if crop is not None:
        set_video_crop(video_device, crop)

    fps_int = max(1, min(30, int(round(fps))))
    num_buffers = max(1, int(round(duration_sec * fps_int)))
    flip_method = _rotation_to_videoflip(rotation)
    bps = max(500_000, int(bitrate_kbps) * 1000)

    with _safe_gst_tmpdir("tspi_cam_vid_") as tmpdir:
        tmp_mp4 = Path(tmpdir) / "clip.mp4"

        def _build_video_pipeline(use_dmabuf: bool) -> list[str]:
            pipe: list[str] = [
                "gst-launch-1.0",
                "-q",
                "-e",
                "v4l2src",
                f"device={video_device}",
            ]
            if use_dmabuf:
                pipe.append("io-mode=4")
            pipe += [
                "!",
                f"video/x-raw,format=NV12,width={width},height={height}",
                "!",
                "videorate",
                "!",
                f"video/x-raw,format=NV12,width={width},height={height},framerate={fps_int}/1",
                "!",
                "identity",
                f"eos-after={num_buffers}",
            ]
            if flip_method:
                pipe += ["!", "videoflip", f"method={flip_method}"]
            if codec == "h265":
                pipe += ["!", "mpph265enc", f"bps={bps}", "!", "h265parse"]
            else:
                pipe += ["!", "mpph264enc", f"bps={bps}", "!", "h264parse"]
            pipe += ["!", "mp4mux", "!", "filesink", f"location={tmp_mp4}"]
            return pipe

        timeout_sec = max(15.0, duration_sec * 3.0 + 15.0)
        rc1, _, err1 = _run_gst_subprocess(_build_video_pipeline(True), timeout_sec=timeout_sec)
        if rc1 != 0 or not tmp_mp4.exists() or tmp_mp4.stat().st_size == 0:
            if tmp_mp4.exists():
                tmp_mp4.unlink()
            rc2, _, err2 = _run_gst_subprocess(_build_video_pipeline(False), timeout_sec=timeout_sec)
            if rc2 != 0 or not tmp_mp4.exists() or tmp_mp4.stat().st_size == 0:
                raise EncoderError(
                    f"Hardware video recording failed (rc={rc1}/{rc2}): "
                    f"{err1.strip()} | {err2.strip()}"
                )

        size_bytes = tmp_mp4.stat().st_size
        _atomic_move_file(tmp_mp4, out_file)
        return size_bytes


MAX_MOOV_BYTES = 64 * 1024 * 1024


def probe_mp4_info(path: str | Path) -> dict[str, Any]:
    """Streaming pure-Python ISO BMFF/MP4 box parser returning video duration, fps, width, height.

    Seeks past top-level `mdat` payload boxes without loading video data into memory,
    reading only the `moov` metadata box (capped at `MAX_MOOV_BYTES`). Supports both
    standard 32-bit box sizes and 64-bit extended (`size == 1`) headers.
    """
    moov_data: bytes | None = None
    with Path(path).open("rb") as fh:
        fh.seek(0, os.SEEK_END)
        file_size = fh.tell()
        pos = 0
        while pos + 8 <= file_size:
            fh.seek(pos)
            header = fh.read(8)
            if len(header) < 8:
                break
            size, box_type = struct.unpack(">I4s", header)
            hdr = 8
            if size == 1:
                ext = fh.read(8)
                if len(ext) < 8:
                    break
                size = struct.unpack(">Q", ext)[0]
                hdr = 16
            elif size == 0:
                size = file_size - pos
            if size < hdr or pos + size > file_size:
                break
            if box_type == b"moov":
                payload_len = size - hdr
                if payload_len <= MAX_MOOV_BYTES:
                    moov_data = fh.read(payload_len)
                break
            pos += size

    if not moov_data:
        return {}

    data = moov_data
    info: dict[str, Any] = {}

    def _iter_boxes(start: int, end: int) -> Iterator[tuple[bytes, int, int]]:
        p = start
        while p + 8 <= end:
            size, box_type = struct.unpack(">I4s", data[p : p + 8])
            hdr = 8
            if size == 1:
                if p + 16 > end:
                    break
                size = struct.unpack(">Q", data[p + 8 : p + 16])[0]
                hdr = 16
            elif size == 0:
                size = end - p
            if size < hdr or p + size > end:
                break
            yield box_type, p + hdr, p + size
            p += size

    def _walk_trak(start: int, end: int) -> None:
        timescale = 0
        media_dur = 0
        sample_count = 0
        total_delta = 0
        width = 0
        height = 0
        is_video = False

        def _scan(s: int, e: int) -> None:
            nonlocal timescale, media_dur, sample_count, total_delta, width, height, is_video
            for btype, cs, ce in _iter_boxes(s, e):
                if btype in (b"mdia", b"minf", b"stbl"):
                    _scan(cs, ce)
                elif btype == b"hdlr" and ce - cs >= 12:
                    if data[cs + 8 : cs + 12] == b"vide":
                        is_video = True
                elif btype == b"tkhd" and ce - cs >= 84:
                    ver = data[cs]
                    off = cs + (88 if ver == 1 else 76)
                    if off + 8 <= ce:
                        w_fp, h_fp = struct.unpack(">II", data[off : off + 8])
                        width = w_fp >> 16
                        height = h_fp >> 16
                elif btype == b"mdhd" and ce - cs >= 24:
                    ver = data[cs]
                    if ver == 1 and ce - cs >= 32:
                        timescale = struct.unpack(">I", data[cs + 20 : cs + 24])[0]
                        media_dur = struct.unpack(">Q", data[cs + 24 : cs + 32])[0]
                    else:
                        timescale = struct.unpack(">I", data[cs + 12 : cs + 16])[0]
                        media_dur = struct.unpack(">I", data[cs + 16 : cs + 20])[0]
                elif btype == b"stts" and ce - cs >= 8:
                    entry_count = struct.unpack(">I", data[cs + 4 : cs + 8])[0]
                    p = cs + 8
                    for _ in range(entry_count):
                        if p + 8 > ce:
                            break
                        cnt, delta = struct.unpack(">II", data[p : p + 8])
                        sample_count += cnt
                        total_delta += cnt * delta
                        p += 8

        _scan(start, end)
        if is_video and timescale > 0:
            dur_ticks = total_delta if total_delta > 0 else media_dur
            dur_sec = dur_ticks / float(timescale) if dur_ticks > 0 else 0.0
            fps = (sample_count / dur_sec) if (sample_count > 0 and dur_sec > 0.0) else 0.0
            info.update(
                {
                    "width": width,
                    "height": height,
                    "frame_count": sample_count,
                    "duration_sec": round(dur_sec, 3),
                    "fps": round(fps, 2),
                }
            )

    for sub_type, scs, sce in _iter_boxes(0, len(data)):
        if sub_type == b"trak":
            _walk_trak(scs, sce)
    return info


def _atomic_write(target: Path, data: bytes) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb",
            dir=str(target.parent),
            prefix=f".{target.name}.",
            suffix=".tmp",
            delete=False,
        ) as fh:
            tmp_path = Path(fh.name)
            fh.write(data)
            fh.flush()
        try:
            os.chmod(tmp_path, 0o644)
        except OSError:
            pass
        os.replace(tmp_path, target)
        tmp_path = None
    finally:
        if tmp_path is not None and tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass


def _atomic_move_file(src: Path, dst: Path) -> None:
    """Atomically move `src` to `dst`, setting readable permissions and handling cross-fs EXDEV."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.chmod(src, 0o644)
    except OSError:
        pass
    try:
        os.replace(src, dst)
        return
    except OSError as exc:
        if exc.errno != errno.EXDEV:
            raise

    tmp_dst: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb",
            dir=str(dst.parent),
            prefix=f".{dst.name}.",
            suffix=".tmp",
            delete=False,
        ) as fh:
            tmp_dst = Path(fh.name)
        shutil.copyfile(src, tmp_dst)
        try:
            os.chmod(tmp_dst, 0o644)
        except OSError:
            pass
        os.replace(tmp_dst, dst)
        tmp_dst = None
    finally:
        if tmp_dst is not None and tmp_dst.exists():
            try:
                tmp_dst.unlink()
            except OSError:
                pass
        if src.exists():
            try:
                src.unlink()
            except OSError:
                pass

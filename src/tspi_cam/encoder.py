"""Rockchip MPP hardware-accelerated JPEG/PNG image and H.264/H.265 video encoder."""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
from pathlib import Path

from .config import CropRect, ImageFormat, Rotation, VideoCodec
from .exceptions import EncoderError


def _has_gst_element(name: str) -> bool:
    if not shutil.which("gst-inspect-1.0"):
        return False
    res = subprocess.run(
        ["gst-inspect-1.0", name],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        timeout=5,
    )
    return res.returncode == 0


def _repack_nv12(data: bytes, width: int, height: int, bytesperline: int) -> bytes:
    """Strip row padding if bytesperline > width so GStreamer rawvideoparse gets tightly packed NV12."""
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


def encode_nv12_frame(
    nv12_data: bytes,
    width: int,
    height: int,
    bytesperline: int,
    output_format: ImageFormat = "jpeg",
    jpeg_quality: int = 90,
    rotation: Rotation = 0,
    output_path: str | Path | None = None,
) -> bytes:
    """Encode an NV12 frame into JPEG (via Rockchip MPP hardware), PNG, or raw NV12.

    If `output_path` is provided, writes atomically to `output_path` and also returns bytes.
    """
    fmt = "jpeg" if output_format == "jpg" else output_format
    packed = _repack_nv12(nv12_data, width, height, bytesperline)

    if fmt == "nv12":
        if rotation != 0:
            raise EncoderError("Rotation is not supported for raw 'nv12' output format.")
        if output_path is not None:
            _atomic_write(Path(output_path), packed)
        return packed

    if not shutil.which("gst-launch-1.0"):
        raise EncoderError("gst-launch-1.0 not found; cannot encode NV12 frame.")

    flip_method = _rotation_to_videoflip(rotation)

    with tempfile.TemporaryDirectory(prefix="tspi_cam_enc_") as tmpdir:
        raw_in = Path(tmpdir) / "frame.nv12"
        enc_out = Path(tmpdir) / f"frame.{fmt}"
        raw_in.write_bytes(packed)

        pipeline: list[str] = [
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

        if flip_method:
            pipeline += ["!", "videoflip", f"method={flip_method}"]

        if fmt == "jpeg":
            if _has_gst_element("mppjpegenc"):
                # Rockchip MPP hardware JPEG encoder (`quant` is 1..10, 10=highest quality)
                quant = max(1, min(10, int(round(jpeg_quality / 10.0))))
                pipeline += ["!", "mppjpegenc", f"quant={quant}"]
            else:
                pipeline += ["!", "videoconvert", "!", "jpegenc", f"quality={jpeg_quality}"]
        elif fmt == "png":
            pipeline += ["!", "videoconvert", "!", "pngenc"]
        else:
            raise EncoderError(f"Unsupported image format: {output_format}")

        pipeline += ["!", "filesink", f"location={enc_out}"]

        res = subprocess.run(pipeline, capture_output=True, text=True, timeout=20)
        if res.returncode != 0 or not enc_out.exists() or enc_out.stat().st_size == 0:
            # Fallback to software jpegenc if mppjpegenc rejects exotic resolution/rotation
            if fmt == "jpeg" and "mppjpegenc" in pipeline:
                sw_pipeline = [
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
                if flip_method:
                    sw_pipeline += ["!", "videoflip", f"method={flip_method}"]
                sw_pipeline += [
                    "!",
                    "videoconvert",
                    "!",
                    "jpegenc",
                    f"quality={jpeg_quality}",
                    "!",
                    "filesink",
                    f"location={enc_out}",
                ]
                res2 = subprocess.run(sw_pipeline, capture_output=True, text=True, timeout=25)
                if res2.returncode != 0 or not enc_out.exists() or enc_out.stat().st_size == 0:
                    raise EncoderError(
                        f"Both mppjpegenc and software jpegenc failed: {res.stderr.strip()} | {res2.stderr.strip()}"
                    )
            else:
                raise EncoderError(f"GStreamer {fmt} encode failed (rc={res.returncode}): {res.stderr.strip()}")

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

    Note: Caller must hold CameraLock, have applied crop/focus/exposure, and have
    stopped any conflicting V4L2MplaneStream on `video_device` before calling this.
    """
    if not shutil.which("gst-launch-1.0"):
        raise EncoderError("gst-launch-1.0 not found; cannot record video.")
    if duration_sec <= 0:
        raise ValueError("duration_sec must be > 0")

    out_file = Path(output_path)
    out_file.parent.mkdir(parents=True, exist_ok=True)

    # Apply hardware ISP crop right before v4l2src opens the node
    if crop is not None and shutil.which("v4l2-ctl"):
        subprocess.run(
            [
                "v4l2-ctl",
                "-d",
                video_device,
                f"--set-selection=target=crop,top={crop.top},left={crop.left},width={crop.width},height={crop.height}",
            ],
            capture_output=True,
            timeout=5,
        )

    fps_int = max(1, min(30, int(round(fps))))
    num_buffers = max(1, int(round(duration_sec * fps_int)))
    flip_method = _rotation_to_videoflip(rotation)

    # Rockchip MPP encoders take bps on `bps` property
    bps = max(500_000, int(bitrate_kbps) * 1000)

    pipeline: list[str] = [
        "gst-launch-1.0",
        "-q",
        "-e",
        "v4l2src",
        f"device={video_device}",
        "io-mode=4",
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
        pipeline += ["!", "videoflip", f"method={flip_method}"]

    if codec == "h265":
        pipeline += ["!", "mpph265enc", f"bps={bps}", "!", "h265parse"]
    else:
        pipeline += ["!", "mpph264enc", f"bps={bps}", "!", "h264parse"]

    pipeline += ["!", "mp4mux", "!", "filesink", f"location={out_file}"]

    timeout_sec = max(15.0, duration_sec * 3.0 + 15.0)
    res = subprocess.run(pipeline, capture_output=True, text=True, timeout=timeout_sec)
    if res.returncode != 0 or not out_file.exists() or out_file.stat().st_size == 0:
        # Fallback without io-mode=4 (dmabuf) in case buffer mode differs
        pipeline_mmap = [p for p in pipeline if p != "io-mode=4"]
        res2 = subprocess.run(pipeline_mmap, capture_output=True, text=True, timeout=timeout_sec)
        if res2.returncode != 0 or not out_file.exists() or out_file.stat().st_size == 0:
            raise EncoderError(
                f"Hardware video recording failed (rc={res.returncode}/{res2.returncode}): "
                f"{res.stderr.strip()} | {res2.stderr.strip()}"
            )

    return out_file.stat().st_size


def _atomic_write(target: Path, data: bytes) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_name(f".{target.name}.{os.getpid()}.tmp")
    try:
        tmp.write_bytes(data)
        os.replace(tmp, target)
    except Exception:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass
        raise

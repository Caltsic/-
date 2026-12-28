"""Native Linux V4L2 MPLANE ioctl + MMAP zero-copy capture engine for RK3576 RKISP.

ABI verified against Linux 6.1.99 aarch64 headers on TaishanPi 3M RK3576:
    sizeof(v4l2_format)            = 208 (offset of fmt = 8)
    sizeof(v4l2_pix_format_mplane) = 192
    sizeof(v4l2_requestbuffers)    = 20
    sizeof(v4l2_buffer)            = 88  (offset of m = 64, length = 72)
    sizeof(v4l2_plane)             = 64  (offset of m = 8, data_offset = 16)
    sizeof(v4l2_selection)         = 64
    sizeof(v4l2_control)           = 8
"""

from __future__ import annotations

import ctypes
import errno
try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX host (unit test import only)
    fcntl = None  # type: ignore[assignment]
import mmap
import os
import platform
import select
from dataclasses import dataclass

from .config import CropRect
from .exceptions import V4L2Error

# V4L2 constants
V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE = 9
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_NONE = 1
V4L2_SEL_TGT_CROP = 0x0000

# FourCC pixel formats
V4L2_PIX_FMT_NV12 = int.from_bytes(b"NV12", "little")
V4L2_PIX_FMT_NV21 = int.from_bytes(b"NV21", "little")
V4L2_PIX_FMT_UYVY = int.from_bytes(b"UYVY", "little")

# IMX415 subdev V4L2 control IDs (verified on /dev/v4l-subdev7)
V4L2_CID_EXPOSURE = 0x00980911
V4L2_CID_HFLIP = 0x00980914
V4L2_CID_VFLIP = 0x00980915
V4L2_CID_VBLANK = 0x009E0901
V4L2_CID_HBLANK = 0x009E0902
V4L2_CID_ANALOGUE_GAIN = 0x009E0903

# Verified Linux aarch64 ioctl numbers
VIDIOC_QUERYCAP = 0x80685600
VIDIOC_G_FMT = 0xC0D05604
VIDIOC_S_FMT = 0xC0D05605
VIDIOC_REQBUFS = 0xC0145608
VIDIOC_QUERYBUF = 0xC0585609
VIDIOC_QBUF = 0xC058560F
VIDIOC_DQBUF = 0xC0585611
VIDIOC_STREAMON = 0x40045612
VIDIOC_STREAMOFF = 0x40045613
VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C
VIDIOC_G_SELECTION = 0xC040565E
VIDIOC_S_SELECTION = 0xC040565F


class V4L2Timeval(ctypes.Structure):
    _fields_ = [
        ("tv_sec", ctypes.c_long),
        ("tv_usec", ctypes.c_long),
    ]


class V4L2Timecode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class V4L2PlanePixFormat(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("sizeimage", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("reserved", ctypes.c_uint16 * 6),
    ]


class V4L2PixFormatMplane(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("plane_fmt", V4L2PlanePixFormat * 8),
        ("num_planes", ctypes.c_uint8),
        ("flags", ctypes.c_uint8),
        ("ycbcr_enc", ctypes.c_uint8),
        ("quantization", ctypes.c_uint8),
        ("xfer_func", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 7),
    ]


class _V4L2FormatUnion(ctypes.Union):
    _fields_ = [
        ("pix_mp", V4L2PixFormatMplane),
        ("raw_data", ctypes.c_uint8 * 200),
    ]


class V4L2Format(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),
        ("fmt", _V4L2FormatUnion),
    ]


class V4L2RequestBuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class V4L2Plane(ctypes.Structure):
    _fields_ = [
        ("bytesused", ctypes.c_uint32),
        ("length", ctypes.c_uint32),
        ("mem_offset", ctypes.c_uint64),  # union { __u32 mem_offset; unsigned long userptr; __s32 fd; }
        ("data_offset", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 11),
    ]


class V4L2Buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("_pad0", ctypes.c_uint32),
        ("timestamp", V4L2Timeval),
        ("timecode", V4L2Timecode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("planes_ptr", ctypes.c_uint64),  # union m { struct v4l2_plane *planes; ... }
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
        ("_pad1", ctypes.c_uint32),
    ]


class V4L2Rect(ctypes.Structure):
    _fields_ = [
        ("left", ctypes.c_int32),
        ("top", ctypes.c_int32),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
    ]


class V4L2Selection(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("target", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("r", V4L2Rect),
        ("reserved", ctypes.c_uint32 * 9),
    ]


class V4L2Control(ctypes.Structure):
    _fields_ = [
        ("id", ctypes.c_uint32),
        ("value", ctypes.c_int32),
    ]


def verify_v4l2_abi() -> None:
    """Assert struct sizes match Linux 64-bit V4L2 kernel ABI on 64-bit Linux hosts."""
    if os.name == "posix" and platform.architecture()[0] == "64bit":
        assert ctypes.sizeof(V4L2Format) == 208, f"V4L2Format={ctypes.sizeof(V4L2Format)}"
        assert ctypes.sizeof(V4L2PixFormatMplane) == 192
        assert ctypes.sizeof(V4L2RequestBuffers) == 20
        assert ctypes.sizeof(V4L2Buffer) == 88, f"V4L2Buffer={ctypes.sizeof(V4L2Buffer)}"
        assert ctypes.sizeof(V4L2Plane) == 64, f"V4L2Plane={ctypes.sizeof(V4L2Plane)}"
        assert ctypes.sizeof(V4L2Selection) == 64
        assert ctypes.sizeof(V4L2Control) == 8


verify_v4l2_abi()


def _xioctl(fd: int, req: int, arg) -> None:
    """Retry ioctl on EINTR, raising V4L2Error on kernel failure."""
    if fcntl is None:
        raise V4L2Error("V4L2 ioctl requires POSIX fcntl.")
    while True:
        try:
            fcntl.ioctl(fd, req, arg)
            return
        except OSError as exc:
            if exc.errno == errno.EINTR:
                continue
            raise V4L2Error(f"ioctl 0x{req:08x} failed: {exc}") from exc


def get_subdev_ctrl(subdev_path: str, ctrl_id: int) -> int:
    """Read an integer V4L2 control from a subdev (e.g. /dev/v4l-subdev7)."""
    fd = os.open(subdev_path, os.O_RDWR)
    try:
        ctrl = V4L2Control(id=ctrl_id, value=0)
        _xioctl(fd, VIDIOC_G_CTRL, ctrl)
        return int(ctrl.value)
    finally:
        os.close(fd)


def set_subdev_ctrl(subdev_path: str, ctrl_id: int, value: int) -> int:
    """Write an integer V4L2 control on a subdev and return the applied value."""
    fd = os.open(subdev_path, os.O_RDWR)
    try:
        ctrl = V4L2Control(id=ctrl_id, value=int(value))
        _xioctl(fd, VIDIOC_S_CTRL, ctrl)
        return int(ctrl.value)
    finally:
        os.close(fd)


def set_video_crop(video_device: str, crop: CropRect) -> CropRect:
    """Apply hardware ISP selection crop to a video node via native VIDIOC_S_SELECTION ioctl."""
    stream = V4L2MplaneStream(video_device)
    try:
        stream.open()
        return stream.set_crop(crop)
    finally:
        stream.close()


@dataclass
class RawFrame:
    """A single NV12 frame dequeued from RKISP."""

    data: bytes
    width: int
    height: int
    bytesperline: int
    sequence: int
    timestamp_sec: float


class V4L2MplaneStream:
    """Zero-copy MMAP V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE stream on RKISP.

    Guarantees clean `STREAMOFF -> munmap -> REQBUFS(0) -> close(fd)` so
    the IMX415 sensor immediately returns to `runtime_status == suspended`.
    """

    def __init__(self, device_path: str, buffer_count: int = 4) -> None:
        self.device_path = device_path
        self.buffer_count = max(2, min(8, int(buffer_count)))
        self._fd: int | None = None
        self._streaming: bool = False
        self._buffers: list[list[mmap.mmap]] = []
        self._plane_arrays: list[ctypes.Array] = []
        self.width: int = 0
        self.height: int = 0
        self.bytesperline: int = 0
        self.num_planes: int = 1
        self.pixelformat: int = V4L2_PIX_FMT_NV12

    @property
    def is_open(self) -> bool:
        return self._fd is not None

    @property
    def is_streaming(self) -> bool:
        return self._streaming

    def open(self) -> "V4L2MplaneStream":
        if self._fd is not None:
            return self
        try:
            self._fd = os.open(self.device_path, os.O_RDWR | os.O_NONBLOCK)
        except OSError as exc:
            raise V4L2Error(f"Failed to open {self.device_path}: {exc}") from exc
        return self

    def set_crop(self, crop: CropRect) -> CropRect:
        """Apply hardware ISP selection crop before starting stream."""
        if self._fd is None:
            self.open()
        assert self._fd is not None
        sel = V4L2Selection()
        sel.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        sel.target = V4L2_SEL_TGT_CROP
        sel.flags = 0
        sel.r.left = crop.left
        sel.r.top = crop.top
        sel.r.width = crop.width
        sel.r.height = crop.height
        _xioctl(self._fd, VIDIOC_S_SELECTION, sel)
        return CropRect(left=sel.r.left, top=sel.r.top, width=sel.r.width, height=sel.r.height)

    def get_crop(self) -> CropRect:
        if self._fd is None:
            self.open()
        assert self._fd is not None
        sel = V4L2Selection()
        sel.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        sel.target = V4L2_SEL_TGT_CROP
        _xioctl(self._fd, VIDIOC_G_SELECTION, sel)
        return CropRect(left=sel.r.left, top=sel.r.top, width=sel.r.width, height=sel.r.height)

    def configure(self, width: int, height: int, pixelformat: int = V4L2_PIX_FMT_NV12) -> tuple[int, int]:
        """Configure MPLANE capture format (hardware scaled by RKISP)."""
        if self._fd is None:
            self.open()
        assert self._fd is not None
        if self._streaming:
            self.stop()

        fmt = V4L2Format()
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        fmt.fmt.pix_mp.width = int(width)
        fmt.fmt.pix_mp.height = int(height)
        fmt.fmt.pix_mp.pixelformat = int(pixelformat)
        fmt.fmt.pix_mp.field = V4L2_FIELD_NONE
        fmt.fmt.pix_mp.num_planes = 1
        _xioctl(self._fd, VIDIOC_S_FMT, fmt)

        self.width = int(fmt.fmt.pix_mp.width)
        self.height = int(fmt.fmt.pix_mp.height)
        self.pixelformat = int(fmt.fmt.pix_mp.pixelformat)
        self.num_planes = max(1, int(fmt.fmt.pix_mp.num_planes))
        self.bytesperline = int(fmt.fmt.pix_mp.plane_fmt[0].bytesperline) or self.width
        return self.width, self.height

    def start(self) -> None:
        """Allocate MMAP buffers, queue them, and issue VIDIOC_STREAMON.

        Cleans up any partial MMAPs and kernel REQBUFS on failure so resources never leak.
        """
        if self._fd is None:
            raise V4L2Error("Cannot start stream before open() and configure().")
        if self._streaming:
            return

        self._buffers = []
        self._plane_arrays = []
        try:
            req = V4L2RequestBuffers()
            req.count = self.buffer_count
            req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
            req.memory = V4L2_MEMORY_MMAP
            _xioctl(self._fd, VIDIOC_REQBUFS, req)
            if req.count < 2:
                raise V4L2Error(f"Insufficient V4L2 MMAP buffers allocated: {req.count}")

            for idx in range(req.count):
                planes = (V4L2Plane * self.num_planes)()
                buf = V4L2Buffer()
                buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                buf.memory = V4L2_MEMORY_MMAP
                buf.index = idx
                buf.length = self.num_planes
                buf.planes_ptr = ctypes.addressof(planes)
                _xioctl(self._fd, VIDIOC_QUERYBUF, buf)

                mapped_planes: list[mmap.mmap] = []
                try:
                    for p_idx in range(self.num_planes):
                        length = int(planes[p_idx].length)
                        offset = int(planes[p_idx].mem_offset & 0xFFFFFFFF)
                        mm = mmap.mmap(
                            self._fd,
                            length,
                            flags=getattr(mmap, "MAP_SHARED", 1),
                            prot=getattr(mmap, "PROT_READ", 1) | getattr(mmap, "PROT_WRITE", 2),
                            offset=offset,
                        )
                        mapped_planes.append(mm)
                except BaseException:
                    for mm in mapped_planes:
                        try:
                            mm.close()
                        except Exception:
                            pass
                    raise

                self._buffers.append(mapped_planes)
                self._plane_arrays.append(planes)

                _xioctl(self._fd, VIDIOC_QBUF, buf)

            buf_type = ctypes.c_uint32(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
            _xioctl(self._fd, VIDIOC_STREAMON, buf_type)
            self._streaming = True
        except BaseException:
            self.stop()
            raise

    def _requeue_buffer(self, idx: int) -> None:
        assert self._fd is not None
        requeue_planes = self._plane_arrays[idx]
        requeue = V4L2Buffer()
        requeue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        requeue.memory = V4L2_MEMORY_MMAP
        requeue.index = idx
        requeue.length = self.num_planes
        requeue.planes_ptr = ctypes.addressof(requeue_planes)
        _xioctl(self._fd, VIDIOC_QBUF, requeue)

    def _wait_and_dqbuf(self, timeout_sec: float) -> tuple[V4L2Buffer, ctypes.Array]:
        if not self._streaming or self._fd is None:
            raise V4L2Error("Stream is not active.")
        rlist, _, _ = select.select([self._fd], [], [], timeout_sec)
        if not rlist:
            raise V4L2Error(f"Timed out waiting {timeout_sec:.1f}s for frame from {self.device_path}")

        planes = (V4L2Plane * self.num_planes)()
        buf = V4L2Buffer()
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        buf.memory = V4L2_MEMORY_MMAP
        buf.length = self.num_planes
        buf.planes_ptr = ctypes.addressof(planes)
        _xioctl(self._fd, VIDIOC_DQBUF, buf)
        return buf, planes

    def read_frame(self, timeout_sec: float = 3.0) -> RawFrame:
        """Dequeue one NV12 frame, copy payload cleanly, and immediately re-queue the buffer.

        Guarantees that a secondary VIDIOC_QBUF failure never masks the primary exception.
        """
        buf, planes = self._wait_and_dqbuf(timeout_sec)
        idx = int(buf.index)
        if idx < 0 or idx >= len(self._buffers):
            raise V4L2Error(f"Invalid V4L2 buffer index {idx} (allocated {len(self._buffers)})")

        primary_exc: BaseException | None = None
        try:
            chunks: list[bytes] = []
            for p_idx in range(self.num_planes):
                mm = self._buffers[idx][p_idx]
                mm_len = len(mm)
                data_off = int(planes[p_idx].data_offset)
                used = int(planes[p_idx].bytesused)
                if used == 0:
                    used = mm_len
                if data_off < 0 or used < data_off or used > mm_len:
                    raise V4L2Error(
                        f"Corrupt V4L2 plane {p_idx} bounds: data_offset={data_off}, "
                        f"bytesused={used}, mmap_len={mm_len}"
                    )
                mm.seek(data_off)
                chunks.append(mm.read(used - data_off))
            payload = b"".join(chunks)
            ts = float(buf.timestamp.tv_sec) + float(buf.timestamp.tv_usec) / 1e6
            seq = int(buf.sequence)
        except BaseException as exc:
            primary_exc = exc
            raise
        finally:
            try:
                self._requeue_buffer(idx)
            except BaseException:
                if primary_exc is None:
                    raise

        return RawFrame(
            data=payload,
            width=self.width,
            height=self.height,
            bytesperline=self.bytesperline,
            sequence=seq,
            timestamp_sec=ts,
        )

    def discard_frame(self, timeout_sec: float = 3.0) -> tuple[int, float]:
        """Dequeue and immediately re-queue one frame WITHOUT copying NV12 bytes (zero-copy)."""
        buf, _ = self._wait_and_dqbuf(timeout_sec)
        idx = int(buf.index)
        if idx < 0 or idx >= len(self._buffers):
            raise V4L2Error(f"Invalid V4L2 buffer index {idx} (allocated {len(self._buffers)})")
        seq = int(buf.sequence)
        ts = float(buf.timestamp.tv_sec) + float(buf.timestamp.tv_usec) / 1e6
        self._requeue_buffer(idx)
        return seq, ts

    def flush_stale(self, max_drain: int = 16) -> int:
        """Non-blocking zero-copy drain of all already-completed buffers sitting in the V4L2 DONE queue.

        Prevents warm-daemon or burst captures from returning seconds-old buffered frames.
        """
        if not self._streaming or self._fd is None or fcntl is None:
            return 0
        flushed = 0
        for _ in range(max(1, int(max_drain))):
            planes = (V4L2Plane * self.num_planes)()
            buf = V4L2Buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
            buf.memory = V4L2_MEMORY_MMAP
            buf.length = self.num_planes
            buf.planes_ptr = ctypes.addressof(planes)
            try:
                fcntl.ioctl(self._fd, VIDIOC_DQBUF, buf)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                if exc.errno == errno.EINTR:
                    continue
                raise V4L2Error(f"flush_stale DQBUF failed: {exc}") from exc
            idx = int(buf.index)
            if 0 <= idx < len(self._plane_arrays):
                self._requeue_buffer(idx)
            flushed += 1
        return flushed

    def drain(self, count: int, timeout_sec: float = 3.0, zero_copy: bool = False) -> RawFrame | None:
        """Discard `count` frames cleanly.

        When `zero_copy=False`, uses zero-copy `discard_frame()` for the first `count - 1`
        frames and copies bytes only for the final returned frame.
        When `zero_copy=True`, discards all `count` frames without copying and returns `None`.
        """
        n = max(0, int(count))
        if n == 0:
            return None
        if zero_copy:
            for _ in range(n):
                self.discard_frame(timeout_sec=timeout_sec)
            return None
        for _ in range(n - 1):
            self.discard_frame(timeout_sec=timeout_sec)
        return self.read_frame(timeout_sec=timeout_sec)

    def stop(self) -> None:
        """Stop streaming and release MMAP buffers cleanly."""
        if self._fd is None:
            self._streaming = False
            return
        if self._streaming:
            try:
                buf_type = ctypes.c_uint32(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
                _xioctl(self._fd, VIDIOC_STREAMOFF, buf_type)
            except V4L2Error:
                pass
            self._streaming = False

        for mapped_planes in self._buffers:
            for mm in mapped_planes:
                try:
                    mm.close()
                except Exception:
                    pass
        self._buffers = []
        self._plane_arrays = []

        # Free kernel buffers (REQBUFS count=0)
        try:
            req = V4L2RequestBuffers()
            req.count = 0
            req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
            req.memory = V4L2_MEMORY_MMAP
            _xioctl(self._fd, VIDIOC_REQBUFS, req)
        except V4L2Error:
            pass

    def close(self) -> None:
        """Stop stream and close file descriptor so sensor immediately suspends."""
        try:
            self.stop()
        finally:
            if self._fd is not None:
                fd = self._fd
                self._fd = None
                os.close(fd)

    def __enter__(self) -> "V4L2MplaneStream":
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

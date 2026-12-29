"""Configuration models, presets, and ISP alignment math for IMX415 on RK3576."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import os
from pathlib import Path
import tempfile
from typing import Any, Literal

# IMX415 + RKISP v10 hardware constants (verified on TaishanPi 3M RK3576 Linux 6.1.99)
SENSOR_MAX_WIDTH = 3840
SENSOR_MAX_HEIGHT = 2160
ISP_STEP = 8
ISP_MIN_WIDTH = 32
ISP_MIN_HEIGHT = 32
MAX_DIGITAL_ZOOM = 8.0

VCM_MIN_POS = 0
VCM_MAX_POS = 1023

# Verified IMX415 timing constants (3864x2192 @ 30fps base mode, SGBRG10)
IMX415_ACTIVE_HEIGHT = 2192
IMX415_BASE_VBLANK = 58          # VTS = 2250 -> ~30 fps
IMX415_MAX_VBLANK = 30575        # VTS = 32767 -> ~2.06 fps
IMX415_BASE_VTS = IMX415_ACTIVE_HEIGHT + IMX415_BASE_VBLANK
IMX415_BASE_FPS = 30.0

DEFAULT_RUNTIME_DIR = Path("/run/tspi-cam")
SYSTEM_CONFIG_PATH = Path("/etc/tspi-cam/config.json")
VALID_ROTATIONS: tuple[int, ...] = (0, 90, 180, 270)

RESOLUTION_PRESETS: dict[str, tuple[int, int]] = {
    "4k": (3840, 2160),
    "8mp": (3840, 2160),
    "2160p": (3840, 2160),
    "2k": (2560, 1440),
    "1440p": (2560, 1440),
    "1080p": (1920, 1080),
    "fhd": (1920, 1080),
    "720p": (1280, 720),
    "hd": (1280, 720),
    "480p": (640, 480),
    "360p": (640, 360),
    "vga": (640, 480),
}

FOCUS_PRESETS: dict[str, int] = {
    "infinity": 0,
    "far": 40,
    "mid": 260,
    "near": 560,
    "macro": 860,
}

VALID_IMAGE_FORMATS = ("jpeg", "jpg", "png", "nv12")
VALID_FOCUS_MODES = ("auto", "manual", "keep", "off")

ImageFormat = Literal["jpeg", "jpg", "png", "nv12"]
VideoCodec = Literal["h264", "h265"]
FocusMode = Literal["auto", "manual", "keep", "off"]
Rotation = Literal[0, 90, 180, 270]


def align_down(value: int, step: int = ISP_STEP) -> int:
    """Align integer down to a multiple of `step`."""
    return (value // step) * step


def align_nearest(value: int, step: int = ISP_STEP) -> int:
    """Align integer to nearest multiple of `step`."""
    return ((value + step // 2) // step) * step


def user_config_path() -> Path:
    """Return per-user persistent preference path (`~/.config/tspi-cam/config.json`)."""
    xdg = os.environ.get("XDG_CONFIG_HOME", "").strip()
    base = Path(xdg) if xdg else (Path.home() / ".config")
    return base / "tspi-cam" / "config.json"


def _parse_rotation_value(val: Any) -> Rotation | None:
    if isinstance(val, bool) or val is None:
        return None
    try:
        deg = int(str(val).strip())
    except (TypeError, ValueError):
        return None
    if deg in VALID_ROTATIONS:
        return deg  # type: ignore[return-value]
    return None


def get_default_rotation() -> Rotation:
    """Resolve optional persistent default rotation (0|90|180|270), defaulting to 0.

    Priority: `TSPI_CAM_DEFAULT_ROTATION` env -> user config -> `/etc/tspi-cam/config.json` -> `0`.
    Explicit per-call `rotation` arguments always take precedence over this default.
    """
    env_rot = _parse_rotation_value(os.environ.get("TSPI_CAM_DEFAULT_ROTATION"))
    if env_rot is not None:
        return env_rot
    for cfg_path in (user_config_path(), SYSTEM_CONFIG_PATH):
        try:
            raw = json.loads(cfg_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if isinstance(raw, dict):
            rot = _parse_rotation_value(raw.get("default_rotation"))
            if rot is not None:
                return rot
    return 0


def set_default_rotation(rotation: int, path: Path | None = None) -> Path:
    """Persist default rotation angle (0|90|180|270) atomically to config JSON."""
    rot = _parse_rotation_value(rotation)
    if rot is None:
        raise ValueError(f"rotation must be one of {VALID_ROTATIONS}, got {rotation!r}")
    target = Path(path) if path is not None else user_config_path()
    existing: dict[str, Any] = {}
    try:
        loaded = json.loads(target.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            existing = loaded
    except (OSError, ValueError):
        pass
    existing["default_rotation"] = int(rot)
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=str(target.parent),
            prefix=f".{target.name}.",
            suffix=".tmp",
            delete=False,
        ) as fh:
            tmp_path = Path(fh.name)
            json.dump(existing, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
            fh.flush()
        if os.name == "posix":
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
    return target


def resolve_focus_position(value: int | str | None) -> int | None:
    """Resolve an integer DAC position, numeric string, or named preset into a clamped 0..1023 int."""
    if value is None:
        return None
    if isinstance(value, bool):
        raise ValueError(f"Invalid focus position: {value!r}")
    if isinstance(value, str):
        key = value.strip().lower()
        if not key:
            return None
        if key in FOCUS_PRESETS:
            return FOCUS_PRESETS[key]
        try:
            pos = int(key)
        except ValueError as exc:
            raise ValueError(
                f"Invalid focus position '{value}'. Use 0..1023 or preset ({', '.join(FOCUS_PRESETS)})."
            ) from exc
    else:
        pos = int(value)
    if pos < VCM_MIN_POS or pos > VCM_MAX_POS:
        raise ValueError(f"Focus position must be within [{VCM_MIN_POS}, {VCM_MAX_POS}], got {pos}")
    return pos


def validate_normalized_roi(
    roi: tuple[float, float, float, float],
    name: str = "roi",
) -> tuple[float, float, float, float]:
    """Validate normalized rectangle (x, y, w, h) strictly within [0, 1] bounds."""
    if len(roi) != 4:
        raise ValueError(f"Invalid {name} {roi!r}; expected 4-tuple (x, y, w, h).")
    rx, ry, rw, rh = (float(roi[0]), float(roi[1]), float(roi[2]), float(roi[3]))
    if not (0.0 <= rx < 1.0 and 0.0 <= ry < 1.0 and 0.0 < rw <= 1.0 and 0.0 < rh <= 1.0):
        raise ValueError(f"Invalid normalized {name} {roi}; expected x,y in [0,1) and w,h in (0,1].")
    if rx + rw > 1.0 + 1e-6 or ry + rh > 1.0 + 1e-6:
        raise ValueError(
            f"Normalized {name} {roi} exceeds unit bounds (x+w={rx + rw:.4f}, y+h={ry + rh:.4f} > 1.0)."
        )
    return (rx, ry, rw, rh)


def parse_resolution(spec: str | tuple[int, int]) -> tuple[int, int]:
    """Parse resolution preset ('4k', '1080p', '720p') or 'WxH' string."""
    if isinstance(spec, (tuple, list)):
        if len(spec) != 2:
            raise ValueError(f"Resolution tuple must have 2 elements, got {spec!r}")
        w, h = int(spec[0]), int(spec[1])
    else:
        key = str(spec).strip().lower()
        if key in RESOLUTION_PRESETS:
            w, h = RESOLUTION_PRESETS[key]
        elif "x" in key:
            parts = key.split("x", 1)
            try:
                w, h = int(parts[0]), int(parts[1])
            except ValueError as exc:
                raise ValueError(f"Invalid resolution '{spec}': expected WxH integers.") from exc
        else:
            raise ValueError(
                f"Unsupported resolution '{spec}'. Use preset ({', '.join(sorted(RESOLUTION_PRESETS))}) or WxH."
            )

    if w <= 0 or h <= 0:
        raise ValueError(f"Resolution dimensions must be positive, got {w}x{h}.")

    w = max(ISP_MIN_WIDTH, min(SENSOR_MAX_WIDTH, align_nearest(w, ISP_STEP)))
    h = max(ISP_MIN_HEIGHT, min(SENSOR_MAX_HEIGHT, align_nearest(h, ISP_STEP)))
    return w, h


@dataclass(frozen=True)
class CropRect:
    """ISP hardware crop rectangle in full-sensor coordinates (3840x2160)."""

    left: int
    top: int
    width: int
    height: int

    def as_dict(self) -> dict[str, int]:
        return asdict(self)


def compute_zoom_crop(
    zoom: float = 1.0,
    center_x: float = 0.5,
    center_y: float = 0.5,
    roi: tuple[float, float, float, float] | None = None,
    sensor_width: int = SENSOR_MAX_WIDTH,
    sensor_height: int = SENSOR_MAX_HEIGHT,
) -> CropRect:
    """Compute an ISP-aligned (8-pixel step) hardware crop rectangle.

    Args:
        zoom: Digital zoom factor in [1.0, 8.0]. Ignored if `roi` is specified.
        center_x: Normalized zoom center X in [0.0, 1.0].
        center_y: Normalized zoom center Y in [0.0, 1.0].
        roi: Optional explicit normalized rectangle (x, y, w, h) in [0.0, 1.0] with x+w<=1, y+h<=1.
        sensor_width: Full ISP crop bounds width (default 3840).
        sensor_height: Full ISP crop bounds height (default 2160).
    """
    if roi is not None:
        rx, ry, rw, rh = validate_normalized_roi(roi, name="crop_roi")
        w = max(ISP_MIN_WIDTH, min(sensor_width, align_down(int(round(sensor_width * rw)), ISP_STEP)))
        h = max(ISP_MIN_HEIGHT, min(sensor_height, align_down(int(round(sensor_height * rh)), ISP_STEP)))
        left = align_down(int(round(sensor_width * rx)), ISP_STEP)
        top = align_down(int(round(sensor_height * ry)), ISP_STEP)
        left = max(0, min(sensor_width - w, left))
        top = max(0, min(sensor_height - h, top))
        return CropRect(left=left, top=top, width=w, height=h)

    if zoom < 1.0 or zoom > MAX_DIGITAL_ZOOM:
        raise ValueError(f"zoom must be within [1.0, {MAX_DIGITAL_ZOOM}], got {zoom}")
    if not (0.0 <= center_x <= 1.0 and 0.0 <= center_y <= 1.0):
        raise ValueError(f"center_x/center_y must be within [0.0, 1.0], got ({center_x}, {center_y})")

    if zoom == 1.0:
        return CropRect(left=0, top=0, width=sensor_width, height=sensor_height)

    w = max(ISP_MIN_WIDTH, align_down(int(round(sensor_width / zoom)), ISP_STEP))
    h = max(ISP_MIN_HEIGHT, align_down(int(round(sensor_height / zoom)), ISP_STEP))

    cx = int(round(sensor_width * center_x))
    cy = int(round(sensor_height * center_y))
    left = align_down(cx - w // 2, ISP_STEP)
    top = align_down(cy - h // 2, ISP_STEP)
    left = max(0, min(sensor_width - w, left))
    top = max(0, min(sensor_height - h, top))
    return CropRect(left=left, top=top, width=w, height=h)


def fps_to_vblank(fps: float) -> int:
    """Convert target sensor FPS (3..30) to IMX415 vertical_blanking value."""
    if fps <= 0:
        raise ValueError(f"fps must be > 0, got {fps}")
    clamped_fps = max(2.1, min(IMX415_BASE_FPS, float(fps)))
    target_vts = int(round(IMX415_BASE_VTS * (IMX415_BASE_FPS / clamped_fps)))
    vblank = target_vts - IMX415_ACTIVE_HEIGHT
    return max(IMX415_BASE_VBLANK, min(IMX415_MAX_VBLANK, vblank))


def vblank_to_fps(vblank: int) -> float:
    """Estimate sensor FPS from IMX415 vertical_blanking register."""
    vts = max(IMX415_BASE_VTS, IMX415_ACTIVE_HEIGHT + int(vblank))
    return round(IMX415_BASE_FPS * (IMX415_BASE_VTS / vts), 2)


@dataclass
class FocusConfig:
    """Autofocus / manual focus configuration."""

    mode: FocusMode = "auto"
    position: int | str | None = None
    roi: tuple[float, float, float, float] = (0.25, 0.25, 0.5, 0.5)
    min_pos: int = 0
    max_pos: int = 900
    coarse_step: int = 150
    fine_step: int = 30
    settle_ms: int = 10
    settle_frames: int = 2
    early_stop_drops: int = 2
    slew_code: int = 0x04

    def resolve_position(self) -> int | None:
        return resolve_focus_position(self.position)

    def validated(self) -> "FocusConfig":
        if self.mode not in VALID_FOCUS_MODES:
            raise ValueError(f"focus.mode must be one of {VALID_FOCUS_MODES}, got {self.mode!r}")
        resolved_pos = resolve_focus_position(self.position)
        roi = validate_normalized_roi(self.roi, name="focus.roi")
        min_p = int(self.min_pos)
        max_p = int(self.max_pos)
        if not (VCM_MIN_POS <= min_p <= max_p <= VCM_MAX_POS):
            raise ValueError(
                f"focus min_pos/max_pos must satisfy {VCM_MIN_POS} <= min_pos <= max_pos <= {VCM_MAX_POS}, "
                f"got ({min_p}, {max_p})"
            )
        coarse = int(self.coarse_step)
        fine = int(self.fine_step)
        if coarse < 1 or fine < 1:
            raise ValueError(f"coarse_step and fine_step must be >= 1, got ({coarse}, {fine})")
        settle_ms = int(self.settle_ms)
        if settle_ms < 0:
            raise ValueError(f"settle_ms must be >= 0, got {settle_ms}")
        settle_frames = int(self.settle_frames)
        if settle_frames < 1:
            raise ValueError(f"settle_frames must be >= 1, got {settle_frames}")
        early_stop = int(self.early_stop_drops)
        if early_stop < 0:
            raise ValueError(f"early_stop_drops must be >= 0, got {early_stop}")
        return FocusConfig(
            mode=self.mode,
            position=resolved_pos,
            roi=roi,
            min_pos=min_p,
            max_pos=max_p,
            coarse_step=coarse,
            fine_step=fine,
            settle_ms=settle_ms,
            settle_frames=settle_frames,
            early_stop_drops=early_stop,
            slew_code=int(self.slew_code) & 0x0F,
        )


@dataclass
class ExposureConfig:
    """Exposure and orientation controls on IMX415 sensor."""

    auto: bool = True
    exposure: int | None = None          # 4..2242 (sensor lines)
    analogue_gain: int | None = None     # 0..240
    hflip: bool = False
    vflip: bool = False
    warmup_frames: int = 12              # Frames for rkaiq AE/AWB convergence
    min_warmup_frames: int = 6
    max_warmup_frames: int = 36
    ae_stable_delta: float = 2.0         # Stop warmup early when Y-mean delta < threshold

    def validated(self) -> "ExposureConfig":
        exp = int(self.exposure) if self.exposure is not None else None
        if exp is not None and not (4 <= exp <= 2242):
            raise ValueError(f"exposure must be in 4..2242, got {exp}")
        gain = int(self.analogue_gain) if self.analogue_gain is not None else None
        if gain is not None and not (0 <= gain <= 240):
            raise ValueError(f"analogue_gain must be in 0..240, got {gain}")
        min_w = int(self.min_warmup_frames)
        max_w = int(self.max_warmup_frames)
        warm = int(self.warmup_frames)
        if min_w < 1 or max_w < min_w or warm < 1:
            raise ValueError(
                f"warmup bounds invalid: min={min_w}, warmup={warm}, max={max_w}"
            )
        delta = float(self.ae_stable_delta)
        if delta < 0.0:
            raise ValueError(f"ae_stable_delta must be >= 0, got {delta}")
        return ExposureConfig(
            auto=bool(self.auto),
            exposure=exp,
            analogue_gain=gain,
            hflip=bool(self.hflip),
            vflip=bool(self.vflip),
            warmup_frames=warm,
            min_warmup_frames=min_w,
            max_warmup_frames=max_w,
            ae_stable_delta=delta,
        )


@dataclass
class CameraConfig:
    """Complete capture / session configuration."""

    width: int = 1920
    height: int = 1080
    fps: float = 30.0
    zoom: float = 1.0
    zoom_center_x: float = 0.5
    zoom_center_y: float = 0.5
    crop_roi: tuple[float, float, float, float] | None = None
    rotation: Rotation = 0
    image_format: ImageFormat = "jpeg"
    jpeg_quality: int = 90
    focus: FocusConfig = field(default_factory=FocusConfig)
    exposure: ExposureConfig = field(default_factory=ExposureConfig)
    video_device: str | None = None
    subdev_device: str | None = None
    i2c_bus: int | None = None
    vcm_addr: int = 0x0C
    lock_timeout_sec: float = 15.0
    power_down_vcm_on_close: bool = True

    def validated(self) -> "CameraConfig":
        """Return a deep-validated copy with ISP-aligned width/height and bounded parameters."""
        w, h = parse_resolution((self.width, self.height))
        if self.rotation not in (0, 90, 180, 270):
            raise ValueError(f"rotation must be 0, 90, 180, or 270, got {self.rotation}")
        if self.image_format not in VALID_IMAGE_FORMATS:
            raise ValueError(
                f"image_format must be one of {VALID_IMAGE_FORMATS}, got {self.image_format!r}"
            )
        if not (1 <= int(self.jpeg_quality) <= 100):
            raise ValueError(f"jpeg_quality must be in 1..100, got {self.jpeg_quality}")
        if not (1.0 <= float(self.fps) <= 30.0):
            raise ValueError(f"fps must be in 1.0..30.0, got {self.fps}")
        lock_timeout = float(self.lock_timeout_sec)
        if lock_timeout < 0.0:
            raise ValueError(f"lock_timeout_sec must be >= 0, got {lock_timeout}")

        validated_roi = (
            validate_normalized_roi(self.crop_roi, name="crop_roi")
            if self.crop_roi is not None
            else None
        )
        # Validate zoom/crop
        _ = compute_zoom_crop(
            zoom=float(self.zoom),
            center_x=float(self.zoom_center_x),
            center_y=float(self.zoom_center_y),
            roi=validated_roi,
        )
        return CameraConfig(
            width=w,
            height=h,
            fps=float(self.fps),
            zoom=float(self.zoom),
            zoom_center_x=float(self.zoom_center_x),
            zoom_center_y=float(self.zoom_center_y),
            crop_roi=validated_roi,
            rotation=self.rotation,
            image_format="jpeg" if self.image_format == "jpg" else self.image_format,
            jpeg_quality=int(self.jpeg_quality),
            focus=self.focus.validated(),
            exposure=self.exposure.validated(),
            video_device=self.video_device,
            subdev_device=self.subdev_device,
            i2c_bus=self.i2c_bus,
            vcm_addr=int(self.vcm_addr),
            lock_timeout_sec=lock_timeout,
            power_down_vcm_on_close=bool(self.power_down_vcm_on_close),
        )

    def crop_rect(self) -> CropRect:
        return compute_zoom_crop(
            zoom=self.zoom,
            center_x=self.zoom_center_x,
            center_y=self.zoom_center_y,
            roi=self.crop_roi,
        )

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["crop_rect"] = self.crop_rect().as_dict()
        return d


@dataclass
class FocusResult:
    """Result of an autofocus or manual focus operation."""

    mode: str
    position: int
    sharpness: float
    luma_mean: float
    steps_evaluated: int
    elapsed_ms: float
    sweep_curve: list[dict[str, float]] = field(default_factory=list)
    peak_sharpness: float | None = None

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if d["peak_sharpness"] is None:
            del d["peak_sharpness"]
        return d


@dataclass
class CaptureResult:
    """Metadata returned after capturing a frame."""

    path: str | None
    width: int
    height: int
    image_format: str
    size_bytes: int
    zoom: float
    crop_rect: dict[str, int]
    focus: dict[str, Any] | None
    luma_mean: float
    sharpness: float
    ae_warmup_frames: int
    capture_ms: float
    sensor_power_after: str
    vcm_powered_down: bool
    timestamp: float
    frame_sequence: int | None = None
    frame_timestamp_sec: float | None = None
    base64_data: str | None = None
    inline_image_mode: str | None = None
    inline_image_mime: str | None = None
    inline_image_bytes: int | None = None

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        for opt_key in (
            "base64_data",
            "frame_sequence",
            "frame_timestamp_sec",
            "inline_image_mode",
            "inline_image_mime",
            "inline_image_bytes",
        ):
            if d[opt_key] is None:
                del d[opt_key]
        return d


@dataclass
class VideoResult:
    """Metadata returned after recording a hardware-encoded video clip."""

    path: str
    width: int
    height: int
    fps: float
    duration_sec: float
    codec: str
    size_bytes: int
    zoom: float
    crop_rect: dict[str, int]
    focus: dict[str, Any] | None
    sensor_power_after: str
    vcm_powered_down: bool
    elapsed_ms: float
    actual_fps: float | None = None
    actual_duration_sec: float | None = None

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if d["actual_fps"] is None:
            del d["actual_fps"]
        if d["actual_duration_sec"] is None:
            del d["actual_duration_sec"]
        return d

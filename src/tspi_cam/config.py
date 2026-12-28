"""Configuration models, presets, and ISP alignment math for IMX415 on RK3576."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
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


def parse_resolution(spec: str | tuple[int, int]) -> tuple[int, int]:
    """Parse resolution preset ('4k', '1080p', '720p') or 'WxH' string."""
    if isinstance(spec, tuple):
        w, h = int(spec[0]), int(spec[1])
    else:
        key = spec.strip().lower()
        if key in RESOLUTION_PRESETS:
            w, h = RESOLUTION_PRESETS[key]
        elif "x" in key:
            parts = key.split("x", 1)
            w, h = int(parts[0]), int(parts[1])
        else:
            raise ValueError(
                f"Unsupported resolution '{spec}'. Use preset ({', '.join(sorted(RESOLUTION_PRESETS))}) or WxH."
            )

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
        roi: Optional explicit normalized rectangle (x, y, w, h) in [0.0, 1.0].
        sensor_width: Full ISP crop bounds width (default 3840).
        sensor_height: Full ISP crop bounds height (default 2160).
    """
    if roi is not None:
        rx, ry, rw, rh = roi
        if not (0.0 <= rx < 1.0 and 0.0 <= ry < 1.0 and 0.0 < rw <= 1.0 and 0.0 < rh <= 1.0):
            raise ValueError(f"Invalid normalized ROI {roi}; expected x,y in [0,1) and w,h in (0,1].")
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
    position: int | None = None
    roi: tuple[float, float, float, float] = (0.25, 0.25, 0.5, 0.5)
    min_pos: int = 0
    max_pos: int = 920
    coarse_step: int = 90
    fine_step: int = 20
    settle_ms: int = 50
    settle_frames: int = 5
    slew_code: int = 0x04

    def resolve_position(self) -> int | None:
        if self.position is None:
            return None
        return max(VCM_MIN_POS, min(VCM_MAX_POS, int(self.position)))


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
    max_warmup_frames: int = 24
    ae_stable_delta: float = 2.0         # Stop warmup early when Y-mean delta < threshold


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
        """Return a validated copy with ISP-aligned width/height and bounded parameters."""
        w, h = parse_resolution((self.width, self.height))
        if self.rotation not in (0, 90, 180, 270):
            raise ValueError(f"rotation must be 0, 90, 180, or 270, got {self.rotation}")
        if not (1 <= self.jpeg_quality <= 100):
            raise ValueError(f"jpeg_quality must be in 1..100, got {self.jpeg_quality}")
        if not (1.0 <= self.fps <= 30.0):
            raise ValueError(f"fps must be in 1.0..30.0, got {self.fps}")
        # Validate zoom/crop
        _ = compute_zoom_crop(
            zoom=self.zoom,
            center_x=self.zoom_center_x,
            center_y=self.zoom_center_y,
            roi=self.crop_roi,
        )
        return CameraConfig(
            width=w,
            height=h,
            fps=float(self.fps),
            zoom=float(self.zoom),
            zoom_center_x=float(self.zoom_center_x),
            zoom_center_y=float(self.zoom_center_y),
            crop_roi=self.crop_roi,
            rotation=self.rotation,
            image_format="jpeg" if self.image_format == "jpg" else self.image_format,
            jpeg_quality=int(self.jpeg_quality),
            focus=self.focus,
            exposure=self.exposure,
            video_device=self.video_device,
            subdev_device=self.subdev_device,
            i2c_bus=self.i2c_bus,
            vcm_addr=self.vcm_addr,
            lock_timeout_sec=float(self.lock_timeout_sec),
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

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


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
    base64_data: str | None = None

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if d["base64_data"] is None:
            del d["base64_data"]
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

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)

"""TaishanPi 3M (RK3576) on-demand low-power IMX415 autofocus camera driver."""

from .camera import IMX415Camera
from .config import (
    CameraConfig,
    CaptureResult,
    CropRect,
    ExposureConfig,
    FOCUS_PRESETS,
    FocusConfig,
    FocusResult,
    PACKAGE_VERSION,
    RESOLUTION_PRESETS,
    VideoResult,
    compute_zoom_crop,
    fps_to_vblank,
    get_default_rotation,
    parse_resolution,
    resolve_focus_position,
    set_default_rotation,
    vblank_to_fps,
)
from .daemon import CameraDaemon, DaemonClient
from .discovery import CameraTopology, discover_camera
from .exceptions import (
    CameraError,
    CaptureError,
    DaemonError,
    DeviceBusyError,
    DeviceNotFoundError,
    EncoderError,
    V4L2Error,
    VCMError,
)
from .vcm import DW9714VCM, VCMState

__all__ = [
    "CameraConfig",
    "CameraDaemon",
    "CameraError",
    "CameraTopology",
    "CaptureError",
    "CaptureResult",
    "CropRect",
    "DW9714VCM",
    "DaemonClient",
    "DaemonError",
    "DeviceBusyError",
    "DeviceNotFoundError",
    "EncoderError",
    "ExposureConfig",
    "FOCUS_PRESETS",
    "FocusConfig",
    "FocusResult",
    "IMX415Camera",
    "RESOLUTION_PRESETS",
    "V4L2Error",
    "VCMError",
    "VCMState",
    "VideoResult",
    "compute_zoom_crop",
    "discover_camera",
    "fps_to_vblank",
    "get_default_rotation",
    "parse_resolution",
    "resolve_focus_position",
    "set_default_rotation",
    "vblank_to_fps",
]

__version__ = PACKAGE_VERSION

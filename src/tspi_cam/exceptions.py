"""Typed exception hierarchy for the TaishanPi RK3576 IMX415 camera driver."""

from __future__ import annotations


class CameraError(Exception):
    """Base exception for all camera driver errors."""


class DeviceNotFoundError(CameraError):
    """Raised when IMX415 sensor, RKISP video node, or VCM device cannot be found."""


class DeviceBusyError(CameraError):
    """Raised when another process/agent currently holds the camera lock."""


class V4L2Error(CameraError):
    """Raised on low-level Linux V4L2 ioctl / mmap / streaming failures."""


class VCMError(CameraError):
    """Raised on I2C VCM autofocus actuator communication errors."""


class EncoderError(CameraError):
    """Raised when hardware/software image or video encoding fails."""


class CaptureError(CameraError):
    """Raised when frame capture or convergence fails."""


class DaemonError(CameraError):
    """Raised on camera warm-daemon communication or lifecycle errors."""

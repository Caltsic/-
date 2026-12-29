"""Optional, decoupled visual web console for TaishanPi RK3576 IMX415 (`tspi_cam`).

This package is intentionally independent of the core `tspi_cam` driver and interacts
strictly through `tspi_cam`'s public API. Removing `console/` leaves `tspi_cam` untouched.
"""

from .backend import CameraConsoleBackend, ConsoleBackendProtocol
from .server import CameraConsoleServer, create_console_server

__all__ = [
    "CameraConsoleBackend",
    "CameraConsoleServer",
    "ConsoleBackendProtocol",
    "create_console_server",
]

__version__ = "0.1.0"

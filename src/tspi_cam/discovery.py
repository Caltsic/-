"""Hardware discovery for IMX415 MIPI-CSI camera, RKISP nodes, VCM actuator, and 3A service."""

from __future__ import annotations

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX host (unit test import only)
    fcntl = None  # type: ignore[assignment]
import os
import re
from dataclasses import asdict, dataclass
from pathlib import Path

from .exceptions import DeviceNotFoundError

I2C_SLAVE = 0x0703


@dataclass
class CameraTopology:
    """Resolved hardware paths and live status for the IMX415 pipeline."""

    sensor_name: str
    sensor_i2c_id: str          # e.g. "5-0037"
    i2c_bus: int                # e.g. 5
    sensor_addr: int            # e.g. 0x37
    subdev_device: str          # e.g. "/dev/v4l-subdev7"
    video_device: str           # e.g. "/dev/video42"
    selfpath_device: str | None # e.g. "/dev/video43"
    camera_symlink: str | None  # e.g. "/dev/video-camera0"
    vcm_addr: int | None        # e.g. 0x0c if responsive
    vcm_accessible: bool
    rkaiq_running: bool
    runtime_status: str         # "suspended" | "active" | "unknown"

    def as_dict(self) -> dict:
        d = asdict(self)
        d["sensor_addr_hex"] = hex(self.sensor_addr)
        d["vcm_addr_hex"] = hex(self.vcm_addr) if self.vcm_addr is not None else None
        return d


def read_sensor_runtime_status(sensor_i2c_id: str) -> str:
    """Read Linux runtime PM state ('suspended' or 'active') for the IMX415 sensor."""
    pm_path = Path(f"/sys/bus/i2c/devices/{sensor_i2c_id}/power/runtime_status")
    try:
        return pm_path.read_text(encoding="utf-8").strip()
    except OSError:
        return "unknown"


def is_rkaiq_running(proc_root: str | Path = "/proc") -> bool:
    """Check whether Rockchip's rkaiq_3A_server daemon is active via pure-Python /proc scan."""
    root = Path(proc_root)
    if not root.is_dir():
        return False
    try:
        entries = list(root.iterdir())
    except OSError:
        return False

    for entry in entries:
        if not entry.name.isdigit():
            continue
        try:
            comm = (entry / "comm").read_text(encoding="utf-8", errors="ignore").strip()
            if comm == "rkaiq_3A_server":
                return True
            if comm.startswith("rkaiq_3A"):
                cmdline = (entry / "cmdline").read_bytes()
                if b"rkaiq_3A_server" in cmdline:
                    return True
        except OSError:
            continue
    return False


def probe_i2c_device(bus: int, addr: int) -> tuple[bool, bool]:
    """Probe whether an I2C device responds on `/dev/i2c-<bus>` at `addr`.

    Returns:
        (present, accessible)
    """
    if fcntl is None:
        return False, False
    dev_path = Path(f"/dev/i2c-{bus}")
    if not dev_path.exists():
        return False, False
    try:
        fd = os.open(str(dev_path), os.O_RDWR)
    except PermissionError:
        return True, False
    except OSError:
        return False, False

    try:
        fcntl.ioctl(fd, I2C_SLAVE, addr)
        os.read(fd, 1)
        return True, True
    except OSError:
        return False, True
    finally:
        os.close(fd)


def _find_imx415_subdev() -> tuple[str, str, int, int]:
    """Locate bound IMX415 v4l-subdev via /sys/class/video4linux."""
    v4l_sys = Path("/sys/class/video4linux")
    if not v4l_sys.exists():
        raise DeviceNotFoundError("/sys/class/video4linux does not exist on this system.")

    pattern = re.compile(r"imx415\s+(\d+)-([0-9a-fA-F]{4})")
    for entry in sorted(v4l_sys.glob("v4l-subdev*")):
        name_file = entry / "name"
        try:
            name = name_file.read_text(encoding="utf-8").strip()
        except OSError:
            continue
        m = pattern.search(name)
        if m:
            bus = int(m.group(1))
            addr = int(m.group(2), 16)
            return name, f"/dev/{entry.name}", bus, addr

    raise DeviceNotFoundError(
        "IMX415 MIPI-CSI subdev not found under /sys/class/video4linux. "
        "Check ribbon cable and kernel dmesg."
    )


def _verify_selfpath_node(main_dev: str, v4l_sys: Path = Path("/sys/class/video4linux")) -> str | None:
    """Return sibling rkisp_selfpath device path only if verified in sysfs."""
    m = re.search(r"video(\d+)$", main_dev)
    if not m:
        return None
    candidate_name = f"video{int(m.group(1)) + 1}"
    candidate_dev = Path(f"/dev/{candidate_name}")
    name_file = v4l_sys / candidate_name / "name"
    try:
        if candidate_dev.exists() and name_file.read_text(encoding="utf-8").strip() == "rkisp_selfpath":
            return str(candidate_dev)
    except OSError:
        pass
    return None


def _find_rkisp_video_nodes() -> tuple[str, str | None, str | None]:
    """Resolve active rkisp_mainpath and verified rkisp_selfpath capture devices."""
    symlink = Path("/dev/video-camera0")
    if symlink.exists():
        resolved = str(symlink.resolve())
        selfpath = _verify_selfpath_node(resolved)
        return resolved, selfpath, str(symlink)

    # Fallback: find rkisp_mainpath entries in sysfs
    v4l_sys = Path("/sys/class/video4linux")
    candidates: list[str] = []
    for entry in sorted(v4l_sys.glob("video*")):
        try:
            name = (entry / "name").read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if name == "rkisp_mainpath":
            candidates.append(f"/dev/{entry.name}")

    if not candidates:
        raise DeviceNotFoundError("No rkisp_mainpath video node found under /dev/video*.")

    # Prefer /dev/video42 (rkisp-vir1 on TaishanPi 3M) if present
    main_dev = "/dev/video42" if "/dev/video42" in candidates else candidates[0]
    selfpath = _verify_selfpath_node(main_dev, v4l_sys=v4l_sys)
    return main_dev, selfpath, None


def discover_camera(
    video_device: str | None = None,
    subdev_device: str | None = None,
    i2c_bus: int | None = None,
    vcm_addr: int = 0x0C,
) -> CameraTopology:
    """Auto-discover the connected IMX415 camera topology and live hardware state."""
    sensor_name, detected_subdev, detected_bus, sensor_addr = _find_imx415_subdev()
    bus = detected_bus if i2c_bus is None else int(i2c_bus)
    subdev = detected_subdev if subdev_device is None else subdev_device
    sensor_i2c_id = f"{bus}-{sensor_addr:04x}"

    if video_device is not None:
        main_dev = str(Path(video_device).resolve()) if Path(video_device).exists() else video_device
        selfpath = _verify_selfpath_node(main_dev)
        symlink = "/dev/video-camera0" if Path("/dev/video-camera0").exists() else None
    else:
        main_dev, selfpath, symlink = _find_rkisp_video_nodes()

    vcm_present, vcm_accessible = probe_i2c_device(bus, vcm_addr)

    return CameraTopology(
        sensor_name=sensor_name,
        sensor_i2c_id=sensor_i2c_id,
        i2c_bus=bus,
        sensor_addr=sensor_addr,
        subdev_device=subdev,
        video_device=main_dev,
        selfpath_device=selfpath,
        camera_symlink=symlink,
        vcm_addr=vcm_addr if vcm_present else None,
        vcm_accessible=vcm_accessible,
        rkaiq_running=is_rkaiq_running(),
        runtime_status=read_sensor_runtime_status(sensor_i2c_id),
    )

"""DW9714-compatible I2C VCM autofocus motor driver (i2c-5 @ 0x0c) with zero-power shutdown.

Empirical hardware notes (verified on TaishanPi 3M RK3576 IMX415 module @ i2c-5 0x0c):
  - After receiving `PD=1` (`[0x80, 0x00]`), the chip enters power-down and reads back `0x0000`
    (`pos=0, flag=False, slew=0`).
  - Waking from `PD=1` requires an initial wake write (`[0x00, 0x00]`) + `t_OPR` (~12 ms)
    before a target DAC code reliably latches; a single direct move from `PD=1` is consumed
    as wake-up and ignored for position.
  - While the internal DAC ramp is active, readback bit 6 (`0x40`, FLAG/moving) reads `1`
    and clears to `0` once the electrical slew completes (~20-30 ms for 500 codes at slew=0x04).
"""

from __future__ import annotations

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX host (unit test import only)
    fcntl = None  # type: ignore[assignment]
import os
import stat
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

from .config import DEFAULT_RUNTIME_DIR, FOCUS_PRESETS, VCM_MAX_POS, VCM_MIN_POS, resolve_focus_position
from .exceptions import VCMError

I2C_SLAVE = 0x0703

# DW9714 / CN3927 / VM149C 16-bit write frame:
#   Byte 0: [PD(7) | FLAG(6)=0 | D9(5) D8(4) D7(3) D6(2) D5(1) D4(0)]
#   Byte 1: [D3(7) D2(6) D1(5) D0(4) | S3(3) S2(2) S1(1) S0(0)]
# S[3:0] = 0x04 enables smooth linear-slope ringing control (DLC/LSC).


def encode_dw9714_command(position: int, power_down: bool = False, slew_code: int = 0x04) -> bytes:
    """Pack a 10-bit DAC position (0..1023) and flags into DW9714's 2-byte I2C payload."""
    pos = max(VCM_MIN_POS, min(VCM_MAX_POS, int(position)))
    if power_down:
        return bytes([0x80, 0x00])
    b0 = (pos >> 4) & 0x3F
    b1 = ((pos & 0x0F) << 4) | (slew_code & 0x0F)
    return bytes([b0, b1])


def decode_dw9714_readback(data: bytes) -> tuple[int, bool, bool, int]:
    """Unpack 2-byte DW9714 readback into (position, power_down, moving_flag, slew_code)."""
    if len(data) != 2:
        raise VCMError(f"Expected 2 bytes from VCM readback, got {len(data)}")
    b0, b1 = data[0], data[1]
    power_down = bool(b0 & 0x80)
    moving_flag = bool(b0 & 0x40)
    position = ((b0 & 0x3F) << 4) | ((b1 >> 4) & 0x0F)
    slew_code = b1 & 0x0F
    return position, power_down, moving_flag, slew_code


class I2CTransport(Protocol):
    """Minimal byte transport protocol allowing deterministic mock unit tests."""

    def write(self, data: bytes) -> None:
        ...

    def read(self, count: int) -> bytes:
        ...

    def close(self) -> None:
        ...


class LinuxI2CTransport:
    """Direct Linux `/dev/i2c-<bus>` ioctl transport (zero external packages)."""

    def __init__(self, bus: int, addr: int) -> None:
        if fcntl is None:
            raise VCMError("LinuxI2CTransport requires POSIX fcntl.")
        self.bus = int(bus)
        self.addr = int(addr)
        dev_path = f"/dev/i2c-{self.bus}"
        self._fd = -1
        try:
            self._fd = os.open(dev_path, os.O_RDWR)
            fcntl.ioctl(self._fd, I2C_SLAVE, self.addr)
        except OSError as exc:
            if self._fd >= 0:
                os.close(self._fd)
                self._fd = -1
            raise VCMError(
                f"Failed to open VCM I2C device {dev_path} @ 0x{self.addr:02x}: {exc}. "
                f"Ensure user is in the 'i2c' group (sudo usermod -aG i2c $USER)."
            ) from exc

    def write(self, data: bytes) -> None:
        try:
            written = os.write(self._fd, data)
            if written != len(data):
                raise VCMError(f"Short I2C write ({written}/{len(data)} bytes)")
        except OSError as exc:
            raise VCMError(f"I2C write failed on i2c-{self.bus}@0x{self.addr:02x}: {exc}") from exc

    def read(self, count: int) -> bytes:
        try:
            return os.read(self._fd, count)
        except OSError as exc:
            raise VCMError(f"I2C read failed on i2c-{self.bus}@0x{self.addr:02x}: {exc}") from exc

    def close(self) -> None:
        if self._fd >= 0:
            fd = self._fd
            self._fd = -1
            os.close(fd)


@dataclass(frozen=True)
class VCMState:
    position: int
    power_down: bool
    moving: bool
    slew_code: int


def _vcm_marker_candidates(bus: int, addr: int) -> tuple[Path, Path]:
    fname = f"vcm_i2c{int(bus)}_{int(addr):02x}.state"
    return (DEFAULT_RUNTIME_DIR / fname, Path("/tmp") / f"tspi-{fname}")


def _vcm_marker_path(bus: int, addr: int) -> Path:
    """Resolve cross-user runtime state file recording last confirmed DW9714 PD=1 write."""
    preferred, fallback = _vcm_marker_candidates(bus, addr)
    if preferred.exists() and os.access(preferred, os.R_OK | os.W_OK):
        return preferred
    if DEFAULT_RUNTIME_DIR.is_dir() and os.access(DEFAULT_RUNTIME_DIR, os.W_OK | os.X_OK):
        return preferred
    return fallback


def write_vcm_power_marker(bus: int, addr: int, powered_down: bool) -> None:
    """Best-effort sticky-safe write recording whether DW9714 coil was last put in PD=1.

    DW9714 hardware clears bit 7 (PD) to 0 when read back after `[0x80, 0x00]`, so
    status callers combine live I2C readback with this marker to report truthful
    zero-current idle state without misleading agents.

    Uses fixed 3-byte payloads (`b"pd\\n"` / `b"on\\n"`) overwritten in-place at offset 0
    without pre-truncating to 0 bytes, preventing transient 0-byte read races.
    """
    if os.name != "posix":
        return
    path = _vcm_marker_path(bus, addr)
    payload = b"pd\n" if powered_down else b"on\n"
    no_follow = getattr(os, "O_NOFOLLOW", 0)
    nonblock = getattr(os, "O_NONBLOCK", 0)
    fd = -1
    try:
        for _ in range(8):
            try:
                fd = os.open(str(path), os.O_RDWR | no_follow | nonblock)
                st = os.fstat(fd)
                if not stat.S_ISREG(st.st_mode):
                    return
                break
            except FileNotFoundError:
                try:
                    fd = os.open(str(path), os.O_CREAT | os.O_EXCL | os.O_RDWR | no_follow, 0o666)
                    try:
                        os.fchmod(fd, 0o666)
                    except OSError:
                        pass
                    break
                except FileExistsError:
                    continue
                except OSError:
                    return
            except OSError:
                return
        if fd < 0:
            return
        os.lseek(fd, 0, os.SEEK_SET)
        os.write(fd, payload)
        if os.fstat(fd).st_size > len(payload):
            os.ftruncate(fd, len(payload))
    except OSError:
        pass
    finally:
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass


def _read_regular_marker_file(path: Path) -> tuple[int, bool] | None:
    """Safely read a regular VCM marker file (no symlink/FIFO following) -> (mtime_ns, is_pd)."""
    no_follow = getattr(os, "O_NOFOLLOW", 0)
    nonblock = getattr(os, "O_NONBLOCK", 0)
    fd = -1
    try:
        fd = os.open(str(path), os.O_RDONLY | no_follow | nonblock)
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode):
            return None
        raw = os.read(fd, 16).decode("ascii", errors="ignore").strip().lower()
        if raw == "pd":
            return st.st_mtime_ns, True
        if raw == "on":
            return st.st_mtime_ns, False
        return None
    except OSError:
        return None
    finally:
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass


def read_vcm_power_marker(bus: int, addr: int) -> bool | None:
    """Return newest valid hardware power marker (True=PD=1, False=energized, None=unknown).

    Checks both `/run/tspi-cam` and `/tmp` safely (O_NOFOLLOW, O_NONBLOCK, S_ISREG) and
    selects the newest valid regular file by `st_mtime_ns` to prevent split-brain staleness.
    """
    if os.name != "posix":
        return None
    newest: tuple[int, bool] | None = None
    for candidate in _vcm_marker_candidates(bus, addr):
        entry = _read_regular_marker_file(candidate)
        if entry is not None and (newest is None or entry[0] > newest[0]):
            newest = entry
    return newest[1] if newest is not None else None


def infer_vcm_powered_down(
    state: VCMState,
    *,
    marker: bool | None,
    sensor_suspended: bool,
) -> bool:
    """Infer truthful DW9714 coil power-down state from live I2C readback + software marker.

    Live hardware readback always takes precedence: any non-zero DAC position, active
    moving flag, or non-zero slew code (when raw PD bit is 0) proves the coil is awake
    (`False`), since DW9714 in PD=1 always reads back `0x0000`.
    """
    if state.position > 0 or state.moving:
        return False
    if state.power_down:
        return True
    if state.slew_code != 0:
        return False
    if marker is not None:
        return bool(marker)
    return bool(sensor_suspended)


class DW9714VCM:
    """High-reliability DW9714-compatible voice coil motor controller.

    Always powers down the coil (`PD=1`, 0 mA holding current) when closed
    so the autofocus actuator consumes zero idle power and generates zero heat.
    """

    def __init__(
        self,
        bus: int = 5,
        addr: int = 0x0C,
        slew_code: int = 0x04,
        power_down_on_close: bool = True,
        wake_delay_ms: int = 12,
        transport: I2CTransport | None = None,
    ) -> None:
        self.bus = int(bus)
        self.addr = int(addr)
        self.slew_code = int(slew_code) & 0x0F
        self.power_down_on_close = bool(power_down_on_close)
        self.wake_delay_ms = max(0, int(wake_delay_ms))
        self._transport: I2CTransport | None = transport
        self._last_pos: int = 0
        self._awake: bool = False
        self._powered_down: bool = False
        self._power_down_confirmed: bool = False

    def open(self) -> "DW9714VCM":
        if self._transport is None:
            self._transport = LinuxI2CTransport(self.bus, self.addr)
        return self

    @property
    def is_open(self) -> bool:
        return self._transport is not None

    @property
    def position(self) -> int:
        return self._last_pos

    @property
    def powered_down(self) -> bool:
        return self._powered_down and self._power_down_confirmed

    def _require_transport(self) -> I2CTransport:
        if self._transport is None:
            self.open()
        assert self._transport is not None
        return self._transport

    def _ensure_awake(self, transport: I2CTransport) -> None:
        """Wake DW9714 out of PD=1 before sending a target DAC position.

        On hardware, the first I2C write after PD=1 brings up the internal regulator
        and does not latch a target position; waiting `t_OPR` (~12ms) guarantees the
        subsequent move command latches accurately on the very first write.
        """
        if self._awake:
            return
        transport.write(bytes([0x00, 0x00]))
        if isinstance(transport, LinuxI2CTransport):
            write_vcm_power_marker(self.bus, self.addr, False)
        if self.wake_delay_ms > 0:
            time.sleep(self.wake_delay_ms / 1000.0)
        self._awake = True
        self._powered_down = False
        self._power_down_confirmed = False
        self._last_pos = 0

    def wait_until_idle(self, max_wait_ms: int = 120, poll_interval_ms: int = 4) -> VCMState | None:
        """Poll DW9714 hardware moving flag (bit 6 / 0x40) until clear or timeout."""
        if max_wait_ms <= 0:
            return None
        deadline = time.monotonic() + (max_wait_ms / 1000.0)
        last_state: VCMState | None = None
        while True:
            try:
                last_state = self.read_state()
            except VCMError:
                return last_state
            if not last_state.moving:
                return last_state
            if time.monotonic() >= deadline:
                return last_state
            time.sleep(max(0.001, poll_interval_ms / 1000.0))

    def move(
        self,
        position: int,
        settle_ms: int = 0,
        verify: bool = False,
        wait_idle: bool = True,
    ) -> int:
        """Move lens to DAC position `0..1023` (0 = infinity/far, 1023 = close/macro)."""
        pos = max(VCM_MIN_POS, min(VCM_MAX_POS, int(position)))
        transport = self._require_transport()
        self._ensure_awake(transport)

        jump = abs(pos - self._last_pos)
        payload = encode_dw9714_command(pos, power_down=False, slew_code=self.slew_code)
        transport.write(payload)
        if isinstance(transport, LinuxI2CTransport):
            write_vcm_power_marker(self.bus, self.addr, False)
        self._last_pos = pos
        self._powered_down = False
        self._power_down_confirmed = False

        if wait_idle and jump > 0:
            # Wait for DW9714 DAC ramp (FLAG bit 0x40) to finish, bounded by jump-scaled timeout
            poll_budget_ms = min(180, max(20, 20 + int(jump * 0.16)))
            self.wait_until_idle(max_wait_ms=poll_budget_ms, poll_interval_ms=4)

        if settle_ms > 0:
            time.sleep(settle_ms / 1000.0)

        if verify:
            state = self.read_state()
            if state.position != pos:
                raise VCMError(f"VCM readback mismatch: wrote {pos}, read {state.position}")
        return pos

    def move_preset(self, preset: str, settle_ms: int = 40) -> int:
        """Move to a named focus distance preset (infinity, far, mid, near, macro)."""
        pos = resolve_focus_position(preset)
        if pos is None:
            raise ValueError(f"Unknown focus preset '{preset}'. Choices: {', '.join(FOCUS_PRESETS)}")
        return self.move(pos, settle_ms=settle_ms)

    def read_state(self) -> VCMState:
        transport = self._require_transport()
        raw = transport.read(2)
        pos, pd, moving, slew = decode_dw9714_readback(raw)
        return VCMState(position=pos, power_down=pd, moving=moving, slew_code=slew)

    def power_down(self) -> bool:
        """Send PD=1 command (`[0x80, 0x00]`) to cut VCM coil current immediately.

        If called before `open()`, opens a transient I2C transport, issues `PD=1`,
        and closes it cleanly rather than silently no-oping.
        """
        self._powered_down = False
        self._power_down_confirmed = False
        transient = self._transport is None
        transport = self._require_transport()
        try:
            transport.write(encode_dw9714_command(0, power_down=True, slew_code=0))
            if isinstance(transport, LinuxI2CTransport):
                write_vcm_power_marker(self.bus, self.addr, True)
            self._powered_down = True
            self._power_down_confirmed = True
            self._awake = False
            self._last_pos = 0
            return True
        finally:
            if transient:
                self._transport = None
                transport.close()

    def close(self) -> None:
        if self._transport is None:
            return
        transport = self._transport
        try:
            if self.power_down_on_close:
                try:
                    self.power_down()
                except VCMError:
                    self._powered_down = False
                    self._power_down_confirmed = False
        finally:
            self._transport = None
            transport.close()

    def __enter__(self) -> "DW9714VCM":
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

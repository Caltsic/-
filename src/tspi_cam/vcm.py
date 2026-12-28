"""DW9714-compatible I2C VCM autofocus motor driver (i2c-5 @ 0x0c) with zero-power shutdown."""

from __future__ import annotations

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX host (unit test import only)
    fcntl = None  # type: ignore[assignment]
import os
import time
from dataclasses import dataclass
from typing import Protocol

from .config import FOCUS_PRESETS, VCM_MAX_POS, VCM_MIN_POS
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

    def write(self, data: bytes) -> None: ...
    def read(self, count: int) -> bytes: ...
    def close(self) -> None: ...


class LinuxI2CTransport:
    """Direct Linux `/dev/i2c-<bus>` ioctl transport (zero external packages)."""

    def __init__(self, bus: int, addr: int) -> None:
        self.bus = int(bus)
        self.addr = int(addr)
        dev_path = f"/dev/i2c-{self.bus}"
        try:
            self._fd = os.open(dev_path, os.O_RDWR)
            fcntl.ioctl(self._fd, I2C_SLAVE, self.addr)
        except OSError as exc:
            if hasattr(self, "_fd") and self._fd >= 0:
                os.close(self._fd)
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
        transport: I2CTransport | None = None,
    ) -> None:
        self.bus = int(bus)
        self.addr = int(addr)
        self.slew_code = int(slew_code) & 0x0F
        self.power_down_on_close = bool(power_down_on_close)
        self._transport: I2CTransport | None = transport
        self._last_pos: int = 0
        self._powered_down: bool = True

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
        return self._powered_down

    def _require_transport(self) -> I2CTransport:
        if self._transport is None:
            self.open()
        assert self._transport is not None
        return self._transport

    def move(self, position: int, settle_ms: int = 0, verify: bool = False) -> int:
        """Move lens to DAC position `0..1023` (0 = infinity/far, 1023 = close/macro)."""
        pos = max(VCM_MIN_POS, min(VCM_MAX_POS, int(position)))
        payload = encode_dw9714_command(pos, power_down=False, slew_code=self.slew_code)
        transport = self._require_transport()
        transport.write(payload)
        self._last_pos = pos
        self._powered_down = False
        if settle_ms > 0:
            time.sleep(settle_ms / 1000.0)
        if verify:
            state = self.read_state()
            if state.position != pos:
                raise VCMError(f"VCM readback mismatch: wrote {pos}, read {state.position}")
        return pos

    def move_preset(self, preset: str, settle_ms: int = 60) -> int:
        """Move to a named focus distance preset (infinity, far, mid, near, macro)."""
        key = preset.strip().lower()
        if key not in FOCUS_PRESETS:
            raise ValueError(f"Unknown focus preset '{preset}'. Choices: {', '.join(FOCUS_PRESETS)}")
        return self.move(FOCUS_PRESETS[key], settle_ms=settle_ms)

    def read_state(self) -> VCMState:
        transport = self._require_transport()
        raw = transport.read(2)
        pos, pd, moving, slew = decode_dw9714_readback(raw)
        return VCMState(position=pos, power_down=pd, moving=moving, slew_code=slew)

    def power_down(self) -> None:
        """Send PD=1 command to cut VCM coil current immediately."""
        if self._transport is None:
            return
        try:
            self._transport.write(encode_dw9714_command(0, power_down=True, slew_code=0))
            self._powered_down = True
            self._last_pos = 0
        except VCMError:
            raise

    def close(self) -> None:
        if self._transport is None:
            return
        transport = self._transport
        try:
            if self.power_down_on_close:
                try:
                    self.power_down()
                except VCMError:
                    pass
        finally:
            self._transport = None
            transport.close()

    def __enter__(self) -> "DW9714VCM":
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

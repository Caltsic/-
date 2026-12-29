"""Mocked unit tests for DW9714 VCM, CDAF, V4L2 error handling, daemon protocol, CLI, and MCP."""

from __future__ import annotations

import math
import unittest
from unittest import mock

from tspi_cam.autofocus import run_cdaf_autofocus
from tspi_cam.cli import _build_config_from_args, build_parser
from tspi_cam.config import CameraConfig, FocusConfig
from tspi_cam.daemon import _config_from_params
from tspi_cam.exceptions import V4L2Error
from tspi_cam.mcp_server import (
    DEFAULT_MAX_INLINE_BYTES,
    MCPWarmSession,
    _build_direct_config,
    _compact_capture,
    _compact_json,
    _resolve_mcp_idle_timeout,
    _resolve_mcp_lock_timeout,
    handle_jsonrpc_message,
)
from tspi_cam.v4l2_native import RawFrame, V4L2Buffer, V4L2MplaneStream, V4L2Plane
from tspi_cam.vcm import (
    DW9714VCM,
    VCMState,
    decode_dw9714_readback,
    encode_dw9714_command,
    infer_vcm_powered_down,
)


class FakeI2CTransport:
    def __init__(self, simulate_wake_requirement: bool = True) -> None:
        self.writes: list[bytes] = []
        self.last_bytes: bytes = b"\x00\x00"
        self.closed: bool = False
        self.awake: bool = not simulate_wake_requirement
        self.reads_since_move: int = 0

    def write(self, data: bytes) -> None:
        self.writes.append(data)
        if data[0] & 0x80:
            self.last_bytes = b"\x00\x00"
            self.awake = False
            self.reads_since_move = 0
        elif not self.awake:
            # Emulate real DW9714: first write after PD=1 only wakes regulator
            self.awake = True
            self.last_bytes = b"\x00\x00"
            self.reads_since_move = 0
        else:
            # Emulate DW9714 setting FLAG bit (0x40) on active move, clearing on 2nd read
            self.last_bytes = bytes([data[0] | 0x40, data[1]])
            self.reads_since_move = 0

    def read(self, count: int) -> bytes:
        self.reads_since_move += 1
        if self.reads_since_move >= 2:
            self.last_bytes = bytes([self.last_bytes[0] & ~0x40, self.last_bytes[1]])
        return self.last_bytes[:count]

    def close(self) -> None:
        self.closed = True


class _FakeMmap:
    def __init__(self, data: bytes) -> None:
        self._data = data
        self._pos = 0
        self.closed = False

    def __len__(self) -> int:
        return len(self._data)

    def seek(self, pos: int) -> None:
        self._pos = pos

    def read(self, n: int) -> bytes:
        out = self._data[self._pos : self._pos + n]
        self._pos += n
        return out

    def close(self) -> None:
        self.closed = True


class TestVCMAndAutofocus(unittest.TestCase):
    def test_dw9714_bit_packing(self) -> None:
        for pos in (0, 1, 256, 512, 768, 1023):
            pkt = encode_dw9714_command(pos, power_down=False, slew_code=0x04)
            dec_pos, pd, moving, slew = decode_dw9714_readback(pkt)
            self.assertEqual(dec_pos, pos)
            self.assertFalse(pd)
            self.assertFalse(moving)
            self.assertEqual(slew, 0x04)

        pd_pkt = encode_dw9714_command(500, power_down=True)
        self.assertEqual(pd_pkt, b"\x80\x00")
        _, pd, _, _ = decode_dw9714_readback(pd_pkt)
        self.assertTrue(pd)

    def test_vcm_wake_before_first_move_and_power_down_on_exception(self) -> None:
        tr = FakeI2CTransport(simulate_wake_requirement=True)
        with self.assertRaises(RuntimeError):
            with DW9714VCM(transport=tr, power_down_on_close=True, wake_delay_ms=0) as vcm:
                vcm.move(400, verify=True)
                self.assertEqual(vcm.position, 400)
                self.assertFalse(vcm.powered_down)
                # First write should be wake pulse 0x0000, second should be position 400
                self.assertEqual(tr.writes[0], b"\x00\x00")
                self.assertEqual(decode_dw9714_readback(tr.writes[1])[0], 400)
                raise RuntimeError("simulated failure")

        self.assertTrue(tr.closed)
        self.assertEqual(tr.writes[-1], b"\x80\x00")
        self.assertTrue(vcm.powered_down)

    def test_vcm_power_down_failure_clears_powered_down_flag(self) -> None:
        from tspi_cam.exceptions import VCMError

        tr = FakeI2CTransport(simulate_wake_requirement=False)
        vcm = DW9714VCM(transport=tr, power_down_on_close=False, wake_delay_ms=0).open()
        vcm.power_down()
        self.assertTrue(vcm.powered_down)
        with mock.patch.object(tr, "write", side_effect=VCMError("i2c bus error")):
            with self.assertRaises(VCMError):
                vcm.power_down()
        self.assertFalse(vcm.powered_down)
        vcm.close()

    def test_cdaf_converges_fast_with_early_stop_and_zero_copy_drain(self) -> None:
        true_peak = 275
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr, wake_delay_ms=0).open()
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))
        seq = 0
        discards = 0
        flushes = 0

        def fake_grab() -> RawFrame:
            nonlocal seq
            seq += 1
            dist = vcm.position - true_peak
            amp = int(round(100.0 * math.exp(-(dist * dist) / (2.0 * 110.0 * 110.0))))
            hi = 128 + amp
            lo = 128 - amp
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, seq, 0.0)

        def fake_discard() -> tuple[int, float]:
            nonlocal discards
            discards += 1
            return seq, 0.0

        def fake_flush() -> int:
            nonlocal flushes
            flushes += 1
            return 2

        fcfg = FocusConfig(
            min_pos=0,
            max_pos=900,
            coarse_step=90,
            fine_step=20,
            settle_ms=0,
            settle_frames=2,
            early_stop_drops=2,
        )
        res = run_cdaf_autofocus(vcm, fake_grab, fcfg, discard_frame=fake_discard, flush_stale=fake_flush)
        vcm.close()

        self.assertLessEqual(abs(res.position - true_peak), 20)
        self.assertGreater(res.sharpness, 2000.0)
        self.assertIsNotNone(res.peak_sharpness)
        self.assertGreaterEqual(res.sharpness, (res.peak_sharpness or 0) * 0.95)
        # Early stop must avoid sweeping all the way to 900
        max_evaluated = max(pt["pos"] for pt in res.sweep_curve)
        self.assertLess(max_evaluated, 700)
        self.assertGreater(discards, 0)
        self.assertGreater(flushes, 0)

    def test_cdaf_skips_fine_sweep_on_flat_featureless_scene(self) -> None:
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr, wake_delay_ms=0).open()
        w, h = 160, 120
        flat_frame = bytes([120] * (w * h)) + bytes([128] * (w * h // 2))
        seq = 0

        def grab_flat() -> RawFrame:
            nonlocal seq
            seq += 1
            return RawFrame(flat_frame, w, h, w, seq, 0.0)

        fcfg = FocusConfig(min_pos=0, max_pos=900, coarse_step=150, fine_step=30, settle_ms=0, settle_frames=1)
        res = run_cdaf_autofocus(vcm, grab_flat, fcfg)
        vcm.close()
        # Only coarse points evaluated (7 points for 0..900 step 150), zero wasted fine steps
        self.assertEqual(res.steps_evaluated, 7)

    def test_cdaf_early_stops_at_infinity_peak_and_converges_on_slow_return(self) -> None:
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr, wake_delay_ms=0).open()
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))
        seq = 0
        # Simulate heavy glass lens returning slowly toward pos=0 across 6 grabs
        effective_pos = 0.0

        def make_frame(eff: float) -> RawFrame:
            nonlocal seq
            seq += 1
            amp = int(round(90.0 * math.exp(-(eff * eff) / (2.0 * 140.0 * 140.0))))
            hi = 128 + amp
            lo = 128 - amp
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, seq, 0.0)

        def grab_lagged() -> RawFrame:
            nonlocal effective_pos
            # Viscous exponential creep toward commanded vcm.position
            effective_pos += (vcm.position - effective_pos) * 0.42
            return make_frame(effective_pos)

        def discard_lagged() -> tuple[int, float]:
            nonlocal effective_pos, seq
            seq += 1
            effective_pos += (vcm.position - effective_pos) * 0.42
            return seq, 0.0

        fcfg = FocusConfig(
            min_pos=0,
            max_pos=900,
            coarse_step=150,
            fine_step=30,
            settle_ms=0,
            settle_frames=1,
            early_stop_drops=2,
        )
        res = run_cdaf_autofocus(vcm, grab_lagged, fcfg, discard_frame=discard_lagged)
        vcm.close()

        # Peak is at pos=0 -> coarse sweep MUST stop at pos=300 (never drag lens to 450+)
        max_evaluated = max(pt["pos"] for pt in res.sweep_curve)
        self.assertLessEqual(max_evaluated, 300)
        self.assertEqual(res.position, 0)
        self.assertIsNotNone(res.peak_sharpness)
        self.assertGreaterEqual(res.sharpness, (res.peak_sharpness or 0.0) * 0.90)

    def test_cdaf_lock_convergence_exits_early_on_plateau(self) -> None:
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr, wake_delay_ms=0).open()
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))
        grabs = 0

        def make_amp_frame(amp: int) -> RawFrame:
            hi, lo = 128 + amp, 128 - amp
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, grabs, 0.0)

        def grab_scene_dimmed() -> RawFrame:
            nonlocal grabs
            grabs += 1
            # First frame sharp at pos=0, later scene moves so sharpness plateaus lower
            if grabs == 1:
                return make_amp_frame(90)
            return make_amp_frame(30)

        fcfg = FocusConfig(
            min_pos=0, max_pos=300, coarse_step=150, fine_step=150, settle_ms=0, settle_frames=1
        )
        res = run_cdaf_autofocus(vcm, grab_scene_dimmed, fcfg)
        vcm.close()
        # Plateau exit must terminate bounded convergence without spinning all 16 retries
        self.assertLess(grabs, 20)
        self.assertEqual(res.position, 0)

    def test_cdaf_non_ratcheting_plateau_does_not_abort_slow_viscous_climb(self) -> None:
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr, wake_delay_ms=0).open()
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))
        seq = 0
        in_lock = False
        lock_step = 0

        def make_frame(amp: float) -> RawFrame:
            nonlocal seq
            seq += 1
            a = max(0, min(110, int(round(amp))))
            hi, lo = 128 + a, 128 - a
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, seq, 0.0)

        # Peak at pos=0 (amp=100 -> sharp ~40000). During final lock-on, simulate slow
        # viscous climb of ~+1.2% sharpness per frame (<1.5% single-frame threshold) over 10 frames.
        lock_amps = [89.0, 89.5, 90.0, 90.5, 91.1, 91.7, 92.3, 93.0, 93.8, 95.2]

        def grab_slow_climb() -> RawFrame:
            nonlocal in_lock, lock_step
            if vcm.position == 0 and seq >= 4:
                in_lock = True
            if in_lock:
                amp = lock_amps[min(lock_step, len(lock_amps) - 1)]
                lock_step += 1
                return make_frame(amp)
            if vcm.position == 0:
                return make_frame(100.0)
            return make_frame(max(10.0, 100.0 - vcm.position * 0.25))

        fcfg = FocusConfig(
            min_pos=0, max_pos=300, coarse_step=150, fine_step=150, settle_ms=0, settle_frames=1
        )
        res = run_cdaf_autofocus(vcm, grab_slow_climb, fcfg, flush_stale=lambda: 0)
        vcm.close()
        self.assertEqual(res.position, 0)
        self.assertIsNotNone(res.peak_sharpness)
        # Non-ratcheting plateau_ref must allow steady ~1.2%/frame climb to reach >= 90% of peak
        self.assertGreaterEqual(res.sharpness, (res.peak_sharpness or 0.0) * 0.90)

    def test_cdaf_lock_convergence_uses_luma_normalized_score(self) -> None:
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))

        def make_luma_frame(mean_luma: float, contrast_ratio: float, seq_id: int) -> RawFrame:
            amp = max(1, min(int(mean_luma) - 5, int(round(mean_luma * contrast_ratio))))
            hi = min(255, int(round(mean_luma + amp)))
            lo = max(0, int(round(mean_luma - amp)))
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, seq_id, 0.0)

        # Case A: AE dims luma -10% (120 -> 108) while focus is ALREADY perfectly settled (same contrast ratio).
        # Raw Tenengrad drops ~19%, yet _norm_score is unchanged -> MUST NOT spin lock-on convergence retries!
        tr_a = FakeI2CTransport()
        vcm_a = DW9714VCM(transport=tr_a, wake_delay_ms=0).open()
        grabs_a = 0

        def grab_ae_dim() -> RawFrame:
            nonlocal grabs_a
            grabs_a += 1
            if vcm_a.position == 0 and grabs_a > 1:
                return make_luma_frame(108.0, 0.50, grabs_a)
            ratio = 0.50 if vcm_a.position == 0 else 0.15
            return make_luma_frame(120.0, ratio, grabs_a)

        fcfg = FocusConfig(
            min_pos=0, max_pos=300, coarse_step=150, fine_step=150, settle_ms=0, settle_frames=1
        )
        res_a = run_cdaf_autofocus(
            vcm_a, grab_ae_dim, fcfg, discard_frame=lambda: (0, 0.0), flush_stale=lambda: 0
        )
        vcm_a.close()
        # 3 coarse frames (0, 150, 300) + 1 final lock-on frame = 4 scored grabs (0 convergence retries!)
        self.assertEqual(grabs_a, 4)
        self.assertEqual(res_a.position, 0)

        # Case B: AE brightens luma +15% (100 -> 115) while lens is STILL out of focus (contrast 0.44 vs 0.50 ->
        # raw sharp ~ (115*0.44)^2 = 2560 > 0.90*(100*0.50)^2 = 2250, yet _norm_score is 0.44^2/0.50^2 = 0.77 < 0.90).
        # Normalized convergence MUST keep waiting until contrast returns to 0.50!
        tr_b = FakeI2CTransport()
        vcm_b = DW9714VCM(transport=tr_b, wake_delay_ms=0).open()
        grabs_b = 0
        lock_reads = 0

        def grab_ae_bright() -> RawFrame:
            nonlocal grabs_b, lock_reads
            grabs_b += 1
            if vcm_b.position == 0 and grabs_b > 1:
                lock_reads += 1
                ratio = 0.44 if lock_reads == 1 else 0.50
                return make_luma_frame(115.0, ratio, grabs_b)
            ratio = 0.50 if vcm_b.position == 0 else 0.15
            return make_luma_frame(100.0, ratio, grabs_b)

        res_b = run_cdaf_autofocus(
            vcm_b, grab_ae_bright, fcfg, discard_frame=lambda: (0, 0.0), flush_stale=lambda: 0
        )
        vcm_b.close()
        self.assertGreaterEqual(lock_reads, 2)
        self.assertEqual(res_b.position, 0)

    def test_cdaf_warm_macro_to_infinity_settles_and_sweeps_stage2_upward(self) -> None:
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr, wake_delay_ms=0).open()
        # Start warm at macro 860 (simulating prior set_focus("macro"))
        vcm.move(860)
        effective_pos = 860.0
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))
        seq = 0
        move_history: list[int] = []
        orig_move = vcm.move

        def tracked_move(pos: int, *args, **kwargs) -> int:
            move_history.append(pos)
            return orig_move(pos, *args, **kwargs)

        vcm.move = tracked_move  # type: ignore[method-assign]

        def step_physics() -> float:
            nonlocal effective_pos
            # Asymmetric physics: upward moves fast (0.85), downward spring return creeps (0.38)
            rate = 0.85 if vcm.position >= effective_pos else 0.38
            effective_pos += (vcm.position - effective_pos) * rate
            return effective_pos

        def grab_warm() -> RawFrame:
            nonlocal seq
            seq += 1
            eff = step_physics()
            amp = int(round(90.0 * math.exp(-(eff * eff) / (2.0 * 140.0 * 140.0))))
            hi, lo = 128 + amp, 128 - amp
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, seq, 0.0)

        def discard_warm() -> tuple[int, float]:
            nonlocal seq
            seq += 1
            step_physics()
            return seq, 0.0

        fcfg = FocusConfig(
            min_pos=0,
            max_pos=900,
            coarse_step=150,
            fine_step=30,
            settle_ms=0,
            settle_frames=1,
            early_stop_drops=2,
        )
        res = run_cdaf_autofocus(
            vcm, grab_warm, fcfg, discard_frame=discard_warm, flush_stale=lambda: 0
        )
        vcm.close()

        # Must accurately lock at pos=0 (NOT poisoned at 126 -> wrong pos=30!)
        self.assertEqual(res.position, 0)
        self.assertIsNotNone(res.peak_sharpness)
        self.assertGreaterEqual(res.sharpness, (res.peak_sharpness or 0.0) * 0.90)
        # Stage 1 stopped at 300 (never dragged to 600), and Stage 2 fine steps moved strictly upward
        self.assertLessEqual(max(pt["pos"] for pt in res.sweep_curve), 300)
        fine_moves = [p for p in move_history if 0 < p < 150]
        self.assertTrue(len(fine_moves) >= 1)
        self.assertEqual(fine_moves, sorted(fine_moves))


class TestV4L2ErrorSafety(unittest.TestCase):
    def test_read_frame_does_not_mask_primary_exception_when_qbuf_fails(self) -> None:
        stream = V4L2MplaneStream("/dev/video42")
        stream._fd = 99
        stream._streaming = True
        stream.width = 64
        stream.height = 64
        stream.bytesperline = 64
        stream.num_planes = 1
        stream._buffers = [[_FakeMmap(b"\x00" * 100)]]  # type: ignore[list-item]
        stream._plane_arrays = [(V4L2Plane * 1)()]

        bad_planes = (V4L2Plane * 1)()
        bad_planes[0].data_offset = 80
        bad_planes[0].bytesused = 40  # corrupt: bytesused < data_offset!
        bad_buf = V4L2Buffer()
        bad_buf.index = 0

        with mock.patch.object(stream, "_wait_and_dqbuf", return_value=(bad_buf, bad_planes)):
            with mock.patch.object(stream, "_requeue_buffer", side_effect=V4L2Error("QBUF failed")):
                with self.assertRaises(V4L2Error) as ctx:
                    stream.read_frame()
        # Original corruption message MUST NOT be masked by secondary QBUF error
        self.assertIn("Corrupt V4L2 plane", str(ctx.exception))

    def test_partial_start_cleans_up_mmaps_and_buffers(self) -> None:
        stream = V4L2MplaneStream("/dev/video42", buffer_count=2)
        stream._fd = 42
        stream.num_planes = 1
        fake_mm = _FakeMmap(b"\x00" * 16)
        call_count = {"n": 0}

        def fake_xioctl(fd, req, arg):
            call_count["n"] += 1
            if hasattr(arg, "count") and arg.count == 2:
                arg.count = 2
            elif hasattr(arg, "planes_ptr") and call_count["n"] == 2:
                # First QUERYBUF ok
                pass
            elif call_count["n"] == 3:
                # First QBUF fails partway through!
                raise V4L2Error("simulated QBUF failure during start")

        with mock.patch("tspi_cam.v4l2_native._xioctl", side_effect=fake_xioctl):
            with mock.patch("tspi_cam.v4l2_native.mmap.mmap", return_value=fake_mm):
                with self.assertRaises(V4L2Error):
                    stream.start()

        self.assertTrue(fake_mm.closed)
        self.assertEqual(stream._buffers, [])
        self.assertFalse(stream.is_streaming)


class TestDaemonConfigAndCLI(unittest.TestCase):
    def test_daemon_config_does_not_leak_and_resolves_focus_presets(self) -> None:
        base = CameraConfig().validated()
        cfg1 = _config_from_params({"zoom": 3.0, "rotation": 90, "hflip": True, "focus_pos": "macro"}, base)
        self.assertEqual(cfg1.zoom, 3.0)
        self.assertEqual(cfg1.rotation, 90)
        self.assertTrue(cfg1.exposure.hflip)
        self.assertEqual(cfg1.focus.mode, "manual")
        self.assertEqual(cfg1.focus.position, 860)

        # Passing explicit focus_mode="auto" WITH focus_pos="macro" (e.g. MCP schema default)
        # MUST switch to manual mode rather than silently ignoring focus_pos!
        cfg3 = _config_from_params({"focus_mode": "auto", "focus_pos": "macro"}, base)
        self.assertEqual(cfg3.focus.mode, "manual")
        self.assertEqual(cfg3.focus.position, 860)

        # Next default request built from base must be completely clean
        cfg2 = _config_from_params({}, base)
        self.assertEqual(cfg2.zoom, 1.0)
        self.assertEqual(cfg2.rotation, 0)
        self.assertFalse(cfg2.exposure.hflip)
        self.assertEqual(cfg2.focus.mode, "auto")
        self.assertIsNone(cfg2.focus.position)

        # Explicit JSON null rotation falls back cleanly; bool rotation is rejected
        with mock.patch("tspi_cam.daemon.get_default_rotation", return_value=90):
            self.assertEqual(_config_from_params({"rotation": None}, None).rotation, 90)
        self.assertEqual(_config_from_params({"rotation": None}, base).rotation, 0)
        with self.assertRaises(ValueError):
            _config_from_params({"rotation": False}, base)

    def test_daemon_malformed_params_never_open_camera_and_errors_never_leak_session(self) -> None:
        from tspi_cam.daemon import CameraDaemon

        class _FakeDaemonCam:
            def __init__(self) -> None:
                self.config = CameraConfig().validated()
                self.is_open = False
                self.open_calls = 0
                self.close_calls = 0
                self.fail_on: str | None = None

            def open(self) -> None:
                self.open_calls += 1
                self.is_open = True

            def close(self) -> None:
                self.close_calls += 1
                self.is_open = False

            def snap(self, **kwargs):
                if self.fail_on == "snap":
                    raise RuntimeError("boom snap")
                raise AssertionError("snap should not have been called")

            def capture_burst(self, **kwargs):
                if self.fail_on == "burst":
                    raise RuntimeError("boom burst")
                raise AssertionError("capture_burst should not have been called")

            def autofocus(self, *args, **kwargs):
                if self.fail_on == "focus":
                    raise RuntimeError("boom focus")
                raise AssertionError("autofocus should not have been called")

            def set_focus(self, *args, **kwargs):
                if self.fail_on == "focus":
                    raise RuntimeError("boom set_focus")
                raise AssertionError("set_focus should not have been called")

            def record_video(self, **kwargs):
                raise AssertionError("record_video should not have been called")

        daemon = CameraDaemon(socket_path="/tmp/tspi-test-never-bound.sock", idle_timeout_sec=5.0)
        fake = _FakeDaemonCam()
        daemon._cam = fake  # type: ignore[assignment]

        # 1. Malformed capture/burst/focus/video params MUST raise BEFORE opening the camera
        for req in (
            {"method": "capture", "params": {"max_inline_bytes": "bad", "close_after": True}},
            {"method": "capture", "params": {"inline_max_width": 12.5}},
            {"method": "burst", "params": {"output_dir": "/tmp/x", "count": 0}},
            {"method": "burst", "params": {"output_dir": "/tmp/x", "interval_ms": -1}},
            {"method": "focus", "params": {"position": "bad_preset"}},
            {"method": "video", "params": {"output_path": "/tmp/a.mp4", "duration_sec": 0}},
            {"method": "video", "params": {"output_path": "/tmp/a.mp4", "codec": "vp9"}},
        ):
            with self.assertRaises(ValueError):
                daemon._handle_request(req)
            self.assertEqual(fake.open_calls, 0, msg=f"Camera opened on malformed req: {req}")
            self.assertFalse(fake.is_open)
            self.assertEqual(daemon._last_activity, 0.0)

        # 2. Freshly opened capture/burst/focus raising mid-operation MUST close immediately (0 idle power)
        for fail_kind, req in (
            ("snap", {"method": "capture", "params": {"close_after": False}}),
            ("burst", {"method": "burst", "params": {"output_dir": "/tmp/x", "close_after": False}}),
            ("focus", {"method": "focus", "params": {"close_after": True}}),
            ("focus", {"method": "focus", "params": {"close_after": False}}),
        ):
            fake.fail_on = fail_kind
            prev_opens = fake.open_calls
            prev_closes = fake.close_calls
            with self.assertRaises(RuntimeError):
                daemon._handle_request(req)
            self.assertEqual(fake.open_calls, prev_opens + 1)
            self.assertEqual(fake.close_calls, prev_closes + 1)
            self.assertFalse(fake.is_open, msg=f"Leaked open session after error on {req}")
            self.assertEqual(daemon._last_activity, 0.0)

        # 3. Already-open session: error with close_after=False refreshes _last_activity for watchdog;
        # error with close_after=True closes immediately.
        daemon._handle_request({"method": "open", "params": {}})
        self.assertTrue(fake.is_open)
        self.assertGreater(daemon._last_activity, 0.0)
        daemon._last_activity = 0.0  # Simulate pre-existing open camera without activity stamp
        fake.fail_on = "snap"
        with self.assertRaises(RuntimeError):
            daemon._handle_request({"method": "capture", "params": {"close_after": False}})
        self.assertTrue(fake.is_open)
        self.assertGreater(daemon._last_activity, 0.0)

        fake.fail_on = "focus"
        with self.assertRaises(RuntimeError):
            daemon._handle_request({"method": "focus", "params": {"close_after": True}})
        self.assertFalse(fake.is_open)
        self.assertEqual(daemon._last_activity, 0.0)

        # 4. Non-finite idle_timeout_sec rejected
        with self.assertRaises(ValueError):
            CameraDaemon(socket_path="/tmp/tspi-test-never-bound.sock", idle_timeout_sec=float("inf"))

    def test_cli_burst_resolves_focus_preset(self) -> None:
        parser = build_parser()
        args = parser.parse_args(["burst", "--dir", "/tmp/b", "--focus-pos", "macro", "--res", "720p"])
        cfg = _build_config_from_args(args)
        self.assertEqual(cfg.focus.mode, "manual")
        self.assertEqual(cfg.focus.position, 860)
        self.assertEqual((cfg.width, cfg.height), (1280, 720))

        # Both global and subcommand --socket positions must work for daemon / daemon-stop
        a1 = parser.parse_args(["--socket", "/run/tspi-cam/a.sock", "daemon", "--idle-timeout", "10"])
        self.assertEqual(a1.socket, "/run/tspi-cam/a.sock")
        a2 = parser.parse_args(["daemon", "--idle-timeout", "10", "--socket", "/run/tspi-cam/b.sock"])
        self.assertEqual(a2.socket, "/run/tspi-cam/b.sock")

        # Persistent default rotation applies when --rotation is omitted, overridden by explicit --rotation
        with mock.patch("tspi_cam.cli.get_default_rotation", return_value=90):
            a_def = parser.parse_args(["capture", "--res", "720p"])
            self.assertEqual(_build_config_from_args(a_def).rotation, 90)
            a_ovr = parser.parse_args(["capture", "--res", "720p", "--rotation", "0"])
            self.assertEqual(_build_config_from_args(a_ovr).rotation, 0)

        a_cfg = parser.parse_args(["config", "--rotation", "270", "--json"])
        self.assertEqual(a_cfg.rotation, 270)
        a_mcp = parser.parse_args(["mcp", "--idle-timeout", "20"])
        self.assertEqual(a_mcp.idle_timeout, 20.0)

    def test_infer_vcm_powered_down_truthfulness(self) -> None:
        # Non-zero position or moving flag ALWAYS overrides stale marker -> energized (False)
        self.assertFalse(
            infer_vcm_powered_down(
                VCMState(position=400, power_down=False, moving=False, slew_code=4),
                marker=True,
                sensor_suspended=True,
            )
        )
        self.assertFalse(
            infer_vcm_powered_down(
                VCMState(position=0, power_down=False, moving=True, slew_code=4),
                marker=True,
                sensor_suspended=True,
            )
        )
        # Non-zero slew_code with raw_pd=False also proves awake (DW9714 PD=1 always reads 0x0000)
        self.assertFalse(
            infer_vcm_powered_down(
                VCMState(position=0, power_down=False, moving=False, slew_code=4),
                marker=True,
                sensor_suspended=True,
            )
        )
        # DW9714 clears raw bit7 to 0x0000 after PD=1 -> marker=True resolves truthfully to True
        self.assertTrue(
            infer_vcm_powered_down(
                VCMState(position=0, power_down=False, moving=False, slew_code=0),
                marker=True,
                sensor_suspended=True,
            )
        )
        # Explicitly awake at pos 0 -> marker=False resolves to False
        self.assertFalse(
            infer_vcm_powered_down(
                VCMState(position=0, power_down=False, moving=False, slew_code=0),
                marker=False,
                sensor_suspended=False,
            )
        )
        # Cold boot without marker: suspended + slew 0 -> idle powered down; active -> False
        self.assertTrue(
            infer_vcm_powered_down(
                VCMState(position=0, power_down=False, moving=False, slew_code=0),
                marker=None,
                sensor_suspended=True,
            )
        )
        self.assertFalse(
            infer_vcm_powered_down(
                VCMState(position=0, power_down=False, moving=False, slew_code=0),
                marker=None,
                sensor_suspended=False,
            )
        )

    def test_fast_same_fd_warm_reconfigure_and_fallback(self) -> None:
        from tspi_cam.camera import IMX415Camera
        from tspi_cam.config import compute_zoom_crop

        class _FakeTopo:
            video_device = "/dev/video42"

        class _FakeStream:
            def __init__(self, fail_crop: bool = False) -> None:
                self.is_open = True
                self.is_streaming = True
                self.fail_crop = fail_crop
                self.calls: list[str] = []

            def stop(self) -> None:
                self.calls.append("stop")
                self.is_streaming = False

            def set_crop(self, crop):
                self.calls.append("set_crop")
                if self.fail_crop:
                    raise V4L2Error("simulated crop error")
                return crop

            def configure(self, w: int, h: int) -> tuple[int, int]:
                self.calls.append("configure")
                return w, h

            def start(self) -> None:
                self.calls.append("start")
                self.is_streaming = True

            def close(self) -> None:
                self.calls.append("close")
                self.is_open = False
                self.is_streaming = False

        cam = IMX415Camera()
        cam.topology = _FakeTopo()  # type: ignore[assignment]
        s_ok = _FakeStream(fail_crop=False)
        cam._stream = s_ok  # type: ignore[assignment]
        cam._ae_warmed = True
        cam._start_stream(1920, 1080, compute_zoom_crop(2.0))
        self.assertEqual(s_ok.calls, ["stop", "set_crop", "configure", "start"])
        self.assertTrue(cam._fast_rewarm)
        self.assertIs(cam._stream, s_ok)

        # Fallback to fresh stream if same-fd crop fails
        s_bad = _FakeStream(fail_crop=True)
        s_fresh = _FakeStream(fail_crop=False)
        s_fresh.open = lambda: s_fresh.calls.append("open")  # type: ignore[attr-defined]
        cam._stream = s_bad  # type: ignore[assignment]
        cam._ae_warmed = True
        with mock.patch("tspi_cam.camera.V4L2MplaneStream", return_value=s_fresh):
            cam._start_stream(1920, 1080, compute_zoom_crop(2.0))
        self.assertIn("close", s_bad.calls)
        self.assertIs(cam._stream, s_fresh)
        self.assertFalse(cam._fast_rewarm)

        # Switching exposure auto False -> True must disable _fast_rewarm
        from tspi_cam.config import ExposureConfig

        cam._fast_rewarm = True
        cam._applied_subdev_key = cam._subdev_key(ExposureConfig(auto=False, exposure=500), 30.0)
        with mock.patch.object(cam, "_apply_subdev_settings"):
            cam._ensure_subdev_settings(ExposureConfig(auto=True), 30.0)
        self.assertFalse(cam._fast_rewarm)

    def test_hardware_status_and_force_power_off_vcm_truthfulness(self) -> None:
        from tspi_cam.camera import IMX415Camera

        class _FakeTopo:
            sensor_i2c_id = "5-0037"
            subdev_device = "/dev/v4l-subdev7"
            i2c_bus = 5
            vcm_addr = 0x0C
            vcm_accessible = False
            runtime_status = "suspended"

            def as_dict(self):
                return {"runtime_status": self.runtime_status, "vcm_addr": self.vcm_addr}

        # VCM present but inaccessible -> low_power_idle MUST be False (cannot confirm coil off)
        with (
            mock.patch("tspi_cam.camera.discover_camera", return_value=_FakeTopo()),
            mock.patch("tspi_cam.camera.get_subdev_ctrl", side_effect=OSError("no hw")),
        ):
            st = IMX415Camera.hardware_status()
        self.assertIsNone(st["vcm_state"])
        self.assertFalse(st["low_power_idle"])

        # force_power_off when live readback still shows energized pos=200 -> consistent False
        topo_ok = _FakeTopo()
        topo_ok.vcm_accessible = True

        class _StuckVCM:
            def __init__(self, **_kw):
                pass

            def __enter__(self):
                return self

            def __exit__(self, *_a):
                pass

            def power_down(self):
                return True

            def read_state(self):
                return VCMState(position=200, power_down=False, moving=False, slew_code=4)

        with (
            mock.patch("tspi_cam.camera.discover_camera", return_value=topo_ok),
            mock.patch("tspi_cam.camera.DW9714VCM", _StuckVCM),
            mock.patch("tspi_cam.camera.read_sensor_runtime_status", return_value="suspended"),
        ):
            off = IMX415Camera.force_power_off()
        self.assertFalse(off["vcm_powered_down"])
        self.assertFalse(off["vcm_state"]["power_down"])
        self.assertFalse(off["low_power_idle"])


class TestMCPProtocol(unittest.TestCase):
    def test_initialize_ping_tools_list_and_invalid_json_guards(self) -> None:
        init_resp = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
        assert init_resp is not None
        self.assertEqual(init_resp["id"], 1)
        self.assertIn("protocolVersion", init_resp["result"])
        self.assertEqual(init_resp["result"]["serverInfo"]["name"], "tspi-imx415-cam")
        self.assertIn("instructions", init_resp["result"])
        self.assertIn("rotation", init_resp["result"]["instructions"])
        self.assertEqual(DEFAULT_MAX_INLINE_BYTES, 131_072)

        notif = handle_jsonrpc_message({"jsonrpc": "2.0", "method": "notifications/initialized"})
        self.assertIsNone(notif)

        ping = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 2, "method": "ping"})
        assert ping is not None
        self.assertEqual(ping["result"], {})

        tools = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 3, "method": "tools/list"})
        assert tools is not None
        names = {t["name"] for t in tools["result"]["tools"]}
        self.assertEqual(
            names,
            {
                "camera_status",
                "camera_capture",
                "camera_focus",
                "camera_burst",
                "camera_record_video",
                "camera_power_off",
            },
        )

        # Non-object JSON inputs must return -32600 instead of raising AttributeError
        for bad_msg in (None, [], 123, "hello"):
            resp = handle_jsonrpc_message(bad_msg)
            assert resp is not None
            self.assertEqual(resp["error"]["code"], -32600)

        # Non-object params must return -32602
        bad_params = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 5, "method": "tools/call", "params": []})
        assert bad_params is not None
        self.assertEqual(bad_params["error"]["code"], -32602)

        err = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 4, "method": "unknown/method"})
        assert err is not None
        self.assertEqual(err["error"]["code"], -32601)

        # Slim tools/list schema stays compact (< 5000B wire) to minimize per-turn context pollution
        wire_tools = _compact_json(tools)
        self.assertLess(len(wire_tools), 5000)

        # _compact_capture strips sweep_curve & full-frame crop_rect by default, keeps when requested
        sample_res = {
            "path": "/tmp/a.jpg",
            "width": 1920,
            "height": 1080,
            "zoom": 1.0,
            "crop_rect": {"left": 0, "top": 0, "width": 3840, "height": 2160},
            "focus": {"mode": "auto", "position": 0, "sharpness": 500.0, "sweep_curve": [{"pos": 0}]},
            "ae_warmup_frames": 10,
            "frame_sequence": 42,
            "frame_timestamp_sec": 123.4,
            "timestamp": 1700000000.0,
            "sensor_power_after": "suspended",
            "vcm_powered_down": True,
        }
        slim = _compact_capture(sample_res, include_curve=False)
        self.assertNotIn("crop_rect", slim)
        self.assertNotIn("sweep_curve", slim["focus"])
        self.assertNotIn("ae_warmup_frames", slim)
        with_curve = _compact_capture(sample_res, include_curve=True)
        self.assertIn("sweep_curve", with_curve["focus"])

    def test_mcp_warm_session_lifecycle_idle_timeout_and_cleanup(self) -> None:
        import time
        from tspi_cam.config import CaptureResult, FocusResult

        created: list[object] = []

        class _FakeCam:
            def __init__(self, cfg: CameraConfig) -> None:
                self.config = cfg
                self.is_open = False
                self.vcm_powered_down = False
                self.topology = None
                self.open_count = 0
                self.close_count = 0
                self.last_focus_pos: int | None = None
                created.append(self)

            def open(self) -> "_FakeCam":
                self.is_open = True
                self.open_count += 1
                self.vcm_powered_down = False
                return self

            def close(self) -> None:
                if self.is_open:
                    self.close_count += 1
                self.is_open = False
                self.vcm_powered_down = True

            def set_focus(self, pos: int) -> FocusResult:
                self.last_focus_pos = pos
                return FocusResult("manual", pos, 600.0, 90.0, 1, 25.0)

            def snap(self, *, output_path, focus_pos, include_base64, max_inline_bytes, inline_max_width, close_after):
                if close_after:
                    self.close()
                return CaptureResult(
                    path=output_path,
                    width=self.config.width,
                    height=self.config.height,
                    image_format="jpeg",
                    size_bytes=50000,
                    zoom=self.config.zoom,
                    crop_rect=self.config.crop_rect().as_dict(),
                    focus={"mode": "keep", "position": self.last_focus_pos or 0},
                    luma_mean=90.0,
                    sharpness=600.0,
                    ae_warmup_frames=1,
                    capture_ms=120.0,
                    sensor_power_after="suspended" if close_after else "active",
                    vcm_powered_down=close_after,
                    timestamp=1.0,
                )

        sess = MCPWarmSession(idle_timeout_sec=1.0)
        sess.idle_timeout_sec = 0.12  # fast deterministic watchdog for unit test
        cfg = CameraConfig(width=1280, height=720).validated()
        with (
            mock.patch("tspi_cam.mcp_server.IMX415Camera", _FakeCam),
            mock.patch("tspi_cam.mcp_server.read_sensor_runtime_status", return_value="suspended"),
        ):
            # 1) focus(keep_warm=True) -> capture(keep_warm=False) reuses ONE open camera then closes
            f_res = sess.focus(cfg, focus_pos=860, keep_warm=True)
            self.assertTrue(f_res["warm_session"])
            self.assertFalse(f_res["vcm_powered_down"])
            self.assertTrue(sess.is_open)

            c_res = sess.capture(
                cfg,
                output_path="/tmp/t.jpg",
                focus_pos=None,
                return_image=False,
                max_inline_bytes=131072,
                inline_max_width=1280,
                keep_warm=False,
            )
            self.assertEqual(len(created), 1)
            self.assertEqual(c_res["focus"]["position"], 860)
            self.assertEqual(c_res["sensor_power_after"], "suspended")
            self.assertFalse(sess.is_open)

            # 2) capture(keep_warm=True) auto-sleeps after idle_timeout_sec
            c2 = sess.capture(
                cfg,
                output_path="/tmp/t2.jpg",
                focus_pos=None,
                return_image=False,
                max_inline_bytes=131072,
                inline_max_width=1280,
                keep_warm=True,
            )
            self.assertEqual(c2["sensor_power_after"], "active")
            self.assertTrue(sess.is_open)
            time.sleep(0.25)
            self.assertFalse(sess.is_open)

            # 3) Early-firing timer callback must re-arm and still close after timeout elapses
            sess.capture(
                cfg,
                output_path="/tmp/t3.jpg",
                focus_pos=None,
                return_image=False,
                max_inline_bytes=131072,
                inline_max_width=1280,
                keep_warm=True,
            )
            self.assertTrue(sess.is_open)
            # Trigger active timer callback immediately while remaining > 0.05 -> must re-arm
            sess._last_activity = time.monotonic()
            sess._on_idle_timeout(sess._timer_gen)
            self.assertTrue(sess.is_open)
            time.sleep(0.25)
            self.assertFalse(sess.is_open)

            # 4) After close(), attempting to acquire camera MUST fail (never leak watchdog-less camera)
            sess.close()
            with self.assertRaises(RuntimeError):
                sess.capture(
                    cfg,
                    output_path="/tmp/t4.jpg",
                    focus_pos=None,
                    return_image=False,
                    max_inline_bytes=131072,
                    inline_max_width=1280,
                    keep_warm=True,
                )

    def test_mcp_null_arguments_nonfinite_timeouts_and_daemon_power_off_safety(self) -> None:
        import os

        # Explicit JSON null values must fall back to defaults instead of crashing or inverting booleans
        with mock.patch("tspi_cam.mcp_server.get_default_rotation", return_value=90):
            cfg, fpos = _build_direct_config(
                {
                    "resolution": None,
                    "fps": None,
                    "zoom": None,
                    "zoom_center_x": None,
                    "zoom_center_y": None,
                    "rotation": None,
                    "focus_mode": None,
                    "focus_pos": None,
                    "image_format": None,
                    "jpeg_quality": None,
                    "hflip": None,
                    "vflip": None,
                    "auto_exposure": None,
                }
            )
        self.assertEqual((cfg.width, cfg.height), (1920, 1080))
        self.assertEqual(cfg.fps, 30.0)
        self.assertEqual(cfg.rotation, 90)
        self.assertIsNone(fpos)

        # Boolean and non-int rotation rejected cleanly as ValueError
        for bad_rot in (False, [], 90.5):
            err_rot = handle_jsonrpc_message(
                {
                    "jsonrpc": "2.0",
                    "id": 9,
                    "method": "tools/call",
                    "params": {"name": "camera_capture", "arguments": {"rotation": bad_rot}},
                }
            )
            assert err_rot is not None
            self.assertTrue(err_rot["result"]["isError"])
            self.assertIn("ValueError", err_rot["result"]["content"][0]["text"])

        # MCP video must reject bool/non-finite duration_sec and bitrate_kbps before invoking daemon/encoder
        for bad_vid_args in (
            {"output_path": "/tmp/v.mp4", "duration_sec": True},
            {"output_path": "/tmp/v.mp4", "duration_sec": float("inf")},
            {"output_path": "/tmp/v.mp4", "bitrate_kbps": True},
        ):
            err_vid = handle_jsonrpc_message(
                {
                    "jsonrpc": "2.0",
                    "id": 11,
                    "method": "tools/call",
                    "params": {"name": "camera_record_video", "arguments": bad_vid_args},
                }
            )
            assert err_vid is not None
            self.assertTrue(err_vid["result"]["isError"])
            self.assertIn("ValueError", err_vid["result"]["content"][0]["text"])

        # Non-finite timeouts rejected / ignored
        with self.assertRaises(ValueError):
            _resolve_mcp_idle_timeout(float("nan"))
        with self.assertRaises(ValueError):
            _resolve_mcp_idle_timeout(float("inf"))
        with mock.patch.dict(os.environ, {"TSPI_CAM_MCP_IDLE_TIMEOUT": "nan", "TSPI_CAM_MCP_LOCK_TIMEOUT": "inf"}):
            self.assertEqual(_resolve_mcp_idle_timeout(), 15.0)
            self.assertEqual(_resolve_mcp_lock_timeout(), 5.0)

        # When daemon is running and in-process session is closed, camera_power_off MUST NOT run unlocked force_power_off
        sess = MCPWarmSession()
        fake_client = mock.MagicMock()
        fake_client.is_available.return_value = True
        fake_client.call.return_value = {"low_power_idle": True, "vcm_powered_down": True}
        with (
            mock.patch("tspi_cam.mcp_server.DaemonClient", return_value=fake_client),
            mock.patch("tspi_cam.mcp_server.IMX415Camera.force_power_off") as mock_force,
        ):
            resp = handle_jsonrpc_message(
                {"jsonrpc": "2.0", "id": 10, "method": "tools/call", "params": {"name": "camera_power_off", "arguments": {}}},
                session=sess,
            )
        assert resp is not None
        mock_force.assert_not_called()
        fake_client.call.assert_called_once_with("close")
        sess.close()


if __name__ == "__main__":
    unittest.main()

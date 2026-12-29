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
from tspi_cam.mcp_server import handle_jsonrpc_message
from tspi_cam.v4l2_native import RawFrame, V4L2Buffer, V4L2MplaneStream, V4L2Plane
from tspi_cam.vcm import DW9714VCM, decode_dw9714_readback, encode_dw9714_command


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


class TestMCPProtocol(unittest.TestCase):
    def test_initialize_ping_tools_list_and_invalid_json_guards(self) -> None:
        init_resp = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
        assert init_resp is not None
        self.assertEqual(init_resp["id"], 1)
        self.assertIn("protocolVersion", init_resp["result"])
        self.assertEqual(init_resp["result"]["serverInfo"]["name"], "tspi-imx415-cam")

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


if __name__ == "__main__":
    unittest.main()

"""Mocked unit tests for DW9714 VCM protocol, CDAF convergence, and MCP JSON-RPC."""

from __future__ import annotations

import math
import unittest

from tspi_cam.autofocus import run_cdaf_autofocus
from tspi_cam.config import FocusConfig
from tspi_cam.mcp_server import handle_jsonrpc_message
from tspi_cam.v4l2_native import RawFrame
from tspi_cam.vcm import DW9714VCM, decode_dw9714_readback, encode_dw9714_command


class FakeI2CTransport:
    def __init__(self) -> None:
        self.writes: list[bytes] = []
        self.last_bytes: bytes = b"\x00\x00"
        self.closed: bool = False

    def write(self, data: bytes) -> None:
        self.writes.append(data)
        if data[0] & 0x80:
            self.last_bytes = b"\x00\x00"
        else:
            # Emulate DW9714 setting FLAG bit (0x40) on active move
            self.last_bytes = bytes([data[0] | 0x40, data[1]])

    def read(self, count: int) -> bytes:
        return self.last_bytes[:count]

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

    def test_vcm_always_powers_down_on_exception(self) -> None:
        tr = FakeI2CTransport()
        with self.assertRaises(RuntimeError):
            with DW9714VCM(transport=tr, power_down_on_close=True) as vcm:
                vcm.move(400, verify=True)
                self.assertEqual(vcm.position, 400)
                self.assertFalse(vcm.powered_down)
                raise RuntimeError("simulated failure")

        self.assertTrue(tr.closed)
        self.assertEqual(tr.writes[-1], b"\x80\x00")

    def test_cdaf_converges_near_synthetic_focus_peak(self) -> None:
        true_peak = 365
        tr = FakeI2CTransport()
        vcm = DW9714VCM(transport=tr).open()
        w, h = 160, 120
        uv = bytes([128] * (w * h // 2))
        seq = 0

        def fake_grab() -> RawFrame:
            nonlocal seq
            seq += 1
            # Contrast scales with Gaussian centered at true_peak
            dist = vcm.position - true_peak
            amp = int(round(100.0 * math.exp(-(dist * dist) / (2.0 * 110.0 * 110.0))))
            hi = 128 + amp
            lo = 128 - amp
            y = bytearray(w * h)
            for r in range(h):
                for c in range(w):
                    y[r * w + c] = hi if ((c // 2 + r // 2) % 2 == 0) else lo
            return RawFrame(bytes(y) + uv, w, h, w, seq, 0.0)

        fcfg = FocusConfig(min_pos=0, max_pos=900, coarse_step=90, fine_step=15, settle_ms=1, settle_frames=1)
        res = run_cdaf_autofocus(vcm, fake_grab, fcfg)
        vcm.close()

        self.assertLessEqual(abs(res.position - true_peak), 20)
        self.assertGreater(res.sharpness, 2000.0)
        self.assertGreater(len(res.sweep_curve), 8)


class TestMCPProtocol(unittest.TestCase):
    def test_initialize_ping_and_tools_list(self) -> None:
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
        self.assertEqual(names, {"camera_status", "camera_capture", "camera_record_video", "camera_power_off"})

        err = handle_jsonrpc_message({"jsonrpc": "2.0", "id": 4, "method": "unknown/method"})
        assert err is not None
        self.assertEqual(err["error"]["code"], -32601)


if __name__ == "__main__":
    unittest.main()

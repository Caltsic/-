"""Fast continuous-stream Contrast-Detection Autofocus (CDAF) engine for IMX415 + DW9714."""

from __future__ import annotations

import time
from typing import Callable

from .config import FocusConfig, FocusResult, VCM_MAX_POS, VCM_MIN_POS
from .v4l2_native import RawFrame
from .vcm import DW9714VCM

try:
    import numpy as _np  # type: ignore
except ImportError:  # pragma: no cover - optional acceleration
    _np = None


def evaluate_luma_metrics(
    nv12_data: bytes,
    width: int,
    height: int,
    bytesperline: int | None = None,
    roi: tuple[float, float, float, float] = (0.25, 0.25, 0.5, 0.5),
) -> tuple[float, float]:
    """Compute (luma_mean, sharpness_tenengrad) on the Y plane of an NV12 frame.

    Automatically uses NumPy when installed and falls back to a fast subsampled
    pure-Python memoryview implementation (zero dependencies).
    """
    stride = bytesperline or width
    y_size = stride * height
    if len(nv12_data) < y_size or width < 8 or height < 8:
        return 0.0, 0.0

    rx, ry, rw, rh = roi
    x0 = max(1, min(width - 4, int(round(width * rx))))
    y0 = max(1, min(height - 4, int(round(height * ry))))
    x1 = max(x0 + 4, min(width - 1, int(round(width * (rx + rw)))))
    y1 = max(y0 + 4, min(height - 1, int(round(height * (ry + rh)))))

    if _np is not None:
        y_plane = _np.frombuffer(nv12_data, dtype=_np.uint8, count=y_size).reshape(height, stride)
        # Subsample step keeps runtime <1.5ms even on 4K frames
        step = max(1, (x1 - x0) // 320)
        patch = y_plane[y0:y1:step, x0:x1:step].astype(_np.float32)
        if patch.shape[0] < 3 or patch.shape[1] < 3:
            return float(patch.mean()) if patch.size else 0.0, 0.0
        gx = patch[1:-1, 2:] - patch[1:-1, :-2]
        gy = patch[2:, 1:-1] - patch[:-2, 1:-1]
        sharpness = float(_np.mean(gx * gx + gy * gy))
        return float(patch.mean()), sharpness

    # Pure-Python fast path: sample ~200x112 grid inside ROI (~10ms on RK3576 A72)
    step_x = max(2, (x1 - x0) // 160)
    step_y = max(2, (y1 - y0) // 90)
    mv = memoryview(nv12_data)
    grad_sum = 0
    val_sum = 0
    cnt = 0
    for y in range(y0 + 1, y1 - 1, step_y):
        row = y * stride
        row_up = (y - 1) * stride
        row_dn = (y + 1) * stride
        for x in range(x0 + 1, x1 - 1, step_x):
            v = mv[row + x]
            gx = mv[row + x + 1] - mv[row + x - 1]
            gy = mv[row_dn + x] - mv[row_up + x]
            grad_sum += gx * gx + gy * gy
            val_sum += v
            cnt += 1
    if cnt == 0:
        return 0.0, 0.0
    return val_sum / cnt, grad_sum / cnt


def run_cdaf_autofocus(
    vcm: DW9714VCM,
    grab_frame: Callable[[], RawFrame],
    focus_cfg: FocusConfig,
) -> FocusResult:
    """Two-stage (coarse + fine) hill-climbing CDAF on an active V4L2 stream.

    Stage 1 (Coarse): Sweeps [min_pos..max_pos] by `coarse_step` to find the global peak
                      (immune to local defocus plateaus).
    Stage 2 (Fine):   Refines around coarse peak ± coarse_step by `fine_step`.
    Final:            Moves VCM directly to the peak position and settles cleanly.
    """
    t0 = time.monotonic()
    min_pos = max(VCM_MIN_POS, int(focus_cfg.min_pos))
    max_pos = min(VCM_MAX_POS, int(focus_cfg.max_pos))
    coarse_step = max(20, int(focus_cfg.coarse_step))
    fine_step = max(5, int(focus_cfg.fine_step))
    settle_ms = max(15, int(focus_cfg.settle_ms))
    settle_frames = max(1, int(focus_cfg.settle_frames))

    evaluated: dict[int, tuple[float, float]] = {}
    last_pos = vcm.position

    def measure(pos: int) -> tuple[float, float]:
        nonlocal last_pos
        pos = max(min_pos, min(max_pos, int(pos)))
        if pos in evaluated:
            return evaluated[pos]
        jump = abs(pos - last_pos)
        wait_ms = max(settle_ms, 90) if jump > 200 else settle_ms
        # Drain enough frames to flush the V4L2 ring buffer + ISP in-flight frame
        drain_n = (settle_frames + 2) if jump > 200 else settle_frames
        vcm.move(pos, settle_ms=wait_ms)
        last_pos = pos
        frame: RawFrame | None = None
        for _ in range(drain_n):
            frame = grab_frame()
        assert frame is not None
        luma, sharp = evaluate_luma_metrics(
            frame.data, frame.width, frame.height, frame.bytesperline, roi=focus_cfg.roi
        )
        evaluated[pos] = (sharp, luma)
        return sharp, luma

    # Stage 1: Coarse sweep
    coarse_positions = list(range(min_pos, max_pos + 1, coarse_step))
    if coarse_positions[-1] != max_pos:
        coarse_positions.append(max_pos)

    best_pos = coarse_positions[0]
    best_sharp = -1.0
    best_luma = 0.0

    for pos in coarse_positions:
        sharp, luma = measure(pos)
        if sharp > best_sharp:
            best_sharp = sharp
            best_luma = luma
            best_pos = pos

    # Stage 2: Fine sweep around coarse peak (walk from end nearest current lens position)
    fine_lo = max(min_pos, best_pos - coarse_step)
    fine_hi = min(max_pos, best_pos + coarse_step)
    fine_positions = list(range(fine_lo, fine_hi + 1, fine_step))
    if abs(last_pos - fine_hi) < abs(last_pos - fine_lo):
        fine_positions.reverse()
    for pos in fine_positions:
        sharp, luma = measure(pos)
        if sharp > best_sharp:
            best_sharp = sharp
            best_luma = luma
            best_pos = pos

    # Move lens to final peak and completely flush V4L2 pipeline FIFO
    final_jump = abs(best_pos - last_pos)
    vcm.move(best_pos, settle_ms=max(settle_ms + 30, 90 if final_jump > 150 else settle_ms + 20))
    for _ in range(settle_frames + 2):
        grab_frame()

    elapsed_ms = (time.monotonic() - t0) * 1000.0
    curve = [
        {"pos": p, "sharpness": round(s, 2), "luma": round(lu, 2)}
        for p, (s, lu) in sorted(evaluated.items())
    ]

    return FocusResult(
        mode="auto",
        position=best_pos,
        sharpness=round(best_sharp, 2),
        luma_mean=round(best_luma, 2),
        steps_evaluated=len(evaluated),
        elapsed_ms=round(elapsed_ms, 1),
        sweep_curve=curve,
    )

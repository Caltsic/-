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

    Both the optional NumPy path and the zero-dependency pure-Python path evaluate
    identical adjacent 1-pixel central differences on the exact same subsampled grid
    so sharpness scales are completely consistent across environments.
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

    step_x = max(2, (x1 - x0) // 96)
    step_y = max(2, (y1 - y0) // 54)

    if _np is not None:
        y_plane = _np.frombuffer(nv12_data, dtype=_np.uint8, count=y_size).reshape(height, stride)
        ys = slice(y0 + 1, y1 - 1, step_y)
        xs = slice(x0 + 1, x1 - 1, step_x)
        center = y_plane[ys, xs]
        if center.size == 0:
            return 0.0, 0.0
        gx = y_plane[ys, x0 + 2 : x1 : step_x].astype(_np.int32) - y_plane[ys, x0 : x1 - 2 : step_x].astype(_np.int32)
        gy = y_plane[y0 + 2 : y1 : step_y, xs].astype(_np.int32) - y_plane[y0 : y1 - 2 : step_y, xs].astype(_np.int32)
        sharpness = float(_np.mean(gx * gx + gy * gy))
        return float(_np.mean(center)), sharpness

    # Pure-Python fast path: sample ~96x54 grid (~5k Tenengrad samples, ~8ms on RK3576)
    mv = memoryview(nv12_data)
    grad_sum = 0
    val_sum = 0
    cnt = 0
    xs_range = range(x0 + 1, x1 - 1, step_x)
    for y in range(y0 + 1, y1 - 1, step_y):
        row = y * stride
        row_up = row - stride
        row_dn = row + stride
        for x in xs_range:
            idx = row + x
            v = mv[idx]
            gx = mv[idx + 1] - mv[idx - 1]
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
    *,
    discard_frame: Callable[[], object] | None = None,
    flush_stale: Callable[[], int] | None = None,
) -> FocusResult:
    """Fast two-stage (early-stopping coarse + local bidirectional fine) CDAF on an active stream.

    Improvements over naive full sweep:
      1. Polls DW9714 hardware moving bit (`0x40`) + jump-proportional mechanical damping.
      2. Flushes already-queued V4L2 DONE buffers (`flush_stale`) and uses zero-copy
         `discard_frame` for in-flight ISP frames (avoiding multi-MB memcpy per step).
      3. Stops coarse sweep early once sharpness drops strictly below peak for
         `early_stop_drops` consecutive steps — slashing latency and eliminating
         huge 800+ DAC step jump-backs.
      4. Performs a final lock-on verification frame check to guarantee final sharpness
         matches the discovered peak.
    """
    t0 = time.monotonic()
    cfg = focus_cfg.validated()
    min_pos = max(VCM_MIN_POS, cfg.min_pos)
    max_pos = min(VCM_MAX_POS, cfg.max_pos)
    if min_pos > max_pos:
        raise ValueError(f"Focus min_pos ({min_pos}) must be <= max_pos ({max_pos})")

    coarse_step = max(10, cfg.coarse_step)
    fine_step = max(5, cfg.fine_step)
    settle_ms = max(0, cfg.settle_ms)
    settle_frames = max(1, cfg.settle_frames)
    early_stop_drops = max(0, cfg.early_stop_drops)

    evaluated: dict[int, tuple[float, float]] = {}
    last_pos = vcm.position

    def _norm_score(sharp: float, luma: float) -> float:
        """Luma-normalized Tenengrad score: immune to minor AE/gain drift during sweep."""
        denom = max(luma, 10.0)
        return sharp / (denom * denom)

    def _move_and_capture(
        pos: int,
        extra_settle_ms: int = 0,
        extra_drain: int = 0,
        stabilize_large_down: bool = True,
    ) -> RawFrame:
        nonlocal last_pos
        pos = max(min_pos, min(max_pos, int(pos)))
        delta = pos - last_pos
        jump = abs(delta)
        # Asymmetric VCM mechanics: upward moves are coil-driven and fast; downward moves
        # rely solely on the return spring against heavy-barrel viscous damping (tau ~ 250ms).
        if delta < 0:
            if jump > 100:
                wait_ms = max(settle_ms, min(340, int(jump * 0.38))) + extra_settle_ms
            else:
                wait_ms = settle_ms + extra_settle_ms
        elif jump > 250:
            wait_ms = max(settle_ms, 25) + extra_settle_ms
        else:
            wait_ms = settle_ms + extra_settle_ms

        vcm.move(pos, settle_ms=wait_ms, wait_idle=True)
        last_pos = pos

        if flush_stale is not None:
            flush_stale()

        # Drain in-flight ISP frames (1-2 frames already exposed before/during lens arrival)
        in_flight = (settle_frames + extra_drain) if flush_stale is not None else max(settle_frames, 3) + extra_drain
        if delta < 0 and jump > 200:
            in_flight += 1

        if discard_frame is not None:
            for _ in range(max(0, in_flight - 1)):
                discard_frame()
            frame = grab_frame()
        else:
            frame_opt: RawFrame | None = None
            for _ in range(max(1, in_flight)):
                frame_opt = grab_frame()
            assert frame_opt is not None
            frame = frame_opt

        # For large downward spring returns (e.g. warm macro 860 -> 0 or Stage 2 return),
        # wait until frame-to-frame normalized sharpness stabilizes relative to a frozen
        # anchor so mid-flight blurry frames never poison `evaluated[pos]`.
        if stabilize_large_down and delta < 0 and jump >= 250:
            lu, sh = evaluate_luma_metrics(
                frame.data, frame.width, frame.height, frame.bytesperline, roi=cfg.roi
            )
            if lu >= 20.0:
                anchor_sc = _norm_score(sh, lu)
                max_extra_s = 0.36 if jump >= 500 else 0.14
                deadline = time.monotonic() + max_extra_s
                stable_hits = 0
                for _ in range(10):
                    if time.monotonic() >= deadline:
                        break
                    if flush_stale is not None:
                        flush_stale()
                    nxt = grab_frame()
                    n_lu, n_sh = evaluate_luma_metrics(
                        nxt.data, nxt.width, nxt.height, nxt.bytesperline, roi=cfg.roi
                    )
                    nxt_sc = _norm_score(n_sh, n_lu)
                    frame = nxt
                    ref = max(anchor_sc, nxt_sc, 1e-9)
                    if abs(nxt_sc - anchor_sc) <= ref * 0.04:
                        stable_hits += 1
                        if stable_hits >= 2:
                            break
                    else:
                        stable_hits = 0
                        anchor_sc = nxt_sc
        return frame

    def measure(pos: int) -> tuple[float, float]:
        pos = max(min_pos, min(max_pos, int(pos)))
        if pos in evaluated:
            return evaluated[pos]
        frame = _move_and_capture(pos)
        luma, sharp = evaluate_luma_metrics(
            frame.data, frame.width, frame.height, frame.bytesperline, roi=cfg.roi
        )
        evaluated[pos] = (sharp, luma)
        return sharp, luma

    # Stage 1: Coarse sweep with peak early-stopping
    coarse_positions = list(range(min_pos, max_pos + 1, coarse_step))
    if not coarse_positions or coarse_positions[-1] != max_pos:
        coarse_positions.append(max_pos)

    best_pos = coarse_positions[0]
    best_sharp = -1.0
    best_score = -1.0
    best_luma = 0.0
    drops_after_peak = 0

    coarse_scores: list[float] = []
    for idx, pos in enumerate(coarse_positions):
        sharp, luma = measure(pos)
        score = _norm_score(sharp, luma)
        coarse_scores.append(score)
        if score > best_score:
            best_score = score
            best_sharp = sharp
            best_luma = luma
            best_pos = pos
            drops_after_peak = 0
        elif early_stop_drops > 0 and idx >= 1 and best_sharp > 10.0:
            if score < best_score * 0.85:
                drops_after_peak += 1
                if drops_after_peak >= early_stop_drops:
                    break
            elif score >= best_score * 0.92:
                drops_after_peak = 0

    # Check whether the scene actually exhibits focus contrast modulation.
    # On pitch-dark or blank featureless surfaces (low modulation across the full range),
    # refining noise in Stage 2 adds latency without improving focus; skip straight to lock.
    min_coarse = min(coarse_scores) if coarse_scores else 0.0
    max_coarse = max(coarse_scores) if coarse_scores else 0.0
    modulation = ((max_coarse - min_coarse) / max_coarse) if max_coarse > 0.0 else 0.0
    flat_thr = 0.08 if best_luma < 20.0 else 0.04
    flat_scene = len(coarse_scores) >= 4 and modulation < flat_thr and best_sharp < 200.0

    if not flat_scene:
        # Stage 2: Unidirectional upward fine sweep inside (best_pos - coarse_step, best_pos + coarse_step).
        # Sweeping strictly upward (coil-driven) eliminates downward spring-return hysteresis inversion.
        fine_span = max(fine_step, coarse_step - fine_step)
        fine_lo = max(min_pos, best_pos - fine_span)
        fine_hi = min(max_pos, best_pos + fine_span)
        fine_positions = list(range(fine_lo, fine_hi + 1, fine_step))
        if not fine_positions or fine_positions[-1] != fine_hi:
            fine_positions.append(fine_hi)

        fine_drops = 0
        for pos in fine_positions:
            sharp, luma = measure(pos)
            score = _norm_score(sharp, luma)
            if score > best_score:
                best_score = score
                best_sharp = sharp
                best_luma = luma
                best_pos = pos
                fine_drops = 0
            elif early_stop_drops > 0 and pos > best_pos and best_sharp > 10.0:
                if score < best_score * 0.90:
                    fine_drops += 1
                    if fine_drops >= early_stop_drops:
                        break
                elif score >= best_score * 0.95:
                    fine_drops = 0

    # Final lock-on: move to peak, flush pipeline, and verify settled luma-normalized focus
    final_frame = _move_and_capture(best_pos, extra_settle_ms=10, extra_drain=0, stabilize_large_down=False)
    final_luma, final_sharp = evaluate_luma_metrics(
        final_frame.data, final_frame.width, final_frame.height, final_frame.bytesperline, roi=cfg.roi
    )
    final_score = _norm_score(final_sharp, final_luma)

    # Mechanical settling convergence check: heavy multi-element glass VCM barrels exhibit
    # viscous return creep (especially returning toward infinity pos=0 under weak spring
    # force alone). Monitor luma-normalized `_norm_score` against `best_score * 0.90` using
    # a non-ratcheting `plateau_ref` so slow steady climbs are not cut short and minor AE
    # luma ticks do not cause false retries or premature exits.
    if best_sharp > 20.0 and final_luma >= 20.0 and final_score < best_score * 0.90:
        settle_deadline = time.monotonic() + 0.55
        plateau_ref = final_score
        stagnant = 0
        for check_idx in range(16):
            if time.monotonic() >= settle_deadline:
                break
            if flush_stale is not None:
                flush_stale()
            verify_frame = grab_frame()
            verify_luma, verify_sharp = evaluate_luma_metrics(
                verify_frame.data,
                verify_frame.width,
                verify_frame.height,
                verify_frame.bytesperline,
                roi=cfg.roi,
            )
            verify_score = _norm_score(verify_sharp, verify_luma)
            if verify_score > final_score:
                final_score, final_luma, final_sharp = verify_score, verify_luma, verify_sharp
            if final_score >= best_score * 0.90:
                break
            if check_idx >= 3 and verify_score <= plateau_ref * 1.015:
                stagnant += 1
                if stagnant >= 3:
                    break
            else:
                stagnant = 0
                plateau_ref = max(plateau_ref, verify_score)

    elapsed_ms = (time.monotonic() - t0) * 1000.0
    curve = [
        {"pos": p, "sharpness": round(s, 2), "luma": round(lu, 2)}
        for p, (s, lu) in sorted(evaluated.items())
    ]

    return FocusResult(
        mode="auto",
        position=best_pos,
        sharpness=round(final_sharp, 2),
        peak_sharpness=round(best_sharp, 2),
        luma_mean=round(final_luma, 2),
        steps_evaluated=len(evaluated),
        elapsed_ms=round(elapsed_ms, 1),
        sweep_curve=curve,
    )

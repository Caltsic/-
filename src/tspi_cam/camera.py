"""High-level smartphone-like IMX415 camera controller with instant wake and zero idle power."""

from __future__ import annotations

import base64
import time
from pathlib import Path
from typing import Any

from .autofocus import evaluate_luma_metrics, run_cdaf_autofocus
from .config import (
    CameraConfig,
    CaptureResult,
    CropRect,
    ExposureConfig,
    FocusConfig,
    FocusResult,
    IMX415_BASE_VBLANK,
    ISP_STEP,
    ImageFormat,
    Rotation,
    SENSOR_MAX_HEIGHT,
    SENSOR_MAX_WIDTH,
    VideoCodec,
    VideoResult,
    align_nearest,
    fps_to_vblank,
    parse_resolution,
    resolve_focus_position,
    vblank_to_fps,
)
from .discovery import CameraTopology, discover_camera, read_sensor_runtime_status
from .encoder import encode_nv12_frame, probe_mp4_info, record_hardware_video
from .exceptions import CaptureError, V4L2Error, VCMError
from .lock import CameraLock
from .v4l2_native import (
    RawFrame,
    V4L2MplaneStream,
    V4L2_CID_ANALOGUE_GAIN,
    V4L2_CID_EXPOSURE,
    V4L2_CID_HFLIP,
    V4L2_CID_VBLANK,
    V4L2_CID_VFLIP,
    get_subdev_ctrl,
    set_subdev_ctrl,
)
from .vcm import DW9714VCM, infer_vcm_powered_down, read_vcm_power_marker


class IMX415Camera:
    """On-demand IMX415 MIPI-CSI + DW9714 VCM autofocus camera controller.

    Lifecycle guarantee:
      - In stateful mode (`with IMX415Camera() as cam:`): opens hardware once for
        rapid multi-shot captures, and guarantees V4L2 close (`suspended`) + VCM
        power-down (`PD=1`) on exit, exception, SIGINT, or SIGTERM.
      - In stateless one-shot mode (`IMX415Camera.quick_capture(...)`): acquires
        lock, wakes sensor, runs AE + optional CDAF autofocus, captures & encodes,
        and immediately shuts everything down to zero idle power.
    """

    def __init__(self, config: CameraConfig | None = None) -> None:
        self.config: CameraConfig = (config or CameraConfig()).validated()
        self.topology: CameraTopology | None = None
        self._lock: CameraLock | None = None
        self._stream: V4L2MplaneStream | None = None
        self._vcm: DW9714VCM | None = None
        self._requested_crop: CropRect | None = None
        self._active_crop: CropRect | None = None
        self._active_size: tuple[int, int] | None = None
        self._applied_subdev_key: tuple[Any, ...] | None = None
        self._ae_warmed: bool = False
        self._fast_rewarm: bool = False
        self._last_focus: FocusResult | None = None
        self._last_vcm_powered_down: bool = False

    @property
    def is_open(self) -> bool:
        return self._stream is not None and self._stream.is_open

    @property
    def vcm_powered_down(self) -> bool:
        if self._vcm is not None:
            return self._vcm.powered_down
        return self._last_vcm_powered_down

    def open(self) -> "IMX415Camera":
        """Acquire exclusive lock, wake sensor/ISP stream, and initialize VCM actuator."""
        if self.is_open:
            return self

        self.config = self.config.validated()
        self.topology = discover_camera(
            video_device=self.config.video_device,
            subdev_device=self.config.subdev_device,
            i2c_bus=self.config.i2c_bus,
            vcm_addr=self.config.vcm_addr,
        )

        lock = CameraLock(timeout_sec=self.config.lock_timeout_sec)
        lock.acquire()
        self._lock = lock

        try:
            self._apply_subdev_settings(self.config.exposure, self.config.fps)

            if self.topology.vcm_addr is not None and self.topology.vcm_accessible:
                self._vcm = DW9714VCM(
                    bus=self.topology.i2c_bus,
                    addr=self.topology.vcm_addr,
                    slew_code=self.config.focus.slew_code,
                    power_down_on_close=self.config.power_down_vcm_on_close,
                ).open()
                self._last_vcm_powered_down = False
            else:
                self._last_vcm_powered_down = self.topology.vcm_addr is None

            self._start_stream(self.config.width, self.config.height, self.config.crop_rect())
            return self
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Immediately stop V4L2 stream (sensor -> suspended), power down VCM (0 mA), release lock."""
        try:
            if self._stream is not None:
                try:
                    self._stream.close()
                finally:
                    self._stream = None
                    self._active_size = None
                    self._active_crop = None
                    self._requested_crop = None
                    self._applied_subdev_key = None
                    self._ae_warmed = False
                    self._fast_rewarm = False
                    self._last_focus = None
        finally:
            try:
                if self._vcm is not None:
                    vcm = self._vcm
                    try:
                        vcm.close()
                        self._last_vcm_powered_down = bool(vcm.powered_down)
                    finally:
                        self._vcm = None
                elif self.topology is not None:
                    self._last_vcm_powered_down = self.topology.vcm_addr is None
            finally:
                if self._lock is not None:
                    try:
                        self._lock.release()
                    finally:
                        self._lock = None

    def __enter__(self) -> "IMX415Camera":
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _start_stream(self, width: int, height: int, crop: CropRect) -> None:
        assert self.topology is not None
        # Fast warm reconfigure path: keep `/dev/video42` open across STREAMOFF -> S_SELECTION
        # -> S_FMT -> STREAMON so IMX415 stays active and rkaiq 3A retains converged AE/AWB
        # (verified on RK3576: ~350-370ms vs ~790ms full close/reopen).
        if self._stream is not None and self._stream.is_open and self._ae_warmed:
            stream = self._stream
            try:
                stream.stop()
                applied_crop = stream.set_crop(crop)
                actual_w, actual_h = stream.configure(width, height)
                stream.start()
                self._requested_crop = crop
                self._active_crop = applied_crop
                self._active_size = (actual_w, actual_h)
                self._ae_warmed = False
                self._fast_rewarm = True
                return
            except (V4L2Error, OSError):
                # Fall back cleanly to full close + reopen
                try:
                    self._stream.close()
                finally:
                    self._stream = None
                    self._active_size = None
                    self._active_crop = None
                    self._requested_crop = None
                    self._ae_warmed = False
                    self._fast_rewarm = False
        elif self._stream is not None:
            try:
                self._stream.close()
            finally:
                self._stream = None
                self._active_size = None
                self._active_crop = None
                self._requested_crop = None
                self._ae_warmed = False
                self._fast_rewarm = False

        stream = V4L2MplaneStream(self.topology.video_device, buffer_count=4)
        try:
            stream.open()
            applied_crop = stream.set_crop(crop)
            actual_w, actual_h = stream.configure(width, height)
            stream.start()
        except BaseException:
            stream.close()
            raise

        self._stream = stream
        self._requested_crop = crop
        self._active_crop = applied_crop
        self._active_size = (actual_w, actual_h)
        self._ae_warmed = False
        self._fast_rewarm = False

    def _ensure_stream_config(self, width: int, height: int, crop: CropRect) -> None:
        """Reconfigure ISP crop/resolution cleanly only if requested config actually changed."""
        if (
            self._stream is None
            or not self._stream.is_streaming
            or self._active_size != (width, height)
            or self._requested_crop != crop
        ):
            self._start_stream(width, height, crop)

    def _subdev_key(self, exp: ExposureConfig, fps: float) -> tuple[Any, ...]:
        return (exp.hflip, exp.vflip, exp.auto, exp.exposure, exp.analogue_gain, round(float(fps), 2))

    def _apply_subdev_settings(self, exp: ExposureConfig, fps: float) -> None:
        """Apply sensor subdev controls independently so one failure never skips others."""
        assert self.topology is not None
        subdev = self.topology.subdev_device
        controls: list[tuple[int, int]] = [
            (V4L2_CID_HFLIP, 1 if exp.hflip else 0),
            (V4L2_CID_VFLIP, 1 if exp.vflip else 0),
            (V4L2_CID_VBLANK, fps_to_vblank(fps) if fps < 29.5 else IMX415_BASE_VBLANK),
        ]
        if not exp.auto:
            if exp.exposure is not None:
                controls.append((V4L2_CID_EXPOSURE, max(4, min(2242, int(exp.exposure)))))
            if exp.analogue_gain is not None:
                controls.append((V4L2_CID_ANALOGUE_GAIN, max(0, min(240, int(exp.analogue_gain)))))

        for ctrl_id, val in controls:
            try:
                set_subdev_ctrl(subdev, ctrl_id, val)
            except V4L2Error:
                pass
        self._applied_subdev_key = self._subdev_key(exp, fps)

    def _ensure_subdev_settings(self, exp: ExposureConfig, fps: float) -> None:
        if self.topology is None:
            return
        prev_key = self._applied_subdev_key
        key = self._subdev_key(exp, fps)
        if prev_key != key:
            # Switching from manual exposure back to auto AE requires full AE convergence,
            # not the 3-frame fast rewarm path.
            if prev_key is not None and not prev_key[2] and exp.auto:
                self._fast_rewarm = False
            self._apply_subdev_settings(exp, fps)
            if self._stream is not None and self._stream.is_streaming and self._ae_warmed:
                self._stream.flush_stale()
                self._stream.drain(2, zero_copy=True)

    def _warmup_ae(self, exp: ExposureConfig) -> tuple[int, RawFrame]:
        """Adaptive AE/AWB convergence; flushes stale FIFO buffers in warm mode."""
        assert self._stream is not None
        if self._ae_warmed:
            self._stream.flush_stale()
            frame = self._stream.read_frame()
            return 1, frame

        if self._fast_rewarm:
            self._fast_rewarm = False
            self._stream.drain(2, zero_copy=True)
            frame = self._stream.read_frame()
            frames_read = 3
            if not exp.auto or self.config.fps < 29.5:
                self._apply_subdev_settings(exp, self.config.fps)
                frame = self._stream.drain(2) or frame
                frames_read += 2
            self._ae_warmed = True
            return frames_read, frame

        min_f = max(2, int(exp.min_warmup_frames))
        max_f = max(min_f, int(exp.max_warmup_frames))
        target_f = max(min_f, min(max_f, int(exp.warmup_frames)))

        luma_hist: list[float] = []
        sharp_hist: list[float] = []
        stable_streak = 0
        last_frame: RawFrame | None = None
        frames_read = 0

        # Zero-copy discard early transient frames before evaluating AE/3DNR convergence
        pre_discard = min_f - 1
        for _ in range(pre_discard):
            self._stream.discard_frame()
            frames_read += 1

        for idx in range(pre_discard + 1, max_f + 1):
            last_frame = self._stream.read_frame()
            frames_read = idx
            if not exp.auto and idx >= min_f:
                break
            luma, sharp = evaluate_luma_metrics(
                last_frame.data, last_frame.width, last_frame.height, last_frame.bytesperline
            )
            luma_hist.append(luma)
            sharp_hist.append(sharp)
            # Check 3-frame window stability on both luma (AE) and sharpness (3DNR noise floor)
            # so slow low-light 3A/3DNR ramps finish converging before CDAF begins.
            if len(luma_hist) >= 4:
                luma_win = abs(luma_hist[-1] - luma_hist[-4])
                sharp_win = abs(sharp_hist[-1] - sharp_hist[-4])
                luma_thr = min(exp.ae_stable_delta, max(0.45, luma * 0.03))
                sharp_thr = max(6.0, sharp * 0.08)
                if luma_win <= luma_thr and sharp_win <= sharp_thr:
                    stable_streak += 1
                    if stable_streak >= 2 and idx >= min(target_f, min_f + 3):
                        break
                else:
                    stable_streak = 0

        assert last_frame is not None
        # rkaiq_3A_server initializes vblank on STREAMON; re-applying manual exposure/gain
        # or sub-30fps vblank after STREAMON sticks reliably on RK3576.
        if not exp.auto or self.config.fps < 29.5:
            self._apply_subdev_settings(exp, self.config.fps)
            last_frame = self._stream.drain(3) or last_frame
            frames_read += 3

        self._ae_warmed = True
        return frames_read, last_frame

    # ---- Runtime control methods (callable while open or before capture) ----

    def set_resolution(self, resolution: str | tuple[int, int]) -> tuple[int, int]:
        w, h = parse_resolution(resolution)
        self.config.width = w
        self.config.height = h
        if self.is_open:
            self._ensure_stream_config(w, h, self.config.crop_rect())
        return w, h

    def set_zoom(
        self,
        zoom: float = 1.0,
        center_x: float = 0.5,
        center_y: float = 0.5,
        roi: tuple[float, float, float, float] | None = None,
    ) -> CropRect:
        self.config.zoom = float(zoom)
        self.config.zoom_center_x = float(center_x)
        self.config.zoom_center_y = float(center_y)
        self.config.crop_roi = roi
        self.config = self.config.validated()
        crop = self.config.crop_rect()
        if self.is_open:
            self._ensure_stream_config(self.config.width, self.config.height, crop)
        return crop

    def set_fps(self, fps: float) -> float:
        self.config.fps = max(1.0, min(30.0, float(fps)))
        if self.topology is not None:
            self._apply_subdev_settings(self.config.exposure, self.config.fps)
        return self.config.fps

    def set_exposure(
        self,
        auto: bool = True,
        exposure: int | None = None,
        analogue_gain: int | None = None,
        hflip: bool | None = None,
        vflip: bool | None = None,
    ) -> ExposureConfig:
        self.config.exposure.auto = bool(auto)
        if exposure is not None:
            self.config.exposure.exposure = int(exposure)
        if analogue_gain is not None:
            self.config.exposure.analogue_gain = int(analogue_gain)
        if hflip is not None:
            self.config.exposure.hflip = bool(hflip)
        if vflip is not None:
            self.config.exposure.vflip = bool(vflip)
        self.config.exposure = self.config.exposure.validated()
        if self.topology is not None:
            self._apply_subdev_settings(self.config.exposure, self.config.fps)
        return self.config.exposure

    def set_focus(self, position_or_preset: int | str, settle_ms: int = 45) -> FocusResult:
        """Move VCM to an explicit DAC position (0..1023) or named preset ('infinity', 'mid', 'macro')."""
        t0 = time.monotonic()
        target_pos = resolve_focus_position(position_or_preset)
        if target_pos is None:
            raise ValueError(f"Invalid focus target: {position_or_preset!r}")

        if self._vcm is None:
            raise VCMError("VCM autofocus actuator (0x0c) is not available or not accessible.")

        applied = self._vcm.move(target_pos, settle_ms=max(settle_ms, 45), wait_idle=True)
        luma, sharp = 0.0, 0.0
        if self._stream is not None and self._stream.is_streaming:
            self._stream.flush_stale()
            frame = self._stream.drain(3)
            if frame is not None:
                luma, sharp = evaluate_luma_metrics(
                    frame.data, frame.width, frame.height, frame.bytesperline, roi=self.config.focus.roi
                )

        res = FocusResult(
            mode="manual",
            position=applied,
            sharpness=round(sharp, 2),
            luma_mean=round(luma, 2),
            steps_evaluated=1,
            elapsed_ms=round((time.monotonic() - t0) * 1000.0, 1),
        )
        self._last_focus = res
        return res

    def autofocus(self, focus_cfg: FocusConfig | None = None) -> FocusResult:
        """Run fast two-stage CDAF autofocus on the active stream."""
        if not self.is_open or self._stream is None:
            raise CaptureError("Camera must be open before running autofocus().")
        if self._vcm is None:
            raise VCMError("VCM autofocus actuator (0x0c) is not available or not accessible.")

        cfg = (focus_cfg or self.config.focus).validated()
        if not self._ae_warmed:
            self._warmup_ae(self.config.exposure)

        # Temporarily run at 30fps during CDAF for lowest latency, then restore target vblank
        restore_vblank = self.config.fps < 29.5 and self.topology is not None
        if restore_vblank and self.topology is not None:
            try:
                set_subdev_ctrl(self.topology.subdev_device, V4L2_CID_VBLANK, IMX415_BASE_VBLANK)
            except V4L2Error:
                restore_vblank = False

        try:
            res = run_cdaf_autofocus(
                self._vcm,
                self._stream.read_frame,
                cfg,
                discard_frame=self._stream.discard_frame,
                flush_stale=self._stream.flush_stale,
            )
        finally:
            if restore_vblank and self.topology is not None:
                try:
                    set_subdev_ctrl(
                        self.topology.subdev_device,
                        V4L2_CID_VBLANK,
                        fps_to_vblank(self.config.fps),
                    )
                except V4L2Error:
                    pass

        self._last_focus = res
        return res

    # ---- Capture & Recording ----

    @staticmethod
    def compute_preview_dimensions(
        width: int,
        height: int,
        rotation: Rotation,
        max_edge: int = 1280,
    ) -> tuple[int, int] | None:
        """Compute post-rotation aspect-preserving preview dimensions aligned to ISP_STEP.

        The encoder applies `target_width`/`target_height` in post-rotation coordinates,
        so 3840x2160 rotated 90 deg scales to 720x1280.
        Returns None when the post-rotation frame already fits within `max_edge`.
        """
        eff_max = max(320, int(max_edge))
        out_w = width if rotation in (0, 180) else height
        out_h = height if rotation in (0, 180) else width
        longest = max(out_w, out_h)
        if longest <= eff_max:
            return None
        scale = eff_max / float(longest)
        tw = max(64, align_nearest(int(round(out_w * scale)), ISP_STEP))
        th = max(64, align_nearest(int(round(out_h * scale)), ISP_STEP))
        return tw, th

    @staticmethod
    def _encode_inline_preview(
        frame: RawFrame,
        rotation: Rotation,
        max_width: int = 1280,
        quality: int = 78,
    ) -> bytes:
        """Generate a downscaled JPEG preview from the live NV12 frame for LLM agents."""
        dims = IMX415Camera.compute_preview_dimensions(
            frame.width, frame.height, rotation=rotation, max_edge=max_width
        )
        tw, th = dims if dims is not None else (None, None)
        return encode_nv12_frame(
            nv12_data=frame.data,
            width=frame.width,
            height=frame.height,
            bytesperline=frame.bytesperline,
            output_format="jpeg",
            jpeg_quality=quality,
            rotation=rotation,
            output_path=None,
            target_width=tw,
            target_height=th,
        )

    def snap(
        self,
        output_path: str | Path | None = None,
        *,
        image_format: ImageFormat | None = None,
        jpeg_quality: int | None = None,
        rotation: Rotation | None = None,
        focus_mode: str | None = None,
        focus_pos: int | str | None = None,
        include_base64: bool = False,
        max_inline_bytes: int | None = None,
        inline_max_width: int = 1280,
        close_after: bool = False,
    ) -> CaptureResult:
        """Capture a single frame on an already-open session (or auto-open/close if `close_after=True`)."""
        t0 = time.monotonic()
        self.config = self.config.validated()
        opened_here = False
        if not self.is_open:
            self.open()
            opened_here = True

        try:
            assert self._stream is not None and self.topology is not None
            crop = self.config.crop_rect()
            self._ensure_stream_config(self.config.width, self.config.height, crop)
            self._ensure_subdev_settings(self.config.exposure, self.config.fps)

            warmup_frames, frame = self._warmup_ae(self.config.exposure)

            eff_focus_mode = focus_mode if focus_mode is not None else self.config.focus.mode
            resolved_pos = resolve_focus_position(focus_pos)
            if resolved_pos is None and eff_focus_mode == "manual":
                resolved_pos = self.config.focus.resolve_position()
            focus_result: FocusResult | None = self._last_focus

            if self._vcm is None:
                if resolved_pos is not None or eff_focus_mode == "manual":
                    raise VCMError("VCM autofocus actuator (0x0c) is not available or not accessible.")
                if eff_focus_mode == "auto":
                    focus_result = FocusResult(
                        mode="unavailable",
                        position=0,
                        sharpness=0.0,
                        luma_mean=0.0,
                        steps_evaluated=0,
                        elapsed_ms=0.0,
                    )
            else:
                if resolved_pos is not None:
                    focus_result = self.set_focus(resolved_pos)
                    self._stream.flush_stale()
                    frame = self._stream.read_frame()
                elif eff_focus_mode == "auto":
                    focus_result = self.autofocus(self.config.focus)
                    self._stream.flush_stale()
                    frame = self._stream.read_frame()
                elif eff_focus_mode == "keep" and self._last_focus is not None:
                    # Return lightweight summary rather than repeating historical sweep_curve
                    focus_result = FocusResult(
                        mode="keep",
                        position=self._last_focus.position,
                        sharpness=self._last_focus.sharpness,
                        luma_mean=self._last_focus.luma_mean,
                        steps_evaluated=0,
                        elapsed_ms=0.0,
                        sweep_curve=[],
                    )
                elif eff_focus_mode == "off":
                    self._vcm.power_down()
                    focus_result = None
                    self._last_focus = None

            luma, sharp = evaluate_luma_metrics(
                frame.data, frame.width, frame.height, frame.bytesperline, roi=self.config.focus.roi
            )

            fmt = image_format or self.config.image_format
            qual = jpeg_quality if jpeg_quality is not None else self.config.jpeg_quality
            rot = rotation if rotation is not None else self.config.rotation

            encoded = encode_nv12_frame(
                nv12_data=frame.data,
                width=frame.width,
                height=frame.height,
                bytesperline=frame.bytesperline,
                output_format=fmt,
                jpeg_quality=qual,
                rotation=rot,
                output_path=output_path,
            )

            inline_bytes: bytes | None = None
            inline_mode: str | None = None
            inline_mime: str | None = None
            if include_base64:
                if max_inline_bytes is not None and max_inline_bytes <= 0:
                    inline_bytes = None
                    inline_mode = "omitted_too_large"
                    inline_mime = None
                elif max_inline_bytes is None or len(encoded) <= max_inline_bytes:
                    inline_bytes = encoded
                    inline_mode = "full"
                    inline_mime = "image/png" if fmt == "png" else "image/jpeg"
                else:
                    # Generate a context-safe downscaled JPEG preview for multimodal agents;
                    # step quality down if a high-detail scene slightly exceeds max_inline_bytes.
                    preview_dims = self.compute_preview_dimensions(
                        frame.width, frame.height, rotation=rot, max_edge=inline_max_width
                    )
                    qualities: tuple[int, ...] = (78, 60, 45)
                    if preview_dims is None and fmt in ("jpeg", "jpg"):
                        qualities = tuple(q for q in qualities if q < qual)
                    preview_fit: bytes | None = None
                    for q in qualities:
                        candidate = self._encode_inline_preview(
                            frame, rotation=rot, max_width=inline_max_width, quality=q
                        )
                        if len(candidate) <= max_inline_bytes:
                            preview_fit = candidate
                            break
                    if preview_fit is not None:
                        inline_bytes = preview_fit
                        inline_mode = "preview_downscaled"
                        inline_mime = "image/jpeg"
                    else:
                        inline_bytes = None
                        inline_mode = "omitted_too_large"
                        inline_mime = None

            sensor_id = self.topology.sensor_i2c_id
            should_close = close_after or opened_here
            if should_close:
                self.close()
                vcm_pd = self._last_vcm_powered_down
                # Give kernel runtime PM a brief moment to report 'suspended'
                time.sleep(0.08)
            else:
                vcm_pd = (
                    bool(self._vcm.powered_down)
                    if self._vcm is not None
                    else (self.topology.vcm_addr is None)
                )

            pm_state = read_sensor_runtime_status(sensor_id)
            elapsed_ms = (time.monotonic() - t0) * 1000.0

            b64 = base64.b64encode(inline_bytes).decode("ascii") if inline_bytes is not None else None
            return CaptureResult(
                path=str(Path(output_path).resolve()) if output_path is not None else None,
                width=frame.width if rot in (0, 180) else frame.height,
                height=frame.height if rot in (0, 180) else frame.width,
                image_format="jpeg" if fmt == "jpg" else fmt,
                size_bytes=len(encoded),
                zoom=self.config.zoom,
                crop_rect=crop.as_dict(),
                focus=focus_result.as_dict() if focus_result is not None else None,
                luma_mean=round(luma, 2),
                sharpness=round(sharp, 2),
                ae_warmup_frames=warmup_frames,
                capture_ms=round(elapsed_ms, 1),
                sensor_power_after=pm_state,
                vcm_powered_down=vcm_pd,
                timestamp=time.time(),
                frame_sequence=frame.sequence,
                frame_timestamp_sec=round(frame.timestamp_sec, 6),
                base64_data=b64,
                inline_image_mode=inline_mode,
                inline_image_mime=inline_mime,
                inline_image_bytes=(len(inline_bytes) if inline_bytes is not None else 0)
                if inline_mode is not None
                else None,
            )
        except BaseException:
            if opened_here or close_after:
                self.close()
            raise

    def capture_burst(
        self,
        output_dir: str | Path,
        count: int = 3,
        interval_ms: int = 200,
        prefix: str = "burst",
        close_after: bool = True,
    ) -> list[CaptureResult]:
        """Capture `count` rapid fresh frames in a single warm session, then power down cleanly."""
        self.config = self.config.validated()
        out_dir = Path(output_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        ext = "jpg" if self.config.image_format in ("jpeg", "jpg") else self.config.image_format
        results: list[CaptureResult] = []
        n_frames = max(1, int(count))

        opened_here = not self.is_open
        if opened_here:
            self.open()
        try:
            for idx in range(n_frames):
                out_path = out_dir / f"{prefix}_{idx:03d}.{ext}"
                # Focus only on the first shot of the burst, then keep locked for speed
                fmode = self.config.focus.mode if idx == 0 else "keep"
                res = self.snap(out_path, focus_mode=fmode, close_after=False)
                results.append(res)
                if idx + 1 < n_frames and interval_ms > 0:
                    time.sleep(interval_ms / 1000.0)
        finally:
            if close_after or opened_here:
                self.close()
                time.sleep(0.08)
                if self.topology is not None and results:
                    pm = read_sensor_runtime_status(self.topology.sensor_i2c_id)
                    results[-1].sensor_power_after = pm
                    results[-1].vcm_powered_down = self._last_vcm_powered_down
        return results

    def record_video(
        self,
        output_path: str | Path,
        duration_sec: float = 5.0,
        codec: VideoCodec = "h264",
        bitrate_kbps: int = 8000,
    ) -> VideoResult:
        """Optionally run AF first, then record hardware H.264/H.265 MP4 and power down cleanly."""
        t0 = time.monotonic()
        self.config = self.config.validated()
        topology = discover_camera(
            video_device=self.config.video_device,
            subdev_device=self.config.subdev_device,
            i2c_bus=self.config.i2c_bus,
            vcm_addr=self.config.vcm_addr,
        )
        self.topology = topology
        crop = self.config.crop_rect()
        focus_result: FocusResult | None = None

        if self.is_open:
            self.close()

        lock = CameraLock(timeout_sec=self.config.lock_timeout_sec)
        lock.acquire()
        vcm: DW9714VCM | None = None
        vcm_pd = topology.vcm_addr is None
        try:
            self._apply_subdev_settings(self.config.exposure, self.config.fps)

            if topology.vcm_addr is not None and topology.vcm_accessible:
                vcm = DW9714VCM(
                    bus=topology.i2c_bus,
                    addr=topology.vcm_addr,
                    slew_code=self.config.focus.slew_code,
                    power_down_on_close=True,
                ).open()

                manual_pos = self.config.focus.resolve_position()
                if self.config.focus.mode == "auto":
                    # Quick pre-focus via V4L2 stream, then release V4L2 before GStreamer opens it
                    pre = V4L2MplaneStream(topology.video_device, buffer_count=3)
                    try:
                        pre.open()
                        pre.set_crop(crop)
                        pre.configure(min(1280, self.config.width), min(720, self.config.height))
                        pre.start()
                        pre.drain(8, zero_copy=True)
                        focus_result = run_cdaf_autofocus(
                            vcm,
                            pre.read_frame,
                            self.config.focus,
                            discard_frame=pre.discard_frame,
                            flush_stale=pre.flush_stale,
                        )
                    finally:
                        pre.close()
                elif self.config.focus.mode == "manual" and manual_pos is not None:
                    pos = vcm.move(manual_pos, settle_ms=45, wait_idle=True)
                    focus_result = FocusResult(
                        mode="manual", position=pos, sharpness=0.0, luma_mean=0.0, steps_evaluated=1, elapsed_ms=45.0
                    )
                elif self.config.focus.mode == "off":
                    vcm.power_down()
            elif self.config.focus.mode == "manual" and self.config.focus.resolve_position() is not None:
                raise VCMError("VCM autofocus actuator (0x0c) is not available or not accessible.")

            size_bytes = record_hardware_video(
                video_device=topology.video_device,
                output_path=output_path,
                width=self.config.width,
                height=self.config.height,
                fps=self.config.fps,
                duration_sec=duration_sec,
                codec=codec,
                bitrate_kbps=bitrate_kbps,
                rotation=self.config.rotation,
                crop=crop,
            )
        finally:
            try:
                if vcm is not None:
                    vcm.close()
                    vcm_pd = bool(vcm.powered_down)
            finally:
                lock.release()

        time.sleep(0.1)
        pm_state = read_sensor_runtime_status(topology.sensor_i2c_id)
        mp4_meta = probe_mp4_info(output_path) if Path(output_path).exists() else {}
        return VideoResult(
            path=str(Path(output_path).resolve()),
            width=self.config.width if self.config.rotation in (0, 180) else self.config.height,
            height=self.config.height if self.config.rotation in (0, 180) else self.config.width,
            fps=self.config.fps,
            duration_sec=float(duration_sec),
            codec=codec,
            size_bytes=size_bytes,
            zoom=self.config.zoom,
            crop_rect=crop.as_dict(),
            focus=focus_result.as_dict() if focus_result is not None else None,
            sensor_power_after=pm_state,
            vcm_powered_down=vcm_pd,
            elapsed_ms=round((time.monotonic() - t0) * 1000.0, 1),
            actual_fps=mp4_meta.get("fps"),
            actual_duration_sec=mp4_meta.get("duration_sec"),
        )

    @classmethod
    def quick_capture(
        cls,
        output_path: str | Path | None = None,
        config: CameraConfig | None = None,
        include_base64: bool = False,
    ) -> CaptureResult:
        """One-shot smartphone-style capture: wake -> AE/AF -> snap -> instant power-down."""
        cam = cls(config=config)
        return cam.snap(output_path=output_path, include_base64=include_base64, close_after=True)

    @staticmethod
    def hardware_status(
        video_device: str | None = None,
        subdev_device: str | None = None,
        i2c_bus: int | None = None,
        vcm_addr: int = 0x0C,
    ) -> dict[str, Any]:
        """Non-intrusively inspect hardware topology, PM state, VCM presence, and sensor controls."""
        topo = discover_camera(
            video_device=video_device,
            subdev_device=subdev_device,
            i2c_bus=i2c_bus,
            vcm_addr=vcm_addr,
        )
        ctrls: dict[str, Any] = {}
        try:
            vblank = get_subdev_ctrl(topo.subdev_device, V4L2_CID_VBLANK)
            ctrls = {
                "exposure": get_subdev_ctrl(topo.subdev_device, V4L2_CID_EXPOSURE),
                "analogue_gain": get_subdev_ctrl(topo.subdev_device, V4L2_CID_ANALOGUE_GAIN),
                "hflip": bool(get_subdev_ctrl(topo.subdev_device, V4L2_CID_HFLIP)),
                "vflip": bool(get_subdev_ctrl(topo.subdev_device, V4L2_CID_VFLIP)),
                "vertical_blanking": vblank,
                "estimated_fps": vblank_to_fps(vblank),
            }
        except Exception as exc:
            ctrls = {"error": str(exc)}

        vcm_state: dict[str, Any] | None = None
        if topo.vcm_addr is not None and topo.vcm_accessible:
            try:
                vcm = DW9714VCM(bus=topo.i2c_bus, addr=topo.vcm_addr, power_down_on_close=False).open()
                try:
                    st = vcm.read_state()
                    marker = read_vcm_power_marker(topo.i2c_bus, topo.vcm_addr)
                    inferred_pd = infer_vcm_powered_down(
                        st,
                        marker=marker,
                        sensor_suspended=(topo.runtime_status == "suspended"),
                    )
                    vcm_state = {
                        "position": st.position,
                        "power_down": inferred_pd,
                        "raw_pd_bit": st.power_down,
                        "moving": st.moving,
                        "slew_code": st.slew_code,
                        "coil_state": "powered_down" if inferred_pd else "energized",
                    }
                finally:
                    vcm.close()
            except Exception as exc:
                vcm_state = {"error": str(exc)}

        vcm_idle_ok = (topo.vcm_addr is None) or (
            isinstance(vcm_state, dict) and bool(vcm_state.get("power_down", False))
        )
        return {
            "topology": topo.as_dict(),
            "sensor_bounds": {"width": SENSOR_MAX_WIDTH, "height": SENSOR_MAX_HEIGHT},
            "controls": ctrls,
            "vcm_state": vcm_state,
            "low_power_idle": topo.runtime_status == "suspended" and vcm_idle_ok,
        }

    @staticmethod
    def force_power_off(i2c_bus: int | None = None, vcm_addr: int = 0x0C) -> dict[str, Any]:
        """Unconditionally send VCM PD=1 (`[0x80, 0x00]`), verify hardware readback, and report PM."""
        topo = discover_camera(i2c_bus=i2c_bus, vcm_addr=vcm_addr)
        pm = read_sensor_runtime_status(topo.sensor_i2c_id)
        vcm_pd = topo.vcm_addr is None
        vcm_state: dict[str, Any] | None = None
        if topo.vcm_addr is not None and topo.vcm_accessible:
            with DW9714VCM(bus=topo.i2c_bus, addr=topo.vcm_addr, power_down_on_close=False) as vcm:
                write_ok = vcm.power_down()
                st = vcm.read_state()
                pm = read_sensor_runtime_status(topo.sensor_i2c_id)
                inferred_pd = infer_vcm_powered_down(
                    st,
                    marker=True if write_ok else False,
                    sensor_suspended=(pm == "suspended"),
                )
                vcm_pd = bool(write_ok and inferred_pd)
                vcm_state = {
                    "position": st.position,
                    "power_down": inferred_pd,
                    "raw_pd_bit": st.power_down,
                    "moving": st.moving,
                    "slew_code": st.slew_code,
                    "coil_state": "powered_down" if inferred_pd else "energized",
                }
        return {
            "vcm_powered_down": vcm_pd,
            "vcm_state": vcm_state,
            "sensor_runtime_status": pm,
            "low_power_idle": pm == "suspended" and vcm_pd,
        }

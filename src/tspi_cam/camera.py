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
    FOCUS_PRESETS,
    FocusConfig,
    FocusResult,
    ImageFormat,
    Rotation,
    SENSOR_MAX_HEIGHT,
    SENSOR_MAX_WIDTH,
    VideoCodec,
    VideoResult,
    fps_to_vblank,
    parse_resolution,
    vblank_to_fps,
)
from .discovery import CameraTopology, discover_camera, read_sensor_runtime_status
from .encoder import encode_nv12_frame, record_hardware_video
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
from .vcm import DW9714VCM


class IMX415Camera:
    """On-demand IMX415 MIPI-CSI + DW9714 VCM autofocus camera controller.

    Lifecycle guarantee:
      - In stateful mode (`with IMX415Camera() as cam:`): opens hardware once for
        rapid multi-shot captures, and guarantees V4L2 close (`suspended`) + VCM
        power-down (`PD=1`) on exit or exception.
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
        self._active_crop: CropRect | None = None
        self._active_size: tuple[int, int] | None = None
        self._ae_warmed: bool = False
        self._last_focus: FocusResult | None = None

    @property
    def is_open(self) -> bool:
        return self._stream is not None and self._stream.is_open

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

            self._start_stream(self.config.width, self.config.height, self.config.crop_rect())
            return self
        except Exception:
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
                    self._ae_warmed = False
        finally:
            try:
                if self._vcm is not None:
                    try:
                        self._vcm.close()
                    finally:
                        self._vcm = None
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
        if self._stream is not None:
            self._stream.close()
            self._stream = None

        stream = V4L2MplaneStream(self.topology.video_device, buffer_count=4)
        stream.open()
        applied_crop = stream.set_crop(crop)
        actual_w, actual_h = stream.configure(width, height)
        stream.start()
        self._stream = stream
        self._active_crop = applied_crop
        self._active_size = (actual_w, actual_h)
        self._ae_warmed = False

    def _ensure_stream_config(self, width: int, height: int, crop: CropRect) -> None:
        """Reconfigure ISP crop/resolution cleanly only if changed."""
        if (
            self._stream is None
            or not self._stream.is_streaming
            or self._active_size != (width, height)
            or self._active_crop != crop
        ):
            self._start_stream(width, height, crop)

    def _apply_subdev_settings(self, exp: ExposureConfig, fps: float) -> None:
        assert self.topology is not None
        subdev = self.topology.subdev_device
        try:
            set_subdev_ctrl(subdev, V4L2_CID_HFLIP, 1 if exp.hflip else 0)
            set_subdev_ctrl(subdev, V4L2_CID_VFLIP, 1 if exp.vflip else 0)
            if fps < 29.5:
                set_subdev_ctrl(subdev, V4L2_CID_VBLANK, fps_to_vblank(fps))
            else:
                set_subdev_ctrl(subdev, V4L2_CID_VBLANK, 58)
            if not exp.auto:
                if exp.exposure is not None:
                    set_subdev_ctrl(subdev, V4L2_CID_EXPOSURE, max(4, min(2242, int(exp.exposure))))
                if exp.analogue_gain is not None:
                    set_subdev_ctrl(subdev, V4L2_CID_ANALOGUE_GAIN, max(0, min(240, int(exp.analogue_gain))))
        except V4L2Error:
            # Non-fatal if a specific control is momentarily locked by 3A
            pass

    def _warmup_ae(self, exp: ExposureConfig) -> tuple[int, RawFrame]:
        """Adaptive AE/AWB convergence: drains frames until brightness stabilizes."""
        assert self._stream is not None
        if self._ae_warmed:
            frame = self._stream.read_frame()
            return 1, frame

        min_f = max(2, int(exp.min_warmup_frames))
        max_f = max(min_f, int(exp.max_warmup_frames))
        target_f = max(min_f, min(max_f, int(exp.warmup_frames)))

        prev_luma: float | None = None
        stable_streak = 0
        last_frame: RawFrame | None = None
        frames_read = 0

        for idx in range(1, max_f + 1):
            last_frame = self._stream.read_frame()
            frames_read = idx
            if not exp.auto and idx >= min_f:
                break
            if idx >= min_f:
                luma, _ = evaluate_luma_metrics(
                    last_frame.data, last_frame.width, last_frame.height, last_frame.bytesperline
                )
                if prev_luma is not None and abs(luma - prev_luma) <= exp.ae_stable_delta:
                    stable_streak += 1
                    if stable_streak >= 2 and idx >= min(target_f, min_f + 2):
                        break
                else:
                    stable_streak = 0
                prev_luma = luma

        assert last_frame is not None
        # Re-apply manual exposure/gain/vblank after stream start if manual mode requested
        if not exp.auto:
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
        if self.topology is not None:
            self._apply_subdev_settings(self.config.exposure, self.config.fps)
        return self.config.exposure

    def set_focus(self, position_or_preset: int | str, settle_ms: int = 60) -> FocusResult:
        """Move VCM to an explicit DAC position (0..1023) or named preset ('infinity', 'mid', 'macro')."""
        t0 = time.monotonic()
        if isinstance(position_or_preset, str):
            key = position_or_preset.strip().lower()
            if key in FOCUS_PRESETS:
                target_pos = FOCUS_PRESETS[key]
            else:
                target_pos = int(key)
        else:
            target_pos = int(position_or_preset)

        if self._vcm is None:
            raise VCMError("VCM autofocus actuator (0x0c) is not available or not accessible.")

        applied = self._vcm.move(target_pos, settle_ms=max(settle_ms, 80))
        luma, sharp = 0.0, 0.0
        if self._stream is not None and self._stream.is_streaming:
            frame = self._stream.drain(6)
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

        cfg = focus_cfg or self.config.focus
        if not self._ae_warmed:
            self._warmup_ae(self.config.exposure)

        res = run_cdaf_autofocus(self._vcm, self._stream.read_frame, cfg)
        self._last_focus = res
        return res

    # ---- Capture & Recording ----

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
        close_after: bool = False,
    ) -> CaptureResult:
        """Capture a single frame on an already-open session (or auto-open/close if `close_after=True`)."""
        t0 = time.monotonic()
        opened_here = False
        if not self.is_open:
            self.open()
            opened_here = True

        try:
            assert self._stream is not None and self.topology is not None
            crop = self.config.crop_rect()
            self._ensure_stream_config(self.config.width, self.config.height, crop)

            warmup_frames, frame = self._warmup_ae(self.config.exposure)

            eff_focus_mode = focus_mode if focus_mode is not None else self.config.focus.mode
            focus_result: FocusResult | None = self._last_focus

            if self._vcm is not None:
                if focus_pos is not None:
                    focus_result = self.set_focus(focus_pos)
                    frame = self._stream.read_frame()
                elif eff_focus_mode == "manual" and self.config.focus.position is not None:
                    focus_result = self.set_focus(self.config.focus.position)
                    frame = self._stream.read_frame()
                elif eff_focus_mode == "auto":
                    focus_result = self.autofocus(self.config.focus)
                    frame = self._stream.read_frame()
                elif eff_focus_mode == "off":
                    self._vcm.power_down()
                    focus_result = None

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

            sensor_id = self.topology.sensor_i2c_id
            should_close = close_after or opened_here
            vcm_pd = False
            if should_close:
                self.close()
                vcm_pd = True
                # Give kernel runtime PM a brief moment to report 'suspended'
                time.sleep(0.08)

            pm_state = read_sensor_runtime_status(sensor_id)
            elapsed_ms = (time.monotonic() - t0) * 1000.0

            b64 = base64.b64encode(encoded).decode("ascii") if include_base64 else None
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
                base64_data=b64,
            )
        except Exception:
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
        """Capture `count` rapid frames in a single warm session, then power down cleanly."""
        out_dir = Path(output_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        ext = "jpg" if self.config.image_format in ("jpeg", "jpg") else self.config.image_format
        results: list[CaptureResult] = []

        opened_here = not self.is_open
        if opened_here:
            self.open()
        try:
            for idx in range(max(1, int(count))):
                out_path = out_dir / f"{prefix}_{idx:03d}.{ext}"
                # Focus only on the first shot of the burst, then keep locked for speed
                fmode = self.config.focus.mode if idx == 0 else "keep"
                res = self.snap(out_path, focus_mode=fmode, close_after=False)
                results.append(res)
                if idx + 1 < count and interval_ms > 0:
                    time.sleep(interval_ms / 1000.0)
        finally:
            if close_after or opened_here:
                self.close()
                time.sleep(0.08)
                if self.topology is not None and results:
                    pm = read_sensor_runtime_status(self.topology.sensor_i2c_id)
                    results[-1].sensor_power_after = pm
                    results[-1].vcm_powered_down = True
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

        was_open = self.is_open
        if was_open:
            self.close()

        lock = CameraLock(timeout_sec=self.config.lock_timeout_sec)
        lock.acquire()
        vcm: DW9714VCM | None = None
        try:
            self._apply_subdev_settings(self.config.exposure, self.config.fps)

            if topology.vcm_addr is not None and topology.vcm_accessible:
                vcm = DW9714VCM(
                    bus=topology.i2c_bus,
                    addr=topology.vcm_addr,
                    slew_code=self.config.focus.slew_code,
                    power_down_on_close=True,
                ).open()

                if self.config.focus.mode == "auto":
                    # Quick pre-focus via V4L2 stream, then release V4L2 before GStreamer opens it
                    pre = V4L2MplaneStream(topology.video_device, buffer_count=3)
                    try:
                        pre.open()
                        pre.set_crop(crop)
                        pre.configure(min(1280, self.config.width), min(720, self.config.height))
                        pre.start()
                        pre.drain(8)
                        focus_result = run_cdaf_autofocus(vcm, pre.read_frame, self.config.focus)
                    finally:
                        pre.close()
                elif self.config.focus.mode == "manual" and self.config.focus.position is not None:
                    pos = vcm.move(self.config.focus.position, settle_ms=60)
                    focus_result = FocusResult(
                        mode="manual", position=pos, sharpness=0.0, luma_mean=0.0, steps_evaluated=1, elapsed_ms=60.0
                    )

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
            if vcm is not None:
                vcm.close()
            lock.release()

        time.sleep(0.1)
        pm_state = read_sensor_runtime_status(topology.sensor_i2c_id)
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
            vcm_powered_down=True,
            elapsed_ms=round((time.monotonic() - t0) * 1000.0, 1),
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
                    vcm_state = {
                        "position": st.position,
                        "power_down": st.power_down,
                        "moving": st.moving,
                        "slew_code": st.slew_code,
                    }
                finally:
                    vcm.close()
            except Exception as exc:
                vcm_state = {"error": str(exc)}

        return {
            "topology": topo.as_dict(),
            "sensor_bounds": {"width": SENSOR_MAX_WIDTH, "height": SENSOR_MAX_HEIGHT},
            "controls": ctrls,
            "vcm_state": vcm_state,
            "low_power_idle": topo.runtime_status == "suspended",
        }

    @staticmethod
    def force_power_off(i2c_bus: int | None = None, vcm_addr: int = 0x0C) -> dict[str, Any]:
        """Ensure VCM coil is powered down (PD=1) and verify sensor runtime_status."""
        topo = discover_camera(i2c_bus=i2c_bus, vcm_addr=vcm_addr)
        vcm_pd = False
        if topo.vcm_addr is not None and topo.vcm_accessible:
            with DW9714VCM(bus=topo.i2c_bus, addr=topo.vcm_addr, power_down_on_close=True) as vcm:
                vcm.power_down()
                vcm_pd = True
        pm = read_sensor_runtime_status(topo.sensor_i2c_id)
        return {
            "vcm_powered_down": vcm_pd,
            "sensor_runtime_status": pm,
            "low_power_idle": pm == "suspended",
        }

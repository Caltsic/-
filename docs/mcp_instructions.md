# `tspi_cam` MCP Usage Guide (TaishanPi RK3576 IMX415)

On-demand low-power 8MP autofocus camera (`/dev/video42` + DW9714 VCM `i2c-5@0x0c`).

## Fast Best Practices
1. **Zero idle power is automatic**: `camera_capture` (default `keep_warm=false`), `camera_burst`, and `camera_record_video` immediately suspend IMX415 (`sensor_power_after="suspended"`) and cut VCM coil current (`vcm_powered_down=true`). Do **not** waste extra turns calling `camera_status` or `camera_power_off` when those fields already confirm sleep.
2. **Viewing images with minimal latency/tokens**:
   - **Clients that natively display MCP `image` blocks (e.g. Codex)**: keep `return_image=true` (default; sends a crisp `<=128 KiB` preview inline while full resolution is saved to `path`).
   - **Clients that offload MCP `image` blocks to disk without attaching pixels (e.g. Antigravity CLI `agy`)**: pass `return_image=false` to `camera_capture` and immediately call `read_file` on the returned `path`.
3. **Orientation / rotation**: If an image appears sideways or upside-down, pass `rotation: 90 | 180 | 270` (clockwise) directly to `camera_capture`, `camera_burst`, or `camera_record_video` (or persist a default with `tspi-cam config --rotation <deg>`). Never write Python/PIL/cv2/gcc scripts to rotate frames.
4. **Intermittent vs continuous multi-step calls**:
   - **Single shot**: pass `focus_mode="auto"` or `focus_pos` (`0..1023` or `"infinity"|"far"|"mid"|"near"|"macro"`) directly to `camera_capture` (`keep_warm=false`). Do **not** call `camera_focus` separately first.
   - **Multi-step inspection** (e.g. wide -> 2x zoom -> refocus, or `camera_focus` -> `camera_capture`): pass `keep_warm=true` on intermediate calls (and `focus_mode="keep"` when keeping focus), then `keep_warm=false` on the final call. `tspi-cam mcp` manages an in-process warm session (or uses `tspi-cam-daemon` if running) and auto-sleeps after 15s idle or on process exit.

## Tool Quick Reference
- `camera_capture`: `{output_path?, resolution="1080p"|"4k"|"2k"|"720p"|"480p"|"WxH", zoom=1.0..8.0, zoom_center_x=0.5, zoom_center_y=0.5, crop_roi=[x,y,w,h], focus_mode="auto"|"manual"|"keep"|"off", focus_pos?, focus_roi?, rotation=0|90|180|270, hflip=false, vflip=false, image_format="jpeg"|"png", jpeg_quality=90, return_image=true, max_inline_bytes=131072, inline_max_width=1280, keep_warm=false, include_focus_curve=false}`
- `camera_focus`: `{mode="auto"|"manual", focus_pos?, focus_roi?, resolution="720p", keep_warm=false, include_focus_curve=false}`
- `camera_burst`: `{output_dir?, count=3, interval_ms=200, prefix="burst", resolution="1080p", zoom=1.0, focus_mode="auto", focus_pos?, rotation?, image_format="jpeg", keep_warm=false}`
- `camera_record_video`: `{output_path (required), duration_sec=5.0, resolution="1080p", fps=30, zoom=1.0, codec="h264"|"h265", bitrate_kbps=8000, focus_mode="auto", focus_pos?, rotation?}`
- `camera_status`: `{}` — non-waking hardware/PM/VCM/warm-session check (`vcm_state.power_down=true` confirms zero coil current).
- `camera_power_off`: `{}` — immediately closes any warm session, suspends IMX415, and sends VCM `PD=1`.

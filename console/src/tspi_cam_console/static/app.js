/* TSPI·IMX415 Optical Console — Frontend Controller (Zero External Dependencies) */
(() => {
  "use strict";

  const state = {
    resolution: "1080p",
    zoom: 1.0,
    centerX: 0.5,
    centerY: 0.5,
    rotation: 0,
    hflip: false,
    vflip: false,
    focusMode: "auto",
    focusPos: 0,
    focusRoi: [0.25, 0.25, 0.5, 0.5],
    autoExposure: true,
    exposure: 800,
    gain: 40,
    imageFormat: "jpeg",
    jpegQuality: 90,
    fps: 30,
    durationSec: 3,
    codec: "h264",
    clickMode: "zoom", // "zoom" | "focus"
    previewActive: false,
    previewStartingUntil: 0,
    busy: false,
    pollTimer: null,
    token: sessionStorage.getItem("tspi_console_token") || "",
    lastPayload: null,
  };

  const $ = (id) => document.getElementById(id);

  function fmtBytes(n) {
    if (n == null) return "--";
    if (n < 1024) return `${n} B`;
    if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
    return `${(n / (1024 * 1024)).toFixed(2)} MB`;
  }

  function withTokenUrl(url) {
    if (!state.token) return url;
    const sep = url.includes("?") ? "&" : "?";
    return `${url}${sep}token=${encodeURIComponent(state.token)}`;
  }

  function showToast(msg, kind = "ok") {
    const el = $("toast");
    el.textContent = msg;
    el.className = `toast ${kind}`;
    el.hidden = false;
    clearTimeout(showToast._t);
    showToast._t = setTimeout(() => {
      el.hidden = true;
    }, 4500);
  }

  function setBusy(flag, text = "处理中...") {
    state.busy = flag;
    $("vf-busy").hidden = !flag;
    $("vf-busy-text").textContent = text;
    for (const id of ["btn-snap", "btn-preview", "btn-af", "btn-burst", "btn-video", "btn-power-off"]) {
      $(id).disabled = flag;
    }
  }

  async function api(method, path, body = null) {
    const headers = {};
    if (state.token) {
      headers["Authorization"] = `Bearer ${state.token}`;
    }
    if (body !== null) {
      headers["Content-Type"] = "application/json";
    }
    const resp = await fetch(path, {
      method,
      headers,
      body: body !== null ? JSON.stringify(body) : undefined,
    });
    if (resp.status === 401) {
      $("token-modal").hidden = false;
      throw new Error("需要访问令牌（401 Unauthorized）");
    }
    const data = await resp.json().catch(() => ({ ok: false, error: `HTTP ${resp.status}` }));
    if (!resp.ok || !data.ok) {
      throw new Error(data.error || `请求失败 (HTTP ${resp.status})`);
    }
    return data.result;
  }

  function collectParams(forPreview = false) {
    const params = {
      resolution: forPreview && (state.resolution === "4k" || state.resolution === "2k") ? "720p" : state.resolution,
      zoom: Number(state.zoom),
      zoom_center_x: Number(state.centerX),
      zoom_center_y: Number(state.centerY),
      rotation: Number(state.rotation),
      hflip: Boolean(state.hflip),
      vflip: Boolean(state.vflip),
      focus_mode: state.focusMode,
      focus_roi: state.focusRoi,
      auto_exposure: Boolean(state.autoExposure),
      image_format: forPreview ? "jpeg" : state.imageFormat,
      jpeg_quality: forPreview ? Math.min(82, Number(state.jpegQuality)) : Number(state.jpegQuality),
      fps: Number(state.fps),
    };
    if (state.focusMode === "manual") {
      params.focus_pos = Number(state.focusPos);
    }
    if (!state.autoExposure) {
      params.exposure = Number(state.exposure);
      params.analogue_gain = Number(state.gain);
    }
    return params;
  }

  function updateLosslessBadge() {
    const tag = $("lossless-tag");
    const is1080OrLower = ["1080p", "720p", "480p"].includes(state.resolution);
    const maxLossless = state.resolution === "720p" ? 3.0 : state.resolution === "480p" ? 4.5 : 2.0;
    if (state.zoom === 1.0) {
      tag.textContent = "全幅视场 105°";
      tag.className = "lossless-tag";
    } else if (is1080OrLower && state.zoom <= maxLossless) {
      tag.textContent = `4K 无损裁剪 ${state.zoom.toFixed(1)}x`;
      tag.className = "lossless-tag";
    } else {
      tag.textContent = `ISP 数码放大 ${state.zoom.toFixed(1)}x`;
      tag.className = "lossless-tag digital";
    }
    $("vf-dims-badge").textContent = `${state.resolution.toUpperCase()} · ${state.zoom.toFixed(1)}x · ${state.rotation}°`;
  }

  function updateReticleOverlays() {
    const ret = $("vf-reticle");
    if (state.zoom > 1.0 || state.centerX !== 0.5 || state.centerY !== 0.5) {
      ret.hidden = false;
      ret.style.left = `${(state.centerX * 100).toFixed(2)}%`;
      ret.style.top = `${(state.centerY * 100).toFixed(2)}%`;
    } else {
      ret.hidden = true;
    }

    const fb = $("vf-focus-box");
    const [rx, ry, rw, rh] = state.focusRoi;
    if (state.clickMode === "focus" || rx !== 0.25 || ry !== 0.25) {
      fb.hidden = false;
      fb.style.left = `${(rx * 100).toFixed(2)}%`;
      fb.style.top = `${(ry * 100).toFixed(2)}%`;
      fb.style.width = `${(rw * 100).toFixed(2)}%`;
      fb.style.height = `${(rh * 100).toFixed(2)}%`;
    } else {
      fb.hidden = true;
    }
  }

  function renderStatus(st) {
    const topo = st.topology || {};
    const pm = topo.runtime_status || "unknown";
    const pmPill = $("pm-pill");
    const dot = $("sensor-dot");
    $("pm-value").textContent = pm === "suspended" ? "SUSPENDED · 0mA" : pm.toUpperCase();
    pmPill.className = `pill ${pm === "suspended" ? "ok" : "warn"}`;
    dot.className = `brand-dot ${pm === "active" ? "active" : ""}`;

    const vcm = st.vcm_state;
    const vcmPill = $("vcm-pill");
    if (vcm && typeof vcm.position === "number") {
      $("vcm-value").textContent = `POS ${String(vcm.position).padStart(4, "0")}${vcm.moving ? " MOV" : ""}`;
      vcmPill.className = `pill ${vcm.position === 0 && !vcm.moving ? "ok" : "warn"}`;
    } else {
      $("vcm-value").textContent = topo.vcm_addr_hex ? topo.vcm_addr_hex : "N/A";
      vcmPill.className = "pill";
    }

    const con = st.console || {};
    const pActive = Boolean(con.preview_active);
    const pPill = $("preview-pill");
    $("preview-value").textContent = pActive ? `LIVE ${con.preview_fps || 0} FPS` : "IDLE";
    pPill.className = `pill ${pActive ? "warn" : "ok"}`;

    if (topo.sensor_name) {
      $("topo-summary").textContent = `${topo.sensor_name} → ${topo.video_device} · 3A ${topo.rkaiq_running ? "ON" : "OFF"} · 自动休眠 ${con.idle_timeout_sec || 30}s`;
    }

    if (pActive) {
      state.previewStartingUntil = 0;
    } else if (state.previewActive && Date.now() >= state.previewStartingUntil) {
      // Server watchdog auto-slept the preview!
      syncPreviewUI(false);
    }
  }

  function renderTelemetry(res) {
    state.lastPayload = res;
    $("json-drawer").textContent = JSON.stringify(res, null, 2);
    $("t-ms").textContent = res.capture_ms != null ? `${res.capture_ms} ms` : (res.elapsed_ms != null ? `${res.elapsed_ms} ms` : "--");
    $("t-dim").textContent = res.width && res.height ? `${res.width}×${res.height}` : "--";
    $("t-size").textContent = res.size_bytes != null ? fmtBytes(res.size_bytes) : "--";
    if (res.luma_mean != null || res.sharpness != null) {
      $("t-sharp").textContent = `Y ${res.luma_mean ?? "--"} / S ${res.sharpness ?? "--"}`;
    } else if (res.actual_fps != null) {
      $("t-sharp").textContent = `${res.actual_fps} fps · ${res.actual_duration_sec ?? res.duration_sec}s`;
    } else {
      $("t-sharp").textContent = "--";
    }
    $("t-pm").textContent = res.sensor_power_after || (res.preview_active ? "active (preview)" : "--");
    $("t-vcm").textContent = res.vcm_powered_down === true ? "YES (0 mA)" : (res.vcm_powered_down === false ? "HOLDING" : "--");

    if (res.focus && Array.isArray(res.focus.sweep_curve) && res.focus.sweep_curve.length > 0) {
      renderAfChart(res.focus);
    } else if (Array.isArray(res.sweep_curve) && res.sweep_curve.length > 0) {
      renderAfChart(res);
    }
  }

  function renderAfChart(focus) {
    const svg = $("af-chart");
    const curve = focus.sweep_curve || [];
    if (!curve.length) return;

    const W = 320;
    const H = 74;
    const padX = 12;
    const padY = 10;
    const xs = curve.map((p) => p.pos);
    const ys = curve.map((p) => p.sharpness);
    const minX = Math.min(...xs);
    const maxX = Math.max(...xs, minX + 1);
    const minY = Math.min(...ys);
    const maxY = Math.max(...ys, minY + 1);

    const sx = (x) => padX + ((x - minX) / (maxX - minX)) * (W - padX * 2);
    const sy = (y) => H - padY - ((y - minY) / (maxY - minY)) * (H - padY * 2);

    const pts = curve.map((p) => `${sx(p.pos).toFixed(1)},${sy(p.sharpness).toFixed(1)}`).join(" ");
    const bestPt = curve.reduce((a, b) => (b.pos === focus.position ? b : a), curve[0]);
    const bx = sx(bestPt.pos).toFixed(1);
    const by = sy(bestPt.sharpness).toFixed(1);

    const areaPts = `${sx(curve[0].pos).toFixed(1)},${H - padY} ${pts} ${sx(curve[curve.length - 1].pos).toFixed(1)},${H - padY}`;
    svg.innerHTML = `
      <polygon points="${areaPts}" fill="rgba(34,211,238,0.12)" />
      <polyline points="${pts}" fill="none" stroke="#22d3ee" stroke-width="1.8" stroke-linejoin="round" />
      <line x1="${bx}" y1="${padY}" x2="${bx}" y2="${H - padY}" stroke="#f59e0b" stroke-dasharray="3,2" stroke-width="1" />
      <circle cx="${bx}" cy="${by}" r="3.6" fill="#f59e0b" stroke="#0b0d10" stroke-width="1.2" />
    `;
    $("af-summary").textContent = `POS ${focus.position} · ${focus.elapsed_ms}ms`;
    $("af-curve-meta").textContent = `peak ${focus.peak_sharpness ?? focus.sharpness} → lock ${focus.sharpness}`;
  }

  function showImageInViewfinder(url, caption, downloadName) {
    const img = $("vf-image");
    const vid = $("vf-video");
    vid.pause();
    vid.removeAttribute("src");
    vid.hidden = true;
    $("vf-standby").hidden = true;
    img.hidden = false;
    img.src = withTokenUrl(url);
    $("vf-caption").textContent = caption;
    const dl = $("vf-download");
    if (downloadName) {
      dl.href = withTokenUrl(url);
      dl.download = downloadName;
      dl.hidden = false;
    } else {
      dl.hidden = true;
    }
  }

  function showVideoInViewfinder(url, caption, downloadName) {
    const img = $("vf-image");
    const vid = $("vf-video");
    img.removeAttribute("src");
    img.hidden = true;
    $("vf-standby").hidden = true;
    vid.hidden = false;
    vid.src = withTokenUrl(url);
    vid.load();
    $("vf-caption").textContent = caption;
    const dl = $("vf-download");
    dl.href = withTokenUrl(url);
    dl.download = downloadName || "clip.mp4";
    dl.hidden = false;
  }

  function syncPreviewUI(active) {
    state.previewActive = active;
    const btn = $("btn-preview");
    const badge = $("vf-mode-badge");
    if (active) {
      btn.textContent = "停止实时取景";
      btn.classList.add("active");
      badge.textContent = "LIVE PREVIEW";
      badge.classList.add("live");
    } else {
      btn.textContent = "开启实时取景";
      btn.classList.remove("active");
      badge.textContent = "STANDBY · 0 mA";
      badge.classList.remove("live");
    }
  }

  async function refreshStatus() {
    try {
      const st = await api("GET", "/api/status");
      renderStatus(st);
    } catch (err) {
      showToast(err.message, "err");
    }
  }

  async function refreshGallery(activeFilename = null) {
    try {
      const data = await api("GET", "/api/media");
      const items = data.items || [];
      $("gallery-count").textContent = `${items.length} files`;
      const strip = $("gallery-strip");
      if (!items.length) {
        strip.innerHTML = `<div class="gallery-empty">暂无拍摄文件</div>`;
        return;
      }
      strip.innerHTML = "";
      for (const item of items) {
        const card = document.createElement("div");
        card.className = `thumb-card${item.filename === activeFilename ? " active" : ""}`;
        const prev = document.createElement("div");
        prev.className = "thumb-preview";
        if (item.kind === "video") {
          prev.innerHTML = `<span class="thumb-video-badge">▶ MP4</span>`;
        } else {
          const im = document.createElement("img");
          im.src = withTokenUrl(item.media_url);
          im.loading = "lazy";
          im.alt = item.filename;
          prev.appendChild(im);
        }
        const meta = document.createElement("div");
        meta.className = "thumb-meta";
        meta.textContent = `${item.filename} · ${fmtBytes(item.size_bytes)}`;
        card.appendChild(prev);
        card.appendChild(meta);
        card.addEventListener("click", () => {
          if (state.previewActive) {
            stopPreview();
          }
          if (item.kind === "video") {
            showVideoInViewfinder(item.media_url, `${item.filename} (${fmtBytes(item.size_bytes)})`, item.filename);
          } else {
            showImageInViewfinder(item.media_url, `${item.filename} (${fmtBytes(item.size_bytes)})`, item.filename);
          }
          for (const c of strip.querySelectorAll(".thumb-card")) c.classList.remove("active");
          card.classList.add("active");
        });
        strip.appendChild(card);
      }
    } catch (_) {
      // Ignore background gallery refresh errors
    }
  }

  function startPreview() {
    const params = collectParams(true);
    const qs = new URLSearchParams();
    for (const [k, v] of Object.entries(params)) {
      if (v === undefined || v === null) continue;
      if (Array.isArray(v)) {
        qs.set(k, v.join(","));
      } else {
        qs.set(k, String(v));
      }
    }
    qs.set("_t", String(Date.now()));
    const streamUrl = `/api/stream.mjpg?${qs.toString()}`;
    state.previewStartingUntil = Date.now() + 4000;
    syncPreviewUI(true);
    showImageInViewfinder(streamUrl, "实时取景中 — 变焦/对焦实时生效，关闭后自动休眠断电", null);
    setTimeout(refreshStatus, 1200);
  }

  async function stopPreview(silent = false) {
    state.previewStartingUntil = 0;
    const img = $("vf-image");
    if (state.previewActive) {
      img.removeAttribute("src");
    }
    syncPreviewUI(false);
    try {
      await api("POST", "/api/preview/stop", {});
      if (!silent) {
        showToast("已停止实时取景，IMX415 传感器与 VCM 已休眠断电", "ok");
      }
      await refreshStatus();
    } catch (err) {
      if (!silent) showToast(err.message, "err");
    }
  }

  let previewUpdateTimer = null;
  function schedulePreviewConfigSync() {
    if (!state.previewActive) return;
    clearTimeout(previewUpdateTimer);
    previewUpdateTimer = setTimeout(async () => {
      try {
        await api("POST", "/api/preview/config", collectParams(true));
      } catch (err) {
        showToast(err.message, "err");
      }
    }, 120);
  }

  async function doSnap() {
    if (state.previewActive) {
      syncPreviewUI(false);
      $("vf-image").removeAttribute("src");
    }
    setBusy(true, `按需唤醒拍照 (${state.resolution.toUpperCase()})...`);
    try {
      const res = await api("POST", "/api/capture", collectParams(false));
      showImageInViewfinder(
        `${res.media_url}?t=${Date.now()}`,
        `${res.filename} · ${res.width}×${res.height} · ${res.capture_ms}ms · ${res.sensor_power_after}`,
        res.filename
      );
      renderTelemetry(res);
      showToast(`拍照完成 (${res.width}×${res.height}, ${res.capture_ms}ms) → 传感器已 ${res.sensor_power_after}`, "ok");
      await refreshGallery(res.filename);
      await refreshStatus();
    } catch (err) {
      showToast(err.message, "err");
    } finally {
      setBusy(false);
    }
  }

  async function doAutofocus() {
    setBusy(true, state.previewActive ? "实时流自动对焦中..." : "按需唤醒 CDAF 自动对焦...");
    try {
      const params = collectParams(true);
      // Clicking "自动对焦" always runs CDAF autofocus even if slider was previously in manual mode
      params.focus_mode = "auto";
      delete params.focus_pos;
      const res = await api("POST", "/api/focus", params);
      if (typeof res.position === "number") {
        state.focusPos = res.position;
        state.focusMode = "auto";
        $("rng-focus").value = String(res.position);
        $("val-focus").textContent = String(res.position);
        $("af-mode-group").querySelectorAll(".opt-btn").forEach((b) => {
          b.classList.toggle("active", b.dataset.af === "auto");
        });
      }
      renderTelemetry(res);
      showToast(`自动对焦完成：DAC=${res.position}，锐度=${res.sharpness} (${res.elapsed_ms}ms)`, "ok");
      await refreshStatus();
    } catch (err) {
      showToast(err.message, "err");
    } finally {
      setBusy(false);
    }
  }

  async function doBurst() {
    if (state.previewActive) {
      syncPreviewUI(false);
      $("vf-image").removeAttribute("src");
    }
    setBusy(true, "三连拍中（单次唤醒连续抓取）...");
    try {
      const params = { ...collectParams(false), count: 3, interval_ms: 150 };
      const res = await api("POST", "/api/burst", params);
      const last = res.frames && res.frames[res.frames.length - 1];
      if (last) {
        showImageInViewfinder(
          `${last.media_url}?t=${Date.now()}`,
          `连拍 3 张完成 · 最新 ${last.filename} · ${last.sensor_power_after}`,
          last.filename
        );
        renderTelemetry(last);
        await refreshGallery(last.filename);
      }
      showToast(`三连拍完成（共 ${res.count} 张），已自动休眠断电`, "ok");
      await refreshStatus();
    } catch (err) {
      showToast(err.message, "err");
    } finally {
      setBusy(false);
    }
  }

  async function doVideo() {
    if (state.previewActive) {
      syncPreviewUI(false);
      $("vf-image").removeAttribute("src");
    }
    setBusy(true, `硬件 ${state.codec.toUpperCase()} 录像 ${state.durationSec}s @ ${state.fps}fps...`);
    try {
      const params = {
        ...collectParams(false),
        duration_sec: Number(state.durationSec),
        codec: state.codec,
      };
      const res = await api("POST", "/api/video", params);
      showVideoInViewfinder(
        `${res.media_url}?t=${Date.now()}`,
        `${res.filename} · ${res.width}×${res.height} @ ${res.actual_fps ?? res.fps}fps · ${fmtBytes(res.size_bytes)}`,
        res.filename
      );
      renderTelemetry(res);
      showToast(`录像完成 (${res.actual_duration_sec ?? res.duration_sec}s @ ${res.actual_fps ?? res.fps}fps) → 已休眠`, "ok");
      await refreshGallery(res.filename);
      await refreshStatus();
    } catch (err) {
      showToast(err.message, "err");
    } finally {
      setBusy(false);
    }
  }

  async function doPowerOff() {
    if (state.previewActive) {
      $("vf-image").removeAttribute("src");
      syncPreviewUI(false);
    }
    setBusy(true, "强制休眠断电中...");
    try {
      const res = await api("POST", "/api/off", {});
      renderTelemetry({
        sensor_power_after: res.sensor_runtime_status,
        vcm_powered_down: res.vcm_powered_down,
        ...res,
      });
      showToast(`已断电：sensor=${res.sensor_runtime_status}，VCM PD=${res.vcm_powered_down}`, "ok");
      await refreshStatus();
    } catch (err) {
      showToast(err.message, "err");
    } finally {
      setBusy(false);
    }
  }

  function wireControls() {
    $("btn-snap").addEventListener("click", doSnap);
    $("btn-preview").addEventListener("click", () => {
      if (state.previewActive) stopPreview();
      else startPreview();
    });
    $("btn-af").addEventListener("click", doAutofocus);
    $("btn-burst").addEventListener("click", doBurst);
    $("btn-video").addEventListener("click", doVideo);
    $("btn-power-off").addEventListener("click", doPowerOff);
    $("btn-refresh").addEventListener("click", refreshStatus);

    $("chk-grid").addEventListener("change", (e) => {
      $("vf-grid").classList.toggle("hidden", !e.target.checked);
    });

    document.querySelectorAll(".seg-mini-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".seg-mini-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        state.clickMode = btn.dataset.clickMode;
        updateReticleOverlays();
      });
    });

    $("viewfinder").addEventListener("click", (e) => {
      if (e.target.tagName === "VIDEO") return;
      const rect = e.currentTarget.getBoundingClientRect();
      const nx = Math.max(0.05, Math.min(0.95, (e.clientX - rect.left) / rect.width));
      const ny = Math.max(0.05, Math.min(0.95, (e.clientY - rect.top) / rect.height));
      if (state.clickMode === "zoom") {
        state.centerX = Number(nx.toFixed(3));
        state.centerY = Number(ny.toFixed(3));
        $("val-center").textContent = `中心 (${state.centerX.toFixed(2)}, ${state.centerY.toFixed(2)})`;
        updateReticleOverlays();
        schedulePreviewConfigSync();
      } else {
        const w = 0.36;
        const h = 0.36;
        const rx = Number(Math.max(0, Math.min(1 - w, nx - w / 2)).toFixed(3));
        const ry = Number(Math.max(0, Math.min(1 - h, ny - h / 2)).toFixed(3));
        state.focusRoi = [rx, ry, w, h];
        updateReticleOverlays();
        if (state.previewActive) doAutofocus();
      }
    });

    $("res-group").addEventListener("click", (e) => {
      const btn = e.target.closest("[data-res]");
      if (!btn) return;
      $("res-group").querySelectorAll(".opt-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      state.resolution = btn.dataset.res;
      updateLosslessBadge();
      schedulePreviewConfigSync();
    });

    $("rng-zoom").addEventListener("input", (e) => {
      state.zoom = Number(e.target.value);
      $("val-zoom").textContent = `${state.zoom.toFixed(1)}x`;
      updateLosslessBadge();
      updateReticleOverlays();
      schedulePreviewConfigSync();
    });

    $("btn-reset-center").addEventListener("click", () => {
      state.centerX = 0.5;
      state.centerY = 0.5;
      $("val-center").textContent = "中心 (0.50, 0.50)";
      updateReticleOverlays();
      schedulePreviewConfigSync();
    });

    $("rot-group").addEventListener("click", (e) => {
      const btn = e.target.closest("[data-rot]");
      if (!btn) return;
      $("rot-group").querySelectorAll(".opt-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      state.rotation = Number(btn.dataset.rot);
      updateLosslessBadge();
      schedulePreviewConfigSync();
    });

    $("chk-hflip").addEventListener("change", (e) => {
      state.hflip = e.target.checked;
      schedulePreviewConfigSync();
    });
    $("chk-vflip").addEventListener("change", (e) => {
      state.vflip = e.target.checked;
      schedulePreviewConfigSync();
    });

    $("af-mode-group").addEventListener("click", (e) => {
      const btn = e.target.closest("[data-af]");
      if (!btn) return;
      $("af-mode-group").querySelectorAll(".opt-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      state.focusMode = btn.dataset.af;
      schedulePreviewConfigSync();
    });

    const selectManualFocus = (pos) => {
      state.focusPos = Number(pos);
      state.focusMode = "manual";
      $("rng-focus").value = String(state.focusPos);
      $("val-focus").textContent = String(state.focusPos);
      $("af-mode-group").querySelectorAll(".opt-btn").forEach((b) => {
        b.classList.toggle("active", b.dataset.af === "manual");
      });
      schedulePreviewConfigSync();
    };

    $("rng-focus").addEventListener("input", (e) => selectManualFocus(e.target.value));
    $("focus-preset-group").addEventListener("click", (e) => {
      const btn = e.target.closest("[data-fpos]");
      if (!btn) return;
      selectManualFocus(btn.dataset.fpos);
    });

    $("chk-ae").addEventListener("change", (e) => {
      state.autoExposure = e.target.checked;
      $("rng-exp").disabled = state.autoExposure;
      $("rng-gain").disabled = state.autoExposure;
      $("manual-exp-box").classList.toggle("disabled", state.autoExposure);
      schedulePreviewConfigSync();
    });
    $("manual-exp-box").classList.add("disabled");

    $("rng-exp").addEventListener("input", (e) => {
      state.exposure = Number(e.target.value);
      $("val-exp").textContent = String(state.exposure);
      schedulePreviewConfigSync();
    });
    $("rng-gain").addEventListener("input", (e) => {
      state.gain = Number(e.target.value);
      $("val-gain").textContent = String(state.gain);
      schedulePreviewConfigSync();
    });
    $("sel-format").addEventListener("change", (e) => {
      state.imageFormat = e.target.value;
    });
    $("rng-quality").addEventListener("input", (e) => {
      state.jpegQuality = Number(e.target.value);
      $("val-quality").textContent = String(state.jpegQuality);
      schedulePreviewConfigSync();
    });
    $("num-fps").addEventListener("change", (e) => {
      state.fps = Math.max(1, Math.min(30, Number(e.target.value) || 30));
      e.target.value = String(state.fps);
      schedulePreviewConfigSync();
    });
    $("num-dur").addEventListener("change", (e) => {
      state.durationSec = Math.max(1, Math.min(60, Number(e.target.value) || 3));
      e.target.value = String(state.durationSec);
    });
    $("sel-codec").addEventListener("change", (e) => {
      state.codec = e.target.value;
    });

    $("btn-toggle-json").addEventListener("click", () => {
      $("json-drawer").hidden = !$("json-drawer").hidden;
    });

    $("vf-image").addEventListener("error", () => {
      if (state.previewActive) {
        state.previewStartingUntil = 0;
        syncPreviewUI(false);
        showToast("实时取景流已断开或启动失败，已切回待机状态", "err");
        refreshStatus();
      }
    });

    $("btn-token").addEventListener("click", () => {
      $("inp-token").value = state.token;
      $("token-modal").hidden = false;
      $("inp-token").focus();
    });
    const submitToken = async () => {
      state.token = $("inp-token").value.trim();
      sessionStorage.setItem("tspi_console_token", state.token);
      $("token-modal").hidden = true;
      await refreshStatus();
      await refreshGallery();
      startStatusPolling();
    };
    $("btn-save-token").addEventListener("click", submitToken);
    $("btn-cancel-token").addEventListener("click", () => {
      $("token-modal").hidden = true;
    });
    $("inp-token").addEventListener("keydown", (e) => {
      if (e.key === "Enter") {
        e.preventDefault();
        submitToken();
      } else if (e.key === "Escape") {
        $("token-modal").hidden = true;
      }
    });

    // Cleanly stop preview if user closes or navigates away from tab
    window.addEventListener("pagehide", () => {
      if (state.previewActive) {
        navigator.sendBeacon?.(withTokenUrl("/api/preview/stop"), "{}");
      }
    });
  }

  function startStatusPolling() {
    if (state.pollTimer !== null) return;
    state.pollTimer = setInterval(() => {
      if (!state.busy && document.visibilityState === "visible") {
        refreshStatus();
      }
    }, 5000);
  }

  async function init() {
    wireControls();
    updateLosslessBadge();
    updateReticleOverlays();

    try {
      const health = await fetch("/api/health").then((r) => r.json());
      if (health.auth_required) {
        $("btn-token").hidden = false;
        if (!state.token) {
          $("token-modal").hidden = false;
          $("inp-token").focus();
          return;
        }
      }
    } catch (_) {
      // Proceed to status check
    }

    await refreshStatus();
    await refreshGallery();
    startStatusPolling();
  }

  init();
})();

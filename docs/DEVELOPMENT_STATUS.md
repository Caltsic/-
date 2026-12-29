# 开发进度与硬件探索归档（Round 1 基线）

- **归档日期**：2026-12-29
- **仓库地址**：`https://github.com/Caltsic/-.git`
- **基线提交**：`main` (`a1242c9`)
- **目标平台**：立创·泰山派 3M（RK3576，4GB RAM + 64GB eMMC，AP6256 Wi-Fi）
- **目标模组**：800 万像素无畸变 105° 自动对焦 Sony IMX415 MIPI-CSI 摄像头

---

## 一、前期环境搭建与硬件探索发现

### 1. 板端系统与 Agent 基础环境
- **系统切换**：开发板原出厂为 Android 14（Linux 6.1.99）；通过实测 `SDIO 02D0:A9BF`（`bcmdhd`）确认板载 Wi-Fi 模组为 **AP6256**（非 RTL8852BE），已通过瑞芯微官方 `upgrade_tool v2.49` 刷入校验通过的 `TaishanPi-3M-RK3576_Debian12-Xfce_AP6256-mSATA.img`（MD5 `1191ae02b4b992b3188f9adc3ec8e33f`）。
- **网络与远程**：
  - Wi-Fi：`MR.WHALE`（`wlan0`，`autoconnect=yes`，IP `192.168.18.194/22`，外网直通）。
  - SSH：`openssh-server` 运行正常，已部署 `id_ed25519_taishanpi` 免密登录（`lckfb` / `root`），主机侧 `Host taishanpi` 及新主机指纹已同步。
- **板端 AI Agent 运行环境**：
  - Node.js `v22.20.0`（ARM64）+ `@openai/codex v0.180.0`（接入 `https://api.aiourstory.top/v1`，默认 `gpt-6.3-astra`，已注册 `[mcp_servers.tspi_cam]`）。
  - Antigravity CLI `agy 1.6.4`（ARM64，接入本地 `agy-relay.service` `127.0.0.1:8787 -> https://api.aiourstory.top`，默认 `gemini-4-neon-xhigh`）。

### 2. IMX415 + RK3576 摄像头核心硬件发现（均为真机实测）
1. **MIPI-CSI 媒体链路**：
   - Sensor：`m01_b_imx415 5-0037`（I2C-5 `0x37`，内核驱动 `imx415` 已绑定，芯片 ID `0x0000e0`，4-lane MIPI-CSI，`pixel_rate = 356.8 MHz`，`/dev/v4l-subdev7`）。
   - 完整管线：`m01_b_imx415 5-0037` → `csi2-dphy0` → `rkcif-mipi-lvds1`（`/dev/media1`）→ `rkisp-vir1`（`/dev/media4`）→ **`/dev/video42` (`rkisp_mainpath`)**，系统自动建立软链 **`/dev/video-camera0 -> /dev/video42`**；另存在 `rkisp_selfpath`（`/dev/video43`）与 `rkvpss-vir1`（`/dev/video65..68`）。
2. **VCM 自动对焦音圈马达（关键发现）**：
   - `i2cdetect -y 5` 扫出 **`0x0c`** 在线响应 ACK；经写入/读回与实拍锐度曲线验证，该芯片为标准 **DW9714 兼容 10-bit VCM 驱动**（`0` = 无穷远/远景，`1023` = 微距，读回 bit6 `0x40` 为运动标志，`[0x80, 0x00]` 为 `PD=1` 断电）。
   - **出厂系统缺口**：当前 Debian 12 设备树 `/proc/device-tree/i2c@2ac80000` 未挂载 `0x0c` 节点，内核与 `/lib/modules` 也未编译 `dw9714` 驱动。因此 Round 1 驱动采用用户态直驱 `/dev/i2c-5 @ 0x0c` + udev 赋予 `i2c` 组免 sudo 权限的方案，免重编内核即可实现完整自动/手动对焦与精准断电。
3. **硬件低功耗 Runtime PM（关键发现）**：
   - `/sys/bus/i2c/devices/5-0037/power/control = auto`。
   - 实测 V4L2 流开启时 `runtime_status = active`，一旦 `STREAMOFF -> munmap -> REQBUFS(0) -> close(fd)`，传感器在 `<100 ms` 内自动回落为 **`suspended`**。
   - 配合向 VCM `0x0c` 发送 `PD=1`（`[0x80, 0x00]`）切断音圈保持电流，实现了真正的零空闲功耗。
4. **ISP 硬件裁剪与缩放能力**：
   - `/dev/video42`（`VIDEO_CAPTURE_MPLANE`，Capabilities `0x84201000`）原生支持 `32×32..3840×2160`（8 像素步进）硬件缩放与 `VIDIOC_S_SELECTION(V4L2_SEL_TGT_CROP)` 硬件 ROI 裁剪。
   - 1080p 输出下 `1.0x–2.0x` 为真 4K 无损裁剪放大。
5. **RK3576 Linux 6.1.99 `aarch64` V4L2 ABI 实测**：
   - 用板端 `gcc` 编译头校验确认：`sizeof(v4l2_format)=208`（`fmt` offset `8`）、`sizeof(v4l2_pix_format_mplane)=192`、`sizeof(v4l2_requestbuffers)=20`、`sizeof(v4l2_buffer)=88`（`m` offset `64`, `length` offset `72`）、`sizeof(v4l2_plane)=64`（`m` offset `8`, `data_offset` offset `16`）、`sizeof(v4l2_selection)=64`、`sizeof(v4l2_control)=8`。
6. **3A 与硬件编解码发现**：
   - `/usr/bin/rkaiq_3A_server` 常驻并加载 `/etc/iqfiles/imx415_CMK-OT2022-PX1_IR0147-50IRC-8M-F20.json` 负责 AE/AWB。
   - 实测 `rkaiq_3A_server` 在流启动时会覆盖传感器 `vertical_blanking`，单纯起流前写 `vblank` 无法锁定帧率。
   - GStreamer 硬件插件 `mppjpegenc`、`mpph264enc`、`mpph265enc` 均预装且可用；`PyGObject` (`gi 3.42.2`) 预装；`numpy`/`cv2`/`PIL` 未预装。

---

## 二、Round 1 任务完成度清单

| 模块 / 能力 | 文件 | 状态 | 验证证据 |
| :--- | :--- | :--- | :--- |
| 硬件自动发现 & PM 状态监控 | `src/tspi_cam/discovery.py` | 已完成 | 实测识别 `5-0037`、`/dev/video42`、`0x0c`、`rkaiq`、`suspended` |
| 跨进程排他锁 (`flock`) | `src/tspi_cam/lock.py` | 已完成 | 防止多 Agent 并发抢占 V4L2/I2C |
| DW9714 VCM 对焦驱动 & `PD=1` 断电 | `src/tspi_cam/vcm.py` | 已完成 | 单元测试 + 真机写读校验 + 异常退出强制断电 |
| 原生 V4L2 MPLANE 零拷贝引擎 | `src/tspi_cam/v4l2_native.py` | 已完成 | 精确匹配 `aarch64` ABI，支持硬件 `crop`、缩放与 Subdev 控制 |
| 两段式 CDAF 自动对焦引擎 | `src/tspi_cam/autofocus.py` | 已完成（待优化速度与大跳稳态） | 实测清晰度从 `194` 提升至 `736+`（见下方已知问题 #1） |
| Rockchip MPP 硬件图/视频编码 | `src/tspi_cam/encoder.py` | 已完成（待优化子进程开销与转义） | 实测 4K/1080p `mppjpegenc`、PNG+旋转、`mpph264enc` MP4 |
| 高层控制器（单次按需 & 上下文热拍） | `src/tspi_cam/camera.py` | 已完成 | 拍完自动 `suspended` + `vcm_powered_down=True` |
| 热待机守护进程（自动空闲休眠） | `src/tspi_cam/daemon.py` | 已完成 | 实测连续抓拍加速 + 2.5s 空闲后自动休眠至 `suspended` |
| Agent CLI（`tspi-cam --json`） | `src/tspi_cam/cli.py` | 已完成 | `status/capture/burst/video/focus/off/daemon/mcp/selftest` |
| 零依赖 MCP stdio 服务 | `src/tspi_cam/mcp_server.py` | 已完成（可补工具与 `agy` 接入） | 实测 JSON-RPC `initialize/tools/list/camera_status`；已接入板端 `codex` |
| 板端一键安装与免 root udev 权限 | `scripts/install_on_board.sh` | 已完成 | 非 root 用户 `lckfb` 跑通全部 17 项测试 |
| 单元测试 + 真机硬件 E2E 套件 | `tests/*.py` | **17/17 通过** | PC 端 11/11 OK（6 skipped），板端 `lckfb` 17/17 OK（20.4s） |

---

## 三、已知问题、技术债与初版评议（PR #1）重点清单

以下问题均为 Round 1 真机实测与代码自查中发现，作为下一轮 **PR 评议与初版打磨** 的输入清单：

### P0 — 影响体验、稳定性或安全的关键项
1. **CDAF 自动对焦大跨度回跳机械到位延迟 & 耗时偏长（当前 ~2.9s）**：
   - 真机日志显示：粗搜到 `920` 后回跳至精搜起点 `80` 时，`pos=80` 锐度仅 `60.39`（而相邻 `pos=90` 为 `579.28`），说明 DW9714 在 `slew_code=0x04` 下大跨度回跳需要更长的机械稳定时间（约 150–200ms），或者应当改用**峰值早停（单峰下降连续 N 步停止粗搜，避免无意义扫到 920）+ 局部双向精搜**，预期可将 AF 耗时从 ~2.9s 压缩至 **<= 1.2s** 且消除大跨度回跳误差。
2. **GStreamer `gst-launch-1.0` 命令拼接路径安全与热启动开销**：
   - `encoder.py` 目前把文件路径直接拼入 `location={path}`，若路径包含空格或特殊字符会导致 GStreamer 解析失败（虽然内部暂存目录无空格，但 `record_hardware_video` 的 `output_path` 由用户/Agent 传入，存在真实 bug 风险！）。
   - 每次单帧编码落盘临时 `.nv12` 再拉起 `gst-launch-1.0` 子进程，在热待机模式下限制了连拍速度；可考虑优先采用临时无空格中转文件 + 原子 `os.replace` 修复路径安全，并评估用板端预装的 `gi`（PyGObject GStreamer）或纯内存管道降延迟。
3. **`V4L2MplaneStream.read_frame` 异常屏蔽与资源边界**：
   - `finally` 中无条件 `_xioctl(VIDIOC_QBUF)`，若设备异常掉线导致 `try` 块和 `finally` 块都报错，原始异常会被覆盖；此外 `set_crop` / `configure` 失败时状态重置和 `bytesperline` 对齐的边界处理需重点审阅。

### P1 — 功能完整度与 Agent 易用性打磨
4. **帧率（FPS）控制闭环与 `rkaiq_3A_server` 交互**：
   - 当前在流启动前写 `vertical_blanking` 会被 `rkaiq_3A_server` 重置；需要验证并实现可靠的 FPS 策略（例如视频录制精确控制帧率并实测 `ffprobe`/元数据校验实际帧率；以及单流连拍的软件帧率限速/曝光协同）。
5. **板端 `agy` MCP 接入与 MCP 工具补齐**：
   - 目前仅将 `[mcp_servers.tspi_cam]` 写入了板端 `codex` 配置；还需确认并配置板端 `agy` 的 MCP 接入并做真实 Agent 工具调用验证。
   - MCP 工具集可补充 `camera_focus`、`camera_burst`（以及对 `camera_capture` 返回过大 4K base64 时提供清晰提示或缩略图选项，防止撑爆 Agent 上下文）。
6. **`daemon.py` 健壮性与协议边界**：
   - `DaemonClient` / `CameraDaemon` 当前按单行 JSON 通信，需增加消息大小上限保护、客户端超时/半关闭处理、热拍后 `sensor_power_after` 与 `vcm_powered_down` 状态字段精确汇报（避免热待机保留开启时语义含糊），并补充并发请求测试。
7. **`cli.py` 交互边界**：
   - `tspi-cam capture` 未指定 `-o` 且未指定 `--base64` 时目前仍执行拍照却丢弃图像数据；应默认保存到 `/tmp/tspi_cam_<ts>.jpg` 或明确给出路径。
8. **实拍样张主观质量检查**：
   - 在光线充足场景下拉取 4K / 1080p / 2x 无损放大 / 近距微距对焦样张，人工确认无偏色、无过曝/欠曝、105° 无畸变边缘正常且焦平面清晰。

### P2 — 工程化与长期维护
9. **代码质量与仓库规范**：
   - 统一仓库换行符为 LF（已补充 `.gitattributes`）。
   - 为关键模块补齐边界单测（含 `v4l2_native` 异常路径、`encoder` 特殊路径、`daemon` 并发与超时、`cli` 参数组合）。

---

## 四、PR #1 初版评议与加固完成记录（`v0.2.0`）

经独立 Gemini 4 Neon 线程对 `main` (`c95092c`) 逐行审计，补齐 6 项 `[BLOCKER]`、7 项 `[MAJOR]`、6 项 `[MINOR]` 及全部 P0/P1 清单项，并完成板端实机 26/26 全量回归：

1. **跨用户锁与系统安全（B1 / B5）**：
   - 解决 Debian 12 `fs.protected_regular=2` 下粘滞目录 `/run/lock` / `/tmp` 导致 `lckfb` 与 `root` 互斥锁 `PermissionError` 的内核限制；新增 `/run/tspi-cam`（`root:video 2775` + `tmpfiles.d`）及无 `os.umask(0)` 的粘滞安全打开流程。
   - `tspi-cam-daemon.service` 切换为非 root（`User=lckfb, Group=video, SupplementaryGroups=i2c`），Unix Socket 改为 `0o660` 并禁止覆盖存活 daemon 的 socket；`conn.sendall` 容错 `BrokenPipeError`。
2. **零空闲功耗闭环与异常/信号安全（B2 / B3 / B6）**：
   - 修复 `V4L2MplaneStream.start()` 部分失败泄漏、`read_frame()` 异常屏蔽与平面越界、`_start_stream()` 失败 fd 泄漏；全链路改为 `except BaseException:`；CLI 注册 `SIGTERM` 清理与 GStreamer `Popen` 强杀（零孤儿进程）。
   - 取消 `vcm_powered_down` 硬编码，真实追踪硬件 I2C 断电状态；`tspi-cam off` / daemon `close` 在 daemon 空闲时仍强制下发 VCM `PD=1`；`close()` 清空过期 `_last_focus`。
3. **硬件实测深度调优（M1 / M2 / M3 / M5）**：
   - **DW9714 唤醒实测发现**：芯片从 `PD=1` 唤醒时首次写入仅激活稳压器不锁存位置，新增 `t_OPR` 唤醒脉冲 + 忙位（`0x40`）轮询确保首次手动/微距对焦准确到位。
   - **CDAF 提速与暗光抗漂移**：引入 `flush_stale()` + 零拷贝 `discard_frame()` + 峰值早停 + 亮度归一化评分 + 3 帧窗口 AE/3DNR 稳态收敛 + 3× 提速纯 Python Tenengrad 网格，1080p AF 由 ~2.9s 降至 **~0.9–1.4s**。
   - **进程内 PyGObject `mppjpegenc` 硬件编码**：修复原 `quant` 参数错误为真实属性 `q-factor` 与硬件 `rotation`/`width`/`height`；1080p 编码降至 ~22–50ms、热拍 `< 300ms` 且 `flush_stale()` 保证绝不返回旧帧；通过 `libc.fflush(None)` + fd 1 隔离彻底消除 `librga` stdout 横幅污染。
   - **视频录制安全与帧率实测**：改用原生 `VIDIOC_S_SELECTION` 裁剪（移除 `v4l2-ctl` 依赖）、隔离临时路径防 GStreamer 注入/空格路径失败、原子替换输出，新增纯 Python MP4 Box 解析并与 `gst-discoverer-1.0` 双校验 15fps/30fps 实测帧率。
4. **守护进程、CLI 与板端 Agent MCP 闭环（M4 / M6 / M7）**：
   - 修复 daemon 跨请求配置污染、热态 subdev 控制同步、`idle_seconds` 统计与 `status` 防重置空闲计时器、请求大小上限与 `burst` 支持。
   - CLI `capture` 无 `-o` 时自动落盘默认路径，`burst`/`video`/`focus` 自动走 daemon 并统一解析焦距预设。
   - MCP 扩展至 6 工具（新增 `camera_focus`、`camera_burst`）、加入 4K/PNG 自动硬件缩略图防爆上下文保护与 fd-1 协议流隔离，并在板端完成 `agy` 与 `codex` 双 Agent 注册验证。

---

## 五、PR #3 实测问题定位与修复记录（RK3576 `mppjpegenc` 灰图 & 日光下大镜组回程稳态）

1. **RK3576 `mppjpegenc` 熵流损坏导致拍图/实时画面纯灰屏（P0）**：
   - **现象**：通过可选 Web 控制台实拍与实时 MJPEG 预览均显示纯灰画面（文件头 `FFD8..FFDA` 正常，但浏览器渲染为纯灰）。
   - **真机实测定位**：确认原始 IMX415 NV12 帧画质完全正常（`min=2, max=255, mean=108.5, std=63.88`），但 RK3576 Debian 12 预装 `gst-rockchip` 的 `mppjpegenc` 在所有测试配置（`gi` 进程内、`gst-launch-1.0`、`zero-copy-pkt=false`、`NV12`/`I420`、`rawvideoparse`/`jpegparse`）下输出的 JPEG 熵编码数据均无法通过 `jpegdec` 解码；而硬件 H.264 录像（`mpph264enc`）经真实解码验证完全正常（`std=69.57`）。
   - **修复**：`src/tspi_cam/encoder.py` 默认改用进程内 PyGObject `videoconvert ! jpegenc`（720p ~33ms / 1080p ~68ms / 4K ~128ms，像素精确还原 `std=63.94`，且不触发 `librga` stdout 横幅；仅在显式设置 `TSPI_CAM_ALLOW_MPP_JPEG=1` 时才尝试 `mppjpegenc`）。对带旋转的缩小预览优化为先缩放到旋转前尺寸再 `videoflip`，4K 旋转预览耗时由 144ms 降至 **~40ms**；并在 `camera.py` 为内联预览增加质量阶梯回退（`78 -> 60 -> 45`）以适配高细节日光画面。
2. **日光高对比度场景下 8MP 无畸变重镜组向下回程机械阻尼（P0）**：
   - **真机实测定位**：对 `DW9714`（`i2c-5 @ 0x0c`）全范围 `slew_code`（`0x00..0x0F` 及 `PD=1` 复位）实测表明，无论是否开启 DAC 斜率控制，8MP 105° 无畸变重玻璃镜组在从大 DAC 位置向无穷远 `pos=0` 回程时，在弱复位弹簧力下均呈机械粘滞指数回落（`tau ≈ 250ms`）。原 CDAF 因 `idx >= 2` 在 `pos=0` 为峰值时仍多扫至 `450`，且锁焦后仅做单次 50ms 重试，导致锁焦帧尚未完全回到峰值即采样。
   - **修复**：`src/tspi_cam/autofocus.py` 针对向上（音圈主动驱动、快）与向下（仅靠弹簧回程、粘滞阻尼）实现非对称稳定策略：粗搜早停门槛调整为 `idx >= 1`；大跨度向下回程（如热态 `macro 860 -> 0`）增加按距离缩放的等待及固定锚点帧稳态检测，防止 `evaluated[0]` 被未到位模糊帧污染；Stage 2 精搜改为严格单向向上扫描消除回程滞后反转；最终锁焦引入基于亮度归一化 `_norm_score` 与非棘轮 `plateau_ref` 的有界收敛监控（目标 `>= 90%` 峰值、最长 550ms / 16 帧、平台期早退），实测冷态 AF ~1.0–1.1s、热态 `macro 860 -> AF` 清晰度由 388 恢复至 534（达冷态 94%）。
3. **端到端真实像素解码与方差断言**：
   - 在 `tests/test_hardware_e2e.py` 与 `console/tests/test_console_hardware_e2e.py` 新增基于 GStreamer `jpegdec` / `pngdec` / `decodebin` 的真实解码、尺寸及灰度动态范围/标准差校验，彻底杜绝“文件头合法但图像数据损坏或纯灰”的漏检。

---

## 六、PR #4 板端 Agent (`agy` / `codex`) 调用实测与体验/效率优化记录

基于 RK3576 真机对比 `agy 1.6.4`（`gemini-4-neon-xhigh`）与 `codex 0.180.0`（`gpt-6.3-astra`）的多轮实拍、变焦、4K、微距+录像及控制台占锁实验，集中修复了以下 6 项端到端瓶颈：

1. **消除 `vcm_state.power_down: false` 回读歧义（P0）**：DW9714 写入 `PD=1` 后 I2C 寄存器回读 `0x0000`，此前导致 `codex` 频繁花 4–5 条 Shell 翻查源码（多烧 70k–100k Token）或误报无法确认断电、`agy` 补调 `camera_power_off`。现于 `/run/tspi-cam/` 维护粘滞安全 VCM 断电状态标记，结合实时 I2C 读回（非零位置或运动标志始终优先）输出真实语义 `power_down` / `coil_state` 与原始 `raw_pd_bit`。
2. **消除 MCP 协议上下文膨胀与 1080p/4K 内联图倒挂（P0）**：将 `DEFAULT_MAX_INLINE_BYTES` 由 `512 KiB` 下调至 `128 KiB`（全分辨率仍落盘 `output_path`，内联预览轻量快速）、精简 `TOOL_DEFINITIONS`（~7.3KB → ~4.3KB）、改用紧凑 JSON 并默认省略 `sweep_curve` 与全幅 `crop_rect`。
3. **补齐 MCP `initialize.instructions` 与 `agy` 懒加载 `instructions.md`（P0）**：同时通过标准 MCP `initialize.result.instructions` 与板端 `~/.gemini/antigravity-cli/mcp/tspi_cam/instructions.md` 告知 Agent 免重复查状态、支持直接传 `rotation=0|90|180|270`（不再写脚本旋转）、以及 `agy` 传 `return_image=false` + `read_file(path)` 规避重复 base64 offload。
4. **便捷旋转角配置（P1）**：保留默认 `0°` 不强绑安装角度，新增 `tspi-cam config --rotation 0|90|180|270` 与 `TSPI_CAM_DEFAULT_ROTATION`（单次调用传 `rotation` 始终优先覆盖），人机均可随时切换。
5. **进程内自动休眠热会话 + 同 fd 快速热变焦（P1）**：`tspi-cam mcp` 内置 `MCPWarmSession`（默认 15s 空闲看门狗，EOF/SIGTERM/`keep_warm=false` 立即断电），无须常驻后台 daemon 即可让 `keep_warm=true` 与 `camera_focus -> camera_capture(keep)` 真正生效；热态切换 `zoom`/分辨率改为同 fd `STREAMOFF -> S_SELECTION -> S_FMT -> STREAMON` + 3 帧快速稳态，热变焦耗时由 ~790ms 降至 ~390–430ms。
6. **可操作占锁报错与 MCP 快超时（P2）**：`DeviceBusyError` 解析 `/proc/<pid>/cmdline` 显示占锁进程名（如 `tspi-cam-console`）并给出操作提示，MCP 默认等锁超时缩至 `5.0s`。

---

## 七、后续协同开发约定（参见 `AGENTS.md`）
- 本归档完成后，后续一切非微小改动均严格走 **独立分支 → GitHub PR → 拉起全新独立 Gemini 4 Neon 线程审阅 → 迭代修复并真机回归 → 审阅线程认可并合并关闭 PR** 的完整闭环。

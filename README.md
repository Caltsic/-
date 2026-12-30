# TaishanPi RK3576 IMX415 On-Demand Autofocus Camera Driver (`tspi-cam`)

面向 **立创·泰山派 3M（RK3576）+ 800 万像素无畸变 105° 自动对焦 IMX415 MIPI-CSI 摄像头** 的低功耗、按需启停驱动服务与 Agent 视觉接口。

设计目标：**像手机相机一样便捷——需要看的时候立刻唤醒、对焦、缩放并拍图/录像；拍完或空闲后立刻休眠断电，杜绝无意义功耗。**

---

## 核心特性

1. **零空闲功耗生命周期（Runtime PM + VCM 断电 + 信号清理）**
   - 原生 Linux V4L2 MPLANE (`VIDEO_CAPTURE_MPLANE`) 零拷贝 MMAP 引擎，退出瞬间（含正常退出、异常、`SIGINT`/`SIGTERM`、守护进程空闲超时）执行 `STREAMOFF -> munmap -> REQBUFS(0) -> close()`，IMX415 传感器立刻回到 `runtime_status = suspended`。
   - 同步向 `i2c-5 @ 0x0c` 的 DW9714 兼容音圈马达写入 `PD=1`（`0x80 0x00`）切断音圈保持电流，并在唤醒首次移动时自动执行 `t_OPR` 唤醒脉冲 + 硬件忙位轮询确保首帧对焦精准锁存。
   - 跨进程文件锁（`flock`，优先 `/run/tspi-cam/imx415.lock`，并兼容 Linux `fs.protected_regular=2` 粘滞目录跨用户访问）防多 Agent 并发冲突。
2. **完整相机参数控制**
   - **分辨率**：`4k`（`3840x2160`）、`2k`、`1080p`、`720p`、`480p` 或任意 `32x32..3840x2160`（8 像素对齐）硬件 ISP 缩放。
   - **硬件无损数码变焦与 ROI 裁剪**：通过 RKISP `VIDIOC_S_SELECTION(crop)` 在硬件级支持 `1.0x–8.0x` 缩放、任意中心点 `--center cx,cy` 或归一化区域 `--roi x,y,w,h`（1080p 输出时 `<= 2.0x` 为真 4K 无损裁剪）。
   - **自动对焦（CDAF）与手动对焦**：在连续流上直接驱动 `i2c-5 0x0c` 音圈马达做粗搜 + 精搜两段式爬山自动对焦（支持自定义对焦 ROI），也支持手动 DAC 位置（`0..1023`）或距离预设（`infinity` / `far` / `mid` / `near` / `macro`）。
   - **帧率 / 曝光 / 增益 / 镜像 / 旋转**：支持 `1–30 fps`、`--exposure`、`--gain`、`--hflip`、`--vflip`、`--rotation 0|90|180|270`。
   - **高效图像编码与 MPP 硬件录像**：进程内 PyGObject GStreamer 图像编码（默认 `videoconvert ! jpegenc`，720p ~33ms / 1080p ~68ms / 4K ~128ms，旋转缩略图先缩放后旋转 ~40ms，零临时文件与子进程开销，并规避 RK3576 Debian 12 上 `mppjpegenc` 熵流损坏导致的灰屏问题；自动屏蔽 `librga` stdout 横幅）及安全原子化 Rockchip MPP 硬件 H.264 / H.265 MP4 录像（`mpph264enc` / `mpph265enc`），零第三方 Python 依赖。
3. **灵活的间歇 / 连续调用策略**
   - **按需单次模式（默认）**：每次调用自动“唤醒 → AE 收敛 → 自动对焦 → 拍照 → 立即休眠断电”，零常驻后台。
   - **MCP 进程内自动休眠热会话（`tspi-cam mcp` 内置，默认 15s 空闲休眠）**：无需常驻守护进程，Agent 在多步视觉调用（如全景 → 2x 放大 → 微距对焦）中传 `keep_warm=true` 即可保持热态与焦距、同 fd 快速热变焦（~390ms），任务结束传 `keep_warm=false`、超时或退出即刻断电。
   - **跨进程热待机守护模式（可选 `tspi-cam daemon --idle-timeout 15`）**：多进程共享热态管线（同参数后续拍照 `< 150 ms`），空闲超时或 `tspi-cam off` 彻底休眠。
4. **原生 AI Agent 接口（CLI JSON + Python SDK + 精简低污染 MCP Server）**
   - `tspi-cam ... --json`：所有命令均支持稳定 JSON 输出；支持 `tspi-cam config --rotation 0|90|180|270` 持久化默认旋转角（单次传 `--rotation` 随时覆盖）。
   - `tspi-cam mcp`：内置零依赖 **MCP stdio 服务**，提供精简 Schema、`<=128 KiB` 内联预览防爆上下文、`initialize.instructions` 与 `agy` 专用 `instructions.md` 速查指引，板端 `agy` 与 `codex` 可高效调用并直接感知视觉图像。

---

## 硬件拓扑（已实测）

| 模块 | 设备节点 / 地址 | 说明 |
| :--- | :--- | :--- |
| 图像传感器 | `i2c-5 @ 0x37` / `/dev/v4l-subdev7` | Sony IMX415（4-lane MIPI-CSI，支持 Runtime PM `suspended`/`active`） |
| 自动对焦马达 | `i2c-5 @ 0x0c` | DW9714 兼容 10-bit VCM 音圈马达（`0`=无穷远，`1023`=微距，`PD=1` 断电） |
| ISP 主通道 | `/dev/video-camera0` → `/dev/video42` | `rkisp_mainpath`（支持硬件裁剪 `crop` 与 `32x32..3840x2160` 缩放） |
| ISP 3A 服务 | `rkaiq_3A_server` | 自动曝光（AE）与自动白平衡（AWB） |

---

## 板端安装

```bash
sudo bash scripts/install_on_board.sh
```

安装完成后 `lckfb` 与 `root` 均可直接运行 `tspi-cam`（无需 `sudo`）。

---

## 快速上手

### 1. CLI 用法

```bash
# 查看摄像头硬件与功耗状态（不唤醒传感器）
tspi-cam status --json

# 按需拍一张 1080p 自动对焦照片，拍完立刻休眠断电
tspi-cam capture -o /tmp/snap.jpg --res 1080p --af auto --json

# 4K 全分辨率拍照 + 2 倍无损中心放大
tspi-cam capture -o /tmp/zoom2x.jpg --res 1080p --zoom 2.0 --center 0.5,0.5 --af auto --json

# 拍摄 5 秒 1080p 30fps H.264 硬件编码视频，拍完自动关机
tspi-cam video -o /tmp/clip.mp4 --duration 5 --res 1080p --fps 30 --codec h264 --json

# 手动对焦到近景/微距，并拍照
tspi-cam capture -o /tmp/macro.jpg --res 4k --focus-pos macro --json

# 强制立即关闭摄像头并切断 VCM 线圈电流
tspi-cam off --json

# 运行全套硬件自检
tspi-cam selftest --json
```

### 2. Python SDK 用法

```python
from tspi_cam import CameraConfig, FocusConfig, IMX415Camera

# 方式一：单次按需拍照（拍完立刻休眠）
result = IMX415Camera.quick_capture(
    "/tmp/agent_view.jpg",
    CameraConfig(width=1920, height=1080, zoom=1.5, focus=FocusConfig(mode="auto")),
)
print(result.path, result.sensor_power_after, result.vcm_powered_down)

# 方式二：上下文管理器（多连拍保持热启动，退出 with 自动彻底休眠）
with IMX415Camera(CameraConfig(width=1920, height=1080)) as cam:
    cam.autofocus()
    r1 = cam.snap("/tmp/shot1.jpg")
    cam.set_zoom(2.5, center_x=0.6, center_y=0.4)
    r2 = cam.snap("/tmp/shot2.jpg", focus_mode="keep")
# 离开 with 后：IMX415 -> suspended，VCM -> PD=1 (0 mA)
```

### 3. 接入板端 Agent（MCP Server）

板端安装脚本已自动为 `agy` 注册 `tspi_cam` MCP 服务，也可手动配置：

- **Antigravity CLI (`agy`)**：
  ```bash
  agy mcp add tspi_cam tspi-cam mcp
  agy mcp list
  ```
- **Codex (`~/.codex/config.toml`)**：
  ```toml
  [mcp_servers.tspi_cam]
  command = "/usr/local/bin/tspi-cam"
  args = ["mcp"]
  ```

可用 MCP 工具（6 个）：`camera_status`、`camera_capture`（支持 4K/PNG 大图自动硬件缩略图内联防爆上下文）、`camera_focus`、`camera_burst`、`camera_record_video`、`camera_power_off`。

---

## 可选扩展模块（完全解耦，可剥离）

- **轻量级可视化控制台**：[`console/`](./console/README.md)（独立子包 `tspi-imx415-cam-console` / `tspi-cam-console`，默认不随核心驱动安装，需时可通过 `sudo bash scripts/install_on_board.sh --with-console` 或 `sudo bash console/scripts/install_console.sh` 选装，支持按需拍照、实时取景、点选变焦/对焦 ROI、CDAF 曲线可视化、MP4 回放与一键断电）。

---

## Git 开发与 PR 协作流程

本项目采用 **受保护主干 + 分支 PR + 独立严苛审阅** 的协作模式，确保核心驱动稳定性与硬件零空闲功耗底线（详细规则见 [AGENTS.md](./AGENTS.md)）：

### 1. 分支策略与改动分级

- **`main` 主干**：始终保持可部署、全量测试通过的稳定状态；**禁止将非微小改动直接提交至 `main`**。
- **改动分级**：仅几十行以内的微小改动（如少量文档补全、单点小修）可直接提交；其余所有功能开发、缺陷修复、重构优化均必须走完整 PR 闭环。
- **分支命名**：从最新 `main` 切出语义化分支——`feat/<topic>`、`fix/<topic>`、`refactor/<topic>`、`docs/<topic>`。
- **提交规范**：使用 Conventional Commits 前缀（`feat:` / `fix:` / `refactor:` / `docs:`），保持单次提交职责单一、无临时文件或敏感信息。

### 2. 标准 PR 闭环步骤

1. **同步主干并新建分支**：基于最新 `origin/main` 创建功能/修复分支。
2. **开发与双端验证**：
   - **本地检查**：通过 `pyflakes`、`flake8 --select=F,E9,W6,E7`、`mypy --platform linux`、`node --check` 及核心/控制台 `unittest`。
   - **板端实机 E2E**：涉及驱动、对焦、ISP、编码、MCP 或控制台改动时，必须在 RK3576 实机以非 `root` 用户（`lckfb`）跑通全量 E2E，并确认核心/`console/`解耦边界与零空闲功耗（`runtime_status == "suspended"`、`vcm_state.power_down == true`、`low_power_idle == true`）。
3. **推送分支并发起 PR**：使用 `gh pr create` 提 PR 至 `main`，说明改动范围、风险点与实测证据。
4. **独立严苛审阅（一 PR 一新线程）**：为每个新 PR 拉起全新独立的 Gemini 4 Neon 审阅线程（不复用历史 PR 线程）；仅提供简明客观的硬件背景、PR 链接与验证信息，避免冗长上下文干扰判断；审阅方以对抗视角直查 diff 并在本地独立复验。
5. **多轮迭代直至认可**：若审阅方提出 `CHANGES REQUESTED`，在同一 PR 分支逐条修复、补充回归测试并重测推送，由同一审阅线程继续复审。
6. **审阅方合并关闭与主干同步**：仅当审阅方明确给出 `APPROVED` 后，由**审阅方**执行 Squash 合并并删除远端分支；随后开发方同步本地 `main`，并在需要时更新板端部署。

### 3. 常用命令速查

```bash
# 1. 同步主干并切出新分支
git checkout main && git pull --ff-only origin main
git checkout -b feat/<topic>

# 2. 提交、推送并创建 PR
git add -A && git commit -m "feat: <summary>"
git push -u origin feat/<topic>
gh pr create --base main --head feat/<topic> --title "<title>" --body "<summary & verification>"

# 3. 审阅方批准后合并关闭（由审阅方执行）
gh pr merge <pr-number> --squash --delete-branch

# 4. 合并后同步本地主干并清理远端已删分支引用
git checkout main && git pull --ff-only origin main && git fetch --prune origin
```

### 4. 相关文档

- 开发进度、硬件探索发现与已知待优化问题归档：[docs/DEVELOPMENT_STATUS.md](./docs/DEVELOPMENT_STATUS.md)
- Agent 开发与独立审阅强制规范：[AGENTS.md](./AGENTS.md)

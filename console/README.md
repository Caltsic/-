# Optional Lightweight Visual Camera Console (`tspi-cam-console`)

面向 **TaishanPi 3M (RK3576) + IMX415** 的**完全独立、可剥离、发布可选**轻量级 Web 可视化控制台。

## 解耦与可剥离设计原则
- **零侵入主驱动**：`src/tspi_cam/` 与根 `pyproject.toml` 对本模块**零依赖、零引用**；直接删除整个 `console/` 目录，主驱动、CLI、Daemon、MCP 与核心测试仍 100% 正常工作。
- **独立可选发布**：本模块拥有独立的 `console/pyproject.toml`（包名 `tspi-imx415-cam-console`，命令 `tspi-cam-console`），仅调用 `tspi_cam` 的公开 API，零第三方 Python 依赖、零外部前端 CDN（离线可用）。
- **零空闲功耗不变量**：
  - 打开网页或轮询状态仅做只读查询，**绝不唤醒 IMX415**（保持 `suspended`、`VCM 0 mA`）。
  - 点击 **按需拍照 / 连拍 / 录像 / 自动对焦** 拍完后立刻休眠断电。
  - **实时取景（MJPEG）** 需显式点击开启；一旦点击停止、关闭浏览器标签页、触发空闲超时（默认 30s）、超过单次最长预览时长（默认 300s）或收到 `SIGINT`/`SIGTERM`，立即关闭 V4L2 流并下发 VCM `PD=1`。

## 安装与卸载（可选）

```bash
# 仅安装核心驱动（默认不包含控制台）
sudo bash scripts/install_on_board.sh

# 可选：连同控制台一并安装
sudo bash scripts/install_on_board.sh --with-console

# 或单独安装 / 彻底卸载控制台（不影响核心驱动）
sudo bash console/scripts/install_console.sh
sudo bash console/scripts/uninstall_console.sh
```

## 快速启动与访问

### 方式 1：本地安全模式 + USB ADB 端口转发（推荐）
在开发板上启动（默认仅监听 `127.0.0.1:8080`）：
```bash
tspi-cam-console --host 127.0.0.1 --port 8080 --idle-timeout 30
```
在电脑端执行端口转发后，直接在浏览器打开 `http://127.0.0.1:8080`：
```bash
adb forward tcp:8080 tcp:8080
```

### 方式 2：局域网直连（建议加 `--token` 访问令牌）
```bash
tspi-cam-console --host 0.0.0.0 --port 8080 --token my-secret-token --idle-timeout 30
```
局域网浏览器访问 `http://<开发板IP>:8080` 并输入令牌即可使用。

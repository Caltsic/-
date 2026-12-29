# AGENTS.md — Development & Review Workflow

This repository provides a low-power, on-demand MIPI-CSI IMX415 autofocus camera driver, CLI, Python SDK, warm daemon, and MCP server for the **LCSC TaishanPi 3M (RK3576)**.

## Mandatory Git & PR Review Workflow

1. **Initial Baseline (`main`)**:
   - The Round 1 baseline implementation lives on `main`.
2. **All Subsequent Non-Trivial Changes (> ~few dozen lines)**:
   - **NEVER commit directly to `main`.**
   - Create a dedicated feature/fix branch from `main` (e.g. `feat/<topic>`, `fix/<topic>`, `refactor/<topic>`).
   - Push the branch and open a GitHub Pull Request against `main` via `gh pr create`.
   - **Mandatory Fresh-Thread Strict Review**:
     - After opening the PR, actively spawn a **brand-new, independent review thread/agent using Gemini 4 Neon** in this project.
     - Keep the reviewer brief **concise and objective**: provide only the essential hardware target (TaishanPi 3M RK3576, IMX415 `5-0037`, DW9714-compatible VCM `i2c-5 0x0c`, RKISP MPLANE + `rkaiq_3A_server`), PR number/URL, scope summary, and verification evidence — **never dump massive conversation history or persuasive rationale that could bias or cloud its independent judgment**.
     - Require a **strict, adversarial review**: audit the diff and affected files directly, scrutinize edge cases, power-down invariants, decoupling boundaries, regressions, and unnecessary complexity, and reject any defect before approval.
     - Address every review comment on the same PR branch until the reviewer explicitly approves.
     - **The reviewer merges and closes the PR** once completely satisfied.
   - **One Fresh Thread Per PR**: Every subsequent PR MUST spawn a brand-new reviewer thread rather than reusing a previous PR's review thread.

## Engineering & Hardware Safety Rules

1. **Zero Idle Power Guarantee**:
   - Closing a camera session (normally, on exception, on `SIGINT`/`SIGTERM`, or on daemon idle timeout) MUST always:
     1. Issue `VIDIOC_STREAMOFF`, unmap buffers, and close the V4L2 fd so IMX415 returns to `runtime_status == suspended`.
     2. Issue VCM power-down (`[0x80, 0x00]`, `PD=1`) to `i2c-5 0x0c` so the AF coil draws 0 mA.
     3. Release the cross-process `flock`.
2. **Real-Hardware Verification**:
   - Always run unit tests (`pytest` / `unittest`) AND verify against the real RK3576 board when modifying V4L2 ioctls, VCM control, ISP crop/zoom, autofocus, encoder pipelines, or power lifecycle.
3. **Agent-First Stability**:
   - CLI subcommands must support `--json` with stable, machine-parseable output and clean exit codes.
   - Never leak open FDs, orphaned GStreamer processes, or stale lock files.

#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INSTALL_ROOT="/opt/imx415-cam"
WITH_CONSOLE=0

for arg in "$@"; do
    case "${arg}" in
        --with-console)
            WITH_CONSOLE=1
            ;;
        -h|--help)
            echo "Usage: $0 [--with-console]"
            exit 0
            ;;
        *)
            echo "Unknown option: ${arg}" >&2
            exit 2
            ;;
    esac
done

echo "[1/5] Syncing source cleanly to ${INSTALL_ROOT}..."
mkdir -p "${INSTALL_ROOT}"
if [ "${REPO_DIR}" != "${INSTALL_ROOT}" ]; then
    rm -rf "${INSTALL_ROOT}/src" "${INSTALL_ROOT}/tests" "${INSTALL_ROOT}/scripts" "${INSTALL_ROOT}/docs"
    cp -r "${REPO_DIR}/src" "${REPO_DIR}/tests" "${REPO_DIR}/scripts" "${REPO_DIR}/pyproject.toml" "${REPO_DIR}/README.md" "${INSTALL_ROOT}/"
    if [ -d "${REPO_DIR}/docs" ]; then
        cp -r "${REPO_DIR}/docs" "${INSTALL_ROOT}/"
    fi
fi

echo "[2/5] Installing tspi_cam Python package and /usr/local/bin/tspi-cam..."
SITE_DIR="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
echo "${INSTALL_ROOT}/src" > "${SITE_DIR}/tspi_cam.pth"

cat <<'EOF' > /usr/local/bin/tspi-cam
#!/usr/bin/env python3
from tspi_cam.cli import main
raise SystemExit(main())
EOF
chmod 755 /usr/local/bin/tspi-cam

echo "[3/5] Configuring non-root camera, I2C VCM permissions, and /run/tspi-cam runtime dir..."
groupadd -f i2c || true
install -m 644 "${INSTALL_ROOT}/scripts/99-tspi-imx415.rules" /etc/udev/rules.d/99-tspi-imx415.rules
install -m 644 "${INSTALL_ROOT}/scripts/tspi-cam.tmpfiles.conf" /etc/tmpfiles.d/tspi-cam.conf
if id lckfb >/dev/null 2>&1; then
    usermod -aG video,i2c lckfb || true
fi
mkdir -p /run/tspi-cam
chown root:video /run/tspi-cam
chmod 2775 /run/tspi-cam
systemd-tmpfiles --create /etc/tmpfiles.d/tspi-cam.conf >/dev/null 2>&1 || true

udevadm control --reload-rules >/dev/null 2>&1 || true
udevadm trigger --subsystem-match=i2c-dev --subsystem-match=video4linux --subsystem-match=media >/dev/null 2>&1 || true
chgrp i2c /dev/i2c-5 2>/dev/null || true
chmod 660 /dev/i2c-5 2>/dev/null || true

echo "[4/5] Installing non-root systemd daemon service (disabled by default for zero background overhead)..."
install -m 644 "${INSTALL_ROOT}/scripts/tspi-cam-daemon.service" /etc/systemd/system/tspi-cam-daemon.service
systemctl daemon-reload >/dev/null 2>&1 || true

echo "[5/5] Registering MCP server and concise instructions for on-board agents (agy / codex) if installed..."
if command -v agy >/dev/null 2>&1 && id lckfb >/dev/null 2>&1; then
    su - lckfb -c 'agy mcp add tspi_cam tspi-cam mcp' >/dev/null 2>&1 || true
    if [ -f "${INSTALL_ROOT}/docs/mcp_instructions.md" ]; then
        su - lckfb -c 'mkdir -p "$HOME/.gemini/antigravity-cli/mcp/tspi_cam"' >/dev/null 2>&1 || true
        AGY_MCP_DIR="/home/lckfb/.gemini/antigravity-cli/mcp/tspi_cam"
        if [ -d "${AGY_MCP_DIR}" ]; then
            install -m 644 -o lckfb -g lckfb "${INSTALL_ROOT}/docs/mcp_instructions.md" "${AGY_MCP_DIR}/instructions.md"
        fi
    fi
fi

echo "Done! Verify with: tspi-cam status --json"

if [ "${WITH_CONSOLE}" -eq 1 ]; then
    if [ -f "${REPO_DIR}/console/scripts/install_console.sh" ]; then
        echo "[optional] Installing decoupled camera web console..."
        bash "${REPO_DIR}/console/scripts/install_console.sh"
    else
        echo "[optional] console/ directory not present; skipping optional console install."
    fi
fi

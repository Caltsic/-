#!/usr/bin/env bash
set -euo pipefail
umask 022

CONSOLE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INSTALL_ROOT="/opt/imx415-cam-console"

if ! python3 -c "import tspi_cam" >/dev/null 2>&1; then
    echo "ERROR: Core 'tspi_cam' driver is not installed. Run 'sudo bash scripts/install_on_board.sh' first." >&2
    exit 1
fi

echo "[1/3] Syncing optional console module to ${INSTALL_ROOT}..."
mkdir -p "${INSTALL_ROOT}"
if [ "${CONSOLE_DIR}" != "${INSTALL_ROOT}" ]; then
    rm -rf "${INSTALL_ROOT}/src" "${INSTALL_ROOT}/tests" "${INSTALL_ROOT}/scripts"
    cp -r "${CONSOLE_DIR}/src" "${CONSOLE_DIR}/tests" "${CONSOLE_DIR}/scripts" "${CONSOLE_DIR}/pyproject.toml" "${CONSOLE_DIR}/README.md" "${INSTALL_ROOT}/"
fi
chown -R root:root "${INSTALL_ROOT}"
chmod -R go-w,a+rX "${INSTALL_ROOT}"
chmod 755 "${INSTALL_ROOT}/scripts/"*.sh

echo "[2/3] Installing optional tspi_cam_console package and /usr/local/bin/tspi-cam-console..."
SITE_DIR="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
echo "${INSTALL_ROOT}/src" > "${SITE_DIR}/tspi_cam_console.pth"
chmod 644 "${SITE_DIR}/tspi_cam_console.pth"

cat <<'EOF' > /usr/local/bin/tspi-cam-console
#!/usr/bin/env python3
from tspi_cam_console.cli import main
raise SystemExit(main())
EOF
chmod 755 /usr/local/bin/tspi-cam-console

echo "[3/3] Installing optional systemd service (disabled by default)..."
install -m 644 "${INSTALL_ROOT}/scripts/tspi-cam-console.service" /etc/systemd/system/tspi-cam-console.service
systemctl daemon-reload >/dev/null 2>&1 || true

echo "Done! Start locally with: tspi-cam-console --host 127.0.0.1 --port 8080"
echo "To remove completely without affecting tspi-cam: sudo bash ${INSTALL_ROOT}/scripts/uninstall_console.sh"

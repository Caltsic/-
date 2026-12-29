#!/usr/bin/env bash
set -euo pipefail

INSTALL_ROOT="/opt/imx415-cam-console"
SITE_DIR="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"

echo "Removing optional tspi-cam-console (core tspi-cam driver remains completely untouched)..."
systemctl disable --now tspi-cam-console.service >/dev/null 2>&1 || true
rm -f /etc/systemd/system/tspi-cam-console.service
systemctl daemon-reload >/dev/null 2>&1 || true
rm -f /usr/local/bin/tspi-cam-console
rm -f "${SITE_DIR}/tspi_cam_console.pth"
rm -rf "${INSTALL_ROOT}"

echo "Optional console cleanly removed."

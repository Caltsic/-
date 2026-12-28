#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INSTALL_ROOT="/opt/imx415-cam"

echo "[1/4] Syncing source to ${INSTALL_ROOT}..."
mkdir -p "${INSTALL_ROOT}"
if [ "${REPO_DIR}" != "${INSTALL_ROOT}" ]; then
    cp -r "${REPO_DIR}/src" "${REPO_DIR}/tests" "${REPO_DIR}/scripts" "${REPO_DIR}/pyproject.toml" "${REPO_DIR}/README.md" "${INSTALL_ROOT}/"
fi

echo "[2/4] Installing tspi_cam Python package and /usr/local/bin/tspi-cam..."
SITE_DIR="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
echo "${INSTALL_ROOT}/src" > "${SITE_DIR}/tspi_cam.pth"

cat <<'EOF' > /usr/local/bin/tspi-cam
#!/usr/bin/env python3
from tspi_cam.cli import main
raise SystemExit(main())
EOF
chmod 755 /usr/local/bin/tspi-cam

echo "[3/4] Configuring non-root camera & I2C VCM permissions (udev + i2c group)..."
install -m 644 "${INSTALL_ROOT}/scripts/99-tspi-imx415.rules" /etc/udev/rules.d/99-tspi-imx415.rules
if id lckfb >/dev/null 2>&1; then
    usermod -aG video,i2c lckfb || true
fi
udevadm control --reload-rules >/dev/null 2>&1 || true
udevadm trigger --subsystem-match=i2c-dev >/dev/null 2>&1 || true
chgrp i2c /dev/i2c-5 2>/dev/null || true
chmod 660 /dev/i2c-5 2>/dev/null || true

echo "[4/4] Installing optional systemd service (disabled by default for zero background overhead)..."
install -m 644 "${INSTALL_ROOT}/scripts/tspi-cam-daemon.service" /etc/systemd/system/tspi-cam-daemon.service
systemctl daemon-reload >/dev/null 2>&1 || true

echo "Done! Verify with: tspi-cam status --json"

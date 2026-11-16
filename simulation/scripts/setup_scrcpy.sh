#!/usr/bin/env bash
# Install the official Genymobile scrcpy Linux build (no root needed) for
# tablet camera ingestion (simulation/finger_sim/tablet_camera.py).
#
# Usage:
#   bash simulation/scripts/setup_scrcpy.sh
#
# Environment overrides:
#   SCRPCY_VERSION           pinned release tag (default v5.0.1)
#   TABLET_CAMERA_SCRCPY_DIR install directory (default ~/.local/share/finger-control/scrcpy)
#
# The tablet is already ADB-paired; this script does NOT touch pairing.
# It downloads and verifies the pinned tarball against the official
# SHA256SUMS.txt, extracts it, and prints the env vars tablet_camera.py needs.
set -euo pipefail

SCRPCY_VERSION="${SCRPCY_VERSION:-v5.0.1}"
INSTALL_DIR="${TABLET_CAMERA_SCRCPY_DIR:-$HOME/.local/share/finger-control/scrcpy}"
ASSET="scrcpy-linux-x86_64-${SCRPCY_VERSION}"
TARGET_DIR="${INSTALL_DIR}/${ASSET}"
SCRPCY_BIN="${TARGET_DIR}/scrcpy"

if [[ -x "${SCRPCY_BIN}" ]] && "${SCRPCY_BIN}" --version >/dev/null 2>&1; then
    echo "scrcpy ${SCRPCY_VERSION} already installed at ${SCRPCY_BIN}"
else
    mkdir -p "${INSTALL_DIR}"
    TMPDIR_DL="$(mktemp -d)"
    trap 'rm -rf "${TMPDIR_DL}"' EXIT
    BASE_URL="https://github.com/Genymobile/scrcpy/releases/download/${SCRPCY_VERSION}"
    echo "Downloading ${ASSET}.tar.gz ..."
    curl -fsSL -o "${TMPDIR_DL}/${ASSET}.tar.gz" "${BASE_URL}/${ASSET}.tar.gz"
    curl -fsSL -o "${TMPDIR_DL}/SHA256SUMS.txt" "${BASE_URL}/SHA256SUMS.txt"
    (cd "${TMPDIR_DL}" && grep " ${ASSET}.tar.gz\$" SHA256SUMS.txt | sha256sum -c -)
    tar -xzf "${TMPDIR_DL}/${ASSET}.tar.gz" -C "${INSTALL_DIR}"
    "${SCRPCY_BIN}" --version
    echo "Installed ${SCRPCY_BIN}"
fi

cat <<EOF

Add to your shell (or pixi activation env) so tablet_camera.py finds the tools:

  export TABLET_CAMERA_SCRCPY="${SCRPCY_BIN}"

adb: tablet_camera.py uses TABLET_CAMERA_ADB if set, else \`adb\` from PATH,
else \$HOME/Android/Sdk/platform-tools/adb. Existing pairing is reused;
the script never re-pairs.

scrcpy is the pinned official Genymobile Linux binary installed above;
Python dependencies (PyAV, the "av" package) are managed by the project's
Pixi environment (simulation/pixi.toml).
EOF

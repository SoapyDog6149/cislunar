#!/usr/bin/env bash
# Auto-discover or fetch the latest CI-cached Yocto ARM64 kernel + rootfs image
# into yocto/build/ so Cislunar boots YOCTO-QEMU automatically when qemu-system-aarch64 is present.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$REPO_ROOT/yocto/build"
mkdir -p "$DEST"

if [ -f "$DEST/Image" ] && [ -f "$DEST/cislunar-fsw-image-qemuarm64.ext4" ]; then
    echo "[yocto] Cached image already present in $DEST"
    exit 0
fi

if command -v gh >/dev/null 2>&1; then
    echo "[yocto] Downloading latest cislunar-yocto-qemuarm64 CI artifact via gh..."
    gh run download --name cislunar-yocto-qemuarm64 --dir "$DEST" || {
        echo "[yocto] No CI artifact available yet. Run scripts/build_yocto_image.sh locally or trigger build-yocto-image.yml."
        exit 0
    }
    echo "[yocto] Downloaded into $DEST"
else
    echo "[yocto] 'gh' CLI not found. Place Image and cislunar-fsw-image-qemuarm64.ext4 in $DEST, or run scripts/build_yocto_image.sh."
fi

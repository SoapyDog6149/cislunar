#!/usr/bin/env bash
# Launch real `qemu-system-aarch64` booting `cislunar-fsw-image` and exposing
# `cislunar-vbus-proto` on TCP 127.0.0.1:9200 for Cislunar (`CISLUNAR_YOCTO_ADDR=127.0.0.1:9200`).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEPLOY="${YOCTO_DEPLOY:-$REPO_ROOT/build/yocto/build-qemuarm64/tmp/deploy/images/qemuarm64}"
KERNEL="${KERNEL:-$DEPLOY/Image}"
ROOTFS="${ROOTFS:-$DEPLOY/cislunar-fsw-image-qemuarm64.ext4}"
VBUS_PORT="${VBUS_PORT:-9200}"

if ! command -v qemu-system-aarch64 >/dev/null 2>&1; then
    echo "ERROR: qemu-system-aarch64 not found on PATH. Install with: sudo apt-get install qemu-system-arm" >&2
    exit 1
fi
if [ ! -f "$KERNEL" ] || [ ! -f "$ROOTFS" ]; then
    echo "ERROR: Yocto artifacts missing ($KERNEL / $ROOTFS). Run ./scripts/build_yocto_image.sh first." >&2
    exit 1
fi

echo "[qemu] booting Yocto ARM64 flight computer -> VBUS TCP 127.0.0.1:$VBUS_PORT"
echo "[qemu] start Cislunar with: CISLUNAR_YOCTO_ADDR=127.0.0.1:$VBUS_PORT cargo run --release -p ui"

exec qemu-system-aarch64 \
    -machine virt -cpu cortex-a57 -smp 2 -m 256M \
    -nographic \
    -kernel "$KERNEL" \
    -drive "file=$ROOTFS,if=virtio,format=raw" \
    -append "root=/dev/vda rw console=ttyAMA0 quiet" \
    -device virtio-serial-pci \
    -chardev "socket,id=vbus0,host=127.0.0.1,port=$VBUS_PORT,server=on,wait=off" \
    -device "virtserialport,chardev=vbus0,name=vport0p1"

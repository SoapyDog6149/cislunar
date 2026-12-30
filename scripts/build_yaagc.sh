#!/usr/bin/env bash
# Optional helper to build upstream VirtualAGC yaAGC out-of-tree for local IPC use.
# Upstream yaAGC is GPLv2 and stays completely outside the Cislunar Rust workspace.
set -euo pipefail
DEST="${1:-/tmp/virtualagc-build}"
if [ ! -d "$DEST" ]; then
    git clone --depth 1 https://github.com/virtualagc/virtualagc.git "$DEST"
fi
make -C "$DEST/yaAGC"
echo "[yaAGC] Built binary at: $DEST/yaAGC/yaAGC"
echo "[yaAGC] Run with: $DEST/yaAGC/yaAGC --core=/path/to/Luminary099.bin --port=19697"

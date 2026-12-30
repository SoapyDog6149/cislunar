#!/usr/bin/env bash
# Reproducible Yocto Project (Scarthgap / qemuarm64) image build for Cislunar's
# flight computer (`cislunar-fsw-image` + `cislunar-fswd` + `fswctl`).
# Uses CROPS (`crops/poky:ubuntu-22.04`) via Docker so host distro packages never pollute the build.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
YOCTO_WORK="${YOCTO_WORK:-$REPO_ROOT/build/yocto}"
POKY_BRANCH="${POKY_BRANCH:-scarthgap}"
MACHINE="${MACHINE:-qemuarm64}"

mkdir -p "$YOCTO_WORK"
if [ ! -d "$YOCTO_WORK/poky" ]; then
    echo "[yocto] cloning poky ($POKY_BRANCH)..."
    git clone --depth 1 -b "$POKY_BRANCH" https://git.yoctoproject.org/poky "$YOCTO_WORK/poky"
fi

echo "[yocto] building cislunar-fsw-image for MACHINE=$MACHINE inside CROPS container..."
docker run --rm -i \
    -v "$REPO_ROOT:/work:ro" \
    -v "$YOCTO_WORK:/yocto" \
    crops/poky:ubuntu-22.04 \
    --workdir=/yocto \
    bash -lc "
        set -euo pipefail
        source /yocto/poky/oe-init-build-env /yocto/build-$MACHINE
        bitbake-layers add-layer /work/yocto/meta-cislunar || true
        grep -q 'MACHINE ?= \"$MACHINE\"' conf/local.conf || echo 'MACHINE = \"$MACHINE\"' >> conf/local.conf
        grep -q 'INHERIT += \"externalsrc\"' conf/local.conf || cat <<'EOF' >> conf/local.conf
INHERIT += \"externalsrc\"
EXTERNALSRC:pn-cislunar-fswd = \"/work/crates/fc-yocto\"
EXTERNALSRC_BUILD:pn-cislunar-fswd = \"/yocto/build-$MACHINE/tmp/fswd-build\"
EOF
        bitbake cislunar-fsw-image
    "

echo "[yocto] build complete. Artifacts:"
echo "  Kernel: $YOCTO_WORK/build-$MACHINE/tmp/deploy/images/$MACHINE/Image"
echo "  RootFS: $YOCTO_WORK/build-$MACHINE/tmp/deploy/images/$MACHINE/cislunar-fsw-image-$MACHINE.ext4"

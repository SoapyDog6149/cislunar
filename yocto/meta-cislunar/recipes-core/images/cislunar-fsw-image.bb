SUMMARY = "Minimal Yocto Linux ARM64 flight-computer image for Cislunar"
LICENSE = "MIT"

inherit core-image

IMAGE_FEATURES += "empty-root-password allow-root-login"
IMAGE_INSTALL += " \
    packagegroup-core-boot \
    busybox \
    cislunar-fswd \
"

# Keep rootfs ultra-lean for fast qemuarm64 boot (< 4 s)
IMAGE_ROOTFS_SIZE ?= "32768"
IMAGE_FSTYPES = "ext4 cpio.gz"

# Create /dev/cislunar virtual device directory on first boot
create_cislunar_dev_mount() {
    install -d ${IMAGE_ROOTFS}/dev/cislunar
}
ROOTFS_POSTPROCESS_COMMAND += "create_cislunar_dev_mount; "

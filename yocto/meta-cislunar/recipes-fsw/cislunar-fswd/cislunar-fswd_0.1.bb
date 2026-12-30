SUMMARY = "Cislunar flight-software daemon (cislunar-fswd) and CLI (fswctl)"
DESCRIPTION = "Deterministic Rust flight-software daemon speaking cislunar-vbus-proto (CRC-32 framed) over virtio-serial or TCP."
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/MIT;md5=0835ade698e0bcf8506ecda2f7b4f302"

inherit cargo update-rc.d

# Point EXTERNALSRC or SRC_URI to the Cislunar workspace crate crates/fc-yocto
SRC_URI = " \
    file://cislunar-fswd.init \
"

INITSCRIPT_NAME = "cislunar-fswd"
INITSCRIPT_PARAMS = "defaults 90 10"

# When built via scripts/build_yocto_image.sh, EXTERNALSRC is bound to /work/crates/fc-yocto
CARGO_SRC_DIR = ""

do_install:append() {
    install -d ${D}${sysconfdir}/init.d
    install -m 0755 ${WORKDIR}/cislunar-fswd.init ${D}${sysconfdir}/init.d/cislunar-fswd
    install -d ${D}/dev/cislunar
}

FILES:${PN} += "${bindir}/cislunar-fswd ${bindir}/fswctl ${sysconfdir}/init.d/cislunar-fswd /dev/cislunar"

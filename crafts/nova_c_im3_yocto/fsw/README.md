# Nova-C IM-3 Yocto Linux Flight Software (`crafts/nova_c_im3_yocto/fsw/`)

Craft-owned Yocto Linux ARM64 daemon configuration (`cislunar-fswd`) and VM profile for `nova_c_im3_yocto`.
All guest identity (`hostname`, `app_user`, `root_user`), filesystem paths (`dev_dir`, `fsw_cfg_dir`, `ssr_mount`),
and VM hardware (`ram_mib`, `vcpus`, `boot_stages_s`, `watchdog_timeout_s`) are configured in `../flight_computer.toml`.

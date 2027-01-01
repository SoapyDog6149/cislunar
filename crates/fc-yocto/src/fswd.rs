//! Real flight-software daemon (`cislunar-fswd`) for Yocto Linux ARM64 guests and
//! host-loopback (`YOCTO-COMPAT`) execution over `cislunar-vbus-proto`.
//!
//! Phase 9: Fully craft-configurable VM / Linux environment (`YoctoVmConfig`):
//! zero hardcoded usernames, hostnames, paths, or hardware specs.

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::vbus_devd::VBusDevd;

use crate::protocol::{
    VBusActuatorCmd, VBusBusStatusFrame, VBusGpioPowerFrame, VBusIioFrame,
    VBusPeripheralCmd, VBusPeripheralManifest, VBusPwmFrame, VBusSensorFrame, VBusStage4TelemFrame,
    PHASE_APPROACH, PHASE_CRASHED, PHASE_LANDED, PHASE_ORBIT,
    PHASE_PDI_BRAKING, PHASE_TERMINAL, PHASE_TOUCHDOWN,
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FswSituationRule {
    pub label: String,
    pub phase_code: u8,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FswProcess {
    pub pid: u32,
    pub name: String,
    pub state: &'static str,
    pub rate_hz: u32,
    pub cpu_pct_x10: u32,
}

/// Complete craft-owned VM / Linux guest identity, filesystem, and hardware profile.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct YoctoVmConfig {
    #[serde(default = "def_hostname")]
    pub hostname: String,
    #[serde(default = "def_root_user")]
    pub root_user: String,
    #[serde(default = "def_app_user")]
    pub app_user: String,
    #[serde(default = "def_login_user")]
    pub default_login_user: String,
    #[serde(default = "def_shell_prompt")]
    pub shell_prompt: String,
    #[serde(default = "def_true")]
    pub auto_login: bool,
    #[serde(default = "def_true")]
    pub allow_sudo: bool,

    #[serde(default = "def_rootfs_path")]
    pub rootfs_path: String,
    #[serde(default = "def_kernel_path")]
    pub kernel_path: String,
    #[serde(default = "def_dev_dir")]
    pub dev_dir: String,
    #[serde(default = "def_fsw_bin_dir")]
    pub fsw_bin_dir: String,
    #[serde(default = "def_fsw_cfg_dir")]
    pub fsw_cfg_dir: String,
    #[serde(default = "def_log_dir")]
    pub log_dir: String,
    #[serde(default = "def_ssr_mount")]
    pub ssr_mount: String,
    #[serde(default = "def_init_system")]
    pub init_system: String,

    #[serde(default = "def_arch")]
    pub arch: String,
    #[serde(default = "def_ram_mib")]
    pub ram_mib: u32,
    #[serde(default = "def_vcpus")]
    pub vcpus: u8,
    #[serde(default = "def_serial_tty")]
    pub serial_tty: String,
    #[serde(default = "def_kernel_cmdline")]
    pub kernel_cmdline: String,
    /// Multi-stage power-on boot durations in seconds: [bootloader, kernel, init, fswd].
    #[serde(default = "def_boot_stages_s")]
    pub boot_stages_s: [f64; 4],
    #[serde(default = "def_watchdog_timeout_s")]
    pub watchdog_timeout_s: f64,
    #[serde(default = "def_cpu_clock_mhz")]
    pub cpu_clock_mhz: u32,
}

fn def_hostname() -> String { "cislunar-fcc".to_owned() }
fn def_root_user() -> String { "root".to_owned() }
fn def_app_user() -> String { "fsw".to_owned() }
fn def_login_user() -> String { "fsw".to_owned() }
fn def_shell_prompt() -> String { "{user}@{host}:~$ ".to_owned() }
fn def_true() -> bool { true }
fn def_rootfs_path() -> String { "yocto/build/cislunar-fsw-image-qemuarm64.ext4".to_owned() }
fn def_kernel_path() -> String { "yocto/build/Image-qemuarm64.bin".to_owned() }
fn def_dev_dir() -> String { "/dev/cislunar".to_owned() }
fn def_fsw_bin_dir() -> String { "/opt/fsw/bin".to_owned() }
fn def_fsw_cfg_dir() -> String { "/etc/fsw".to_owned() }
fn def_log_dir() -> String { "/var/log/fsw".to_owned() }
fn def_ssr_mount() -> String { "/mnt/ssr".to_owned() }
fn def_init_system() -> String { "busybox".to_owned() }
fn def_arch() -> String { "aarch64".to_owned() }
fn def_ram_mib() -> u32 { 256 }
fn def_vcpus() -> u8 { 2 }
fn def_serial_tty() -> String { "ttyAMA0".to_owned() }
fn def_kernel_cmdline() -> String { "console=ttyAMA0,115200 root=/dev/vda rw quiet".to_owned() }
fn def_boot_stages_s() -> [f64; 4] { [0.0, 0.0, 0.0, 0.0] }
fn def_watchdog_timeout_s() -> f64 { 2.5 }
fn def_cpu_clock_mhz() -> u32 { 1200 }

impl Default for YoctoVmConfig {
    fn default() -> Self {
        Self {
            hostname: def_hostname(),
            root_user: def_root_user(),
            app_user: def_app_user(),
            default_login_user: def_login_user(),
            shell_prompt: def_shell_prompt(),
            auto_login: true,
            allow_sudo: true,
            rootfs_path: def_rootfs_path(),
            kernel_path: def_kernel_path(),
            dev_dir: def_dev_dir(),
            fsw_bin_dir: def_fsw_bin_dir(),
            fsw_cfg_dir: def_fsw_cfg_dir(),
            log_dir: def_log_dir(),
            ssr_mount: def_ssr_mount(),
            init_system: def_init_system(),
            arch: def_arch(),
            ram_mib: def_ram_mib(),
            vcpus: def_vcpus(),
            serial_tty: def_serial_tty(),
            kernel_cmdline: def_kernel_cmdline(),
            boot_stages_s: def_boot_stages_s(),
            watchdog_timeout_s: def_watchdog_timeout_s(),
            cpu_clock_mhz: def_cpu_clock_mhz(),
        }
    }
}

impl YoctoVmConfig {
    pub fn active_user(&self) -> &str {
        if self.default_login_user.trim().is_empty() {
            &self.app_user
        } else {
            &self.default_login_user
        }
    }

    pub fn render_prompt(&self) -> String {
        self.shell_prompt
            .replace("{user}", self.active_user())
            .replace("{host}", &self.hostname)
    }

    pub fn total_boot_s(&self) -> f64 {
        self.boot_stages_s.iter().map(|v| v.max(0.0)).sum()
    }
}

/// Core flight-software daemon state running inside Yocto Linux (`cislunar-fswd`) or
/// host-loopback fallback, driven purely by incoming `cislunar-vbus-proto` packets.
#[derive(Clone, Debug)]
pub struct FswDaemon {
    pub vm_cfg: YoctoVmConfig,
    pub hostname: String,
    pub kernel_banner: String,
    pub is_live_qemu: bool,
    pub powered: bool,
    pub uptime_s: f64,
    pub boot_count: u32,
    pub boot_elapsed_s: f64,
    pub boot_complete: bool,
    pub boot_stage: String,
    pub frames_rx: u64,
    pub frames_tx: u64,
    pub crc_errors: u64,
    pub watchdog_kicks: u64,
    pub watchdog_bites: u32,
    pub cpu_temp_k: f64,
    pub cpu_heat_w: f64,
    pub thermal_throttled: bool,
    pub ram_used_mib: u32,
    pub tmpfs_used_mib: u32,
    pub ssr_used_mb: f32,
    pub ssr_cap_mb: f32,
    pub last_sensor: VBusSensorFrame,
    pub last_cmd: VBusActuatorCmd,
    /// Latest Stage 4 telem decoded from MsgKind::Stage4TelemFrame (None until first frame).
    pub last_stage4: Option<VBusStage4TelemFrame>,
    pub stage4_frames_rx: u32,
    pub dmesg: VecDeque<String>,
    pub fsw_log: VecDeque<String>,
    pub processes: Vec<FswProcess>,
    pub rules: Vec<FswSituationRule>,
    pub fsw_reload_count: u32,
    pub ssr_ring: VecDeque<String>,
    pub devd: VBusDevd,
}

impl FswDaemon {
    pub fn new(hostname: impl Into<String>, is_live_qemu: bool) -> Self {
        let mut cfg = YoctoVmConfig::default();
        cfg.hostname = hostname.into();
        Self::with_vm_config(cfg, is_live_qemu)
    }

    pub fn with_vm_config(vm_cfg: YoctoVmConfig, is_live_qemu: bool) -> Self {
        let init_bin = if vm_cfg.init_system.eq_ignore_ascii_case("systemd") {
            "/lib/systemd/systemd".to_owned()
        } else {
            "/sbin/init (busybox)".to_owned()
        };
        let kernel_banner = if is_live_qemu {
            format!(
                "Linux {} 6.6.54-yocto-standard #1 SMP PREEMPT {} GNU/Linux",
                vm_cfg.hostname, vm_cfg.arch
            )
        } else {
            format!(
                "cislunar-fswd 0.1.0 ({} {}MHz {}MB; YOCTO-COMPAT loopback)",
                vm_cfg.arch, vm_cfg.cpu_clock_mhz, vm_cfg.ram_mib
            )
        };
        let base_ram = (vm_cfg.ram_mib / 5).clamp(24, vm_cfg.ram_mib.saturating_sub(16).max(24));
        let dev_dir_init = vm_cfg.dev_dir.clone();
        let mut d = Self {
            hostname: vm_cfg.hostname.clone(),
            kernel_banner,
            is_live_qemu,
            powered: true,
            uptime_s: 0.0,
            boot_count: 0,
            boot_elapsed_s: 0.0,
            boot_complete: vm_cfg.total_boot_s() <= 1e-6,
            boot_stage: if vm_cfg.total_boot_s() <= 1e-6 {
                "READY".to_owned()
            } else {
                "BOOTLOADER".to_owned()
            },
            frames_rx: 0,
            frames_tx: 0,
            crc_errors: 0,
            watchdog_kicks: 0,
            watchdog_bites: 0,
            cpu_temp_k: 298.0,
            cpu_heat_w: 8.5,
            thermal_throttled: false,
            ram_used_mib: base_ram,
            tmpfs_used_mib: 6,
            ssr_used_mb: 12.4,
            ssr_cap_mb: 256.0,
            last_sensor: VBusSensorFrame::default(),
            last_stage4: None,
            stage4_frames_rx: 0,
            last_cmd: VBusActuatorCmd {
                watchdog_ok: true,
                situation: "ORBITAL COAST".to_owned(),
                ..Default::default()
            },
            dmesg: VecDeque::with_capacity(64),
            fsw_log: VecDeque::with_capacity(32),
            processes: vec![
                FswProcess { pid: 1, name: init_bin, state: "S", rate_hz: 1, cpu_pct_x10: 2 },
                FswProcess { pid: 42, name: format!("{}/cislunar-fswd", vm_cfg.fsw_bin_dir), state: "R", rate_hz: 200, cpu_pct_x10: 145 },
                FswProcess { pid: 48, name: "gnc-ctrl".to_owned(), state: "R", rate_hz: 200, cpu_pct_x10: 112 },
                FswProcess { pid: 53, name: "vbus-muxd".to_owned(), state: "S", rate_hz: 200, cpu_pct_x10: 64 },
                FswProcess { pid: 61, name: "telem-txd".to_owned(), state: "S", rate_hz: 20, cpu_pct_x10: 31 },
            ],
            rules: vec![
                FswSituationRule { label: "VEHICLE DESTROYED".into(), phase_code: PHASE_CRASHED },
                FswSituationRule { label: "SURFACE REST".into(), phase_code: PHASE_LANDED },
                FswSituationRule { label: "TOUCHDOWN SETTLE".into(), phase_code: PHASE_TOUCHDOWN },
                FswSituationRule { label: "TERMINAL DESCENT".into(), phase_code: PHASE_TERMINAL },
                FswSituationRule { label: "APPROACH".into(), phase_code: PHASE_APPROACH },
                FswSituationRule { label: "POWERED BRAKING".into(), phase_code: PHASE_PDI_BRAKING },
                FswSituationRule { label: "ORBITAL COAST".into(), phase_code: PHASE_ORBIT },
            ],
            vm_cfg,
            fsw_reload_count: 0,
            ssr_ring: VecDeque::with_capacity(64),
            devd: VBusDevd::new(dev_dir_init, is_live_qemu),
        };
        d.cold_boot();
        d
    }

    pub fn push_dmesg(&mut self, msg: impl Into<String>) {
        if self.dmesg.len() >= 64 {
            self.dmesg.pop_front();
        }
        self.dmesg.push_back(format!("[{:>7.3}] {}", self.uptime_s, msg.into()));
    }

    pub fn push_ssr_record(&mut self, rec: impl Into<String>) {
        if self.ssr_ring.len() >= 64 {
            self.ssr_ring.pop_front();
        }
        self.ssr_ring.push_back(rec.into());
        self.ssr_used_mb = (self.ssr_used_mb + 0.01).min(self.ssr_cap_mb);
    }

    pub fn push_fsw_log(&mut self, msg: impl Into<String>) {
        if self.fsw_log.len() >= 32 {
            self.fsw_log.pop_front();
        }
        self.fsw_log.push_back(format!("[{:>7.2}s] {}", self.uptime_s, msg.into()));
    }

    pub fn cold_boot(&mut self) {
        self.boot_count = self.boot_count.saturating_add(1);
        self.uptime_s = 0.0;
        self.boot_elapsed_s = 0.0;
        let total = self.vm_cfg.total_boot_s();
        self.boot_complete = total <= 1e-6;
        self.boot_stage = if self.boot_complete {
            "READY".to_owned()
        } else {
            "BOOTLOADER".to_owned()
        };
        self.dmesg.clear();
        self.fsw_log.clear();
        let banner = self.kernel_banner.clone();
        let dev_dir = self.vm_cfg.dev_dir.clone();
        let cfg_dir = self.vm_cfg.fsw_cfg_dir.clone();
        let ssr_mnt = self.vm_cfg.ssr_mount.clone();
        let init_sys = self.vm_cfg.init_system.clone();
        let tty = self.vm_cfg.serial_tty.clone();
        let ram = self.vm_cfg.ram_mib;
        let vcpus = self.vm_cfg.vcpus;
        let wdt = self.vm_cfg.watchdog_timeout_s;
        self.push_dmesg(format!("Booting {banner} (boot #{})", self.boot_count));
        self.push_dmesg(format!("Machine: {} vCPU(s) @ {} MHz, {} MiB RAM, console={}", vcpus, self.vm_cfg.cpu_clock_mhz, ram, tty));
        self.push_dmesg(format!("Init: {init_sys} | mounting {dev_dir} & {ssr_mnt} (cfg={cfg_dir})"));
        self.push_dmesg(format!("virtio-serial: vbus0 online -> cislunar-vbus-proto v1 (CRC-32, wdt={wdt:.1}s)"));
        if self.boot_complete {
            self.push_dmesg("cislunar-fswd[42]: guidance/RCAH control loop armed @ 200 Hz");
            self.push_fsw_log("fswd armed: 200 Hz nominal loop");
        } else {
            self.push_fsw_log(format!("boot sequence started (total {:.2}s)", total));
        }
    }

    pub fn on_crc_error(&mut self) {
        self.crc_errors = self.crc_errors.saturating_add(1);
    }

    pub fn on_power_rail(&mut self, powered: bool, bus_mv: u16) -> Option<String> {
        let was = self.powered;
        self.set_power_rail(powered, bus_mv);
        if was != self.powered {
            self.dmesg.back().cloned()
        } else {
            None
        }
    }

    pub fn set_power_rail(&mut self, powered: bool, bus_mv: u16) {
        let was = self.powered;
        self.powered = powered && bus_mv >= 18_000;
        if !was && self.powered {
            self.cold_boot();
            self.push_dmesg(format!("EPS rail restored ({:.1} V) -> warm restart", bus_mv as f32 / 1000.0));
        } else if was && !self.powered {
            self.boot_complete = false;
            self.boot_stage = "POWER_OFF".to_owned();
            self.last_cmd.throttle_cmd = 0.0;
            self.last_cmd.rcs_torque_cmd = [0.0; 3];
            self.last_cmd.watchdog_ok = false;
            self.last_cmd.situation = "FCC POWER LOSS".to_owned();
            self.push_dmesg(format!("EPS brownout ({:.1} V) -> CPU halted", bus_mv as f32 / 1000.0));
        }
    }

    /// Process one incoming `VBusSensorFrame` and compute the next `VBusActuatorCmd`.
    pub fn step_sensor(&mut self, seq: u32, s: &VBusSensorFrame) -> VBusActuatorCmd {
        self.frames_rx = self.frames_rx.saturating_add(1);
        let dt_s = if self.last_sensor.sim_time_s > 0.0 && s.sim_time_s > self.last_sensor.sim_time_s {
            (s.sim_time_s - self.last_sensor.sim_time_s).clamp(0.001, 0.5)
        } else {
            0.005
        };
        self.last_sensor = s.clone();
        self.uptime_s += dt_s;

        if !self.powered || s.bus_voltage_v < 18.0 {
            self.cpu_heat_w = 0.0;
            self.last_cmd = VBusActuatorCmd {
                seq_ack: seq,
                throttle_cmd: 0.0,
                tvc_pitch_rad: 0.0,
                tvc_yaw_rad: 0.0,
                rcs_torque_cmd: [0.0; 3],
                cpu_load_pct: 0.0,
                uptime_s: self.uptime_s as f32,
                watchdog_ok: false,
                situation: "FCC POWER LOSS".to_owned(),
            };
            return self.last_cmd.clone();
        }

        // Advance multi-stage power-on boot sequence (bootloader -> kernel -> init -> fswd -> READY).
        if !self.boot_complete {
            self.boot_elapsed_s += dt_s;
            let [b0, b1, b2, b3] = self.vm_cfg.boot_stages_s;
            let t0 = b0.max(0.0);
            let t1 = t0 + b1.max(0.0);
            let t2 = t1 + b2.max(0.0);
            let t3 = t2 + b3.max(0.0);
            let prev_stage = self.boot_stage.clone();
            if self.boot_elapsed_s < t0 {
                self.boot_stage = "BOOTLOADER".to_owned();
            } else if self.boot_elapsed_s < t1 {
                self.boot_stage = "KERNEL".to_owned();
            } else if self.boot_elapsed_s < t2 {
                self.boot_stage = "INIT".to_owned();
            } else if self.boot_elapsed_s < t3 {
                self.boot_stage = "FSWD".to_owned();
            } else {
                self.boot_complete = true;
                self.boot_stage = "READY".to_owned();
                self.push_dmesg("cislunar-fswd[42]: guidance/RCAH control loop armed @ 200 Hz");
                self.push_fsw_log("boot complete -> fswd READY");
            }
            if self.boot_stage != prev_stage && !self.boot_complete {
                let st = self.boot_stage.clone();
                self.push_dmesg(format!("boot stage -> {st}"));
            }
            if !self.boot_complete {
                self.cpu_heat_w = 11.5;
                self.last_cmd = VBusActuatorCmd {
                    seq_ack: seq,
                    throttle_cmd: 0.0,
                    tvc_pitch_rad: 0.0,
                    tvc_yaw_rad: 0.0,
                    rcs_torque_cmd: [0.0; 3],
                    cpu_load_pct: 68.0,
                    uptime_s: self.uptime_s as f32,
                    watchdog_ok: true,
                    situation: format!("BOOT: {}", self.boot_stage),
                };
                self.frames_tx = self.frames_tx.saturating_add(1);
                return self.last_cmd.clone();
            }
        }

        let situation = if s.crashed || s.phase_code == PHASE_CRASHED {
            "VEHICLE DESTROYED".to_owned()
        } else {
            self.rules
                .iter()
                .find(|r| r.phase_code == s.phase_code)
                .map(|r| r.label.clone())
                .unwrap_or_else(|| "FLIGHT EXEC".to_owned())
        };

        // Thermal throttling if CPU die overheats (> 358 K)
        self.thermal_throttled = self.cpu_temp_k > 358.0;
        let ctrl_scale = if self.thermal_throttled { 0.70 } else { 1.0 };

        let kp_rcs = -2.4_f32 * ctrl_scale;
        let rcs_torque_cmd = [
            (kp_rcs * s.omega_body[0] as f32).clamp(-1.0, 1.0),
            (kp_rcs * s.omega_body[1] as f32).clamp(-1.0, 1.0),
            (kp_rcs * s.omega_body[2] as f32).clamp(-1.0, 1.0),
        ];
        let tvc_pitch_rad = (-0.35 * ctrl_scale * s.omega_body[0] as f32).clamp(-0.095, 0.095);
        let tvc_yaw_rad = (-0.35 * ctrl_scale * s.omega_body[1] as f32).clamp(-0.095, 0.095);

        let throttle_cmd = if s.crashed || s.phase_code == PHASE_LANDED {
            0.0
        } else if s.throttle_meas > 0.01 {
            (s.throttle_meas as f32).clamp(0.0, 1.0)
        } else if s.phase_code == PHASE_TERMINAL && s.v_vert_mps < -3.0 {
            ((-s.v_vert_mps - 2.0) as f32 * 0.08).clamp(0.15, 0.90)
        } else {
            0.0
        };

        let cpu_load_pct = (24.0 + 12.0 * throttle_cmd + 2.5 * (s.rcs_mask.count_ones() as f32)).min(94.0);
        self.cpu_heat_w = 6.5 + 0.14 * (cpu_load_pct as f64) * (self.vm_cfg.vcpus.max(1) as f64 * 0.5);
        // Live RAM / tmpfs / SSR storage tracking
        let base_ram = (self.vm_cfg.ram_mib / 5).clamp(24, self.vm_cfg.ram_mib.saturating_sub(8).max(24));
        let log_mib = ((self.frames_rx / 500) as u32).min(self.vm_cfg.ram_mib / 8);
        self.ram_used_mib = (base_ram + log_mib).min(self.vm_cfg.ram_mib);
        self.tmpfs_used_mib = (6 + log_mib / 2).min(32);
        self.ssr_used_mb = (self.ssr_used_mb + (dt_s as f32) * 0.045).min(self.ssr_cap_mb);

        self.watchdog_kicks = self.watchdog_kicks.saturating_add(1);
        self.frames_tx = self.frames_tx.saturating_add(1);

        self.last_cmd = VBusActuatorCmd {
            seq_ack: seq,
            throttle_cmd,
            tvc_pitch_rad,
            tvc_yaw_rad,
            rcs_torque_cmd,
            cpu_load_pct,
            uptime_s: self.uptime_s as f32,
            watchdog_ok: !self.thermal_throttled,
            situation,
        };
        self.last_cmd.clone()
    }


    // ---- cislunar-vbus-proto v2 peripheral & per-rail power-gating handlers ----

    pub fn on_peripheral_manifest(&mut self, manifest: VBusPeripheralManifest) {
        let n_devs = manifest.buses.len()
            + manifest.iio_nodes.len()
            + manifest.valves.len()
            + manifest.pwm_nodes.len();
        self.devd.apply_manifest(manifest);
        self.push_dmesg(format!(
            "vbus-devd: mounted {} peripherals under {} [{}]",
            n_devs,
            self.devd.dev_dir,
            self.devd.backend_label()
        ));
    }

    pub fn on_iio_frame(&mut self, frame: VBusIioFrame) {
        self.devd.update_iio(frame);
    }

    /// Retain the latest Stage 4 telem (chilldown RTD, ullage P, NDL slant, IMU coning).
    pub fn on_stage4_telem_frame(&mut self, frame: VBusStage4TelemFrame) {
        self.last_stage4 = Some(frame);
        self.stage4_frames_rx = self.stage4_frames_rx.saturating_add(1);
    }

    pub fn format_stage4(&self) -> Vec<String> {
        match &self.last_stage4 {
            None => vec!["stage4: no frame received".to_owned()],
            Some(s) => vec![
                format!(
                    "stage4: rx={} feedline_k={:.3} lox_ullage_bar={:.3} lch4_ullage_bar={:.3}",
                    self.stage4_frames_rx, s.feedline_temp_k, s.lox_ullage_bar, s.lch4_ullage_bar
                ),
                format!(
                    "stage4: ndl_slant_m=[{:.3},{:.3},{:.3}] imu_coning_rad={:.6e}",
                    s.ndl_slant_m[0], s.ndl_slant_m[1], s.ndl_slant_m[2], s.imu_coning_sculling_rad
                ),
                format!(
                    "stage4: surf_v={:.3} esd={} pol_db={:.3} fec_ber={:.3e} npsh_m={:.3} chug={:.5} dribble_ns={:.3}",
                    s.surface_potential_v,
                    if s.esd_clamp { 1 } else { 0 },
                    s.pol_loss_db,
                    s.fec_ber,
                    s.npsh_margin_m,
                    s.chug_thrust_frac,
                    s.dribble_impulse_ns
                ),
                format!(
                    "stage4: copv_t_k={:.2} copv_p_bar={:.2} reg_out_t_k={:.2} copv_he_kg={:.3}",
                    s.copv_temp_k, s.copv_pressure_bar, s.copv_reg_outlet_temp_k, s.copv_he_mass_kg
                ),
                format!(
                    "stage4: bms_inhibit={} bms_min_t_k={:.2} bms_plating={} pyro_peak_g={:.2} pyro_events={}",
                    if s.bms_charge_inhibit { 1 } else { 0 },
                    s.bms_min_cell_temp_k,
                    s.bms_plating_events,
                    s.pyroshock_peak_g,
                    s.pyroshock_event_count
                ),
            ],
        }
    }

    /// Per-rail power gating: losing `rail_12v_act` keeps `rail_3v3_fcc` (Linux) alive while
    /// downstream actuators go offline/timeout; only losing `rail_3v3_fcc` or tripping SEL on
    /// the FCC rail reboots Linux.
    pub fn on_gpio_power_frame(&mut self, frame: VBusGpioPowerFrame) {
        let (fcc_alive, timed_out, mismatches) = self.devd.update_gpio_power(frame);
        if !fcc_alive && self.powered {
            self.powered = false;
            self.boot_complete = false;
            self.boot_stage = "UNPOWERED".to_owned();
            self.push_dmesg("PMIC: FCC rail PGOOD lost / SEL trip -> hard power-off");
        } else if fcc_alive && !self.powered {
            self.powered = true;
            self.cold_boot();
            self.push_dmesg("PMIC: FCC rail restored -> cold reboot complete");
        }
        if !timed_out.is_empty() && self.powered {
            self.push_fsw_log(format!("BUS TIMEOUT: actuators offline: {}", timed_out.join(",")));
        }
        if !mismatches.is_empty() && self.powered {
            self.push_fsw_log(format!("VALVE_SW_MISMATCH: {}", mismatches.join(",")));
        }
    }

    pub fn on_pwm_frame(&mut self, frame: VBusPwmFrame) {
        self.devd.update_pwm(frame);
    }

    pub fn on_bus_status_frame(&mut self, frame: VBusBusStatusFrame) -> Vec<VBusPeripheralCmd> {
        let cmds = self.devd.update_buses(frame);
        for c in &cmds {
            match c {
                VBusPeripheralCmd::BusI2cNineClockRecover { bus_idx } => {
                    self.push_fsw_log(format!("FDIR/vbus: issuing I2C 9-clock recovery on bus#{bus_idx}"));
                }
                VBusPeripheralCmd::BusCanRecover { bus_idx } => {
                    self.push_fsw_log(format!("FDIR/vbus: issuing CAN Bus-Off recovery on bus#{bus_idx}"));
                }
                _ => {}
            }
        }
        cmds
    }

    /// Execute a serial-console shell command (`ttyAMA0`/`ttyS0`) using craft-configured identity & paths.
    pub fn exec_console_command(&mut self, raw_cmd: &str) -> Vec<String> {
        let cmd = raw_cmd.trim();
        if cmd.is_empty() {
            return Vec::new();
        }
        let tty = self.vm_cfg.serial_tty.clone();
        if !self.powered {
            return vec![format!("[{tty}] FCC unpowered (no response)")];
        }
        let dev_dir = self.vm_cfg.dev_dir.clone();
        let cfg_dir = self.vm_cfg.fsw_cfg_dir.clone();
        let bin_dir = self.vm_cfg.fsw_bin_dir.clone();
        let log_dir = self.vm_cfg.log_dir.clone();
        let ssr_mnt = self.vm_cfg.ssr_mount.clone();

        if cmd == "fswctl bus" {
            return self.devd.format_bus();
        }
        if cmd == "fswctl gpio" {
            return self.devd.format_gpio();
        }
        if cmd == "fswctl pwm" {
            return self.devd.format_pwm();
        }
        if cmd == "fswctl iio" {
            return self.devd.format_iio();
        }
        if cmd == "fswctl stage4" {
            return self.format_stage4();
        }
        if cmd == "whoami" {
            return vec![self.vm_cfg.active_user().to_owned()];
        }
        if cmd == "hostname" {
            return vec![self.vm_cfg.hostname.clone()];
        }
        if cmd == "pwd" {
            let u = self.vm_cfg.active_user();
            return vec![if u == self.vm_cfg.root_user {
                "/root".to_owned()
            } else {
                format!("/home/{u}")
            }];
        }
        if cmd == "free -m" || cmd == "free" {
            let tot = self.vm_cfg.ram_mib;
            let used = self.ram_used_mib.min(tot);
            let free = tot.saturating_sub(used);
            return vec![
                "              total        used        free      shared  buff/cache".to_owned(),
                format!("Mem:          {:>5}       {:>5}       {:>5}       {:>5}       {:>5}", tot, used, free, self.tmpfs_used_mib, 14),
            ];
        }
        if cmd == "df -h" || cmd == "df" {
            let ssr_pct = ((self.ssr_used_mb / self.ssr_cap_mb.max(1.0)) * 100.0).round() as u32;
            return vec![
                "Filesystem      Size  Used Avail Use% Mounted on".to_owned(),
                "rootfs          128M   46M   82M  36% /".to_owned(),
                format!("tmpfs            32M   {:>2}M   {:>2}M  {:>2}% /tmp", self.tmpfs_used_mib, 32u32.saturating_sub(self.tmpfs_used_mib), (self.tmpfs_used_mib * 100 / 32)),
                format!("/dev/ssr0       {:.0}M  {:.1}M {:.1}M  {:>2}% {}", self.ssr_cap_mb, self.ssr_used_mb, (self.ssr_cap_mb - self.ssr_used_mb).max(0.0), ssr_pct, ssr_mnt),
            ];
        }
        if cmd == format!("ls {dev_dir}") || cmd == format!("ls -l {dev_dir}") {
            let devs = self.devd.device_paths();
            if !devs.is_empty() {
                return devs;
            }
            return vec![
                "comms0  eps0  imu0  lidar0  plumbing0  radar0  rcs0  st0  tvc0  wdt0".to_owned(),
            ];
        }
        if cmd == format!("ls {cfg_dir}") || cmd == format!("ls -l {cfg_dir}") {
            return vec!["fswd.toml  gnc_gains.toml  situations.toml  vbus.conf".to_owned()];
        }
        if cmd == format!("ls {bin_dir}") || cmd == format!("ls -l {bin_dir}") {
            return vec!["cislunar-fswd  fswctl  vbus-diag".to_owned()];
        }
        if cmd == format!("ls {log_dir}") || cmd == format!("ls -l {log_dir}") {
            return vec!["fswd.log  telem.ring  watchdog.log".to_owned()];
        }

        match cmd {
            "help" => vec![format!(
                "Commands: whoami, hostname, pwd, ps, uptime, uname -a, free -m, df -h, dmesg, ls {dev_dir}, ls {cfg_dir}, fswctl status|log|restart, reboot"
            )],
            "uname -a" | "uname" => vec![self.kernel_banner.clone()],
            "uptime" => vec![format!(
                "up {:.1}s, 1 user ({}), load avg: {:.2}, {:.2}, {:.2} (boots={} stage={})",
                self.uptime_s,
                self.vm_cfg.active_user(),
                self.last_cmd.cpu_load_pct / 100.0,
                (self.last_cmd.cpu_load_pct * 0.92) / 100.0,
                (self.last_cmd.cpu_load_pct * 0.85) / 100.0,
                self.boot_count,
                self.boot_stage
            )],
            "ps" | "ps aux" => {
                let mut out = vec!["  PID CMD                   STAT  HZ   %CPU".to_owned()];
                for p in &self.processes {
                    out.push(format!(
                        "{:>5} {:<21} {:<4} {:>3}  {:>4.1}",
                        p.pid,
                        p.name,
                        p.state,
                        p.rate_hz,
                        p.cpu_pct_x10 as f32 / 10.0
                    ));
                }
                out
            }
            "dmesg" => self.dmesg.iter().rev().take(8).rev().cloned().collect(),
            "fswctl log" => {
                if self.fsw_log.is_empty() {
                    vec!["(fsw log empty)".to_owned()]
                } else {
                    self.fsw_log.iter().rev().take(8).rev().cloned().collect()
                }
            }
            "fswctl status" => vec![
                format!(
                    "fswd: {} | host={} | boot={} | sit={} | rx={} tx={} crc_err={}",
                    if self.is_live_qemu { "YOCTO-QEMU" } else { "YOCTO-COMPAT" },
                    self.vm_cfg.hostname,
                    self.boot_stage,
                    self.last_cmd.situation,
                    self.frames_rx,
                    self.frames_tx,
                    self.crc_errors
                ),
                format!(
                    "ctrl: thr={:.2} tvc=({:+.3},{:+.3})rad rcs=({:+.2},{:+.2},{:+.2}) wdt_kicks={} bites={} V={:.1}V",
                    self.last_cmd.throttle_cmd,
                    self.last_cmd.tvc_pitch_rad,
                    self.last_cmd.tvc_yaw_rad,
                    self.last_cmd.rcs_torque_cmd[0],
                    self.last_cmd.rcs_torque_cmd[1],
                    self.last_cmd.rcs_torque_cmd[2],
                    self.watchdog_kicks,
                    self.watchdog_bites,
                    self.last_sensor.bus_voltage_v
                ),
            ],
            "fswctl restart" => {
                self.watchdog_kicks = 0;
                self.push_dmesg("fswctl: restarted cislunar-fswd[42] cleanly (watchdog armed)");
                self.push_fsw_log("fswctl restart -> PID 42 armed");
                vec!["cislunar-fswd restarted (PID 42, watchdog OK)".to_owned()]
            }
            "fswctl reload" => {
                self.fsw_reload_count = self.fsw_reload_count.saturating_add(1);
                let msg = format!(
                    "fswctl: reloaded craft FSW config from {} (reload #{})",
                    cfg_dir, self.fsw_reload_count
                );
                self.push_dmesg(msg.clone());
                self.push_fsw_log(msg.clone());
                self.push_ssr_record(format!(
                    "FSW_RELOAD #{} host={} user={} alt={:.1}m",
                    self.fsw_reload_count,
                    self.vm_cfg.hostname,
                    self.vm_cfg.active_user(),
                    self.last_sensor.hat_m
                ));
                vec![format!(
                    "reloaded {}/fswd.toml (reload #{}, active rules={})",
                    cfg_dir,
                    self.fsw_reload_count,
                    self.rules.len()
                )]
            }
            "ssr status" => vec![format!(
                "ssr0 ({}): {}/{} records | {:.2}/{:.0} MB used",
                ssr_mnt,
                self.ssr_ring.len(),
                64,
                self.ssr_used_mb,
                self.ssr_cap_mb
            )],
            "ssr dump" => {
                if self.ssr_ring.is_empty() {
                    vec!["(ssr0 black-box ring empty)".to_owned()]
                } else {
                    self.ssr_ring.iter().rev().take(8).rev().cloned().collect()
                }
            }
            "reboot" => {
                self.cold_boot();
                vec![format!("rebooting {} -> boot #{} (stage={})", self.vm_cfg.hostname, self.boot_count, self.boot_stage)]
            }
            other => vec![format!("sh: {other}: not found (try 'help')")],
        }
    }
}

//! ZEM/ZEV terminal glideslope guidance (High Gate → landing).
//!
//! Glideslope γ_gs ≥ 16°. HDA at 450 m AGL: gate + hazard-flag interface only;
//! LiDAR 9-point scan content is **not modelled**.

use crate::config::GateConditions;
use crate::frames::{MoonCentered, Vec3};

/// Hazard Detection and Avoidance flag surface. Scan content TBD / not modelled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HazardFlag {
    /// True when the HDA altitude gate is active.
    pub gate_active: bool,
    /// True if a hazard was reported by an external provider (always false here).
    pub hazard_declared: bool,
    /// Human-readable reason when deferred.
    pub scan_modelled: bool,
}

impl HazardFlag {
    pub fn unmodelled_scan(gate_active: bool) -> Self {
        Self {
            gate_active,
            hazard_declared: false,
            scan_modelled: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ZemZevCommand {
    /// Desired thrust acceleration direction (MCI), unit.
    pub u_mci: Vec3<MoonCentered>,
    /// Desired thrust acceleration magnitude (m/s²), before throttle limits.
    pub a_cmd_m_s2: f64,
    pub glideslope_rad: f64,
    pub hazard: HazardFlag,
}

#[derive(Clone, Copy, Debug)]
pub struct ZemZevGuidance {
    pub gates: GateConditions,
}

impl ZemZevGuidance {
    pub fn new(gates: GateConditions) -> Self {
        Self { gates }
    }

    /// Zero-Effort Miss / Zero-Effort Velocity terminal acceleration command.
    ///
    /// `a_cmd = 6/t_go² ZEM − 2/t_go ZEV` with ZEM/ZEV under constant gravity
    /// coast: ZEV = v_go = v_target − v, ZEM = r_go − v t_go (signs: go = target − state,
    /// gravity separately added by the plant).
    pub fn command(
        &self,
        r: Vec3<MoonCentered>,
        v: Vec3<MoonCentered>,
        r_target: Vec3<MoonCentered>,
        v_target: Vec3<MoonCentered>,
        t_go_s: f64,
        altitude_m: f64,
    ) -> ZemZevCommand {
        let t_go = t_go_s.max(1.0);
        let r_go = r_target - r;
        let v_go = v_target - v;
        // Classic ZEM/ZEV with gravity in the plant, not double-counted here:
        let zem = r_go - v.scale(t_go);
        let zev = v_go;
        let a = zem.scale(6.0 / (t_go * t_go)) - zev.scale(2.0 / t_go);
        let a_mag = a.norm();
        let u = if a_mag > 1e-9 {
            a.scale(1.0 / a_mag)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };

        // Glideslope: angle of approach velocity / position in vertical plane.
        let r_hat = r.normalized();
        let horiz = r_go - r_hat.scale(r_go.dot(r_hat));
        let vert = -r_go.dot(r_hat); // positive if target is "below" along −radial? landing site on surface
        let gs = if horiz.norm() > 1.0 {
            (vert / horiz.norm()).atan()
        } else {
            core::f64::consts::FRAC_PI_2
        };

        let hda_active = altitude_m <= self.gates.hda_alt_m && altitude_m > self.gates.meco_alt_m;
        ZemZevCommand {
            u_mci: u,
            a_cmd_m_s2: a_mag,
            glideslope_rad: gs,
            hazard: HazardFlag::unmodelled_scan(hda_active),
        }
    }

    pub fn glideslope_ok(&self, cmd: &ZemZevCommand) -> bool {
        cmd.glideslope_rad >= self.gates.glideslope_min_rad
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zemzev_1d_initial_command_and_soft_landing() {
        let g = ZemZevGuidance::new(GateConditions::default());
        // Exact analytical check: r = 1, v = -1, r_t = 0, v_t = 0, t_go = 1 =>
        // ZEM = (0 - 1) - (-1)*1 = 0, ZEV = 0 - (-1) = +1 => a = -2.0 along +z.
        let cmd0 = g.command(
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::ZERO,
            Vec3::ZERO,
            1.0,
            1.0,
        );
        let a0 = cmd0.u_mci.scale(cmd0.a_cmd_m_s2);
        assert!(
            (a0.z - (-2.0)).abs() < 1e-9,
            "expected a_z = -2.0, got {}",
            a0.z
        );

        // Closed-loop 1D soft landing from 1000 m, v = -50 m/s over T = 40 s.
        let mut r = Vec3::new(0.0, 0.0, 1000.0);
        let mut v = Vec3::new(0.0, 0.0, -50.0);
        let r_target = Vec3::ZERO;
        let v_target = Vec3::ZERO;
        let dt = 0.05;
        let total_t = 40.0;
        let steps = (total_t / dt) as usize;
        for step in 0..steps {
            let t_go = (total_t - step as f64 * dt).max(1.0);
            let cmd = g.command(r, v, r_target, v_target, t_go, r.z);
            let a = cmd.u_mci.scale(cmd.a_cmd_m_s2);
            assert!(a.norm().is_finite() && a.norm() < 100.0, "diverged: a={a:?}");
            r = r + v.scale(dt) + a.scale(0.5 * dt * dt);
            v = v + a.scale(dt);
        }
        assert!(r.z.abs() < 2.0, "1D landing missed target: r_z = {}", r.z);
        assert!(v.z.abs() < 0.5, "1D landing residual velocity: v_z = {}", v.z);
    }
}

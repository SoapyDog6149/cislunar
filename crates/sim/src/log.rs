//! Replay / log hooks for DOI burns (Phase 1).

use crate::dynamics::VehicleState;
use crate::orbit::osculating;

/// One sample of plant state for offline replay.
#[derive(Clone, Debug)]
pub struct LogSample {
    pub t_s: f64,
    pub position_m: [f64; 3],
    pub velocity_m_s: [f64; 3],
    pub attitude_wxyz: [f64; 4],
    pub omega_body_rad_s: [f64; 3],
    pub main_prop_kg: f64,
    pub he_kg: f64,
    pub main_thrust_n: f64,
    pub altitude_m: f64,
    pub radial_rate_m_s: f64,
    pub pe_alt_m: f64,
    pub ap_alt_m: f64,
}

/// In-memory burn log.
#[derive(Clone, Debug, Default)]
pub struct BurnLog {
    pub samples: Vec<LogSample>,
    pub label: String,
}

impl BurnLog {
    pub fn new(label: impl Into<String>) -> Self {
        Self {
            samples: Vec::new(),
            label: label.into(),
        }
    }

    pub fn record(
        &mut self,
        state: &VehicleState,
        main_thrust_n: f64,
        moon_radius_m: f64,
    ) {
        let el = osculating(state.position_mci, state.velocity_mci);
        self.samples.push(LogSample {
            t_s: state.t_s,
            position_m: [
                state.position_mci.0.x,
                state.position_mci.0.y,
                state.position_mci.0.z,
            ],
            velocity_m_s: [
                state.velocity_mci.0.x,
                state.velocity_mci.0.y,
                state.velocity_mci.0.z,
            ],
            attitude_wxyz: [
                state.attitude.w,
                state.attitude.x,
                state.attitude.y,
                state.attitude.z,
            ],
            omega_body_rad_s: [
                state.omega_body.0.x,
                state.omega_body.0.y,
                state.omega_body.0.z,
            ],
            main_prop_kg: state.main_prop_kg,
            he_kg: state.he_kg,
            main_thrust_n,
            altitude_m: state.altitude_m(),
            radial_rate_m_s: el.radial_rate_m_s,
            pe_alt_m: el.periapsis_altitude_m(moon_radius_m),
            ap_alt_m: el.apoapsis_altitude_m(moon_radius_m),
        });
    }

    pub fn last_elements(&self) -> Option<&LogSample> {
        self.samples.last()
    }

    pub fn to_csv(&self) -> String {
        let mut out = String::from(
            "t_s,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,prop_kg,he_kg,thrust_n,alt_m,rdot,pe_alt,ap_alt\n",
        );
        for s in &self.samples {
            out.push_str(&format!(
                "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
                s.t_s,
                s.position_m[0],
                s.position_m[1],
                s.position_m[2],
                s.velocity_m_s[0],
                s.velocity_m_s[1],
                s.velocity_m_s[2],
                s.attitude_wxyz[0],
                s.attitude_wxyz[1],
                s.attitude_wxyz[2],
                s.attitude_wxyz[3],
                s.omega_body_rad_s[0],
                s.omega_body_rad_s[1],
                s.omega_body_rad_s[2],
                s.main_prop_kg,
                s.he_kg,
                s.main_thrust_n,
                s.altitude_m,
                s.radial_rate_m_s,
                s.pe_alt_m,
                s.ap_alt_m,
            ));
        }
        out
    }
}

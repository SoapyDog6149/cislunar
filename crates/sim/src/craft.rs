//! Data-driven per-craft package schema, strict TOML loader, validator, and registry.
//!
//! Each craft lives under `crafts/<craft_id>/`:
//! - `craft.toml`      — identity, role, dry mass, inertia, dimensions, defaults, asset paths
//! - `hardpoints.toml` — body-frame coords, outward normals/boresights, glTF node refs, pick bounds
//! - `systems.toml`    — tanks, plumbing edges, engine, RCS, EPS, thermal faces, comms, sensors,
//!                       avionics, optional reaction wheels, deployables, landing gear
//! - `thumbnail.png`   — optional craft selector card preview
//! - `audio.toml`      — optional per-craft audio profile hooks
//!
//! Right-handed model <-> body conversion (single source of truth across `sim`, `assets-tooling`,
//! `render`, `ui`):
//! - `(x, y, z)_model -> (x, -z, y - body_origin_y_m)_body` (`det = +1.0`)
//! - `(x, y, z)_body  -> (x, z + body_origin_y_m, -y)_model`

use std::borrow::Cow;
use std::collections::BTreeSet;
use std::fmt;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::actuators::{RcsLayout, RcsThruster, TvcGeometry};
use crate::contact::ContactProbe;
use crate::frames::{Position, Vec3};
use crate::systems::campaign_contract::{ResourceId, VehicleSpec};

/// Convert a model-space point `(x_m, y_m, z_m)` (`+Y` up, `+X` starboard, `-Z` dorsal)
/// into body frame `(x_b, y_b, z_b)` (`+Z` nose/up, `+X` starboard, `+Y` dorsal).
#[inline]
pub fn model_to_body_point(p_m: [f64; 3], body_origin_y_m: f64) -> [f64; 3] {
    [p_m[0], -p_m[2], p_m[1] - body_origin_y_m]
}

/// Convert a body-frame point `(x_b, y_b, z_b)` into model space `(x_m, y_m, z_m)`.
#[inline]
pub fn body_to_model_point(p_b: [f64; 3], body_origin_y_m: f64) -> [f64; 3] {
    [p_b[0], p_b[2] + body_origin_y_m, -p_b[1]]
}

/// Convert a model-space direction vector into body frame.
#[inline]
pub fn model_to_body_dir(d_m: [f64; 3]) -> [f64; 3] {
    [d_m[0], -d_m[2], d_m[1]]
}

/// Convert a body-frame direction vector into model space.
#[inline]
pub fn body_to_model_dir(d_b: [f64; 3]) -> [f64; 3] {
    [d_b[0], d_b[2], -d_b[1]]
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn all_finite(v: [f64; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

/// Structured error returned by craft loading and validation (no `.expect()` panics).
#[derive(Clone, Debug)]
pub enum CraftLoadError {
    Io { path: PathBuf, message: String },
    Parse { path: PathBuf, message: String },
    Validation { craft_id: String, errors: Vec<String> },
    NotFound { message: String },
}

impl fmt::Display for CraftLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CraftLoadError::Io { path, message } => {
                write!(f, "craft IO error ({}): {message}", path.display())
            }
            CraftLoadError::Parse { path, message } => {
                write!(f, "craft TOML parse error ({}): {message}", path.display())
            }
            CraftLoadError::Validation { craft_id, errors } => {
                write!(
                    f,
                    "craft validation failed for '{craft_id}': {}",
                    errors.join("; ")
                )
            }
            CraftLoadError::NotFound { message } => write!(f, "craft not found: {message}"),
        }
    }
}

impl std::error::Error for CraftLoadError {}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CraftManifest {
    pub id: String,
    pub display_name: String,
    #[serde(default)]
    pub agency: String,
    #[serde(default)]
    pub vehicle_class: String,
    #[serde(default)]
    pub program: String,
    #[serde(default)]
    pub propulsion_label: String,
    #[serde(default)]
    pub summary: String,
    #[serde(default)]
    pub hidden_dev_only: bool,
    #[serde(default)]
    pub has_virtual_cockpit: bool,
    pub dry_mass_kg: f64,
    pub z_dry_m: f64,
    #[serde(default)]
    pub payload_mass_kg: f64,
    pub inertia_wet_kg_m2: [f64; 3],
    pub inertia_dry_kg_m2: [f64; 3],
    pub body_origin_y_m: f64,
    pub hull_center_xy_body_m: [f64; 2],
    pub hull_cylinder_radius_m: f64,
    pub hull_z_min_m: f64,
    pub hull_z_max_m: f64,
    #[serde(default = "default_realism_str")]
    pub default_realism: String,
    pub model_path: String,
    #[serde(default)]
    pub model_config_path: Option<String>,
    #[serde(default)]
    pub rigging_path: Option<String>,
    #[serde(default)]
    pub thumbnail_path: Option<String>,
    /// Optional relative directory (e.g. `"../nova_c_im3"`) to inherit shared assets and
    /// un-overridden TOML files from without duplicating `model.gltf` or `thumbnail.png`.
    #[serde(default)]
    pub inherits_dir: Option<String>,
    /// Breakable real-mesh structural debris groups derived from `model.gltf`.
    #[serde(default)]
    pub debris_groups: Vec<DebrisGroupDef>,
}

/// Real `model.gltf` sub-mesh partition used when a craft breaks apart on impact.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DebrisGroupDef {
    pub id: String,
    pub label: String,
    /// Kind tag: `"leg"`, `"solar_panel"`, `"tank_shell"`, `"mli_shred"`, `"bus_panel"`,
    /// `"engine_bell"`, `"hga_dish"`, `"rcs_pod"`.
    pub kind: String,
    #[serde(default)]
    pub gltf_node: String,
    /// Initial fragment centroid in craft body frame (m).
    pub center_body_m: [f64; 3],
    /// Tight OBB half-extents (m) for inertia & terrain contact radius.
    pub half_extents_m: [f64; 3],
    pub mass_kg: f64,
    /// Optional `[min_x, min_y, min_z, max_x, max_y, max_z]` model-space selector box
    /// (in meters, glTF `+Y` up) used to assign real `model.gltf` triangles to this group.
    #[serde(default)]
    pub model_bounds: Option<[f64; 6]>,
}


/// Migrate legacy craft IDs (`"nova_c_im3"`, `"nova_c_im3_yocto"`) to current IDs (`"nova_c"`, `"nova_c_yocto"`).
pub fn migrate_craft_id(id: &str) -> &str {
    match id.trim() {
        "nova_c_im3" => "nova_c",
        "nova_c_im3_yocto" => "nova_c_yocto",
        other => other,
    }
}

fn default_model_file() -> String {
    "model.gltf".to_owned()
}
fn default_scale_one() -> [f32; 3] {
    [1.0, 1.0, 1.0]
}
fn default_lod_cull_m() -> f32 {
    5000.0
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DecalUvFlipDef {
    pub material: String,
    #[serde(default)]
    pub flip_u: bool,
    #[serde(default)]
    pub flip_v: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MaterialOverrideDef {
    pub name: String,
    #[serde(default)]
    pub albedo_texture: Option<String>,
    #[serde(default)]
    pub metallic_texture: Option<String>,
    #[serde(default)]
    pub roughness_texture: Option<String>,
    #[serde(default)]
    pub normal_texture: Option<String>,
    #[serde(default)]
    pub base_color_rgba: Option<[u8; 4]>,
    #[serde(default)]
    pub metallic_factor: Option<f32>,
    #[serde(default)]
    pub roughness_factor: Option<f32>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EngineBellSplitRule {
    /// `"radial_region"`, `"node_name"`, or `"none"`.
    #[serde(default = "default_bell_mode")]
    pub mode: String,
    #[serde(default)]
    pub node_names: Vec<String>,
    #[serde(default)]
    pub material: String,
    #[serde(default)]
    pub axis_xz: [f32; 2],
    #[serde(default)]
    pub pivot_model: [f32; 3],
    #[serde(default)]
    pub exit_center_model: [f32; 3],
    #[serde(default = "default_exit_radius")]
    pub exit_radius_m: f32,
    #[serde(default = "default_plume_len")]
    pub plume_length_m: f32,
    #[serde(default)]
    pub y_min: f32,
    #[serde(default)]
    pub y_max_bell: f32,
    #[serde(default)]
    pub r_bell: f32,
    #[serde(default)]
    pub y_max_throat: f32,
    #[serde(default)]
    pub r_throat: f32,
    #[serde(default)]
    pub procedural_collar: bool,
    #[serde(default)]
    pub procedural_tvc_struts: bool,
    /// Nozzle manufacturing finish: `"dmls"` (monolithic additive DMLS, default for VR900)
    /// or `"spun_welded"` (heritage flow-formed/welded bell with circumferential weld ribs).
    #[serde(default = "default_mfg_finish")]
    pub manufacturing_finish: String,
}

fn default_mfg_finish() -> String {
    "dmls".to_owned()
}

fn default_bell_mode() -> String {
    "none".to_owned()
}
fn default_exit_radius() -> f32 {
    0.20
}
fn default_plume_len() -> f32 {
    0.50
}

/// Self-contained per-craft `model.toml` asset, material, and breakup configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CraftModelConfig {
    /// Optional relative path (e.g. `"../nova_c/model"`) for lean variant inheritance.
    #[serde(default)]
    pub base_model_dir: Option<String>,
    #[serde(default = "default_model_file")]
    pub model_file: String,
    #[serde(default = "default_scale_one")]
    pub scale: [f32; 3],
    #[serde(default)]
    pub offset_m: [f32; 3],
    #[serde(default)]
    pub rotation_euler_deg: [f32; 3],
    #[serde(default)]
    pub handedness_flip_x: bool,
    #[serde(default)]
    pub discard_nodes: Vec<String>,
    #[serde(default)]
    pub discard_materials: Vec<String>,
    #[serde(default)]
    pub iva_hide_nodes: Vec<String>,
    #[serde(default = "default_lod_cull_m")]
    pub lod_cull_distance_m: f32,
    #[serde(default)]
    pub decal_uv_flips: Vec<DecalUvFlipDef>,
    #[serde(default)]
    pub materials: Vec<MaterialOverrideDef>,
    #[serde(default)]
    pub engine_bell_split: Option<EngineBellSplitRule>,
    #[serde(default)]
    pub debris_groups: Vec<DebrisGroupDef>,
}

impl CraftModelConfig {
    pub fn load_from_file(path: &Path) -> Result<Self, CraftLoadError> {
        read_toml(path)
    }
}

impl Default for CraftModelConfig {
    fn default() -> Self {
        Self {
            base_model_dir: None,
            model_file: default_model_file(),
            scale: default_scale_one(),
            offset_m: [0.0; 3],
            rotation_euler_deg: [0.0; 3],
            handedness_flip_x: false,
            discard_nodes: Vec::new(),
            discard_materials: Vec::new(),
            iva_hide_nodes: Vec::new(),
            lod_cull_distance_m: default_lod_cull_m(),
            decal_uv_flips: Vec::new(),
            materials: Vec::new(),
            engine_bell_split: None,
            debris_groups: Vec::new(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RigJointKind {
    Revolute,
    Prismatic,
    Gimbal2Axis,
    TelescopingLeg,
    DebrisDetach,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RigJointDef {
    pub id: String,
    #[serde(default)]
    pub label: String,
    pub kind: RigJointKind,
    #[serde(default)]
    pub parent_joint: Option<String>,
    #[serde(default)]
    pub gltf_nodes: Vec<String>,
    /// Optional `[min_x, min_y, min_z, max_x, max_y, max_z]` model-space selector for merged CAD meshes.
    #[serde(default)]
    pub region_bounds: Option<[f32; 6]>,
    pub pivot_model: [f32; 3],
    pub axis: [f32; 3],
    #[serde(default)]
    pub secondary_axis: Option<[f32; 3]>,
    #[serde(default)]
    pub min_limit: f32,
    #[serde(default)]
    pub max_limit: f32,
    #[serde(default)]
    pub home_value: f32,
    #[serde(default)]
    pub actuator_id: Option<String>,
    #[serde(default)]
    pub secondary_actuator_id: Option<String>,
    #[serde(default)]
    pub leg_index: Option<usize>,
    #[serde(default)]
    pub detach_debris_group: Option<String>,
}

/// Self-contained per-craft `rigging.toml` kinematic tree and live actuator bindings.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CraftRiggingFile {
    #[serde(default)]
    pub joints: Vec<RigJointDef>,
}

impl CraftRiggingFile {
    pub fn find_joint(&self, id: &str) -> Option<&RigJointDef> {
        self.joints.iter().find(|j| j.id == id)
    }

    /// Evaluate live joint values from hardware `ActuatorsSoa` physical shaft angles and per-leg
    /// crush-core compression strokes. Unbound joints hold `home_value`.
    pub fn evaluate_live_joint_values(
        &self,
        actuators: &crate::systems::hardware::ActuatorsSoa,
        leg_compression_m: &[f32; 6],
    ) -> Vec<(String, f32)> {
        let mut out = Vec::with_capacity(self.joints.len());
        for j in &self.joints {
            let val = if let Some(ref aid) = j.actuator_id {
                actuators
                    .ids
                    .iter()
                    .position(|id| id == aid)
                    .map(|idx| actuators.pos_rad[idx] as f32)
                    .unwrap_or(j.home_value)
            } else if let Some(li) = j.leg_index {
                leg_compression_m.get(li).copied().unwrap_or(j.home_value)
            } else {
                j.home_value
            };
            let clamped = val.clamp(j.min_limit.min(j.max_limit), j.min_limit.max(j.max_limit));
            out.push((j.id.clone(), clamped));
        }
        out
    }
}

fn default_realism_str() -> String {
    "Realistic".to_owned()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComponentCategory {
    RcsQuad,
    MainEngine,
    VentPort,
    Tank,
    Copv,
    SolarPanel,
    Radiator,
    MliFace,
    Antenna,
    Sensor,
    Avionics,
    LandingGear,
    ReactionWheel,
    Deployable,
    Payload,
    TransferPort,
}

impl ComponentCategory {
    pub const fn label(self) -> &'static str {
        match self {
            ComponentCategory::RcsQuad => "RCS Quad",
            ComponentCategory::MainEngine => "Main Engine",
            ComponentCategory::VentPort => "Vent Port",
            ComponentCategory::Tank => "Propellant Tank",
            ComponentCategory::Copv => "COPV Bottle",
            ComponentCategory::SolarPanel => "Solar Array",
            ComponentCategory::Radiator => "Radiator",
            ComponentCategory::MliFace => "MLI Face",
            ComponentCategory::Antenna => "Antenna",
            ComponentCategory::Sensor => "GNC Sensor",
            ComponentCategory::Avionics => "Avionics",
            ComponentCategory::LandingGear => "Landing Gear",
            ComponentCategory::ReactionWheel => "Reaction Wheel",
            ComponentCategory::Deployable => "Deployable",
            ComponentCategory::Payload => "Payload",
            ComponentCategory::TransferPort => "Transfer Port",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HardpointComponent {
    pub id: String,
    pub name: String,
    pub category: ComponentCategory,
    /// Node/component reference in `model.gltf` (e.g. `M-1_A_M-1_A_0:c366` or `internal`).
    pub gltf_node: String,
    /// Body-frame center/exit coordinate (m).
    pub pos_body_m: [f64; 3],
    /// Outward surface normal, thrust direction, or sensor boresight in body frame.
    #[serde(default)]
    pub dir_body: Option<[f64; 3]>,
    /// Pick bounding sphere radius (m) for right-click 3D component inspection.
    #[serde(default = "default_pick_radius")]
    pub pick_radius_m: f64,
    /// Optional oriented/axis-aligned half-extents (m) in body frame for box wireframe highlight.
    #[serde(default)]
    pub box_half_extents_m: Option<[f64; 3]>,
    /// Allocated component dry mass (kg) for inspector readout.
    #[serde(default)]
    pub mass_kg: f64,
    /// Optional old hardcoded Phase 5 body-frame position for `--diff-table` audit reporting.
    #[serde(default)]
    pub legacy_hardcoded_pos_body_m: Option<[f64; 3]>,
    /// True if mounted inside the pressure/structural hull (skips exterior proximity check).
    #[serde(default)]
    pub internal: bool,
    /// Optional brief physical note.
    #[serde(default)]
    pub note: String,
}

fn default_pick_radius() -> f64 {
    0.20
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HardpointsFile {
    pub schema_version: u32,
    pub body_origin_y_m: f64,
    pub components: Vec<HardpointComponent>,
}

impl HardpointsFile {
    pub fn find(&self, id: &str) -> Option<&HardpointComponent> {
        self.components.iter().find(|c| c.id == id)
    }

    pub fn by_category(&self, cat: ComponentCategory) -> impl Iterator<Item = &HardpointComponent> {
        self.components.iter().filter(move |c| c.category == cat)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TankDef {
    pub id: String,
    pub hardpoint_id: String,
    pub resource: ResourceId,
    /// Role tag: `"main_ox"`, `"main_fuel"`, `"pressurant"`, `"rcs"`, or `"aux"`.
    pub role: String,
    pub initial_mass_kg: f64,
    #[serde(default)]
    pub initial_vapor_kg: f64,
    #[serde(default)]
    pub initial_ullage_he_kg: f64,
    #[serde(default)]
    pub residual_fraction: f64,
    pub volume_m3: f64,
    pub initial_temp_k: f64,
    #[serde(default = "default_prv_crack")]
    pub prv_crack_bar: f64,
    #[serde(default = "default_prv_reseat")]
    pub prv_reseat_bar: f64,
    #[serde(default = "default_vent_dir")]
    pub vent_dir_body: [f64; 3],
}

fn default_prv_crack() -> f64 {
    4.20
}
fn default_prv_reseat() -> f64 {
    3.85
}
fn default_vent_dir() -> [f64; 3] {
    [1.0, 0.0, 0.0]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PlumbingEdgeKind {
    Pipe,
    CheckValve,
    LatchValve,
    Regulator,
    Filter,
    HeatExchanger,
    Crossfeed,
    Purge,
    PrvVent,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlumbingEdgeDef {
    pub id: String,
    pub from_node: String,
    pub to_node: String,
    pub kind: PlumbingEdgeKind,
    pub resource: ResourceId,
    #[serde(default = "default_true")]
    pub initially_open: bool,
    #[serde(default = "default_flow_resist")]
    pub flow_resistance_bar_per_kg_s: f64,
    #[serde(default)]
    pub nominal_pressure_drop_bar: f64,
    #[serde(default)]
    pub regulated_bar: Option<f64>,
}

fn default_true() -> bool {
    true
}
fn default_flow_resist() -> f64 {
    0.05
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IgniterType {
    #[default]
    Spark,
    TeaTeb,
    Hypergolic,
    SingleShot,
}

impl IgniterType {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Spark => "Spark Torch",
            Self::TeaTeb => "TEA-TEB",
            Self::Hypergolic => "Hypergolic",
            Self::SingleShot => "Single-Shot",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EngineDef {
    pub id: String,
    pub name: String,
    pub hardpoint_id: String,
    pub max_thrust_n: f64,
    pub isp_s: f64,
    pub throttle_min: f64,
    pub throttle_max: f64,
    pub nominal_of_ratio: f64,
    #[serde(alias = "max_igniters")]
    pub igniters_initial: u32,
    pub pivot_body_m: [f64; 3],
    pub exit_body_m: [f64; 3],
    pub gimbal_limit_deg: f64,
    pub gimbal_slew_deg_s: f64,
    #[serde(default = "default_mixture_id")]
    pub mixture_id: String,
    #[serde(default = "default_nozzle_eps")]
    pub nozzle_expansion_ratio: f64,
    #[serde(default = "default_nominal_pc_bar")]
    pub nominal_pc_bar: f64,
    #[serde(default = "default_lstar_tau")]
    pub chamber_l_star_tau_s: f64,
    #[serde(default)]
    pub igniter_type: IgniterType,
    #[serde(default = "default_ignition_delay_s")]
    pub ignition_delay_s: f64,
    #[serde(default = "default_min_ullage_settled")]
    pub min_ullage_settled: f64,
    #[serde(default = "default_chilldown_req_k")]
    pub chilldown_req_k: f64,
    #[serde(default = "default_hard_start_risk")]
    pub hard_start_risk: f64,
    #[serde(default = "default_restart_cooldown_s")]
    pub restart_cooldown_s: f64,
}

fn default_ignition_delay_s() -> f64 { 0.12 }
fn default_min_ullage_settled() -> f64 { 0.55 }
fn default_chilldown_req_k() -> f64 { 145.0 }
fn default_hard_start_risk() -> f64 { 0.15 }
fn default_restart_cooldown_s() -> f64 { 1.2 }

fn default_mixture_id() -> String {
    "lox_lch4".to_owned()
}
fn default_nozzle_eps() -> f64 {
    80.0
}
fn default_nominal_pc_bar() -> f64 {
    45.0
}
fn default_lstar_tau() -> f64 {
    0.035
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RcsPropulsionDef {
    #[serde(default = "default_rcs_species")]
    pub species: String,
    #[serde(default = "default_rcs_reg_bar")]
    pub regulator_bar: f64,
    #[serde(default = "default_rcs_eps")]
    pub nozzle_expansion_ratio: f64,
}

fn default_rcs_species() -> String {
    "GHe".to_owned()
}
fn default_rcs_reg_bar() -> f64 {
    12.0
}
fn default_rcs_eps() -> f64 {
    50.0
}

impl Default for RcsPropulsionDef {
    fn default() -> Self {
        Self {
            species: default_rcs_species(),
            regulator_bar: default_rcs_reg_bar(),
            nozzle_expansion_ratio: default_rcs_eps(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RcsThrusterDef {
    pub id: String,
    pub quad_index: u8,
    pub hardpoint_id: String,
    pub pos_body_m: [f64; 3],
    pub thrust_dir_body: [f64; 3],
    pub max_thrust_n: f64,
    pub isp_s: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SolarPanelDef {
    pub id: String,
    pub hardpoint_id: String,
    pub area_m2: f64,
    pub efficiency: f64,
    pub pos_body_m: [f64; 3],
    pub normal_body: [f64; 3],
    #[serde(default = "default_one")]
    pub self_shadow_factor: f64,
    #[serde(default)]
    pub sun_tracking: bool,
}

fn default_one() -> f64 {
    1.0
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PowerSourceDef {
    FuelCell {
        id: String,
        max_electric_w: f64,
        fuel_resource: ResourceId,
        oxidizer_kg_per_kwh: f64,
        fuel_kg_per_kwh: f64,
        efficiency: f64,
        #[serde(default)]
        enabled: bool,
    },
    Rtg {
        id: String,
        base_electric_w: f64,
        thermal_w: f64,
        half_life_yr: f64,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BatteryDef {
    pub nominal_wh: f64,
    pub strings: u8,
    pub min_bus_v: f64,
    pub nominal_bus_v: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CryocoolerDef {
    pub equipped: bool,
    pub cooling_w: f64,
    pub power_w: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ThermalFaceDef {
    pub id: String,
    pub hardpoint_id: String,
    /// `"mli"`, `"radiator"`, `"solar"`, or `"bus"`.
    pub surface_kind: String,
    pub area_m2: f64,
    pub alpha_solar: f64,
    pub eps_ir: f64,
    pub heat_cap_j_k: f64,
    pub normal_body: [f64; 3],
    pub initial_temp_k: f64,
    #[serde(default = "default_face_conduct")]
    pub bus_conductance_w_k: f64,
}

fn default_face_conduct() -> f64 {
    0.25
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CommsDef {
    pub hga_hardpoint_id: String,
    pub lga_hardpoint_id: String,
    pub hga_pos_body_m: [f64; 3],
    pub hga_boresight_body: [f64; 3],
    pub dish_diameter_m: f64,
    pub hga_gain_dbi: f64,
    pub lga_gain_dbi: f64,
    pub beamwidth_3db_deg: f64,
    pub gimbal_max_cone_deg: f64,
    pub gimbal_slew_deg_s: f64,
    #[serde(default = "default_ssr_cap")]
    pub ssr_capacity_mb: f64,
}

fn default_ssr_cap() -> f64 {
    8_192.0
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SensorDefKind {
    Lidar,
    Radar,
    OpticalCamera,
    StarTracker,
    Imu,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorDef {
    pub id: String,
    pub hardpoint_id: String,
    pub kind: SensorDefKind,
    pub pos_body_m: [f64; 3],
    pub boresight_body: [f64; 3],
    #[serde(default)]
    pub fov_deg: f64,
    #[serde(default)]
    pub max_range_m: f64,
    #[serde(default)]
    pub sun_keepout_deg: f64,
    #[serde(default)]
    pub limb_keepout_deg: f64,
    #[serde(default)]
    pub power_w: f64,
    #[serde(default)]
    pub data_rate_kbps: f64,
    #[serde(default)]
    pub gyro_bias_deg_h: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AvionicsDef {
    pub fcc_hardpoint_id: String,
    pub fcc_strings: u8,
    pub base_power_w: f64,
    #[serde(default = "default_payload_w")]
    pub payload_default_w: f64,
}

fn default_payload_w() -> f64 {
    15.0
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ReactionWheelDef {
    pub id: String,
    pub hardpoint_id: String,
    pub axis_body: [f64; 3],
    pub max_torque_nm: f64,
    pub max_momentum_nms: f64,
    pub power_idle_w: f64,
    pub power_max_w: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DeployableDef {
    pub id: String,
    pub name: String,
    pub hardpoint_id: String,
    pub initially_deployed: bool,
    pub deploy_time_s: f64,
    pub motor_power_w: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LandingLegDef {
    pub id: String,
    pub hardpoint_id: String,
    pub footpad_body_m: [f64; 3],
    pub root_hinge_body_m: [f64; 3],
    pub probe_radius_m: f64,
    pub yield_force_n: f64,
    pub max_stroke_m: f64,
}


#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NozzleThermalDef {
    pub wall_material: String,
    pub density_kg_m3: f64,
    pub thickness_m: f64,
    pub k_base_w_mk: f64,
    pub k_slope_w_mk2: f64,
    pub cp_base_j_kgk: f64,
    pub cp_slope_j_kgk2: f64,
    pub emissivity_base: f64,
    pub emissivity_slope: f64,
    /// Fraction of axial nozzle length (0..1) that is regeneratively cooled (0.0 = fully radiative).
    pub regen_end_frac: f64,
    pub regen_htc_w_m2k: f64,
    pub regen_coolant_k: f64,
    pub throat_radius_m: f64,
    pub exit_radius_m: f64,
    pub bell_length_m: f64,
    pub t_gas_k: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SystemsFile {
    pub schema_version: u32,
    pub engine: EngineDef,
    #[serde(default)]
    pub nozzle_thermal: Option<NozzleThermalDef>,
    pub tanks: Vec<TankDef>,
    #[serde(default)]
    pub plumbing: Vec<PlumbingEdgeDef>,
    pub rcs_thrusters: Vec<RcsThrusterDef>,
    pub solar_panels: Vec<SolarPanelDef>,
    #[serde(default)]
    pub power_sources: Vec<PowerSourceDef>,
    pub battery: BatteryDef,
    pub cryocooler: CryocoolerDef,
    #[serde(default)]
    pub thermal_faces: Vec<ThermalFaceDef>,
    pub comms: CommsDef,
    #[serde(default)]
    pub sensors: Vec<SensorDef>,
    pub avionics: AvionicsDef,
    #[serde(default)]
    pub reaction_wheels: Vec<ReactionWheelDef>,
    #[serde(default)]
    pub deployables: Vec<DeployableDef>,
    #[serde(default)]
    pub landing_legs: Vec<LandingLegDef>,
    #[serde(default)]
    pub rcs_propulsion: RcsPropulsionDef,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AudioProfile {
    #[serde(default = "default_audio_gain")]
    pub main_engine_gain: f32,
    #[serde(default = "default_audio_gain")]
    pub rcs_gain: f32,
    #[serde(default = "default_engine_pitch")]
    pub main_engine_pitch_hz: f32,
    #[serde(default = "default_rcs_pitch")]
    pub rcs_hiss_center_hz: f32,
}

fn default_audio_gain() -> f32 {
    1.0
}
fn default_engine_pitch() -> f32 {
    72.0
}
fn default_rcs_pitch() -> f32 {
    1850.0
}

impl Default for AudioProfile {
    fn default() -> Self {
        Self {
            main_engine_gain: 1.0,
            rcs_gain: 1.0,
            main_engine_pitch_hz: 72.0,
            rcs_hiss_center_hz: 1850.0,
        }
    }
}

/// Spectral mode for a simulated onboard camera sensor (`sensors.toml`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CameraSpectralMode {
    Mono,
    Rgb,
    Lwir,
}

/// Per-camera optical & detector specification loaded from `crafts/<id>/sensors.toml`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CameraOpticalProfile {
    pub id: String,
    pub hardpoint_id: String,
    pub label: String,
    pub res_w: u32,
    pub res_h: u32,
    pub hfov_deg: f64,
    pub vfov_deg: f64,
    pub pixel_pitch_um: f64,
    pub spectral_mode: CameraSpectralMode,
    pub quantum_efficiency: f64,
    pub read_noise_e: f64,
    pub full_well_e: f64,
    pub dark_current_ref_e_s: f64,
    pub dark_current_ref_temp_k: f64,
    pub dynamic_range_db: f64,
    pub auto_exposure: bool,
    pub k1_distortion: f64,
    pub k2_distortion: f64,
    pub chromatic_aberration_px: f64,
    pub vignetting: f64,
    pub hot_pixel_frac: f64,
    pub dead_pixel_frac: f64,
    pub sun_bloom_keepout_deg: f64,
    pub dust_backscatter_alt_m: f64,
}

/// Per-craft IMU noise & drift parameters (`sensors.toml`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImuNoiseProfile {
    pub gyro_bias_deg_hr: f64,
    pub gyro_arw_deg_sqrt_hr: f64,
    pub accel_bias_mg: f64,
    pub accel_vrw_mps_sqrt_hr: f64,
    pub quantization_rad_s: f64,
    pub temp_drift_ppm_k: f64,
    pub lever_arm_body_m: [f64; 3],
}

impl Default for ImuNoiseProfile {
    fn default() -> Self {
        Self {
            gyro_bias_deg_hr: 0.08,
            gyro_arw_deg_sqrt_hr: 0.015,
            accel_bias_mg: 0.12,
            accel_vrw_mps_sqrt_hr: 0.025,
            quantization_rad_s: 1.5e-5,
            temp_drift_ppm_k: 18.0,
            lever_arm_body_m: [0.06, -0.05, 0.92],
        }
    }
}

/// Per-craft LiDAR/Radar noise & plume-dust dropout thresholds (`sensors.toml`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RangeSensorNoiseProfile {
    pub lidar_noise_m_at_1km: f64,
    pub radar_noise_m_at_1km: f64,
    pub dust_dropout_alt_m: f64,
    pub dust_dropout_throttle: f64,
}

impl Default for RangeSensorNoiseProfile {
    fn default() -> Self {
        Self {
            lidar_noise_m_at_1km: 0.18,
            radar_noise_m_at_1km: 0.65,
            dust_dropout_alt_m: 20.0,
            dust_dropout_throttle: 0.18,
        }
    }
}

/// Root structure of `crafts/<craft_id>/sensors.toml`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorsProfileFile {
    #[serde(default)]
    pub imu: ImuNoiseProfile,
    #[serde(default)]
    pub range: RangeSensorNoiseProfile,
    #[serde(default)]
    pub cameras: Vec<CameraOpticalProfile>,
}

impl Default for SensorsProfileFile {
    fn default() -> Self {
        Self {
            imu: ImuNoiseProfile::default(),
            range: RangeSensorNoiseProfile::default(),
            cameras: vec![
                CameraOpticalProfile {
                    id: "cam_hazard".to_owned(),
                    hardpoint_id: "cam_hazard".to_owned(),
                    label: "Hazard Nav Cam (Mono)".to_owned(),
                    res_w: 1024,
                    res_h: 1024,
                    hfov_deg: 68.0,
                    vfov_deg: 54.0,
                    pixel_pitch_um: 5.5,
                    spectral_mode: CameraSpectralMode::Mono,
                    quantum_efficiency: 0.64,
                    read_noise_e: 11.0,
                    full_well_e: 14_500.0,
                    dark_current_ref_e_s: 3.2,
                    dark_current_ref_temp_k: 293.0,
                    dynamic_range_db: 62.0,
                    auto_exposure: true,
                    k1_distortion: -0.14,
                    k2_distortion: 0.03,
                    chromatic_aberration_px: 0.4,
                    vignetting: 0.28,
                    hot_pixel_frac: 0.0012,
                    dead_pixel_frac: 0.0005,
                    sun_bloom_keepout_deg: 24.0,
                    dust_backscatter_alt_m: 20.0,
                },
                CameraOpticalProfile {
                    id: "cam_scalpss".to_owned(),
                    hardpoint_id: "cam_scalpss".to_owned(),
                    label: "SCALPSS Plume Cam (RGB)".to_owned(),
                    res_w: 1280,
                    res_h: 960,
                    hfov_deg: 82.0,
                    vfov_deg: 62.0,
                    pixel_pitch_um: 3.75,
                    spectral_mode: CameraSpectralMode::Rgb,
                    quantum_efficiency: 0.56,
                    read_noise_e: 8.5,
                    full_well_e: 11_000.0,
                    dark_current_ref_e_s: 4.5,
                    dark_current_ref_temp_k: 293.0,
                    dynamic_range_db: 59.0,
                    auto_exposure: true,
                    k1_distortion: -0.22,
                    k2_distortion: 0.06,
                    chromatic_aberration_px: 1.6,
                    vignetting: 0.34,
                    hot_pixel_frac: 0.0015,
                    dead_pixel_frac: 0.0006,
                    sun_bloom_keepout_deg: 28.0,
                    dust_backscatter_alt_m: 24.0,
                },
            ],
        }
    }
}

/// Fully loaded and validated craft package from `crafts/<craft_id>/`.
#[derive(Clone, Debug)]
pub struct CraftPackage {
    pub dir: PathBuf,
    pub manifest: CraftManifest,
    pub hardpoints: HardpointsFile,
    pub systems: SystemsFile,
    pub audio: AudioProfile,
    pub flight_computer: crate::flight_computer::FlightComputerFile,
    pub sensors_profile: SensorsProfileFile,
    pub hardware: crate::systems::hardware::CraftHardwareFiles,
    pub model_config: CraftModelConfig,
    pub rigging: CraftRiggingFile,
    pub collider: crate::collider::CraftColliderSpec,
    /// Per-craft live 3×3 / Housner mass model (`mass_properties.toml`; optional).
    pub mass_properties: crate::mass_properties::MassPropertiesFile,
    /// Resolved base directory containing `model.gltf` / `model.bin` (honors `base_model_dir`).
    pub model_dir_abs: PathBuf,
    /// This craft's own `model/` directory (checked first for per-variant texture/decal overrides).
    pub local_model_dir_abs: PathBuf,
    pub model_abs: PathBuf,
    pub thumbnail_abs: Option<PathBuf>,
}

fn read_toml<T: for<'de> Deserialize<'de>>(path: &Path) -> Result<T, CraftLoadError> {
    let raw = std::fs::read_to_string(path).map_err(|e| CraftLoadError::Io {
        path: path.to_path_buf(),
        message: e.to_string(),
    })?;
    toml::from_str::<T>(&raw).map_err(|e| CraftLoadError::Parse {
        path: path.to_path_buf(),
        message: e.to_string(),
    })
}

impl CraftPackage {
    pub fn load_from_dir(dir: &Path) -> Result<Self, CraftLoadError> {
        let mut manifest: CraftManifest = read_toml(&dir.join("craft.toml"))?;
        let base_dir: Option<PathBuf> = manifest
            .inherits_dir
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(|rel| dir.join(rel));

        if manifest.debris_groups.is_empty() {
            if let Some(ref bdir) = base_dir {
                let parent_craft = bdir.join("craft.toml");
                if parent_craft.is_file() {
                    if let Ok(pm) = read_toml::<CraftManifest>(&parent_craft) {
                        manifest.debris_groups = pm.debris_groups;
                    }
                }
            }
        }

        let resolve_file = |name: &str| -> PathBuf {
            let local = dir.join(name);
            if local.is_file() {
                local
            } else if let Some(ref bdir) = base_dir {
                let inherited = bdir.join(name);
                if inherited.is_file() {
                    return inherited;
                }
                local
            } else {
                local
            }
        };

        let hardpoints: HardpointsFile = read_toml(&resolve_file("hardpoints.toml"))?;
        let systems: SystemsFile = read_toml(&resolve_file("systems.toml"))?;
        let audio_path = resolve_file("audio.toml");
        let audio = if audio_path.is_file() {
            read_toml(&audio_path)?
        } else {
            AudioProfile::default()
        };
        let fc_path = resolve_file("flight_computer.toml");
        let mut flight_computer: crate::flight_computer::FlightComputerFile = if fc_path.is_file() {
            read_toml(&fc_path)?
        } else {
            crate::flight_computer::FlightComputerFile::default()
        };
        // Phase 9: Load craft-owned FSW source/bytecode from crafts/<craft_id>/fsw/<fsw_entry_file>.
        if let Some(ref entry) = flight_computer.fsw_entry_file.clone() {
            let local_fsw = dir.join("fsw").join(entry);
            let fsw_path = if local_fsw.is_file() {
                Some(local_fsw)
            } else {
                base_dir
                    .as_ref()
                    .map(|b| b.join("fsw").join(entry))
                    .filter(|p| p.is_file())
            };
            if let Some(p) = fsw_path {
                if let Ok(text) = std::fs::read_to_string(&p) {
                    if entry.ends_with(".asm") {
                        flight_computer.vm_program_asm = Some(text);
                    }
                }
            }
        }
        let sensors_path = resolve_file("sensors.toml");
        let sensors_profile = if sensors_path.is_file() {
            read_toml(&sensors_path)?
        } else {
            SensorsProfileFile::default()
        };

        let load_hw = |name: &str| -> PathBuf { resolve_file(name) };
        let buses_p = load_hw("buses.toml");
        let buses = if buses_p.is_file() { read_toml(&buses_p)? } else { Default::default() };
        let elec_p = load_hw("electronics.toml");
        let electronics = if elec_p.is_file() { read_toml(&elec_p)? } else { Default::default() };
        let act_p = load_hw("actuators.toml");
        let actuators = if act_p.is_file() { read_toml(&act_p)? } else { Default::default() };
        let valv_p = load_hw("valves.toml");
        let valves = if valv_p.is_file() { read_toml(&valv_p)? } else { Default::default() };
        let rf_p = load_hw("rf_pyro.toml");
        let rf_pyro = if rf_p.is_file() { read_toml(&rf_p)? } else { Default::default() };
        let tr_p = load_hw("transducers.toml");
        let transducers = if tr_p.is_file() { read_toml(&tr_p)? } else { Default::default() };
        let fdir_p = load_hw("fdir.toml");
        let fdir = if fdir_p.is_file() { read_toml(&fdir_p)? } else { Default::default() };
        let hardware = crate::systems::hardware::CraftHardwareFiles {
            buses,
            electronics,
            actuators,
            valves,
            rf_pyro,
            transducers,
            fdir,
        };

        let model_cfg_name = manifest
            .model_config_path
            .as_deref()
            .unwrap_or("model.toml");
        let model_cfg_path = resolve_file(model_cfg_name);
        let model_config: CraftModelConfig = if model_cfg_path.is_file() {
            read_toml(&model_cfg_path)?
        } else {
            CraftModelConfig::default()
        };
        if !model_config.debris_groups.is_empty() {
            manifest.debris_groups = model_config.debris_groups.clone();
        }

        let collider_path = resolve_file("collider.toml");
        let collider: crate::collider::CraftColliderSpec = if collider_path.is_file() {
            read_toml(&collider_path)?
        } else {
            crate::collider::CraftColliderSpec::default()
        };
        let rigging_name = manifest.rigging_path.as_deref().unwrap_or("rigging.toml");
        let rigging_path = resolve_file(rigging_name);
        let rigging: CraftRiggingFile = if rigging_path.is_file() {
            read_toml(&rigging_path)?
        } else {
            CraftRiggingFile::default()
        };

        let local_model_dir_abs = dir.join("model");
        let model_dir_abs = if let Some(ref bmd) = model_config.base_model_dir {
            let c = dir.join(bmd);
            if c.is_dir() {
                c
            } else if let Some(ref bdir) = base_dir {
                bdir.join("model")
            } else {
                c
            }
        } else if local_model_dir_abs.is_dir() {
            local_model_dir_abs.clone()
        } else if let Some(ref bdir) = base_dir {
            let bm = bdir.join("model");
            if bm.is_dir() { bm } else { dir.to_path_buf() }
        } else {
            dir.to_path_buf()
        };

        let model_abs = {
            let by_cfg_local = local_model_dir_abs.join(&model_config.model_file);
            let by_cfg_base = model_dir_abs.join(&model_config.model_file);
            let model_candidate = dir.join(&manifest.model_path);
            if by_cfg_local.is_file() {
                by_cfg_local
            } else if by_cfg_base.is_file() {
                by_cfg_base
            } else if model_candidate.is_file() {
                model_candidate
            } else if let Some(ref bdir) = base_dir {
                let b_cand = bdir.join(&manifest.model_path);
                if b_cand.is_file() {
                    b_cand
                } else {
                    by_cfg_base
                }
            } else {
                by_cfg_base
            }
        };
        let mass_props_path = resolve_file("mass_properties.toml");
        let mass_properties: crate::mass_properties::MassPropertiesFile = if mass_props_path.is_file() {
            read_toml(&mass_props_path)?
        } else {
            crate::mass_properties::MassPropertiesFile::default()
        };

        let thumbnail_abs = manifest
            .thumbnail_path
            .as_deref()
            .and_then(|p| {
                let c = dir.join(p);
                if c.is_file() {
                    return Some(c);
                }
                base_dir
                    .as_ref()
                    .map(|b| b.join(p))
                    .filter(|bp| bp.is_file())
            })
            .or_else(|| {
                let p = dir.join("thumbnail.png");
                if p.is_file() {
                    return Some(p);
                }
                base_dir
                    .as_ref()
                    .map(|b| b.join("thumbnail.png"))
                    .filter(|bp| bp.is_file())
            });

        let pkg = Self {
            dir: dir.to_path_buf(),
            manifest,
            hardpoints,
            systems,
            audio,
            flight_computer,
            sensors_profile,
            hardware,
            model_config,
            rigging,
            collider,
            mass_properties,
            model_dir_abs,
            local_model_dir_abs,
            model_abs,
            thumbnail_abs,
        };
        pkg.validate()?;
        Ok(pkg)
    }

    pub fn validate(&self) -> Result<(), CraftLoadError> {
        let mut errs = Vec::new();
        let m = &self.manifest;
        if m.id.trim().is_empty() {
            errs.push("craft.toml: id must be non-empty".into());
        }
        if !(m.dry_mass_kg.is_finite() && m.dry_mass_kg > 0.0) {
            errs.push("craft.toml: dry_mass_kg must be > 0".into());
        }
        for i in 0..3 {
            if !(m.inertia_wet_kg_m2[i].is_finite() && m.inertia_wet_kg_m2[i] > 0.0) {
                errs.push(format!("craft.toml: inertia_wet_kg_m2[{i}] must be > 0"));
            }
            if !(m.inertia_dry_kg_m2[i].is_finite() && m.inertia_dry_kg_m2[i] > 0.0) {
                errs.push(format!("craft.toml: inertia_dry_kg_m2[{i}] must be > 0"));
            }
        }
        if !(m.hull_cylinder_radius_m.is_finite() && m.hull_cylinder_radius_m > 0.0) {
            errs.push("craft.toml: hull_cylinder_radius_m must be > 0".into());
        }

        let mut hp_ids = BTreeSet::new();
        for c in &self.hardpoints.components {
            if !hp_ids.insert(c.id.as_str()) {
                errs.push(format!("hardpoints.toml: duplicate component id '{}'", c.id));
            }
            if !all_finite(c.pos_body_m) {
                errs.push(format!("hardpoints.toml: '{}' has non-finite pos_body_m", c.id));
            }
            if let Some(d) = c.dir_body {
                if !all_finite(d) || norm3(d) < 1e-6 {
                    errs.push(format!("hardpoints.toml: '{}' has invalid dir_body", c.id));
                }
            }
        }

        let check_hp = |errs: &mut Vec<String>, ctx: &str, hp_id: &str| {
            if !hp_ids.contains(hp_id) {
                errs.push(format!(
                    "systems.toml: {ctx} references missing hardpoint_id '{hp_id}'"
                ));
            }
        };

        let s = &self.systems;
        check_hp(&mut errs, "engine", &s.engine.hardpoint_id);
        if !(s.engine.max_thrust_n.is_finite() && s.engine.max_thrust_n > 0.0) {
            errs.push("systems.toml: engine.max_thrust_n must be > 0".into());
        }
        if !(s.engine.isp_s.is_finite() && s.engine.isp_s > 0.0) {
            errs.push("systems.toml: engine.isp_s must be > 0".into());
        }

        let mut tank_ids = BTreeSet::new();
        for t in &s.tanks {
            if !tank_ids.insert(t.id.as_str()) {
                errs.push(format!("systems.toml: duplicate tank id '{}'", t.id));
            }
            check_hp(&mut errs, &format!("tank '{}'", t.id), &t.hardpoint_id);
            if !(t.volume_m3.is_finite() && t.volume_m3 > 0.0) {
                errs.push(format!("systems.toml: tank '{}' volume_m3 must be > 0", t.id));
            }
            if !(t.initial_mass_kg.is_finite() && t.initial_mass_kg >= 0.0) {
                errs.push(format!(
                    "systems.toml: tank '{}' initial_mass_kg must be >= 0",
                    t.id
                ));
            }
        }

        // Valid plumbing endpoints include tanks, engine, vents, and manifold virtual nodes.
        let mut valid_nodes: BTreeSet<&str> = tank_ids.clone();
        valid_nodes.insert(s.engine.id.as_str());
        for c in &self.hardpoints.components {
            valid_nodes.insert(c.id.as_str());
        }
        let mut edge_ids = BTreeSet::new();
        for e in &s.plumbing {
            if !edge_ids.insert(e.id.as_str()) {
                errs.push(format!("systems.toml: duplicate plumbing edge id '{}'", e.id));
            }
            let from_ok = valid_nodes.contains(e.from_node.as_str())
                || e.from_node.contains("manifold")
                || e.from_node.contains("bus");
            let to_ok = valid_nodes.contains(e.to_node.as_str())
                || e.to_node.contains("manifold")
                || e.to_node.contains("bus");
            if !from_ok {
                errs.push(format!(
                    "systems.toml: plumbing '{}' from_node '{}' unknown",
                    e.id, e.from_node
                ));
            }
            if !to_ok {
                errs.push(format!(
                    "systems.toml: plumbing '{}' to_node '{}' unknown",
                    e.id, e.to_node
                ));
            }
        }

        let mut rcs_ids = BTreeSet::new();
        for th in &s.rcs_thrusters {
            if !rcs_ids.insert(th.id.as_str()) {
                errs.push(format!("systems.toml: duplicate rcs thruster id '{}'", th.id));
            }
            check_hp(&mut errs, &format!("rcs '{}'", th.id), &th.hardpoint_id);
            if !all_finite(th.thrust_dir_body) || norm3(th.thrust_dir_body) < 1e-6 {
                errs.push(format!("systems.toml: rcs '{}' invalid thrust_dir_body", th.id));
            }
            if !(th.max_thrust_n > 0.0 && th.isp_s > 0.0) {
                errs.push(format!("systems.toml: rcs '{}' thrust/isp must be > 0", th.id));
            }
        }

        for sp in &s.solar_panels {
            check_hp(&mut errs, &format!("solar '{}'", sp.id), &sp.hardpoint_id);
            if !all_finite(sp.normal_body) || norm3(sp.normal_body) < 1e-6 {
                errs.push(format!("systems.toml: solar '{}' invalid normal_body", sp.id));
            }
            if !(sp.area_m2 > 0.0 && sp.efficiency > 0.0 && sp.efficiency <= 1.0) {
                errs.push(format!(
                    "systems.toml: solar '{}' invalid area/efficiency",
                    sp.id
                ));
            }
        }

        for tf in &s.thermal_faces {
            check_hp(&mut errs, &format!("thermal_face '{}'", tf.id), &tf.hardpoint_id);
            if !all_finite(tf.normal_body) || norm3(tf.normal_body) < 1e-6 {
                errs.push(format!("systems.toml: thermal_face '{}' invalid normal_body", tf.id));
            }
        }

        check_hp(&mut errs, "comms.hga", &s.comms.hga_hardpoint_id);
        check_hp(&mut errs, "comms.lga", &s.comms.lga_hardpoint_id);
        if !all_finite(s.comms.hga_boresight_body) || norm3(s.comms.hga_boresight_body) < 1e-6 {
            errs.push("systems.toml: comms.hga_boresight_body invalid".into());
        }
        check_hp(&mut errs, "avionics.fcc", &s.avionics.fcc_hardpoint_id);

        let mut sensor_ids = BTreeSet::new();
        for sn in &s.sensors {
            if !sensor_ids.insert(sn.id.as_str()) {
                errs.push(format!("systems.toml: duplicate sensor id '{}'", sn.id));
            }
            check_hp(&mut errs, &format!("sensor '{}'", sn.id), &sn.hardpoint_id);
            if !all_finite(sn.boresight_body) || norm3(sn.boresight_body) < 1e-6 {
                errs.push(format!("systems.toml: sensor '{}' invalid boresight_body", sn.id));
            }
        }

        let mut rw_ids = BTreeSet::new();
        for rw in &s.reaction_wheels {
            if !rw_ids.insert(rw.id.as_str()) {
                errs.push(format!("systems.toml: duplicate reaction_wheel id '{}'", rw.id));
            }
            check_hp(&mut errs, &format!("reaction_wheel '{}'", rw.id), &rw.hardpoint_id);
            if !all_finite(rw.axis_body) || norm3(rw.axis_body) < 1e-6 {
                errs.push(format!(
                    "systems.toml: reaction_wheel '{}' invalid axis_body",
                    rw.id
                ));
            }
        }

        let mut dep_ids = BTreeSet::new();
        for dep in &s.deployables {
            if !dep_ids.insert(dep.id.as_str()) {
                errs.push(format!("systems.toml: duplicate deployable id '{}'", dep.id));
            }
            check_hp(&mut errs, &format!("deployable '{}'", dep.id), &dep.hardpoint_id);
        }

        for leg in &s.landing_legs {
            check_hp(&mut errs, &format!("landing_leg '{}'", leg.id), &leg.hardpoint_id);
        }

        if errs.is_empty() {
            Ok(())
        } else {
            Err(CraftLoadError::Validation {
                craft_id: self.manifest.id.clone(),
                errors: errs,
            })
        }
    }

    pub fn to_vehicle_spec(&self) -> VehicleSpec {
        let s = &self.systems;
        let ox = s.tanks.iter().find(|t| t.role == "main_ox");
        let fuel = s.tanks.iter().find(|t| t.role == "main_fuel");
        let copv = s.tanks.iter().find(|t| t.role == "pressurant");
        let rcs = s.tanks.iter().find(|t| t.role == "rcs");

        let ox_mass = ox.map(|t| t.initial_mass_kg).unwrap_or(0.0);
        let fuel_mass = fuel.map(|t| t.initial_mass_kg).unwrap_or(0.0);
        let main_prop_initial_kg = if ox_mass + fuel_mass > 0.0 {
            ox_mass + fuel_mass
        } else {
            s.tanks
                .iter()
                .filter(|t| t.role == "aux")
                .map(|t| t.initial_mass_kg)
                .sum()
        };
        let solar_peak_w: f64 = s
            .solar_panels
            .iter()
            .map(|p| 1_361.0 * p.area_m2 * p.efficiency * p.self_shadow_factor)
            .sum();

        VehicleSpec {
            id: self.manifest.id.clone(),
            display_name: self.manifest.display_name.clone(),
            dry_mass_kg: self.manifest.dry_mass_kg,
            z_dry_m: self.manifest.z_dry_m,
            inertia_wet: self.manifest.inertia_wet_kg_m2,
            inertia_dry: self.manifest.inertia_dry_kg_m2,
            main_prop_initial_kg,
            nominal_of_ratio: s.engine.nominal_of_ratio,
            lox_volume_m3: ox.map(|t| t.volume_m3).unwrap_or(0.25),
            lch4_volume_m3: fuel.map(|t| t.volume_m3).unwrap_or(0.25),
            lox_initial_vapor_kg: ox.map(|t| t.initial_vapor_kg).unwrap_or(0.0),
            lch4_initial_vapor_kg: fuel.map(|t| t.initial_vapor_kg).unwrap_or(0.0),
            lox_tank_pos_body_m: ox
                .and_then(|t| self.hardpoints.find(&t.hardpoint_id).map(|h| h.pos_body_m))
                .unwrap_or([0.0, 0.0, 0.0]),
            lch4_tank_pos_body_m: fuel
                .and_then(|t| self.hardpoints.find(&t.hardpoint_id).map(|h| h.pos_body_m))
                .unwrap_or([0.0, 0.0, 0.0]),
            residual_fraction: ox.map(|t| t.residual_fraction).unwrap_or(0.01),
            copv_he_initial_kg: copv.map(|t| t.initial_mass_kg).unwrap_or(0.0),
            lox_ullage_he_initial_kg: ox.map(|t| t.initial_ullage_he_kg).unwrap_or(0.0),
            lch4_ullage_he_initial_kg: fuel.map(|t| t.initial_ullage_he_kg).unwrap_or(0.0),
            copv_volume_m3: copv.map(|t| t.volume_m3).unwrap_or(0.05),
            copv_pos_body_m: copv
                .and_then(|t| self.hardpoints.find(&t.hardpoint_id).map(|h| h.pos_body_m))
                .unwrap_or([0.0, 0.0, 0.0]),
            rcs_prop_initial_kg: rcs.map(|t| t.initial_mass_kg).unwrap_or(0.0),
            rcs_tank_volume_m3: rcs.map(|t| t.volume_m3).unwrap_or(0.10),
            rcs_pos_body_m: rcs
                .and_then(|t| self.hardpoints.find(&t.hardpoint_id).map(|h| h.pos_body_m))
                .unwrap_or([0.0, 0.0, 0.0]),
            rcs_isp_s: s.rcs_thrusters.first().map(|r| r.isp_s).unwrap_or(165.0),
            main_max_thrust_n: s.engine.max_thrust_n,
            main_isp_s: s.engine.isp_s,
            igniters_initial: s.engine.igniters_initial,
            solar_peak_w: solar_peak_w.max(1.0),
            battery_nominal_wh: s.battery.nominal_wh,
            battery_strings: s.battery.strings,
            cryocooler_equipped: s.cryocooler.equipped,
            cryocooler_cooling_w: s.cryocooler.cooling_w,
            cryocooler_power_w: s.cryocooler.power_w,
            payload_default_w: s.avionics.payload_default_w,
        }
    }

    pub fn to_rcs_layout(&self) -> RcsLayout {
        let thrusters = self
            .systems
            .rcs_thrusters
            .iter()
            .map(|r| {
                let d = r.thrust_dir_body;
                let n = norm3(d).max(1e-9);
                RcsThruster {
                    position_body: Position(Vec3::new(
                        r.pos_body_m[0],
                        r.pos_body_m[1],
                        r.pos_body_m[2],
                    )),
                    thrust_direction_body: Vec3::new(d[0] / n, d[1] / n, d[2] / n),
                    max_thrust_n: r.max_thrust_n,
                    id: Cow::Owned(r.id.clone()),
                }
            })
            .collect();
        RcsLayout { thrusters }
    }

    pub fn to_tvc_geometry(&self) -> TvcGeometry {
        let p = self.systems.engine.pivot_body_m;
        TvcGeometry {
            pivot_body: Position(Vec3::new(p[0], p[1], p[2])),
        }
    }

    pub fn to_contact_probes(&self) -> Vec<ContactProbe> {
        let mut probes = Vec::with_capacity(self.systems.landing_legs.len() + 9);
        for leg in &self.systems.landing_legs {
            probes.push(ContactProbe {
                pos_body_m: leg.footpad_body_m,
                radius_m: leg.probe_radius_m.max(0.05),
                is_footpad: true,
            });
        }
        // Nozzle exit safety probe
        probes.push(ContactProbe {
            pos_body_m: self.systems.engine.exit_body_m,
            radius_m: 0.25,
            is_footpad: false,
        });
        let r = self.manifest.hull_cylinder_radius_m;
        let z_lo = self.manifest.hull_z_min_m + 0.4;
        let z_hi = self.manifest.hull_z_max_m - 0.15;
        for &(x, y) in &[(r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)] {
            probes.push(ContactProbe {
                pos_body_m: [x, y, z_lo],
                radius_m: 0.22,
                is_footpad: false,
            });
        }
        for &(x, y) in &[(r * 0.85, 0.0), (-r * 0.85, 0.0), (0.0, r * 0.85), (0.0, -r * 0.85)] {
            probes.push(ContactProbe {
                pos_body_m: [x, y, z_hi],
                radius_m: 0.22,
                is_footpad: false,
            });
        }
        probes
    }

    /// Resolve a relative texture or asset path inside this craft's model folder,
    /// preferring `crafts/<id>/model/<rel>` (variant override) before `base_model_dir/<rel>`.
    pub fn resolve_model_asset(&self, rel: &str) -> PathBuf {
        let local = self.local_model_dir_abs.join(rel);
        if local.is_file() {
            return local;
        }
        self.model_dir_abs.join(rel)
    }

    pub fn total_initial_propellant_kg(&self) -> f64 {
        self.systems
            .tanks
            .iter()
            .filter(|t| matches!(t.role.as_str(), "main_ox" | "main_fuel" | "aux"))
            .map(|t| t.initial_mass_kg)
            .sum()
    }

    pub fn total_initial_wet_mass_kg(&self) -> f64 {
        self.manifest.dry_mass_kg
            + self
                .systems
                .tanks
                .iter()
                .map(|t| t.initial_mass_kg + t.initial_ullage_he_kg)
                .sum::<f64>()
    }
}

/// Discovered registry of per-craft packages under `crafts/`.
#[derive(Clone, Debug)]
pub struct CraftRegistry {
    pub root_dir: PathBuf,
    crafts: Vec<CraftPackage>,
}

impl CraftRegistry {
    /// Locate `crafts/` using `CISLUNAR_CRAFTS_DIR`, CWD, and multi-ancestor `current_exe()`.
    pub fn find_crafts_dir() -> Option<PathBuf> {
        if let Ok(env_dir) = std::env::var("CISLUNAR_CRAFTS_DIR") {
            let p = PathBuf::from(env_dir);
            if p.is_dir() {
                return Some(p);
            }
        }
        let cwd = PathBuf::from("crafts");
        if cwd.is_dir() {
            return Some(cwd);
        }
        if let Ok(exe) = std::env::current_exe() {
            let mut cur = exe.parent();
            for _ in 0..5 {
                if let Some(d) = cur {
                    let cand = d.join("crafts");
                    if cand.is_dir() {
                        return Some(cand);
                    }
                    cur = d.parent();
                } else {
                    break;
                }
            }
        }
        let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let mut cur = manifest_dir.parent();
        for _ in 0..4 {
            if let Some(d) = cur {
                let cand = d.join("crafts");
                if cand.is_dir() {
                    return Some(cand);
                }
                cur = d.parent();
            } else {
                break;
            }
        }
        None
    }

    pub fn discover_default() -> Result<Self, CraftLoadError> {
        let dir = Self::find_crafts_dir().ok_or_else(|| CraftLoadError::NotFound {
            message: "could not locate crafts/ directory".into(),
        })?;
        Self::load_from_dir(&dir)
    }

    pub fn load_from_dir(crafts_root: &Path) -> Result<Self, CraftLoadError> {
        let entries = std::fs::read_dir(crafts_root).map_err(|e| CraftLoadError::Io {
            path: crafts_root.to_path_buf(),
            message: e.to_string(),
        })?;
        let mut crafts = Vec::new();
        for entry in entries {
            let entry = entry.map_err(|e| CraftLoadError::Io {
                path: crafts_root.to_path_buf(),
                message: e.to_string(),
            })?;
            let sub = entry.path();
            if sub.is_dir() && sub.join("craft.toml").is_file() {
                crafts.push(CraftPackage::load_from_dir(&sub)?);
            }
        }
        crafts.sort_by(|a, b| {
            let a_def = a.manifest.id == "nova_c";
            let b_def = b.manifest.id == "nova_c";
            b_def.cmp(&a_def).then_with(|| a.manifest.id.cmp(&b.manifest.id))
        });
        Ok(Self {
            root_dir: crafts_root.to_path_buf(),
            crafts,
        })
    }

    pub fn all_crafts(&self) -> &[CraftPackage] {
        &self.crafts
    }

    pub fn visible_crafts(&self) -> Vec<&CraftPackage> {
        self.crafts
            .iter()
            .filter(|c| !c.manifest.hidden_dev_only)
            .collect()
    }

    pub fn get(&self, id: &str) -> Option<&CraftPackage> {
        let canon = migrate_craft_id(id);
        self.crafts.iter().find(|c| c.manifest.id == canon)
    }

    pub fn default_craft(&self) -> Option<&CraftPackage> {
        self.get("nova_c")
            .or_else(|| self.crafts.iter().find(|c| !c.manifest.hidden_dev_only))
            .or_else(|| self.crafts.first())
    }
}

#[cfg(test)]
mod stage1_amendment_tests {
    use super::*;

    #[test]
    fn craft_id_migration_and_nova_c_display_name() {
        assert_eq!(migrate_craft_id("nova_c_im3"), "nova_c");
        assert_eq!(migrate_craft_id("nova_c_im3_yocto"), "nova_c_yocto");
        assert_eq!(migrate_craft_id("apollo_lm_block2"), "apollo_lm_block2");

        let reg = CraftRegistry::discover_default().expect("discover crafts");
        let nova = reg.get("nova_c_im3").expect("legacy alias resolves to nova_c");
        assert_eq!(nova.manifest.id, "nova_c");
        assert!(nova.manifest.display_name.contains("Nova-C"));
        assert!(!nova.manifest.display_name.contains("IM-3"));

        let yocto = reg.get("nova_c_im3_yocto").expect("legacy alias resolves to nova_c_yocto");
        assert_eq!(yocto.manifest.id, "nova_c_yocto");
        assert!(yocto.manifest.display_name.contains("Nova-C"));
        assert!(!yocto.manifest.display_name.contains("IM-3"));
    }

    #[test]
    fn nova_c_prv_vents_and_optical_sensors_have_zero_overlap() {
        let reg = CraftRegistry::discover_default().expect("discover crafts");
        let nova = reg.get("nova_c").expect("nova_c");
        let vents: Vec<_> = nova
            .hardpoints
            .components
            .iter()
            .filter(|c| c.category == ComponentCategory::VentPort)
            .collect();
        let sensors: Vec<_> = nova
            .hardpoints
            .components
            .iter()
            .filter(|c| c.category == ComponentCategory::Sensor && !c.internal)
            .collect();
        assert!(vents.len() >= 2, "expected stbd & port PRV vents");
        assert!(sensors.len() >= 5, "expected NDL, NavPods, SCALPSS, Hazard, Star Trackers");
        let ndl = nova.hardpoints.find("lidar_trn").expect("lidar_trn");
        assert_eq!(ndl.gltf_node, "M-1_A_M-1_A_0:c337", "NDL 3-beam optical head must map to c337");
        for v in &vents {
            assert_ne!(v.gltf_node, "M-1_A_M-1_A_0:c337", "PRV vent must never emit from NDL optical head c337");
            assert_ne!(v.gltf_node, "M-1_B_M-1_B_0:c007", "PRV vent must never map to bus panel c007");
            for s in &sensors {
                assert_ne!(v.gltf_node, s.gltf_node, "vent '{}' shares node with sensor '{}'", v.id, s.id);
                let dx = v.pos_body_m[0] - s.pos_body_m[0];
                let dy = v.pos_body_m[1] - s.pos_body_m[1];
                let dz = v.pos_body_m[2] - s.pos_body_m[2];
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                assert!(dist >= 0.50, "vent '{}' too close to sensor '{}': {dist:.3} m", v.id, s.id);
            }
        }
    }
}

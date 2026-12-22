//! Cislunar Phase 4 UI shell prototype (decoupled from `sim` and `render`).
//!
//! Drives the 5-state `AppState` machine (`BootLoading`, `MainMenu`,
//! `MissionConfig`, `ScenarioLoading`, `InGame`) with an X-Plane 12-inspired
//! utilitarian aerospace design system.

pub mod contracts;
pub mod mock;
pub mod screens;
pub mod theme;

use std::time::Instant;

use contracts::{LoaderHandle, ScenarioManifest, Settings, VehicleManifest};
use mock::{MockLoader, StartPhase, curated_apollo_slides, default_scenario, default_vehicle};
use screens::boot::{BootAction, BootSplashState};
use screens::config::{ConfigAction, CustomizeTab, MapZoomMode, MissionConfigState};
use screens::hud::HudAction;
use screens::loading::{LoadingAction, ScenarioLoadingState};
use screens::menu::{MainMenuState, MenuAction};

/// Brief settle period at 100% before `BootLoading` auto-advances to `MainMenu`.
const BOOT_AUTO_ADVANCE_DELAY_S: f32 = 0.5_f32;

/// Total scripted duration of `--demo-tour` mode (seconds).
pub const DEMO_TOUR_DURATION_S: f32 = 38.0_f32;

/// Top-level UI shell state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppState {
    BootLoading,
    MainMenu,
    MissionConfig,
    ScenarioLoading,
    InGame,
}

/// Standalone `eframe::App` driving the Phase 4 UI prototype.
pub struct CislunarUiApp {
    pub state: AppState,
    pub settings: Settings,
    pub vehicle: VehicleManifest,
    pub scenario: ScenarioManifest,
    pub boot_splash: BootSplashState,
    pub menu_state: MainMenuState,
    pub config_state: MissionConfigState,
    pub loading_state: ScenarioLoadingState,
    pub boot_loader: MockLoader,
    pub scenario_loader: MockLoader,
    boot_finish_dwell_s: f32,
    demo_tour_active: bool,
    demo_tour_elapsed_s: f32,
    theme_applied: bool,
    last_frame: Option<Instant>,
}

impl Default for CislunarUiApp {
    fn default() -> Self {
        Self::new()
    }
}

impl CislunarUiApp {
    pub fn new() -> Self {
        Self {
            state: AppState::BootLoading,
            settings: Settings::default(),
            vehicle: default_vehicle(),
            scenario: default_scenario(),
            boot_splash: BootSplashState::new(curated_apollo_slides()),
            menu_state: MainMenuState::default(),
            config_state: MissionConfigState::new(),
            loading_state: ScenarioLoadingState::default(),
            boot_loader: MockLoader::boot_default(),
            scenario_loader: MockLoader::scenario_default(),
            boot_finish_dwell_s: 0.0_f32,
            demo_tour_active: false,
            demo_tour_elapsed_s: 0.0_f32,
            theme_applied: false,
            last_frame: None,
        }
    }

    /// Start in `BootLoading` locked directly onto a single slide index (`--slide <index>`).
    pub fn start_at_slide(index: usize) -> Self {
        let mut app = Self::new();
        app.boot_splash = BootSplashState::new(curated_apollo_slides()).with_locked_slide(index);
        app
    }

    /// Start directly on the X-Plane 12-inspired `MainMenu` (`--main-menu`).
    pub fn start_at_main_menu() -> Self {
        let mut app = Self::new();
        app.state = AppState::MainMenu;
        app
    }

    /// Start directly on `MissionConfig` (`--mission-config`).
    pub fn start_at_mission_config() -> Self {
        let mut app = Self::new();
        app.state = AppState::MissionConfig;
        app
    }

    /// Start directly on `MissionConfig` with `Spawn in Orbit` + `Advanced` expanded (`--config-orbit`).
    pub fn start_at_config_orbit() -> Self {
        let mut app = Self::new();
        app.config_state.start_phase = StartPhase::SpawnInOrbit;
        app.config_state.orbital_advanced_open = true;
        app.state = AppState::MissionConfig;
        app
    }

    /// Start directly on `MissionConfig` with `Configure` open on Nova-C (`--config-customize`).
    pub fn start_at_config_customize() -> Self {
        let mut app = Self::new();
        app.config_state.select_vehicle(0);
        app.config_state.customize_open = true;
        app.config_state.customize_tab = CustomizeTab::Overview;
        app.state = AppState::MissionConfig;
        app
    }

    /// Start in `ScenarioLoading` (`--scenario-loading`).
    pub fn start_at_scenario_loading() -> Self {
        let mut app = Self::new();
        app.vehicle = app.config_state.selected_vehicle();
        app.scenario = app.config_state.build_scenario_manifest();
        app.scenario_loader.tick(2.8_f32);
        app.state = AppState::ScenarioLoading;
        app
    }

    /// Start deterministic scripted UI tour (`--demo-tour`, 38.0 s total).
    pub fn start_demo_tour() -> Self {
        let mut app = Self::new();
        // Fast-forward boot splash to the final 2.5 s (+0.5 s settle = 3.0 s before MainMenu).
        let total_s = screens::boot::total_slideshow_duration_s(curated_apollo_slides().len());
        let fast_fwd = (total_s - 2.5_f32).max(0.0_f32);
        app.boot_loader.tick(fast_fwd);
        app.boot_splash.tick(fast_fwd);
        app.demo_tour_active = true;
        app.demo_tour_elapsed_s = 0.0_f32;
        app
    }

    fn sync_from_config(&mut self) {
        self.vehicle = self.config_state.selected_vehicle();
        self.scenario = self.config_state.build_scenario_manifest();
    }

    fn update_demo_tour(&mut self, dt_s: f32) {
        if !self.demo_tour_active {
            return;
        }
        self.demo_tour_elapsed_s += dt_s;
        let t = self.demo_tour_elapsed_s;

        // 0.0..3.0 s: BootLoading finishes naturally and auto-advances into MainMenu.
        // 3.0..8.0 s: Hold MainMenu (5.0 s).
        if t >= 3.0_f32 && t < 8.0_f32 {
            self.state = AppState::MainMenu;
        } else if t >= 8.0_f32 && t < 14.0_f32 {
            // 8.0..14.0 s: MissionConfig vehicle grid, cycling 3 craft cards.
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            let idx = if t < 10.0_f32 {
                0
            } else if t < 12.0_f32 {
                1
            } else if t < 13.4_f32 {
                2
            } else {
                0
            };
            if self.config_state.selected_vehicle_idx != idx {
                self.config_state.select_vehicle(idx);
            }
        } else if t >= 14.0_f32 && t < 20.0_f32 {
            // 14.0..20.0 s: Open Configure sub-view (Overview -> Mass, CG & Propellant -> Failures).
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = true;
            if t < 16.0_f32 {
                self.config_state.customize_tab = CustomizeTab::Overview;
            } else if t < 18.0_f32 {
                self.config_state.customize_tab = CustomizeTab::MassPropellant;
                let u = ((t - 16.0_f32) / 2.0_f32).clamp(0.0_f32, 1.0_f32);
                self.config_state.main_prop_pct = 100.0_f32 - 35.0_f32 * u;
            } else {
                self.config_state.customize_tab = CustomizeTab::Failures;
                if self.config_state.failures.len() >= 2 {
                    self.config_state.failures[0].enabled = true;
                    self.config_state.failures[1].enabled = t >= 19.0_f32;
                }
            }
        } else if t >= 20.0_f32 && t < 26.0_f32 {
            // 20.0..26.0 s: Close Configure and toggle Wide <-> Site map.
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            if t < 23.0_f32 {
                self.config_state.map_mode = MapZoomMode::Wide;
                self.config_state.map_center_lat = 0.0;
                self.config_state.map_center_lon = 0.0;
            } else {
                self.config_state.map_mode = MapZoomMode::Site;
                self.config_state.map_center_lat = self.config_state.manual_lat_deg;
                self.config_state.map_center_lon = self.config_state.manual_lon_deg;
            }
        } else if t >= 26.0_f32 {
            // 26.0..38.0 s: Spawn in Orbit + Advanced open + solar elevation sweep.
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            self.config_state.start_phase = StartPhase::SpawnInOrbit;
            self.config_state.orbital_advanced_open = true;
            self.config_state.illum_manual_override = true;
            let p = ((t - 26.0_f32) / 12.0_f32).clamp(0.0_f32, 1.0_f32);
            let elev = if p < 0.5_f32 {
                4.0_f32 + (p * 2.0_f32) * 74.0_f32
            } else {
                78.0_f32 - ((p - 0.5_f32) * 2.0_f32) * 66.0_f32
            };
            self.config_state.solar_elevation_deg = elev;
        }
    }
}

impl eframe::App for CislunarUiApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if !self.theme_applied {
            theme::apply_theme(ctx);
            self.theme_applied = true;
        }

        let now = Instant::now();
        let dt_s = self
            .last_frame
            .map(|prev| now.duration_since(prev).as_secs_f32().clamp(0.0_f32, 0.1_f32))
            .unwrap_or(1.0_f32 / 60.0_f32);
        self.last_frame = Some(now);

        self.update_demo_tour(dt_s);

        ctx.request_repaint();

        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| match self.state {
                AppState::BootLoading => {
                    self.boot_splash.tick(dt_s);
                    self.boot_loader.tick(dt_s);
                    let progress = self.boot_loader.progress();
                    let skip =
                        screens::boot::show(ui, &mut self.boot_splash, &progress)
                            == BootAction::ContinueToMenu;

                    if skip {
                        self.boot_finish_dwell_s = 0.0_f32;
                        self.state = AppState::MainMenu;
                    } else if self.boot_splash.locked_slide.is_none() && progress.finished {
                        self.boot_finish_dwell_s += dt_s;
                        if self.boot_finish_dwell_s >= BOOT_AUTO_ADVANCE_DELAY_S {
                            self.boot_finish_dwell_s = 0.0_f32;
                            self.state = AppState::MainMenu;
                        }
                    } else {
                        self.boot_finish_dwell_s = 0.0_f32;
                    }
                }
                AppState::MainMenu => {
                    match screens::menu::show(ui, &mut self.menu_state, &self.vehicle, &self.scenario) {
                        MenuAction::ResumeLastMission => {
                            self.scenario_loader.reset();
                            self.state = AppState::ScenarioLoading;
                        }
                        MenuAction::NewMission => {
                            self.state = AppState::MissionConfig;
                        }
                        MenuAction::LoadSavedState
                        | MenuAction::GuidedTutorials
                        | MenuAction::Settings => {
                            self.state = AppState::MissionConfig;
                        }
                        MenuAction::Quit => {
                            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                        MenuAction::None => {}
                    }
                }
                AppState::MissionConfig => match screens::config::show(ui, &mut self.config_state) {
                    ConfigAction::BackToMenu => {
                        self.state = AppState::MainMenu;
                    }
                    ConfigAction::LaunchMission => {
                        self.sync_from_config();
                        self.scenario_loader.reset();
                        self.state = AppState::ScenarioLoading;
                    }
                    ConfigAction::None => {}
                },
                AppState::ScenarioLoading => {
                    self.scenario_loader.tick(dt_s);
                    let progress = self.scenario_loader.progress();
                    let backdrop_path = self.config_state.selected_site().backdrop_photo_path;
                    match screens::loading::show(
                        ui,
                        &mut self.loading_state,
                        backdrop_path,
                        &self.vehicle,
                        &self.scenario,
                        &progress,
                    ) {
                        LoadingAction::BackToMenu => self.state = AppState::MissionConfig,
                        LoadingAction::EnterInGame => self.state = AppState::InGame,
                        LoadingAction::None => {}
                    }
                }
                AppState::InGame => {
                    if screens::hud::show(ui, &self.vehicle, &self.scenario)
                        == HudAction::ReturnToMenu
                    {
                        self.state = AppState::MainMenu;
                    }
                }
            });
    }
}

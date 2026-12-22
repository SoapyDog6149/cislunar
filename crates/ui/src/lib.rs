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
use mock::{MockLoader, curated_apollo_slides, default_scenario, default_vehicle};
use screens::boot::{BootAction, BootSplashState};
use screens::config::{ConfigAction, MissionConfigState};
use screens::hud::HudAction;
use screens::loading::{LoadingAction, ScenarioLoadingState};
use screens::menu::{MainMenuState, MenuAction};

/// Brief settle period at 100% before `BootLoading` auto-advances to `MainMenu`.
const BOOT_AUTO_ADVANCE_DELAY_S: f32 = 0.5_f32;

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

    /// Start in `ScenarioLoading` (`--scenario-loading`).
    pub fn start_at_scenario_loading() -> Self {
        let mut app = Self::new();
        app.vehicle = app.config_state.selected_vehicle();
        app.scenario = app.config_state.build_scenario_manifest();
        app.scenario_loader.tick(2.8_f32);
        app.state = AppState::ScenarioLoading;
        app
    }

    fn sync_from_config(&mut self) {
        self.vehicle = self.config_state.selected_vehicle();
        self.scenario = self.config_state.build_scenario_manifest();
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

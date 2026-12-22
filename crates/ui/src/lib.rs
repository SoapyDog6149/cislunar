//! Cislunar Phase 4 UI shell prototype (decoupled from `sim` and `render`).
//!
//! Focuses on the `BootLoading` Apollo splash slideshow and `ScenarioLoading`
//! briefing/progress screens while providing minimal `MainMenu` and `InGame`
//! stubs so the 4-state `AppState` machine runs end-to-end.

pub mod contracts;
pub mod mock;
pub mod screens;

use std::time::Instant;

use contracts::{LoaderHandle, ScenarioManifest, Settings, VehicleManifest};
use mock::{MockLoader, curated_apollo_slides, default_scenario, default_vehicle};
use screens::boot::{BootAction, BootSplashState};
use screens::hud::HudAction;
use screens::loading::LoadingAction;
use screens::menu::MenuAction;

/// Top-level 4-state UI shell machine planned in `docs/phase4-ui-and-flow.md`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppState {
    BootLoading,
    MainMenu,
    ScenarioLoading,
    InGame,
}

/// Standalone `eframe::App` driving the Phase 4 splash & loading prototype.
pub struct CislunarUiApp {
    pub state: AppState,
    pub settings: Settings,
    pub vehicle: VehicleManifest,
    pub scenario: ScenarioManifest,
    pub boot_splash: BootSplashState,
    pub boot_loader: MockLoader,
    pub scenario_loader: MockLoader,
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
            boot_loader: MockLoader::boot_default(),
            scenario_loader: MockLoader::scenario_default(),
            last_frame: None,
        }
    }

    /// Start in `BootLoading` locked directly onto a single slide index with
    /// the wordmark visible (`--slide <index>`).
    pub fn start_at_slide(index: usize) -> Self {
        let mut app = Self::new();
        app.boot_splash = BootSplashState::new(curated_apollo_slides()).with_locked_slide(index);
        app
    }

    /// Start in `ScenarioLoading` for quick previewing of the secondary loader.
    pub fn start_at_scenario_loading() -> Self {
        let mut app = Self::new();
        app.state = AppState::ScenarioLoading;
        app
    }
}

impl eframe::App for CislunarUiApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let dt_s = self
            .last_frame
            .map(|prev| now.duration_since(prev).as_secs_f32().clamp(0.0_f32, 0.1_f32))
            .unwrap_or(1.0_f32 / 60.0_f32);
        self.last_frame = Some(now);

        // Keep animations and mock loaders smooth.
        ctx.request_repaint();

        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| match self.state {
                AppState::BootLoading => {
                    self.boot_splash.tick(dt_s);
                    self.boot_loader.tick(dt_s);
                    let progress = self.boot_loader.progress();
                    if screens::boot::show(ui, &mut self.boot_splash, &progress)
                        == BootAction::ContinueToMenu
                    {
                        self.state = AppState::MainMenu;
                    }
                }
                AppState::MainMenu => match screens::menu::show(ui, &self.vehicle, &self.scenario) {
                    MenuAction::LaunchScenario => {
                        self.scenario_loader.reset();
                        self.state = AppState::ScenarioLoading;
                    }
                    MenuAction::ReplaySplash => {
                        self.boot_splash.reset();
                        self.boot_loader.reset();
                        self.state = AppState::BootLoading;
                    }
                    MenuAction::None => {}
                },
                AppState::ScenarioLoading => {
                    self.scenario_loader.tick(dt_s);
                    let progress = self.scenario_loader.progress();
                    match screens::loading::show(ui, &self.vehicle, &self.scenario, &progress) {
                        LoadingAction::BackToMenu => self.state = AppState::MainMenu,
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

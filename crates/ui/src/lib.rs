//! Cislunar Phase 4 UI shell prototype (decoupled from `sim` and `render`).
//!
//! Drives the 5-state `AppState` machine (`BootLoading`, `MainMenu`,
//! `MissionConfig`, `ScenarioLoading`, `InGame`) with an X-Plane 12-inspired
//! utilitarian aerospace design system.

pub mod audio;
pub mod avionics_schematic;
pub mod contracts;
pub mod flight;
pub mod inspector;
pub mod live_settings;
pub mod cockpit;
pub mod map_view;
pub mod mock;
pub mod replay_ui;
pub mod schematics;
pub mod screens;
pub mod sensor_feed;
pub mod hmi_panels;
pub mod synoptics;
pub mod theme;
pub mod voice_loop;

use std::path::PathBuf;
use std::time::Instant;

use audio::{AudioEngine, AudioMixerConfig, FlightAudioTelemetry};
use contracts::{LoaderHandle, ScenarioManifest, Settings, VehicleManifest};
use flight::{LiveFlightSession, RealScenarioLoader};
use mock::{MockLoader, StartPhase, curated_apollo_slides, default_scenario, default_vehicle};
use screens::boot::{BootAction, BootSplashState};
use screens::config::{ConfigAction, CustomizeTab, MapZoomMode, MissionConfigState, RightScrollTarget};
use screens::settings::{SettingsAction, SettingsState};
use screens::hud::HudAction;
use screens::loading::{LoadingAction, ScenarioLoadingState};
use screens::menu::{MainMenuState, MenuAction};

/// Brief settle period at 100% before `BootLoading` auto-advances to `MainMenu`.
const BOOT_AUTO_ADVANCE_DELAY_S: f32 = 0.5_f32;

/// Total scripted duration of `--demo-tour` mode (seconds).
pub const DEMO_TOUR_DURATION_S: f32 = 104.0_f32;

/// Duration allotted in `--demo-tour` to step through all 19 splash slides (`0..=18`).
const DEMO_BOOT_SLIDES_S: f32 = 40.0_f32;

/// Top-level UI shell state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppState {
    BootLoading,
    MainMenu,
    MissionConfig,
    Settings,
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
    pub settings_state: SettingsState,
    pub loading_state: ScenarioLoadingState,
    pub boot_loader: MockLoader,
    pub scenario_loader: MockLoader,
    pub real_loader: RealScenarioLoader,
    pub live_flight: Option<Box<LiveFlightSession>>,
    viewport_tex: Option<egui::TextureHandle>,
    pub hud_state: screens::hud::HudState,
    pub live_settings: live_settings::LiveSimSettings,
    pub audio_engine: AudioEngine,
    pub voice_loop: voice_loop::VoiceLoopController,
    pub borderless_fullscreen: bool,
    boot_finish_dwell_s: f32,
    demo_tour_active: bool,
    demo_tour_start: Option<Instant>,
    demo_tour_last_s: f32,
    demo_tour_elapsed_s: f32,
    demo_tour_scroll_stage: u8,
    demo_launched_loading: bool,
    theme_applied: bool,
    last_frame: Option<Instant>,
}

impl Default for CislunarUiApp {
    fn default() -> Self {
        Self::new()
    }
}

impl CislunarUiApp {
    /// Cleanly shut down active flight session & async worker threads.
    pub fn shutdown_flight(&mut self) {
        if let Some(flight) = self.live_flight.take() {
            flight.shutdown();
        }
    }

    pub fn new() -> Self {
        let mut config_state = MissionConfigState::new();
        // Start decoding LRO WAC global mosaic & vehicle renders immediately during BootLoading.
        config_state.kick_off_preload();

        let live_settings = live_settings::LiveSimSettings::load_from_disk();
        config_state.realism_preset = live_settings.realism_preset;
        config_state.select_craft_by_id(&live_settings.selected_craft_id);
        let initial_vehicle = config_state.selected_vehicle();
        let mut settings = Settings::default();
        settings.quality_tier = live_settings.quality_tier;
        let mut settings_state = SettingsState::new();
        settings_state.sync_from_live(&live_settings);
        let borderless_fullscreen = live_settings.borderless_fullscreen;
        let audio_engine = AudioEngine::try_init(&PathBuf::from("assets"));
        let mut voice_loop = voice_loop::VoiceLoopController::new(&PathBuf::from("assets"), 48_000.0);
        voice_loop.muted = live_settings.audio_voice_muted;
        // Phase 7: `show_hardpoint_gizmos` always defaults to `false` on fresh launch (toggle via `F8`).
        let hud_state = screens::hud::HudState::default();

        Self {
            state: AppState::BootLoading,
            settings,
            vehicle: initial_vehicle,
            scenario: default_scenario(),
            boot_splash: BootSplashState::new(curated_apollo_slides()),
            menu_state: MainMenuState::default(),
            config_state,
            settings_state,
            loading_state: ScenarioLoadingState::default(),
            boot_loader: MockLoader::boot_default(),
            scenario_loader: MockLoader::scenario_default(),
            real_loader: RealScenarioLoader::default(),
            live_flight: None,
            viewport_tex: None,
            hud_state,
            live_settings,
            audio_engine,
            voice_loop,
            borderless_fullscreen,
            boot_finish_dwell_s: 0.0_f32,
            demo_tour_active: false,
            demo_tour_start: None,
            demo_tour_last_s: 0.0_f32,
            demo_tour_elapsed_s: 0.0_f32,
            demo_tour_scroll_stage: 0,
            demo_launched_loading: false,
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

    /// Start directly on `MissionConfig` (`--mission-config`) with non-blocking background preload.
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
        app.config_state.request_right_scroll(RightScrollTarget::StartSituation);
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

    /// Start directly on the X-Plane 12-inspired `Settings` screen (`--settings`).
    pub fn start_at_settings() -> Self {
        let mut app = Self::new();
        app.state = AppState::Settings;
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

    /// Start deterministic scripted UI tour (`--demo-tour`, `104.0 s` total).
    pub fn start_demo_tour() -> Self {
        let mut app = Self::new();
        app.demo_tour_active = true;
        app.demo_tour_start = None;
        app.demo_tour_last_s = 0.0_f32;
        app.demo_tour_elapsed_s = 0.0_f32;
        app.demo_tour_scroll_stage = 0;
        app.demo_launched_loading = false;
        app
    }

    fn sync_from_config(&mut self) {
        self.vehicle = self.config_state.selected_vehicle();
        self.scenario = self.config_state.build_scenario_manifest();
    }

    fn update_demo_tour(&mut self, now: Instant, dt_s: f32) -> f32 {
        if !self.demo_tour_active {
            return dt_s;
        }
        let start = *self.demo_tour_start.get_or_insert(now);
        let t = now.duration_since(start).as_secs_f32();
        let wall_dt_s = (t - self.demo_tour_last_s).max(0.0_f32);
        self.demo_tour_last_s = t;
        self.demo_tour_elapsed_s = t;

        // 0.0..40.5 s: BootLoading plays ALL 19 slides (0..=18) smoothly on wall-clock schedule,
        //              preloading assets in background, hits 100%, and advances to MainMenu at 40.5 s.
        let boot_total = screens::boot::total_slideshow_duration_s(curated_apollo_slides().len());
        let boot_speed = (boot_total / DEMO_BOOT_SLIDES_S).max(1.0_f32);
        if t < 40.5_f32 {
            self.state = AppState::BootLoading;
            return wall_dt_s * boot_speed;
        }

        // 40.5..45.5 s (5.0 s): Hold MainMenu.
        if t < 45.5_f32 {
            self.state = AppState::MainMenu;
            self.config_state.map_context_menu_demo = false;
        } else if t < 51.5_f32 {
            // 45.5..51.5 s (6.0 s): Vehicle selection grid (Nova-C -> Apollo LM -> Blue Moon -> Nova-C).
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            self.config_state.map_context_menu_demo = false;
            let idx = if t < 47.5_f32 {
                0
            } else if t < 49.5_f32 {
                1
            } else if t < 50.8_f32 {
                2
            } else {
                0
            };
            if self.config_state.selected_vehicle_idx != idx {
                self.config_state.select_vehicle(idx);
            }
        } else if t < 61.5_f32 {
            // 51.5..61.5 s (10.0 s): Configure view (Overview w/ MANUFACTURER -> Mass/CG -> Failures).
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = true;
            if t < 54.5_f32 {
                self.config_state.customize_tab = CustomizeTab::Overview;
            } else if t < 58.0_f32 {
                self.config_state.customize_tab = CustomizeTab::MassPropellant;
                let u = ((t - 54.5_f32) / 3.5_f32).clamp(0.0_f32, 1.0_f32);
                self.config_state.main_prop_pct = 100.0_f32 - 38.0_f32 * u;
            } else {
                self.config_state.customize_tab = CustomizeTab::Failures;
                if self.config_state.failures.len() >= 2 {
                    self.config_state.failures[0].enabled = true;
                    self.config_state.failures[1].enabled = t >= 59.5_f32;
                }
            }
        } else if t < 66.5_f32 {
            // 61.5..66.5 s (5.0 s): Close Configure & trial-select landing sites.
            self.state = AppState::MissionConfig;
            if self.demo_tour_scroll_stage != 1 {
                self.demo_tour_scroll_stage = 1;
                self.config_state.request_right_scroll(RightScrollTarget::Top);
            }
            self.config_state.customize_open = false;
            self.config_state.map_context_menu_demo = false;
            let site_idx = if t < 63.0_f32 {
                0 // Reiner Gamma
            } else if t < 64.7_f32 {
                4 // Tycho Crater
            } else {
                3 // Mare Tranquillitatis
            };
            if self.config_state.selected_site_idx != Some(site_idx) {
                self.config_state.select_site(site_idx);
            }
        } else if t < 71.5_f32 {
            // 66.5..71.5 s (5.0 s): 2D `Site` lunar map pan with cartographic labels.
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            self.config_state.map_mode = MapZoomMode::Site;
            self.config_state.map_context_menu_demo = false;
            let u = ((t - 66.5_f32) / 5.0_f32).clamp(0.0_f32, 1.0_f32) as f64;
            self.config_state.map_center_lat = 0.67 + u * 22.0;
            self.config_state.map_center_lon = 23.47 - u * 8.0;
        } else if t < 77.5_f32 {
            // 71.5..77.5 s (6.0 s): 3D orbital `Wide` Moon globe rotation.
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            self.config_state.map_mode = MapZoomMode::Wide;
            self.config_state.map_context_menu_demo = false;
            let u = ((t - 71.5_f32) / 6.0_f32).clamp(0.0_f32, 1.0_f32) as f64;
            self.config_state.map_center_lat = 8.0 + (u * std::f64::consts::TAU).sin() * 14.0;
            self.config_state.map_center_lon = -45.0 + u * 90.0;
        } else if t < 80.5_f32 {
            // 77.5..80.5 s (3.0 s): Visible right-click context menu demo.
            self.state = AppState::MissionConfig;
            self.config_state.customize_open = false;
            self.config_state.map_mode = MapZoomMode::Wide;
            self.config_state.map_context_menu_demo = true;
        } else if t < 83.0_f32 {
            // 80.5..83.0 s (2.5 s): Drop pin at new coordinate.
            self.state = AppState::MissionConfig;
            self.config_state.map_context_menu_demo = false;
            self.config_state.map_mode = MapZoomMode::Site;
            self.config_state.selected_site_idx = None;
            self.config_state.manual_pin_active = true;
            self.config_state.manual_lat_deg = -11.8250;
            self.config_state.manual_lon_deg = 14.5400;
            self.config_state.map_center_lat = -11.8250;
            self.config_state.map_center_lon = 14.5400;
            self.config_state.recompute_solar_elevation();
        } else if t < 89.0_f32 {
            // 83.0..89.0 s (6.0 s): Spawn in Orbit + Advanced orbital parameters expanded.
            self.state = AppState::MissionConfig;
            self.config_state.map_context_menu_demo = false;
            self.config_state.start_phase = StartPhase::SpawnInOrbit;
            self.config_state.orbital_advanced_open = true;
            if self.demo_tour_scroll_stage != 2 {
                self.demo_tour_scroll_stage = 2;
                self.config_state.request_right_scroll(RightScrollTarget::StartSituation);
            }
        } else if t < 94.0_f32 {
            // 89.0..94.0 s (5.0 s): Time & date presets updating sun elevation & diagram.
            self.state = AppState::MissionConfig;
            self.config_state.map_context_menu_demo = false;
            self.config_state.illum_manual_override = false;
            let preset_idx = if t < 91.5_f32 { 1 } else { 4 };
            self.config_state.apply_preset_index(preset_idx);
            if self.demo_tour_scroll_stage != 3 {
                self.demo_tour_scroll_stage = 3;
                self.config_state.request_right_scroll(RightScrollTarget::EpochUtc);
            }
        } else {
            // 94.0..104.0 s (10.0 s): Launch vehicle -> ScenarioLoading.
            if !self.demo_launched_loading {
                self.demo_launched_loading = true;
                self.sync_from_config();
                self.scenario_loader.reset();
            }
            self.state = AppState::ScenarioLoading;
        }

        dt_s
    }
}

impl eframe::App for CislunarUiApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if !self.theme_applied {
            theme::apply_theme(ctx);
            self.theme_applied = true;
        }

        // F11 or Alt+Enter toggles borderless fullscreen <-> windowed mode cleanly.
        let toggle_fs = ctx.input(|i| {
            i.key_pressed(egui::Key::F11)
                || (i.modifiers.alt && i.key_pressed(egui::Key::Enter))
        });
        if toggle_fs {
            self.borderless_fullscreen = !self.borderless_fullscreen;
            self.live_settings.borderless_fullscreen = self.borderless_fullscreen;
            let _ = self.live_settings.save_to_disk();
            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(self.borderless_fullscreen));
            if !self.borderless_fullscreen {
                ctx.send_viewport_cmd(egui::ViewportCommand::Decorations(true));
                ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(1280.0, 720.0)));
            }
        }

        // Apply wired HUD scale factor globally.
        let desired_zoom = self.live_settings.hud_scale.clamp(0.80, 1.25);
        if (ctx.zoom_factor() - desired_zoom).abs() > 0.005 {
            ctx.set_zoom_factor(desired_zoom);
        }

        // Physical viewport pixel dimensions (native DPI, zero fixed 1280x720 upscale blur).
        let (phys_w, phys_h) = {
            let ppp = ctx.pixels_per_point().max(0.5);
            let sr = ctx.screen_rect();
            let w = ((sr.width() * ppp).round() as u32).clamp(320, 3840);
            let h = ((sr.height() * ppp).round() as u32).clamp(200, 2160);
            ((w / 2) * 2, (h / 2) * 2)
        };

        let now = Instant::now();
        let raw_dt_s = self
            .last_frame
            .map(|prev| now.duration_since(prev).as_secs_f32().clamp(0.0_f32, 0.1_f32))
            .unwrap_or(1.0_f32 / 60.0_f32);
        self.last_frame = Some(now);

        // Continuously poll background preloads so assets upload immediately during BootLoading.
        self.config_state.poll_preload(ctx);

        let boot_dt_s = self.update_demo_tour(now, raw_dt_s);

        if self.live_settings.fps_cap > 0 {
            let period_s = 1.0 / (self.live_settings.fps_cap.max(15) as f64);
            ctx.request_repaint_after(std::time::Duration::from_secs_f64(period_s));
        } else {
            ctx.request_repaint();
        }

        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| match self.state {
                AppState::BootLoading => {
                    self.boot_splash.tick(boot_dt_s);
                    self.boot_loader.tick(boot_dt_s);
                    let mut progress = self.boot_loader.progress();
                    if !self.config_state.assets_ready() && progress.fraction > 0.25_f32 {
                        progress.stage_caption =
                            "Decoding LRO WAC lunar globe & vehicle renders...".to_owned();
                    }
                    let skip = screens::boot::show(ui, &mut self.boot_splash, &progress)
                        == BootAction::ContinueToMenu;

                    if skip {
                        self.boot_finish_dwell_s = 0.0_f32;
                        self.state = AppState::MainMenu;
                    } else if !self.demo_tour_active
                        && self.boot_splash.locked_slide.is_none()
                        && progress.finished
                    {
                        self.boot_finish_dwell_s += raw_dt_s;
                        if self.boot_finish_dwell_s >= BOOT_AUTO_ADVANCE_DELAY_S {
                            self.boot_finish_dwell_s = 0.0_f32;
                            self.state = AppState::MainMenu;
                        }
                    } else {
                        self.boot_finish_dwell_s = 0.0_f32;
                    }
                }
                AppState::MainMenu => {
                    match screens::menu::show(
                        ui,
                        &mut self.menu_state,
                        &self.vehicle,
                        &self.scenario,
                    ) {
                        MenuAction::ResumeLastMission => {
                            self.shutdown_flight();
                            self.settings.quality_tier = self.live_settings.quality_tier;
                            self.real_loader.start_with_craft_and_realism(
                                &self.scenario,
                                &self.live_settings.selected_craft_id,
                                self.live_settings.quality_tier,
                                self.live_settings.realism_preset,
                                phys_w,
                                phys_h,
                            );
                            self.state = AppState::ScenarioLoading;
                        }
                        MenuAction::NewMission => {
                            self.config_state.realism_preset = self.live_settings.realism_preset;
                            self.config_state.select_craft_by_id(&self.live_settings.selected_craft_id);
                            self.state = AppState::MissionConfig;
                        }
                        MenuAction::LoadSavedState | MenuAction::GuidedTutorials => {
                            self.config_state.realism_preset = self.live_settings.realism_preset;
                            self.config_state.select_craft_by_id(&self.live_settings.selected_craft_id);
                            self.state = AppState::MissionConfig;
                        }
                        MenuAction::Settings => {
                            self.settings_state.sync_from_live(&self.live_settings);
                            self.state = AppState::Settings;
                        }
                        MenuAction::Quit => {
                            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                        MenuAction::None => {}
                    }
                }
                AppState::MissionConfig => match screens::config::show(ui, &mut self.config_state) {
                    ConfigAction::BackToMenu => {
                        self.live_settings.realism_preset = self.config_state.realism_preset;
                        self.live_settings.selected_craft_id = self.config_state.selected_craft_id();
                        self.state = AppState::MainMenu;
                    }
                    ConfigAction::LaunchMission => {
                        self.live_settings.realism_preset = self.config_state.realism_preset;
                        self.live_settings.selected_craft_id = self.config_state.selected_craft_id();
                        let _ = self.live_settings.save_to_disk();
                        self.sync_from_config();
                        self.shutdown_flight();
                        self.settings.quality_tier = self.live_settings.quality_tier;
                        self.real_loader.start_with_craft_and_realism(
                            &self.scenario,
                            &self.live_settings.selected_craft_id,
                            self.live_settings.quality_tier,
                            self.live_settings.realism_preset,
                            phys_w,
                            phys_h,
                        );
                        self.state = AppState::ScenarioLoading;
                    }
                    ConfigAction::None => {}
                },
                AppState::Settings => match screens::settings::show(ui, &mut self.settings_state) {
                    SettingsAction::BackToMenu => {
                        self.state = AppState::MainMenu;
                    }
                    SettingsAction::Applied => {
                        let prev_fs = self.live_settings.borderless_fullscreen;
                        self.settings_state.apply_to_live(&mut self.live_settings);
                        self.config_state.realism_preset = self.live_settings.realism_preset;
                        self.settings.quality_tier = self.live_settings.quality_tier;
                        let _ = self.live_settings.save_to_disk();
                        if self.live_settings.borderless_fullscreen != prev_fs {
                            self.borderless_fullscreen = self.live_settings.borderless_fullscreen;
                            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(self.borderless_fullscreen));
                            if !self.borderless_fullscreen {
                                ctx.send_viewport_cmd(egui::ViewportCommand::Decorations(true));
                                ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(1280.0, 720.0)));
                            }
                        }
                    }
                    SettingsAction::None => {}
                },
                AppState::ScenarioLoading => {
                    let progress = if self.demo_tour_active {
                        self.scenario_loader.tick(raw_dt_s);
                        self.scenario_loader.progress()
                    } else {
                        self.real_loader.tick(raw_dt_s);
                        self.real_loader.progress()
                    };
                    let backdrop_path = self.config_state.selected_site().backdrop_photo_path;
                    match screens::loading::show(
                        ui,
                        &mut self.loading_state,
                        backdrop_path,
                        &self.vehicle,
                        &self.scenario,
                        &progress,
                    ) {
                        LoadingAction::BackToMenu => {
                            self.real_loader.cancel();
                            self.state = AppState::MissionConfig;
                        }
                        LoadingAction::EnterInGame => {
                            if !self.demo_tour_active {
                                if let Some(flight) = self.real_loader.take_ready_flight() {
                                    self.live_flight = Some(flight);
                                    self.state = AppState::InGame;
                                }
                            }
                        }
                        LoadingAction::None => {}
                    }
                }
                AppState::InGame => {
                    if let Some(ref mut flight) = self.live_flight {
                        flight.apply_live_settings(&self.live_settings);
                        flight.resize_if_needed(phys_w, phys_h);
                        flight.step_and_render(raw_dt_s);
                        let prev_fs = self.live_settings.borderless_fullscreen;
                        let hud_act = screens::hud::show(
                            ctx,
                            ui,
                            &self.vehicle,
                            &self.scenario,
                            flight,
                            &mut self.hud_state,
                            &mut self.live_settings,
                            &mut self.viewport_tex,
                        );
                        self.settings.quality_tier = self.live_settings.quality_tier;
                        if self.live_settings.borderless_fullscreen != prev_fs {
                            self.borderless_fullscreen = self.live_settings.borderless_fullscreen;
                            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(self.borderless_fullscreen));
                            if !self.borderless_fullscreen {
                                ctx.send_viewport_cmd(egui::ViewportCommand::Decorations(true));
                                ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(1280.0, 720.0)));
                            }
                        }
                        match hud_act {
                            HudAction::Restart => {
                                self.shutdown_flight();
                                self.real_loader.start_with_craft_and_realism(
                                    &self.scenario,
                                    &self.live_settings.selected_craft_id,
                                    self.live_settings.quality_tier,
                                    self.live_settings.realism_preset,
                                    phys_w,
                                    phys_h,
                                );
                                self.state = AppState::ScenarioLoading;
                            }
                            HudAction::OpenSiteSelector | HudAction::ReturnToSiteSelect => {
                                self.shutdown_flight();
                                self.config_state.realism_preset = self.live_settings.realism_preset;
                                self.config_state.select_craft_by_id(&self.live_settings.selected_craft_id);
                                self.state = AppState::MissionConfig;
                            }
                            HudAction::ReturnToMenu => {
                                self.shutdown_flight();
                                self.state = AppState::MainMenu;
                            }
                            HudAction::None => {}
                        }
                    } else {
                        self.state = AppState::MissionConfig;
                    }
                }
            });

        // Push live mixer gains & spacecraft propulsion telemetry to fail-safe audio engine.
        let audio_mixer = AudioMixerConfig {
            master: self.live_settings.audio_master,
            music: self.live_settings.audio_music,
            sfx: self.live_settings.audio_sfx,
            muted: self.live_settings.audio_muted,
        };
        let audio_telem = if self.state == AppState::InGame {
            if let Some(ref fl) = self.live_flight {
                let t = fl.current_telem();
                FlightAudioTelemetry::from_flight(
                    fl.effective_throttle(),
                    fl.rcs_pulse.active_mask,
                    t.hat_m,
                    t.phase,
                    fl.paused,
                )
            } else {
                FlightAudioTelemetry::default()
            }
        } else {
            FlightAudioTelemetry::default()
        };
        self.audio_engine.set_voice_muted(self.live_settings.audio_voice_muted);
        self.voice_loop.muted = self.live_settings.audio_voice_muted;
        if self.state == AppState::InGame {
            if let Some(ref fl) = self.live_flight {
                let t = fl.current_telem();
                if let Some(vs) = fl.sim.vehicle_systems() {
                    let caution_active = vs.propulsion.cavitation_warning || matches!(t.phase, sim::pdi_sim::PdiPhase::Crashed);
                    let caution_label = if vs.propulsion.cavitation_warning {
                        "propellant ullage cavitation".to_owned()
                    } else if matches!(t.phase, sim::pdi_sim::PdiPhase::Crashed) {
                        "impact anomaly".to_owned()
                    } else {
                        String::new()
                    };
                    let snap = voice_loop::VoiceFlightSnapshot {
                        sim_time_s: t.t_s,
                        hat_m: t.hat_m,
                        throttle: fl.effective_throttle(),
                        phase: t.phase,
                        master_caution_active: caution_active,
                        master_caution_label: caution_label,
                        paused: fl.paused,
                    };
                    let voice_pcm = self.voice_loop.step(&snap, &vs.comms);
                    if !voice_pcm.is_empty() {
                        self.audio_engine.push_voice_pcm(&voice_pcm);
                    }
                }
            }
        }
        self.audio_engine.update(audio_mixer, audio_telem);
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn demo_tour_advances_through_all_stages_past_context_menu() {
        let mut app = CislunarUiApp::start_demo_tour();
        let t0 = Instant::now();
        app.demo_tour_start = Some(t0);

        let step = |app: &mut CislunarUiApp, secs: f32| {
            app.update_demo_tour(t0 + Duration::from_secs_f32(secs), 1.0 / 60.0);
        };

        step(&mut app, 1.0);
        assert_eq!(app.state, AppState::BootLoading);

        step(&mut app, 42.0);
        assert_eq!(app.state, AppState::MainMenu);

        step(&mut app, 78.5);
        assert_eq!(app.state, AppState::MissionConfig);
        assert!(app.config_state.map_context_menu_demo);

        step(&mut app, 81.5);
        assert_eq!(app.state, AppState::MissionConfig);
        assert!(!app.config_state.map_context_menu_demo);
        assert_eq!(app.config_state.map_mode, MapZoomMode::Site);
        assert!(app.config_state.manual_pin_active);

        step(&mut app, 85.0);
        assert_eq!(app.state, AppState::MissionConfig);
        assert_eq!(app.config_state.start_phase, StartPhase::SpawnInOrbit);
        assert!(app.config_state.orbital_advanced_open);
        assert_eq!(app.config_state.pending_right_scroll, Some(RightScrollTarget::StartSituation));

        step(&mut app, 91.0);
        assert_eq!(app.state, AppState::MissionConfig);
        assert_eq!(app.config_state.pending_right_scroll, Some(RightScrollTarget::EpochUtc));

        step(&mut app, 96.0);
        assert_eq!(app.state, AppState::ScenarioLoading);
        assert!(app.demo_launched_loading);
    }
}

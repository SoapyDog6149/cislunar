# Phase 4 — Cislunar UI, Flow & App Shell (Rough Plan)

> **Status:** Approved rough plan (21 Dec 2026). Not implemented yet; `crates/ui` is currently a placeholder (`src/lib.rs`).
>
> This document records the intended Phase 4 application shell, screen flow, settings tabs, and build order for **Cislunar**. It keeps `crates/sim` completely headless and decoupled from rendering and UI.

---

## Architecture Overview

`crates/ui` hosts the top-level desktop shell wrapping:

- **`eframe` / `egui`** for splash screens, menus, settings modals, loading progress, and the toggleable cockpit HUD.
- **`wgpu::Surface`** driving the shared renderer in `crates/render`.
- **Fixed-timestep `200 Hz` `crates/sim` accumulator**, completely decoupled from render FPS.

**Core rule:** `crates/ui` reads simulation state and submits pilot/scenario commands—it never owns physics, coordinate-frame conversions, or tier-gated physics behavior.

---

## 4-State `AppState` Machine

### 1. `BootLoading` — Boot Splash & Fast Startup

Purpose: reach an interactive main menu quickly without blocking on multi-GB terrain loads.

- **Background startup tasks:**
  - Initialize `wgpu` adapter/device and run `detect_tier` (respecting manual overrides if configured).
  - Load `config/settings.toml`, falling back to `config/settings.example.toml` if missing.
  - Scan vehicle and scenario manifests (lightweight metadata only).
  - Compile base render pipelines (no multi-GB `.pak`/SLDEM tile pyramid loads yet).
- **Splash screen visual sequence:**
  - Displays a progress bar alongside a full-bleed splash background.
  - Opens with **Cislunar** branding, then loops with smooth fading cross-transitions through Apollo-era photography, modern lunar exploration photos, in-sim screenshots, and related imagery.
- **Imagery attribution & licensing:**
  - Prefer public-domain NASA photography (and in-sim captures).
  - Track every bundled splash image's source URL, credit, and license in `assets/ATTRIBUTION.txt`.

### 2. `MainMenu` — X-Plane 11/12 Inspired Hub

Dark translucent overlay floating over a subtle animated orbital backdrop.

- **Top-level actions:**
  - **New Scenario / Launch** primary CTA (transitions to `ScenarioLoading`).
  - **Vehicle Selection & Config** card grid driven by manifests:
    - **Nova-C IM-3** is vehicle #1.
    - Future-proofed for additional landers with per-vehicle mass, propellant, payload, and nozzle overrides (see [`docs/future-roadmap.md`](future-roadmap.md)).
  - **Settings** modal (tabbed):
    - **Physical:** simulation presets (`IDEAL` / `NOMINAL` / `STRESS` / `CUSTOM`), GNC toggles (3D PVG / ZEM-ZEV / MEKF), gravity mode, and realism flags.
    - **Audio:** Master, Engine, RCS, and UI volume/mute buses (UI stubbed until an audio crate such as `kira` or `cpal` is selected).
    - **Graphics:** `QualityTier` (`Low` / `Medium` / `High`), clipmap ring size, Earth rendering, shadow, and plume knobs.
    - **Input:** keyboard bindings, gamepad/HOTAS axis mapping, sensitivity, deadzones, and interactive rebinding.

### 3. `ScenarioLoading` — Secondary Loading Screen

Triggered when launching a scenario from `MainMenu`.

- Displays the selected **vehicle**, **target landing site** (e.g., Reiner Gamma), **epoch / lighting preview**, and a real progress bar.
- Progress is driven by channel messages emitted from a background loader performing:
  1. Initial toroidal `.pak` / tile ring load around the target site and approach trajectory.
  2. Earth and starfield ephemeris setup (`sim::ephemeris`, `BSC5`).
  3. Vehicle glTF/GLB mesh & PBR texture load.
  4. Priming `crates/sim` state, gravity model, and MEKF filter before entering frame 1.

### 4. `InGame` — Live Descent & Cockpit View

- Full-screen `wgpu` viewport driven by a fixed **`200 Hz` `crates/sim` accumulator** decoupled from render frame rate (with planned `400 Hz` contact sub-stepping once `PLAN.md` Step 6 lands).
- **Toggleable `egui` cockpit HUD / telemetry overlay:**
  - Altitude (AGL / radial)
  - Vertical and horizontal velocity rates
  - Attitude / artificial horizon ball
  - Main propellant (and RCS reserve when modeled)
  - Active GNC mode (e.g., DOI, PVG, ZEM/ZEV, Manual, SAS)
  - Delta-V remaining / used
  - Mission / phase timer
- **Pause / menu overlay:** Resume, Settings, Restart scenario, Return to `MainMenu`.
- **Quick camera switching:** cycle between cockpit/lander, chase, orbital, and external look-dev viewpoints.

---

## Rough Build Order

1. **Shell & state machine:** `eframe`/`egui` window + `wgpu::Surface` bootstrap, `AppState` enum (`BootLoading` → `MainMenu` → `ScenarioLoading` → `InGame`), animated `BootLoading` splash cross-fade sequence, and pause overlay skeleton.
2. **Settings persistence (`schema_version = 1`):** read/write `config/settings.toml` (falling back to `config/settings.example.toml`), wire Physical and Graphics tabs to live `RunConfig` / `RenderSettings`.
3. **Vehicle & scenario manifests:** define lightweight TOML/JSON manifest schema, load Nova-C IM-3 as vehicle #1, populate the `MainMenu` card grid and `ScenarioLoading` background channel loader.
4. **In-game HUD, input bindings & audio stub:** build toggleable cockpit telemetry HUD, camera switching, keyboard/gamepad/HOTAS input mapping + rebinding UI, and stubbed Audio tab buses.

---

## Related Docs

- [`docs/phases.md`](phases.md) — overall project phase status
- [`docs/settings-quality-tiers.md`](settings-quality-tiers.md) — `schema_version = 1` settings & `QualityTier` notes
- [`docs/PLAN.md`](PLAN.md) — active Phase 3 graphics architecture & Steps 3–10
- [`docs/future-roadmap.md`](future-roadmap.md) — future multi-vehicle & post-nominal extensions

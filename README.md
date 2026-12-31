# Cislunar

Native Rust / `wgpu` lunar descent, orbital mechanics, and spacecraft-systems simulator targeting the Moon (Nova-C IM-3 Reiner Gamma baseline, Apollo LM Block II, and custom per-craft packages).

---

## Key Features

- **Whole-Moon Lunar Terrain (`SLDEM2015` + `LROC WAC`):**
  - Toroidal GPU clipmap streaming global L0–L8 height (`height_l0_l8.pak`) and L0–L7 albedo (`albedo_l0_l7.pak`) archives (`.pak`-only runtime, zero loose-tile dependency).
  - Physically based Hapke / Lommel-Seeliger regolith BRDF, micro-regolith hex-tile normal/AO detail, deterministic global boulder fields, dynamic RCS/main-engine plume scour, footpad imprints, and impact craters.
  - HDR `AgX` tonemapping, photographic Auto-EV, and optical bloom.
- **Real `8K` Earth v3 & Physically Based Terminator:**
  - Official NASA Blue Marble Next Generation (`8192×4096` `BC7` Topo+Bathy with tamed shelf collar), seamless Visible Earth global cloud deck (`8192×4096` `BC4`), drifting `1024²` `~12.5 km` upper-altitude cirrus parallax layer, pre-smoothed `GEBCO_08` `4K` `BC5` land normals (masked `0.0` over ocean and attenuated over polar ice), `4K` `BC4` land/water mask, and `2K` `BC4` Black Marble nightlights (`82.67 MiB` total VRAM vs `90 MiB` cap).
  - Analytical Rayleigh + Mie + Ozone Chappuis solar transmittance (`exp(-τ_sun)`), `0.53°` solar angular penumbra + atmospheric refraction, altitude-lit twilight clouds past the surface terminator, `90°–98°` indigo civil twilight glow, and wind-roughened GGX ocean sunglint.
- **Spacecraft Visuals, Hardpoints & Real Mesh Crash Physics:**
  - `model.gltf`-anchored hardpoints (12-deg outward-only RCS thrusters, TVC main engine bell, solar arrays, antennas, landing legs) with zero self-impingement.
  - High-velocity impact detection spawning real glTF mesh debris fragments, flash/ejecta, crater deformation, and settled post-crash wreckage.

---

## Physics & Spacecraft Systems

- **Propulsion & Cryogenics:** Precomputed NASA CEA-derived shifting/frozen equilibrium combustion tables (`O/F`, `P_c`, dynamic `η_c*` across `LOX/LCH4`, `LOX/LH2`, `MMH/NTO`, `N2H4`, plus real-gas Peng-Robinson `GHe`/`GN2` cold gas). Two-phase stratified cryogenic tanks with boiloff, ullage pressurization, and pressure-relief valves (PRV).
- **Electrical Power System (EPS):** Dual-bus (`Bus A / Bus B`) with tie contactor, 2-RC Thevenin Li-Ion battery model (load sag, SoC, thermal coupling), solar array MPPT/cosine incidence, fuses, and solid-state power controllers (SSPCs).
- **Thermal & Surface Mechanics:** 12-node attitude-coupled radiative/conductive thermal network (solar, lunar IR, albedo, internal dissipation) and Bekker-Wong regolith leg-sinkage / 6-leg ground contact solver.
- **Astrodynamics:** Lunar gravity harmonics (`GRGM` / mascons), Keplerian / CR3BP / NRHO / N-body propagation modes, live 3D Map View with maneuver planning, and `3σ` landing dispersal ellipses.
- **Comms & Ground Network:** Earth-rotation 12-dish Deep Space Network (DSN) visibility, link-budget SNR, light-time delayed command queue, and mission Voice Loop.
- **Component-Level Multi-Rate Hardware (Zero-Alloc SoA):** Flat Structure-of-Arrays avionics graph running at `1 kHz` / `200 Hz` / `10 Hz` (`0` heap allocations per step, `1.2–2.4 µs` p95 vs `750 µs` budget) modeling `CAN-FD`, `MIL-STD-1553B`, `SpaceWire`, `I²C`, `SPI`, `RS-422`, motor drivers, solenoid/latch valves, RF transponders, pyro channels, and transducers—inspectable live in the **Avionics & Bus Schematic** window with pin-level fault injection.
- **Monte Carlo Dispersal CLI:** Headless `mc_dispersal` binary executing 1,000-run seeded dispersion sweeps in `~2.2 ms` with CSV/JSON summaries.

---

## Per-Craft Package Schema & Flight Computers

Every spacecraft lives as a self-contained data package under `crafts/<id>/` (`nova_c_im3`, `nova_c_im3_yocto`, `apollo_lm_block2`, `_test_probe`):

```text
crafts/<id>/
├── craft.toml              # Identity, mass properties, FCC architecture lock
├── hardpoints.toml         # model.gltf-anchored thrusters, sensors, PV, legs
├── systems.toml            # Propulsion, cryo tanks, EPS, thermal, comms
├── sensors.toml            # IMU, star tracker, radar/lidar altimeters, cameras
├── buses.toml              # CAN-FD / MIL-STD-1553B / SpaceWire / I2C / SPI / RS-422
├── electronics.toml        # FCC, PDU, SSPC, transponders, EDAC memory nodes
├── actuators.toml          # TVC gimbals, reaction wheels, motor drivers
├── valves.toml             # Solenoid/latch propellant & pressurant valves
├── rf_pyro.toml            # RF chains, antennas, pyro squibs
├── transducers.toml        # Pressure/temperature/strain gauges
├── flight_computer.toml    # Locked FCC backend & boot config
└── fsw/                    # Craft-specific flight software scripts / binaries
```

### Locked Flight Computer Architectures & HIL
- **`NativeAutopilot`:** Built-in Rust 6-DOF GNC (PVG3D, MEKF, RCAH).
- **`Yocto Linux` (`YOCTO-QEMU` / `YOCTO-COMPAT`):** Real Linux flight-software daemon (`cislunar-fswd` + `fswctl`) over virtual bus + live serial console (optional QEMU/Docker-CROPS image via `yocto/meta-cislunar/`).
- **`yaAGC` / `VintageAsmVm`:** Apollo Guidance Computer DSKY + vintage assembly VM for `apollo_lm_block2`.
- **Opt-In Localhost HIL Bridge:** TCP/JSON closed-loop Hardware-in-the-Loop server (`sim::hil::HilServer`) verified with `scripts/hil_examples/python_pd_hover.py`.

---

## Workspace Layout

| Crate | Path | Responsibility |
| --- | --- | --- |
| `sim` | `crates/sim` | 6-DOF rigid-body physics, GNC/MEKF, CEA propulsion, cryo/EPS/thermal/DSN, multi-rate SoA hardware graph, CR3BP/NRHO, HIL server |
| `render` | `crates/render` | `wgpu` (DX12/Vulkan) HDR renderer, toroidal `.pak` clipmap, lunar BRDF, `8K` Earth v3 + terminator, plume/dust VFX, crash debris, lookdev runners |
| `ui` | `crates/ui` | `egui` cockpit HUD, 3D Map View, 3D Virtual Cockpit (IVA), Avionics & Bus Schematic, Sensor Feed, Yocto/DSKY consoles, Mission Config, `mc_dispersal` |
| `assets-tooling` | `crates/assets-tooling` | Offline asset packers (`pack_earth_maps`, `pack_lroc_nac`, `import_cea`, `inspect_craft`) |
| `fc-yocto` | `crates/fc-yocto` | Yocto Linux flight-software daemon (`cislunar-fswd`) and CLI (`fswctl`) |
| `fc-yaagc` | `crates/fc-yaagc` | Apollo Guidance Computer (`yaAGC`) bridge & DSKY integration |

---

## Quick Start & Build Commands

### Prerequisites
- **Rust** (stable, edition 2024 — verified with `rustc 1.100.1`)
- **GPU:** DX12 (Windows 10/11) or Vulkan (Linux/Windows); `dxcompiler.dll` + `dxil.dll` in `target/release/` on Windows DX12
- **Terrain `.pak` archives:** `albedo_l0_l7.pak` (3.13 GiB) and `height_l0_l8.pak` (18.22 GiB) placed in `assets/paks/` or `$env:USERPROFILE\nova-c-im3-paks`
- **Optional:** Python 3 (for HIL example & parity scripts), QEMU / Docker-CROPS (for full Yocto ARM64 guest), `yaAGC`

### PowerShell (Windows DX12, `.pak`-only)
```powershell
$env:NOVA_TILES_PAK = "assets\paks" # or "$env:USERPROFILE\nova-c-im3-paks"
$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
$env:NOVA_LOOKDEV_BACKEND = "dx12"

# Type-check & run full release test suite
cargo check --workspace --all-targets
cargo test --release --workspace

# Launch interactive simulator UI
cargo run --release -p ui --bin cislunar-ui-preview

# Headless 6-DOF PDI -> Touchdown -> Rest verification
cargo run --release -p render --bin lookdev_descent_live -- --headless-sim --assets assets --site "7.5,-58.9"

# 1,000-run Monte Carlo landing dispersal
cargo run --release -p ui --bin mc_dispersal -- -n 1000 --seed 20261001 --out-dir logs/mc_1000
```

### Optional External Asset Packers
```powershell
cargo run --release -p assets-tooling --bin pack_earth_maps -- --help
cargo run --release -p assets-tooling --bin pack_lroc_nac -- --help
bash scripts/fetch_yocto_image.sh
```

See [`CREDITS.md`](CREDITS.md) for NASA/USGS/LROC/SLDEM/Blue Marble asset attributions and [`docs/`](docs/) for architecture notes (`docs/PLAN.md`, `docs/lighting-shading-plume.md`, `docs/earth_assets.md`, `docs/yaagc.md`).

---

## Controls & Hotkeys

Matches live bindings in `crates/ui/src/screens/hud.rs`:

| Input / Key | Action |
| --- | --- |
| `RMB` (short click) | Pick / inspect spacecraft component on 3D vehicle |
| `RMB` (drag) | Orbit camera around vehicle |
| `MMB` (drag) / double-`MMB` | Pan camera / reset camera focus to vehicle CG |
| `Scroll` | Logarithmic camera zoom |
| `M` | Toggle 3D Map View |
| `C` | Toggle 3D Virtual Cockpit (IVA) |
| `,` / `.` | Decrease / increase on-rails time warp (up to `1000×`) |
| `Alt + ,` / `Alt + .` | Decrease / increase physics time warp (up to `4×`) |
| `/` | Stop time warp (return to `1×`) |
| `F2` | Toggle HUD visibility |
| `F6` | Toggle 3D Force / Torque / CoM vectors debug overlay |
| `F7` | Toggle 3D Thermal heatmap node overlay |
| `F8` | Toggle 3D Hardpoints & Gizmos overlay (**off by default**) |
| `F5` | **Intentionally unbound** (use `Esc` → `Revert Flight`) |
| `F11` / `Alt + Enter` | Toggle borderless fullscreen |
| `Esc` | Pause simulation & open modal (`Revert Flight`, live `Settings`, `Controls`) |
| NavBall `RCAH` & Hold Modes | Rate Command / Attitude Hold: `HLD`, `PRO`, `RET`, `NRM`, `ANM`, `RD+`, `RD-`, `TGT` |

---

## Current Hardware Verification & Status (Phase 11d @ `6a1dbc2`)

Verified natively on **Windows 11 (Build 26300), Intel Core i7-12700H, NVIDIA GeForce RTX 3060 Laptop GPU (6,144 MiB), DX12, `1920×1080` @ 125% DPI, `.pak`-only**:

### Quality-Tier Steady-State Frame Pacing (`1920×1080` DX12, pure render+sim)
| Tier | `p50` (ms / FPS) | `p95` (ms / FPS) | `p99` (ms) | Avg FPS | `>= 35 FPS` (`p95 <= 28.5 ms`) |
| --- | --- | --- | --- | --- | --- |
| **Low** | 9.42 ms (106.2) | 18.58 ms (53.8) | 31.99 ms | 95.0 | **PASS** |
| **Medium** | 9.20 ms (108.7) | 21.46 ms (46.6) | 43.59 ms | 90.1 | **PASS** |
| **High** | 9.28 ms (107.8) | 16.41 ms (60.9) | 61.10 ms | 88.9 | **PASS** |
| **Ultra** | 8.95 ms (111.7) | 16.03 ms (62.4) | 37.40 ms | 96.3 | **PASS** |

### Full `--adaptive-warp` 6-DOF Descent (`1920×1080` DX12, `High` tier)
| Scenario / Altitude Band | Frames | `p50` (ms) | `p95` (ms / FPS) | `p99` (ms) | Avg FPS |
| --- | --- | --- | --- | --- | --- |
| **Nominal `(7.5, -58.9)` — All** | 2,535 | 6.46 | **12.74 (78.5)** | 15.79 | **136.2** |
| Nominal `>= 3 km` | 711 | 8.81 | 15.01 (66.6) | 19.86 | 104.8 |
| Nominal `0.3–3 km` | 516 | 7.55 | 11.95 (83.7) | 15.14 | 125.0 |
| Nominal `< 300 m` | 1,308 | 5.09 | 9.16 (109.2) | 12.41 | 169.9 |
| **Off-Site `(8.2, -58.9)` — All** | 2,540 | 6.12 | **14.20 (70.4)** | 26.23 | **129.8** |
| Off-Site `>= 3 km` | 711 | 5.18 | 9.52 (105.0) | 13.00 | 171.5 |
| Off-Site `0.3–3 km` | 515 | 5.64 | 9.71 (103.0) | 12.57 | 165.6 |
| Off-Site `< 300 m` | 1,314 | 6.97 | 18.34 (54.5) | 29.78 | 106.7 |

- **GPU Telemetry (`1 Hz` `nvidia-smi`, `1,279` samples):** VRAM steady `p50 = 2,040 MiB`, `p95 = 3,235 MiB`, **peak `3,525 MiB`** (vs `5,120 MiB` budget / `6,144 MiB` total); temp `46.6 °C` idle → `60.2 °C` mean → `87.8 °C` peak; power `41.7 W` mean / `162.7 W` peak; zero TDRs/crashes.
- **CPU & SoA Hardware:** 6-DOF sim step `0.20–0.30 ms` p50 (`0.90–1.30 ms` p95); SoA hardware graph `2.40 µs` p95 (`nova_c_im3` / `nova_c_im3_yocto`) and `1.20 µs` p95 (`apollo_lm_block2` / `_test_probe`) vs `750 µs` budget.
- **Determinism & Tests:** `--headless-sim` nominal `35.59 m / 1.603°` and off-site `39.87 m / 5.404°` (exact match); `mc_dispersal` 1,000 runs in `2.2 ms` (`100%` success); live Python HIL `20/20` closed-loop steps PASS; workspace tests `232/233` PASS on DX12 (1 known DX12 8-bit hardware bilinear quantization diff of `0.061 m` in `terrain_parity`; Vulkan `233/233` PASS); DX12 `llo` parity vs `phase4e_dx12_d3414ad` shows `72 / 921,600` pixels at `max_abs = 1` LSB (driver rounding; Vulkan `0 / 921,600`).

### Deferred Roadmap (Phase 12+)
- **Flight Replay & Telemetry Scrubbing**
- **Orbital Rendezvous & Docking**
- **Campaign Core & Multi-Mission Progression**

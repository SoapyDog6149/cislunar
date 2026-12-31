<p align="center">
  <img src="docs/assets/hero.png" alt="Cislunar" width="100%" />
</p>

<h1 align="center">Cislunar</h1>

<p align="center">
  <strong>A native Rust &amp; <code>wgpu</code> lunar orbital and powered-descent flight simulator built around real NASA lunar topography, physical spacecraft engineering, and configurable flight computers.</strong>
</p>

---

## What Cislunar Does

Cislunar puts you in command of lunar spacecraft from high cislunar orbit all the way down through powered descent, terminal hazard avoidance, and surface touchdown. Every flight runs on real global lunar elevation and imagery, physically based lighting, and component-level vehicle engineering—so fuel boiloff, valve timing, power bus faults, signal delay from Earth, and landing-gear contact all affect the mission directly.

### Core Experience

- **Lunar Orbit & Powered Descent:** Fly full 6-DOF orbital coast, deorbit burns, powered descent initiation (PDI), and terminal landing across the entire Moon using real `SLDEM2015` elevation and `LROC WAC` albedo datasets streamed from compact `.pak` archives.
- **Real Moon & Earth Lighting:** Physically based lunar regolith shading with micro-terrain detail, boulder fields, engine plume scour, footpad imprints, and HDR `AgX` tonemapping. Look up from lunar orbit or the surface to see a real `8K` NASA Blue Marble Earth with moving global clouds, high-altitude cirrus parallax, wind-roughened ocean sunglint, Black Marble city lights, and a physically based Rayleigh/Mie/Ozone twilight terminator.
- **Propulsion, Cryogenics & Chemistry:** Combustion performance is driven by precomputed NASA CEA equilibrium tables across multiple propellant pairs (`LOX/LCH4`, `LOX/LH2`, `MMH/NTO`, `N2H4`, and real-gas `GHe`/`GN2` cold gas), paired with two-phase stratified cryogenic tanks, boiloff, ullage pressurization, and relief valves.
- **Component-Level Electronics & Thermal Modeling:** Manage dual power buses (`Bus A / Bus B`) with tie contactors, battery load sag, solar array incidence, fuses, solid-state power controllers, solenoid/latch valves, avionics buses (`CAN-FD`, `MIL-STD-1553B`, `SpaceWire`, `I²C`, `SPI`, `RS-422`), and a 12-node attitude-coupled thermal network. Open the live **Avionics & Bus Schematic** window to inspect individual lines or inject pin-level faults in flight.
- **Real Ground Stations & Light-Time Comms:** Track line-of-sight visibility and link SNR against Earth's Deep Space Network (DSN) dishes as Earth rotates, with realistic light-time command latency and a mission voice loop.
- **Configurable Flight Computers & HIL:** Each spacecraft locks to its own flight-computer architecture—built-in Rust autopilot (`NativeAutopilot`), a real Yocto Linux flight-software daemon (`cislunar-fswd` + `fswctl` with live serial console), or the Apollo Guidance Computer (`yaAGC` + DSKY). You can also connect external controllers over an opt-in localhost TCP/JSON Hardware-in-the-Loop (HIL) bridge.
- **Crash Forensics & Physical Debris:** Hard impacts aren't a fade-to-black. Excess touchdown energy deforms the regolith into an impact crater, spawns physical mesh debris fragments from the spacecraft model, and leaves settled wreckage on the surface alongside post-flight telemetry.
- **Compact Flight Instrumentation:** Clean, unobtrusive flight windows give you a 3D Map View with maneuver planning and landing dispersal ellipses, a 3D Virtual Cockpit (`C`), live camera/LiDAR sensor feeds, and clickable 3D vehicle component inspection.

---

## Building Custom Craft Folders

Every vehicle is defined as a self-contained data package under `crafts/<craft_id>/`. To build a new lander or orbital vehicle, duplicate an existing package and edit its TOML files—no engine recompilation required:

```text
crafts/<craft_id>/
├── craft.toml            # Name, mass properties, and flight-computer backend
├── hardpoints.toml       # 3D model-anchored thrusters, legs, solar arrays, antennas
├── systems.toml          # Propulsion, cryo tanks, power, thermal, and comms
├── sensors.toml          # IMU, star tracker, radar/LiDAR altimeters, cameras
├── buses.toml            # Avionics data buses
├── electronics.toml      # Flight computers, power distribution, memory nodes
├── actuators.toml        # Engine gimbals, reaction wheels, motor drivers
├── valves.toml           # Propellant and pressurant valves
├── rf_pyro.toml          # Radios, antennas, and pyro channels
├── transducers.toml      # Pressure, temperature, and strain sensors
├── flight_computer.toml  # Boot and controller configuration
└── fsw/                  # Craft-specific flight software scripts or binaries
```

---

## Controls & Hotkeys

| Input / Key | Action |
| --- | --- |
| `RMB` (short click) | Pick / inspect a spacecraft component on the 3D vehicle |
| `RMB` (drag) | Orbit camera around the vehicle |
| `MMB` (drag) / double-`MMB` | Pan camera / reset camera focus to vehicle CG |
| `Scroll` | Logarithmic camera zoom |
| `M` | Toggle 3D Map View |
| `C` | Toggle 3D Virtual Cockpit (IVA) |
| `,` / `.` | Decrease / increase on-rails time warp (up to `1000×`) |
| `Alt + ,` / `Alt + .` | Decrease / increase physics time warp (up to `4×`) |
| `/` | Stop time warp (return to `1×`) |
| `F2` | Toggle HUD visibility |
| `F6` | Toggle 3D force, torque, and center-of-mass debug vectors |
| `F7` | Toggle 3D thermal node overlay |
| `F8` | Toggle 3D hardpoints and gizmos overlay (**off by default**) |
| `F5` | Intentionally unbound (use `Esc` → `Revert Flight`) |
| `F11` / `Alt + Enter` | Toggle borderless fullscreen |
| `Esc` | Pause simulation & open menu (`Revert Flight`, `Settings`, `Controls`) |
| NavBall `RCAH` & Hold Modes | Rate Command / Attitude Hold: `HLD`, `PRO`, `RET`, `NRM`, `ANM`, `RD+`, `RD-`, `TGT` |

---

## Quick Start

### Prerequisites
- **Rust** (stable, edition 2024 — verified on `rustc 1.100.1`)
- **GPU:** DirectX 12 (Windows 10/11) or Vulkan (Linux/Windows). On Windows DX12, place `dxcompiler.dll` and `dxil.dll` beside the compiled binary in `target/release/`.
- **Lunar Terrain Archives:** Place `albedo_l0_l7.pak` (3.13 GiB) and `height_l0_l8.pak` (18.22 GiB) in `assets/paks/` or `$env:USERPROFILE\nova-c-im3-paks`.
- **Optional:** Python 3 (for HIL examples), QEMU (for full Yocto Linux ARM64 guest flight software), `yaAGC`.

### Build & Run (Windows PowerShell, DX12)
```powershell
$env:NOVA_TILES_PAK = "assets\paks"
$env:NOVA_TILES_ROOT = "C:\nonexistent_force_pak_only"
$env:NOVA_LOOKDEV_BACKEND = "dx12"

# Compile & run the full release test suite
cargo check --workspace --all-targets
cargo test --release --workspace

# Launch the interactive simulator
cargo run --release -p ui --bin cislunar-ui-preview

# Run a headless 6-DOF powered descent verification
cargo run --release -p render --bin lookdev_descent_live -- --headless-sim --assets assets --site "7.5,-58.9"

# Run a 1,000-flight seeded Monte Carlo landing dispersal sweep
cargo run --release -p ui --bin mc_dispersal -- -n 1000 --seed 20261001 --out-dir logs/mc_1000
```

---

## Verified Hardware Performance (`v0.11.0-foundation` / `2b5aebc`)

Tested natively on **Windows 11, Intel Core i7-12700H, NVIDIA GeForce RTX 3060 Laptop GPU (6 GB VRAM), DX12, `1920×1080` @ 125% DPI, `.pak`-only**:

### Quality Tiers (Steady-State `1920×1080` DX12)
| Quality Tier | `p50` Frame Time | `p95` Frame Time / FPS | `p99` Frame Time | Avg FPS |
| --- | --- | --- | --- | --- |
| **Low** | 9.42 ms (106.2 FPS) | 18.58 ms (53.8 FPS) | 31.99 ms | 95.0 |
| **Medium** | 9.20 ms (108.7 FPS) | 21.46 ms (46.6 FPS) | 43.59 ms | 90.1 |
| **High** | 9.28 ms (107.8 FPS) | 16.41 ms (60.9 FPS) | 61.10 ms | 88.9 |
| **Ultra** | 8.95 ms (111.7 FPS) | 16.03 ms (62.4 FPS) | 37.40 ms | 96.3 |

### Full Powered Descent (`1920×1080` DX12, `High` Tier, Adaptive Warp)
| Scenario / Altitude Band | Frames | `p50` (ms) | `p95` (ms / FPS) | `p99` (ms) | Avg FPS |
| --- | ---: | ---: | ---: | ---: | ---: |
| **Nominal `(7.5, -58.9)` — All** | 2,535 | 6.46 | **12.74 (78.5)** | 15.79 | **136.2** |
| Nominal `>= 3 km` / `0.3–3 km` / `< 300 m` | 711 / 516 / 1,308 | 8.81 / 7.55 / 5.09 | 15.01 / 11.95 / 9.16 | 19.86 / 15.14 / 12.41 | 104.8 / 125.0 / 169.9 |
| **Off-Site `(8.2, -58.9)` — All** | 2,540 | 6.12 | **14.20 (70.4)** | 26.23 | **129.8** |
| Off-Site `>= 3 km` / `0.3–3 km` / `< 300 m` | 711 / 515 / 1,314 | 5.18 / 5.64 / 6.97 | 9.52 / 9.71 / 18.34 | 13.00 / 12.57 / 29.78 | 171.5 / 165.6 / 106.7 |

- **GPU Telemetry (`1 Hz` `nvidia-smi`):** Median VRAM `2,040 MiB`, `p95` `3,235 MiB`, peak `3,525 MiB` (comfortably inside the `5,120 MiB` budget on a 6 GB card); mean GPU temp `60.2 °C` (peak `87.8 °C`), mean power `41.7 W` (peak `162.7 W`), zero crashes or TDRs.
- **Simulation & Determinism:** 6-DOF step `0.20–0.30 ms` `p50`; avionics hardware graph `1.2–2.4 µs` `p95` (vs `750 µs` budget); 1,000-run Monte Carlo sweep in `2.2 ms` (`100%` success); live Python HIL `20/20` closed-loop steps PASS.

---

## Roadmap

- **Phase 12 (In Progress):** Deterministic flight replay (`.cslrep`) with incident forensics scrubbing, DX12 startup & parity polish, and regional high-resolution LROC NAC terrain packs.
- **Phase 13+:** Orbital rendezvous, docking & cryogenic propellant transfer, followed by multi-mission campaign progression.

---

## Credits & Documentation

All real-world planetary datasets, physics references, and upstream open-source tools (NASA/GSFC/ASU `SLDEM2015` & `LROC`, NASA Visible Earth Blue Marble & Black Marble, `GRGM1200`, NASA CEA, Yocto Project, `yaAGC`) are attributed in [**`CREDITS.md`**](CREDITS.md). Additional technical notes live under [`docs/`](docs/).

# Cislunar Aerospace Mission-Critical HMI Design Specification (Phase 14a)

**Status:** Stage 1 Normative Design Spec (Branch: `feat/phase14a-aerospace-hmi-gui`, base `b6ef08e`)
**Target Viewport:** `1920×1080` physical at `125%` Windows DPI (`1536×864` logical) on RTX 3060 6 GB (`>= 35 FPS`, zero per-frame heap allocations in hot `egui` paths)
**Scope:** Redesign of content, internal layout, visual tokens, and custom `egui::Painter` instruments **inside** existing `crates/ui/src/` windows, popups, and wired controls. Simulation physics, `docs/PLAN.md` (`0` diff bytes), and Vulkan `llo` parity (`0 / 921,600`) remain untouched.

---

## 1. Cross-Vendor Aerospace HMI Comparison

Grounded in the verified references cataloged in `docs/refs/hmi/SOURCES.md` (`NASA-STD-3001-Vol2-RevD.pdf` Ch. 10 & Appendix F, `FAA-AC-25-11B.pdf`, `MIL-STD-1472H.pdf`, `ECSS-E-ST-10-11C.pdf`, `Lockheed-Orion-CEV-Controls-2008-EAAP.pdf`, `SKYbrary-Airbus-ECAM-4246.pdf`, `ISA101-High-Performance-HMI-Whitepaper-2023.pdf`, Boeing 787 EICAS FCOM 15.20, SpaceX Crew Dragon UX, and NASA Open MCT).

| Principle | Airbus ECAM (A320/A350) | Boeing EICAS / Starliner (787) | Lockheed Martin Orion (CEV / eProc) | SpaceX Crew Dragon | NASA-STD-3001 Vol. 2 Rev. D / Appendix F | ISA-101 / EEMUA 201 | **Chosen Cislunar Rule** |
|---|---|---|---|---|---|---|---|
| **Nominal Visual State** | "Dark Cockpit": extinguished lights & quiet neutral synoptics in normal flight | "Quiet, Dark Cockpit": blank alert queue in normal flight; muted gray/white synoptics | Low-clutter 3-DU MFD layout; nominal values quiet neutral | "Quiet-dark" matte near-black canvas; minimal nominal chrome | Low cognitive load, uncluttered hierarchy; color never decorative (F.5.10.a) | Low-saturation gray/charcoal nominal state; color reserved for abnormal | **Matte quiet-dark** (`#0A0E14` / `#10161F`), crisp `1 px` hairlines, `2 px` max radius; nominal paths calm & low-saturation |
| **Alert Hierarchy** | 3-level: L3 Red Warning, L2 Amber Caution, L1 Amber Advisory | 4-tier: Time-Critical Warning, Warning (Red), Caution (Amber), Advisory (Amber indented) | 4-tier NASA C&W (Emergency, Warning, Caution, Advisory) | Unified Alert Drawer prioritized by severity + vehicle/ground parity | Emergency & Warning = Red; Caution = Yellow; Advisory = Blue (Table F.5-1, F.6.4) | Distinct priority levels with alarm flood suppression | **3 operational tiers + phase inhibit**: L3 `WARN` (Red), L2 `CAUT` (Amber), L1 `ADV` (Amber/Cyan secondary tag), `INHIB` (Magenta) |
| **Invalid / Stale / Unpowered Data** | **Amber `XX`** replaces numeric readout; never shows `0.0` as valid | Blank / amber dashed box / `---` or amber flag | Data quality indicator (DQI) adjacent to value | Explicit stale/loss-of-comm indicator; never fake zero | Cyan stale/missing tag (Table F.5-1); right-aligned DQI (F.5.5.d) | Explicit bad-quality badge distinct from zero | **Amber `XX`** (plus `NO DATA` / `INVLD` / `STALE` tag) on unpowered rails, open-wire, or stale sensors; **never render `0.0` as healthy** |
| **Phase-Based Inhibition** | `T.O INHIBIT` / `LDG INHIBIT` magenta memo; suppressed alerts logged to `STATUS` | Takeoff/landing EICAS inhibit windows; separate `MEMO` and `STATUS` pages | Mission-phase C&W suppression with audit trail (V2 10.3) | Phase-aware alert filtering during ascent/entry | Alert Signal Inhibit + Alert Inhibit Audit (V2 10.3, F.6.4.f/i) | State-based alarm shelving & suppression log | **Magenta inhibit banners** (`DESCENT INHIB`, `BURN INHIB`, `SAFE MODE LATCH`); inhibited items logged to `STATUS` tab |
| **Failure Action Readout** | ECAM `SUBSYSTEM .. ACTION` blue lines turning white/cleared as state responds | EICAS linked electronic checklist (ECL) with closed-loop sensed completion | `eProc` electronic procedures with active/completed step tracking (F.6.3) | Linked procedure steps inside alert drawer | Linked malfunction procedure + explicit active/completed steps (F.6.3, F.6.4.h) | Guided operator response embedded in Level 2/3 views | **ECAM/eProc `SUBSYSTEM .. ACTION`** lines in Cyan that auto-confirm as simulated telemetry responds, plus `STATUS` lost-redundancy list |
| **Hazardous / Irreversible Controls** | Guarded physical switches (red/black guard covers) + dual-action confirm | Guarded switches + `EXEC` confirmation | Guarded switches & consequence confirmation prior to override (F.6.2.h) | Two-step arm + execute with large touch targets for gloves/vibration | Consequence notice before override (F.6.2.h); black/yellow hazard-tape border on hazardous controls | Protected critical setpoints with confirmation | **Black/yellow diagonal hazard-tape border** + 2-step `ARM` -> `CONFIRM` + independent `CMD` vs `CONF` (FSW/microswitch) state |
| **Flashing & Silence** | Master Warn/Caut flash until single-click cancel/ACK | Master Warn/Caut reset + aural silence | Synchronized flash, crew-controlled termination | Non-distracting persistent drawer badge after ACK | Sync flash across displays: `0.8 Hz` (70% duty) text / `3 Hz` (50% duty) non-text; auto-terminable after `10 s`; single-action silence (F.5.11, F.6.4.k) | Flash only unacknowledged alarms; steady on ACK | **Synchronized flash** for unack L3/L2 only (`0.8 Hz` text / `2.5–3 Hz` master annunciator), `10 s` cap or single-click `ACK / SILENCE` |
| **Non-Color Redundancy** | Hollow/solid/crossed valves, triangle/square cues, text codes | Indentation + shape + text prefixes | Distinct icon/symbol library + text DQI (F.5.7, F.5.10.e) | Geometric status glyphs + uppercase badges | Mandatory additional non-color cue for all critical states (F.5.10.e) | Shape + pattern + text + position (protanopia/deuteranopia safe) | **Every state carries >= 2 cues**: shape + text code (`[WARN]`, `[CAUT]`, `[ADV]`, `[INHIB]`, `XX`) + line style (solid/dashed/crossed) |
| **Trend & Limit Context** | Compact synoptic needles + limit ticks | Analog-style dial/bar + digital box | Tabular + graphical limit lines (F.5.8.f) | Clean numerical + compact trend graphics | Unique graph title, axis units, highlighted off-nominal limits (F.5.8) | Operating-range bars (normal band + Hi/Lo ticks) + rolling sparklines | **ISA-101 operating-range bars** + trend arrows (`↑`/`↓`/`→` vector chevrons) + fixed zero-alloc `30–60 s` sparklines |

---

## 2. Anti-Patterns Rejected & Register Discipline

### 2.1 Banned "Vibecoded" / Default-AI / Untouched-`egui` Motifs
Zero instances of the following are permitted in operational views under `crates/ui/src/`:
- **No web-dashboard palettes:** No Tailwind dark-slate/indigo/purple/teal gradients, neon cyan/magenta glow halos, blurred drop shadows, glassmorphism, or rainbow left-border card stripes.
- **No decorative chrome:** No over-rounded pill buttons (`CornerRadius > 3 px`), puffy nested card-inside-card boxes, empty KPI tiles, or symmetric gauge-soup added to fill whitespace.
- **No default untouched `egui` styling:** No default beveled gray `egui` widgets, no proportional-font numeric jitter, no default slider chrome for discrete operational states.
- **No emojis or cartoon clip-art:** Zero Unicode emojis (`⚠️`, `🔥`, `⚡`, `✅`, `🛰️`, etc.). Use crisp geometric `egui::Painter` vector symbology only (triangles, diamonds, squares, hollow/filled/crossed valves, dashed unpowered buses, hairline `1 px` rules).
- **No conversational / chatty copy:** Zero filler sentences ("Everything looks nominal!", "Click below to...", tutorial prose, marketing buzzwords, or exclamation marks `!` in operational labels).

### 2.2 Operational Register & Grammar
- **Terse, noun-first, declarative phrasing.**
- **Standardized uppercase annunciators & compact state codes:**
  `WARN`, `CAUT`, `ADV`, `INHIB`, `NO DATA`, `INVLD`, `STALE`, `FAIL`, `DEGR`, `OVRD`, `OPEN`, `CLSD`, `ARMED`, `SAFE`, `STBY`, `ACTV`, `NOM`, `TRIP`, `LOCKOUT`, `XX`.
- **Standardized engineering abbreviations & separated units:**
  `LOX ULL P`, `LCH4 INLT T`, `COPV HE P`, `COPV HE T`, `REG JT T`, `HE REM`, `VR900 THRT T`, `BUS V`, `BMS SOC`, `CELL MIN T`, `PLTG CNT`, `PYRO PK`, `EVT CNT`, `SSPC I2T`, `NDL RNG A/B/C`, `FEC MARG`, `BER`, `dBm`, `kPa`, `bar`, `K`, `VDC`, `A`, `m/s`, `deg`, `rad/s`.
- **Numeric formatting (NASA-STD-3001 Appendix F.5.6):**
  - Right-align numbers in vertical columns with aligned decimal points.
  - Leading zero for `|x| < 1` (`0.25`, never `.25`); suppress leading zeros for `|x| >= 1` (`3.14`, never `03.14`).
  - Always display `-` for negatives; suppress `+` except where signed deltas/margins (`+6.2 dB`, `+0.017 m`) are task-required.
  - Separate unit column/label in muted Cyan/Secondary text (`LABEL -> VALUE -> UNIT`).
- **ECAM / eProc action-line grammar:**
  `SUBSYSTEM .. ACTION` (e.g., `BUS TIE .. OPEN`, `I2C-0 .. 9-CLK CLR`, `SSPC_TVC .. RESET`, `BMS COLD INHIB .. OVRD`), transitioning from Cyan (pending) to muted Green/Neutral `CONF` once telemetry reflects the commanded state.
- **Fault-injection / test-bench register:**
  Visually segregated behind a hazard-striped divider and labeled strictly in terse test-bench terms (`FAULT INJ`, `INJECT`, `CLR`, `LATCH`, `OVRD`).

### 2.3 Preserved Cislunar Naming & UX Guardrails (Non-Negotiable)
- Keep `Apoapsis` / `Periapsis`, `RCAH` (zero `"SAS"`), `Revert Flight`, window title `Cislunar`.
- Zero `"AUTO"` warp label, zero `"RCS prop"`, zero Camera Presets.
- `F5` unbound, `F8` default `false`.
- Honest loopback badge: `YOCTO-COMPAT` transparently distinguished from `YOCTO-QEMU`.

---

## 3. Concrete Design Tokens (`crates/ui/src/theme.rs`)

All contrast ratios below are exact WCAG 2.1 relative-luminance ratios computed against `BG_VOID` (`#0A0E14`), `BG_PANEL` (`#10161F`), and `BG_HEADER` (`#161E2B`). Every primary and semantic foreground token exceeds **both** WCAG 2.1 AA (`>= 4.5:1`) and **NASA-STD-3001 Vol. 2 Rev. D Appendix F.5.10.f** (`>= 6.0:1` on primary surfaces).

### 3.1 Surface & Hairline Tokens

| Token | Hex | RGB | Role |
|---|---|---|---|
| `BG_VOID` | `#0A0E14` | `(10, 14, 20)` | Primary matte near-black synoptic & window body canvas |
| `BG_PANEL` | `#10161F` | `(16, 22, 31)` | Recessed table / schematic / trend-strip surface |
| `BG_HEADER` | `#161E2B` | `(22, 30, 43)` | Window title strip, section header bar |
| `BG_CONTROL` | `#1B2432` | `(27, 36, 50)` | Flat rectangular interactive button surface |
| `BG_CONTROL_HOVER` | `#243042` | `(36, 48, 66)` | Button hover fill |
| `BG_CONTROL_PRESSED` | `#0E131B` | `(14, 19, 27)` | Pressed / latched recessed fill |
| `BORDER_HAIRLINE` | `#2A3546` | `(42, 53, 70)` | Standard `1.0 px` crisp hairline border |
| `BORDER_STRONG` | `#46566E` | `(70, 86, 110)` | Active / focused / selected `1.0–1.5 px` border |

**Geometry Tokens:**
- `RADIUS_NONE = 0 px` (hairline dividers, schematics, hazard strips)
- `RADIUS_SHARP = 2 px` (windows, buttons, annunciator badges — hard ceiling `3 px`, zero pills)
- `STROKE_HAIRLINE = 1.0 px`, `STROKE_BUS = 1.5 px`, `STROKE_EMPHASIS = 2.0 px`

### 3.2 Semantic & Typography Foreground Tokens (Verified WCAG / NASA F.5.10.f Contrast)

| Token | Hex | vs `#0A0E14` | vs `#10161F` | vs `#161E2B` | Reserved Meaning (Strict) |
|---|---|---:|---:|---:|---|
| `TEXT_PRIMARY` | `#E6ECF2` | **16.25:1** | **15.26:1** | **14.06:1** | Primary telemetry numerals, static titles, confirmed states |
| `TEXT_SECONDARY` | `#A8B5C4` | **9.28:1** | **8.71:1** | **8.03:1** | Parameter labels (`LOX ULL P`), table headers, axis ticks |
| `TEXT_DIM` | `#8594A6` | **6.25:1** | **5.87:1** | **5.41:1** | Unavailable / unselectable / inactive metadata (NASA Table F.5-1 Gray) |
| `SEM_WARN_RED` | `#FF5C5C` | **6.39:1** | **6.00:1** | **5.53:1** | **Level 3 `WARN`**, Emergency, Failed, SSPC `TRIP`, hard limit breach |
| `SEM_CAUT_AMBER` | `#F2B632` | **10.60:1** | **9.95:1** | **9.18:1** | **Level 2 `CAUT`**, **Level 1 `ADV`**, off-nominal, `OVRD`, **amber `XX`** stale/unpowered/invalid |
| `SEM_NOM_GREEN` | `#45C486` | **8.74:1** | **8.21:1** | **7.57:1** | Confirmed nominal active path, closed valve, healthy bus (sparingly — quiet-dark rule) |
| `SEM_CMD_CYAN` | `#56CCF2` | **10.42:1** | **9.78:1** | **9.02:1** | Pending ECAM/eProc `ITEM .. ACTION` lines, commanded setpoints, separated units |
| `SEM_INHIB_MAGENTA` | `#E274FF` | **7.53:1** | **7.07:1** | **6.52:1** | Phase-inhibit banners (`DESCENT INHIB`, `BURN INHIB`, `SAFE MODE LATCH`), system-directed eProc |
| `HAZARD_YELLOW` | `#F5C400` | **11.77:1** | **11.05:1** | **10.18:1** | Paired with `#0A0E14` for 45° diagonal hazard-tape border on irreversible controls |

*Note on Color Reconciliation:* NASA-STD-3001 Table F.5-1 assigns Cyan to stale data and Blue to Advisory; Airbus ECAM assigns **Amber `XX`** to invalid/stale data and Cyan to pending crew actions. Cislunar adopts Airbus's unmistakable **Amber `XX`** (paired with explicit `NO DATA` / `INVLD` / `STALE` text) so unpowered/stale nodes immediately attract caution-level scan attention, while reserving **Cyan** strictly for pending operator actions, commanded setpoints, and units.

---

## 4. Redundant Vector Symbology & Reusable Primitives (`crates/ui/src/synoptics.rs`)

All custom widgets draw directly with `egui::Painter` using fixed-capacity stack/pre-allocated structs (zero per-frame `Vec`/`String` churn in hot paths) and enforce **protanopia/deuteranopia safety** via shape + pattern + text redundancy:

1. **Geometric Alert Glyphs:**
   - Level 3 `WARN`: Filled Red equilateral triangle + inverted `!` glyph or `[WARN]` reverse-video badge (NASA F.5.10.g).
   - Level 2 `CAUT`: Filled Amber diamond + `[CAUT]` badge.
   - Level 1 `ADV`: Hollow Amber/Cyan square + `[ADV]` badge.
   - Phase Inhibit: Solid Magenta chamfered frame + `[INHIB]` badge.
   - Invalid / Unpowered: Amber `XX` over recessed dark box + `[NO DATA]` / `[STALE]` / `[INVLD]`.
2. **P&ID Valve & Flow Symbols (NASA F.5.9):**
   - **Open / Passing:** Hollow bowtie valve aligned with solid flow line + `OPEN`.
   - **Closed / Isolated:** Filled bowtie valve perpendicular bar + `CLSD`.
   - **CMD vs. SW (Microswitch) Mismatch:** Hatched/crossed bowtie valve in Amber + `CMD!=SW` tag.
   - **Bus / Power Path:** Solid `1.5 px` line = energized; **dashed `1.5 px` line** = unpowered / open breaker; crossing unconnected lines have no dot, connected junctions have a `3 px` solid junction dot (NASA F.5.9.c–d).
3. **ISA-101 Operating-Range Bar + Trend Chevron:**
   - Horizontal `64–110 px × 10 px` dark track with muted normal-band region, crisp Amber caution ticks, Red warning ticks, high-contrast pointer needle, and a 3-state vector trend chevron (`↑` rising, `↓` falling, `→` steady).
4. **Zero-Alloc Rolling Sparkline (`30–60 s`):**
   - Fixed ring buffer `[f32; 60]` (1 Hz sample or decimated), drawn as a single polyline with horizontal caution/warning dashed limit lines and min/max axis labels (NASA F.5.8).
5. **NASA Appendix F Hazardous Control Guard:**
   - 45° diagonal `HAZARD_YELLOW` / `BG_VOID` (`6 px` pitch) border enclosing a two-step toggle: Step 1 `ARM` (unlocks for `5 s` timeout, displays consequence tag per F.6.2.h), Step 2 `EXEC` / `CONFIRM`, with read-only `CMD` vs `CONF` status pills adjacent.
6. **Alerting & Flashing State Machine (NASA F.5.11, F.6.4):**
   - Single global synchronized clock phase (`t_ui`) driving all displays:
     - Master annunciator non-text frame: `3.0 Hz`, `50%` duty cycle.
     - Unacknowledged alert text intensity alternation: `0.8 Hz`, `70%` on / `30%` legible dim (never invisible).
   - Automatic flash termination after `10.0 s` continuous flash OR immediate termination on single-click `ACK / SILENCE`.
   - Individual alert `SUPP` (suppress) and `INHIB` (inhibit) state tracked and audited in the `STATUS` tab.

---

## 5. Typography & `125%` DPI (`1536×864` Logical) Legibility Budget

### 5.1 Vendored Font Candidate (Stage 2 Asset Plan)
- **Primary Cockpit Font Family:** **PolarSys B612** (`https://github.com/polarsys/b612`), designed specifically by Airbus, ENAC, Université de Toulouse III, and Intactile DESIGN for aircraft cockpit LCD displays (maximizes character-form separation `0/O`, `1/I/l`, `5/S`, `8/B` with full screen hinting).
  - **License:** **SIL Open Font License 1.1 (OFL-1.1)** — permissive, allows local vendoring and redistribution with `OFL.txt` notice.
  - **Files to vendor in Stage 2 under `crates/ui/assets/fonts/`** (via `include_bytes!` so `--offline` Cargo builds stay 100% self-contained with zero new crate dependencies):
    - `B612-Regular.ttf` / `B612-Bold.ttf` — proportional headers, annunciators, action lines.
    - `B612Mono-Regular.ttf` / `B612Mono-Bold.ttf` — all telemetry numerals, tabular columns, timestamps (`MET dddd/hh:mm:ss`), register hex/codes (zero numeric width jitter).
  - **Verified Local Fallback on Box:** `LiberationMono-Regular.ttf` / `LiberationMono-Bold.ttf` (`/usr/share/fonts/truetype/liberation/`, SIL OFL-1.1) if any glyph is missing.

### 5.2 Type Scale at `1536×864` Logical (`1920×1080` @ `125%` DPI)
- **Window / Synoptic Title:** `11.5 pt` B612 Bold uppercase (`14.4 px` physical)
- **Primary Telemetry Value:** `11.5–12.5 pt` B612 Mono Bold, right-aligned (`14.4–15.6 px` physical)
- **Parameter Label / Table Row:** `10.0 pt` B612 Mono Regular (`12.5 px` physical)
- **Unit / Limit / Sub-tag:** `9.0 pt` B612 Mono Regular (`11.25 px` physical — hard floor `9.0 pt` so zero text blurs or clips at `125%` DPI)
- **Row Height Budget:** `16–18 pt` per tabular row; every floating window constrained to fit comfortably inside `1536×864` without horizontal scroll or clipped labels.

---

## 6. Information Architecture Mapped to Existing `crates/ui/src/` Windows & Controls

**Strict Preservation Rule:** All 15 existing `FloatingWindowState` keys in `crates/ui/src/live_settings.rs`, all `hud.win_*` booleans, all `ztheme_window` containers, all hotkeys (`F2`, `M`, `C`, `F6`, `F7`, `F8`, `F5` unbound), the `Windows` menu popup (`screens/hud.rs:2130–2175`), the 3D-anchored Component Inspector (`inspector.rs`), and the Avionics Schematic + Pin Inspector (`avionics_schematic.rs`) remain **intact**. Stage 2 redesigns their **internal content, visual styling, and custom `egui::Painter` synoptics**.

| Synoptic View | Existing Window / Container in `crates/ui/src/` | Existing Window Key / Trigger | Stage 2 Content Redesign Inside Existing Container |
|---|---|---|---|
| **Master Alert Bar & C&W Drawer** | Top telemetry bar + integrated alert drawer in `screens/hud.rs` (lines 1180–1620) | Always-visible minimal top strip; drawer expands on alert or click | Persistent `MASTER WARN` / `MASTER CAUT` / `INHIB` strip, single-click `ACK / SILENCE`, active counts, magenta phase-inhibit banner (`DESCENT INHIB` / `BURN INHIB` / `SAFE MODE LATCH`), ECAM `SUBSYSTEM .. ACTION` lines + `STATUS` tab |
| **`OVRV`** (Overview) | Existing `craft_info` ("Craft Info") + `sim_perf` ("Sim & Perf") + top bar in `screens/hud.rs` | `hud.win_craft_info`, `hud.win_sim_perf` | Quiet-dark summary cards: vehicle mass/CG/inertia summary, mission phase, active FDIR/inhibit digest, frame/SoA timing, zero-clutter nominal readout |
| **`PROP`** (Propulsion & Cryo) | Existing `prop_cryo` ("Propellant & Cryo") + `rcs` ("RCS Info / Set") in `screens/hud.rs` | `hud.win_prop_cryo`, `hud.win_rcs` | Custom vector P&ID: hex-core stacked **LOX & LCH4 tanks** (level, `ULL P`, slosh `ω₁`), **side-lobe GHe COPVs** + Stage 4j live `vbus` registers (`COPV HE T`, `COPV HE P`, negative-JT `REG JT T`, `HE REM`), chilldown inlet RTD vs boiling limit, VR900 thermal ring bar, independent valve `CMD` vs `SW` indicators, ISA-101 range bars + `ULL P`/`THRT T` sparklines |
| **`ELEC`** (Electrical Power) | Existing `eps_power` ("EPS / Power") in `screens/hud.rs` | `hud.win_eps_power` | Single-line vector diagram: 3 solar arrays (`+20°` top deck + 2 ventral, bypass diodes, `MPPT`), `N_s×N_p` **Li-ion BMS** strip with Stage 4j `COLD-SOAK INHIB`, `CELL MIN T`, live `PLTG CNT` + hazard-tape guarded inhibit-override toggle, contactors/pre-charge, `28V`/`12V`/`3.3V` rails, SSPCs with `I2T` margin bars, guarded `SEL` power-cycle controls, `BUS V`/`SOC` sparklines |
| **`BUS`** (Avionics, Buses, Rad & FDIR) | Existing `avionics_schematic` ("Avionics & Bus Schematic") in `avionics_schematic.rs` + `flight_computer` ("Flight Computer") in `screens/hud.rs` | `hud.win_avionics_schematic`, `hud.win_flight_computer` | Orthogonal bus backbones (`CAN-FD`, `1553B`, `SPW`, `SPI`, `I2C`, `RS-422`), `TEC/REC` margin bars, **amber `XX`** on unpowered/stale nodes (`rail_12v_act` drop with `rail_3v3_fcc` alive), `YOCTO-COMPAT` vs `YOCTO-QEMU` honest badge, Stage 4j `PYRO PK` (g) & `EVT CNT` (`leg_latch`), `TID`/`SET`/`SEL` card, guarded `FDIR` inhibit toggles + `.cslrep` trip log |
| **`GNC`** (Guidance, Orbit, Mass, Sensors) | Existing `delta_v`, `autopilot`, `flight_loops`, `gnc_orbital`, `orbit_info`, `sensor_feed`, `thermal_tcs` in `screens/hud.rs` | `hud.win_delta_v`, `win_autopilot`, `win_flight_loops`, `win_gnc`, `win_orbit_info`, `win_sensor_feed`, `win_thermal_tcs` | Quiet-dark tabular `LABEL | VALUE | UNIT | LIMIT | STAT` rows, ISA-101 range bars, `CG` drift / `ω₁` sparkline, `NDL RNG A/B/C` tabular readout, preserving `Apoapsis`/`Periapsis` and `RCAH` |
| **`COMM`** (RF & DSN) | Existing `comms_sys` ("Comms & Systems") in `screens/hud.rs` | `hud.win_comms_sys` | Quiet-dark RF synoptic: HGA + 4× LGA links, polarization mismatch bar (`>20 dB` cross-sense cliff), `LDPC`/`RS` `FEC MARG` & `BER` cliff bar + sparkline, DSN handover `T-` countdown |
| **`PROC`** (Electronic Procedures) | Compact `PROC` checklist strip integrated inside the C&W / `flight_computer` drawer | Linked from C&W alert lines & `hud.win_flight_computer` | Live telemetry-tied eProc checklist (`SUBSYSTEM .. ACTION`), active/completed step indicators (NASA F.6.3), manual step-complete override |
| **Component & Pin Inspector** | Existing 3D-anchored `inspector.rs` + `draw_hardware_pin_inspector` in `avionics_schematic.rs` | 3D component pick / schematic node click | Tabular `LABEL | VALUE | UNIT | LIMIT | STAT` rows, live `rigging.toml` joints, and hazard-striped `FAULT INJ` zone (`INJECT`, `CLR`, `LATCH`, `OVRD`) strictly walled off from flight controls |

---

## 7. Stage 2 & Stage 3 Verification Criteria
- **Contrast:** Automated WCAG 2.1 luminance verification on rendered PNGs (`>= 4.5:1` AA, target `>= 6.0:1` NASA F.5.10.f).
- **Colorblind safety:** Simulated protanopia & deuteranopia renders confirming shape + text + `XX` distinguishability without color.
- **Anti-vibecode / register grep:** `0` emojis, `0` exclamation marks in operational labels, `0` conversational filler, `0` forbidden terms (`"SAS"`, `"AUTO"` warp, `"RCS prop"`, Camera Presets), `0` unreserved neon/purple/indigo colors.
- **Performance & regression:** Zero per-frame heap churn in sim/ring buffers, `cargo check --workspace --offline`, `.pak`-only `cargo test --release --workspace --offline`, Vulkan `llo` parity `0 / 921,600`, `git diff docs/PLAN.md` = `0` bytes.

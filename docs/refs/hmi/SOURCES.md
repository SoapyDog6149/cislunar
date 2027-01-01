# Aerospace Mission-Critical HMI Reference Sources (`docs/refs/hmi/`)

All PDF binaries in `docs/refs/hmi/*.pdf` are excluded from git via `.gitignore` and verified locally by file type (`file` / `pdfinfo`), byte size, and SHA-256 checksum on **2027-01-01**. Web and open-source repository references are recorded with exact access URLs and verification dates.

## 1. Downloaded & Verified Local PDFs (`docs/refs/hmi/*.pdf`)

| File | Family | Document / Revision ID | Pages | Size (bytes) | Download Date | SHA-256 | Source URL |
|---|---|---|---:|---:|---|---|---|
| `NASA-STD-3001-Vol2-RevD.pdf` | NASA | NASA-STD-3001, Vol. 2, Rev. D (Ch. 10 Displays, Controls & Alerts; Appendix F Display Standard, pp. 385–392) | 392 | 7,186,075 | 2027-01-01 | `169090645b6c7b5f75f2f71f8873cf927a76c26a66178f417ed9c9fba2770642` | https://standards.nasa.gov/sites/default/files/standards/NASA/D/nasa-std-3001-vol-2-rev-d-signature.pdf |
| `NASA-HIDP-SP-2014-3705.pdf` | NASA | NASA/SP-2014-3705 Human Integration Design Processes (HIDP, companion to HIDH) | 308 | 4,346,416 | 2027-01-01 | `04a43994f40f6652eb74bcdda721d83c0534afaced750e429cc9df317bbfcef6` | https://www.nasa.gov/wp-content/uploads/2023/03/human-integration-design-processes.pdf |
| `NASA-OCHMO-HB-004.pdf` | NASA | OCHMO-HB-004 Anthropometry, Biomechanics, and Strength (HIDH companion) | 77 | 3,367,397 | 2027-01-01 | `ae38d30adbe9b8dcedb89874dcc246d48e834c24bc54d1cfd770d5594c0ee4b5` | https://www.nasa.gov/wp-content/uploads/2025/09/ochmo-hb-004.pdf |
| `Lockheed-Orion-CEV-Controls-2008-EAAP.pdf` | Lockheed Martin / Orion | Olofinboba, Hamblin, Dorneich, DeMers & Wise (2008), *The Design of Controls for NASA's Orion Crew Exploration Vehicle*, EAAP 2008 | 6 | 518,515 | 2027-01-01 | `c65dab09675a9c5ade2a6c1e7a7c6d2fe3f61d762926e548645cf07274a7bbfa` | https://www.imse.iastate.edu/dorneich/files/2013/02/2008_EAAP_CEV_Final.pdf |
| `SKYbrary-Airbus-ECAM-4246.pdf` | Airbus | Airbus *Safety First*, Issue #25 (Jan 2018, Ref. X00D16031905) — ECAM alerts, A350 ECAM Dispatch Messages, SD page indications, MMEL correlation | 44 | 2,340,431 | 2027-01-01 | `563d79038b79a2f5922f943d928d219c2c9760b5f4c85c93ad117bae17968590` | https://skybrary.aero/bookshelf/books/4246.pdf |
| `FAA-AC-25-11B.pdf` | Standards (FAA) | FAA Advisory Circular AC 25-11B, *Electronic Flight Displays* (2014) | 135 | 1,223,892 | 2027-01-01 | `accd6c34956243be4586a940b7c914cf800ca122f37d11197b62570a277a7832` | https://www.faa.gov/documentlibrary/media/advisory_circular/ac_25-11b.pdf |
| `ECSS-E-ST-10-11C.pdf` | Standards (ESA/ECSS) | ECSS-E-ST-10-11C, *Space Engineering: Human Factors Engineering* (31 July 2008) | 56 | 505,087 | 2027-01-01 | `ae3f610bdf8f3d8ed3c50f499bda1440e1637c263b646d51f01346d7a345b6f7` | http://everyspec.com/ESA/download.php?spec=ECSS-E-ST-10-11C.048165.pdf |
| `MIL-STD-1472H.pdf` | Standards (DoD) | MIL-STD-1472H, *Department of Defense Design Criteria Standard: Human Engineering* (15 Sept 2020) | 456 | 12,924,635 | 2027-01-01 | `0734daa04641e6b66a63532191186743dcc985b35aadd2ec44a254e76c29599a` | https://everyspec.com/MIL-STD/MIL-STD-1400-1499/download.php?spec=MIL-STD-1472H.057041.pdf |
| `ISA101-High-Performance-HMI-Whitepaper-2023.pdf` | Standards (ISA-101 / EEMUA 201) | *Best Practices for High Performance HMI Design* (2023 public technical white paper summarizing ISA-101 / EEMUA 201 principles) | 9 | 1,288,998 | 2027-01-01 | `5c68327fa4c2803b2e0b3d2b3df3fbb165420a60eea90b987de16954ec6cca63` | https://resources.ipd.com.au/documents/white-papers/Best-practices-for-high-performance-HMI-design_White%20Paper_ENUS_2023.pdf |

## 2. Verified Public Web & Repository References (Accessed 2027-01-01)

| Reference | Family | Scope & Notes | URL |
|---|---|---|---|
| NASA Appendix F: Display Standard (Web Encyclopedia) | NASA | Live web mirror of NASA-STD-3001 Vol. 2 Appendix F (F.1–F.6: schematics, color tables, flashing, time, automation, eProc, alerts) | https://www.nasa.gov/reference/appendix-f-vol-2/ |
| NASA Human Integration Design Handbook (HIDH) Portal | NASA | Official NASA portal for NASA/SP-2010-3407/REV1 (HIDH Rev. 1, 25.3 MB) and companion handbooks | https://www.nasa.gov/human-integration-design-handbook/ |
| NASA Ames Intelligent Spacecraft Interface Systems (ISIS) Lab | NASA | NASA Ames HSI Division overview of next-gen spacecraft cockpit display & caution/warning research | https://www.nasa.gov/human-systems-integration-division/cockpit-display-design-intelligent-spacecraft-interface-systems/ |
| NASA Open MCT (Mission Control Technologies) | NASA | Open-source mission-control telemetry layout framework (Ames + JPL); quiet-dark tabular & trend-plot layout patterns | https://nasa.github.io/openmct/about-open-mct/ (repo: https://github.com/nasa/openmct) |
| Airbus A350 ECAM System (FWS + CDS Architecture) | Airbus | Technical breakdown of A350 FWS alert computation, CDS display formats, 3-level alerting, flight-phase inhibit, SD synoptics, amber `XX` invalid data | https://www.avioscope.com/articles/airbus-a350-ecam-system |
| Boeing 787 EICAS Warning & Alert Reference | Boeing | FCOM 15.20.1–15.20.2 synthesis: 4-tier urgency (Time-Critical Warning, Warning, Caution, Advisory), 4 message classes (Alert, Comm, Memo, Status), Quiet/Dark Cockpit | https://preflightbase.com/en/787/warnings.html |
| SpaceX Crew Dragon Software Team AMA & UX Case Studies | SpaceX | Public SpaceX Crew Dragon UI/UX principles: quiet-dark nominal state, shared vehicle-to-ground display architecture, alert drawer, docking overlay, glove/vibration legibility | https://www.reddit.com/r/spacex/comments/gxb7j1/we_are_the_spacex_software_team_ask_us_anything/ft6fngd/ ; https://www.shanemielke.com/work/spacex/crew-dragon-displays/ ; https://www.andrewjfitzpatrick.com/portfolio-spacex.html |
| PolarSys B612 Aeronautical Cockpit Font Family | Typography (Airbus / PolarSys) | Open-source cockpit display typeface created by Airbus + ENAC + Université de Toulouse III + Intactile DESIGN; **SIL Open Font License 1.1 (OFL-1.1)**; `B612-Regular.ttf`, `B612-Bold.ttf`, `B612Mono-Regular.ttf`, `B612Mono-Bold.ttf` | https://github.com/polarsys/b612 (License: https://raw.githubusercontent.com/polarsys/b612/master/OFL.txt) |

## 3. Paywalled / Unavailable Sources & Honest Fallbacks

- **ANSI/ISA-101.01-2015 & EEMUA Publication 201:** Full normative texts are paywalled standards (ISA / EEMUA). Principles are sourced from the verified public 2023 High-Performance HMI technical white paper (`ISA101-High-Performance-HMI-Whitepaper-2023.pdf`).
- **NASA NTRS direct PDF downloads (`ntrs.nasa.gov/api/citations/...`) & DTIC (`apps.dtic.mil`)**: During this session (2027-01-01), `ntrs.nasa.gov` and `apps.dtic.mil` timed out from the box network, preventing direct download of NTRS-hosted `NASA/SP-2010-3407/REV1` (25.3 MB), Orion `eProc` NTRS `20140011761`, Boeing/NASA NTRS `20180003389`, and `MIL-STD-1787` DTIC PDFs. Primary NASA requirements are nonetheless covered directly by the downloaded official `NASA-STD-3001-Vol2-RevD.pdf` (which includes the complete **Appendix F Display Standard**, pp. 385–392), `NASA-HIDP-SP-2014-3705.pdf`, `Lockheed-Orion-CEV-Controls-2008-EAAP.pdf`, `FAA-AC-25-11B.pdf`, `MIL-STD-1472H.pdf`, and `ECSS-E-ST-10-11C.pdf`.

## 4. Vendored Cockpit Typography (`crates/ui/assets/fonts/`)

Embedded directly via `include_bytes!` in `crates/ui/src/theme.rs` for self-contained `--offline` Cargo builds (zero runtime file I/O, zero new crate dependencies). Source: https://github.com/polarsys/b612 (License: **SIL Open Font License 1.1**, vendored in `crates/ui/assets/fonts/OFL.txt`).

| File | Role | Size (bytes) | Download Date | SHA-256 |
|---|---|---:|---|---|
| `B612-Regular.ttf` | Proportional cockpit headers, annunciators, action lines | 153,192 | 2027-01-01 | `139dce659100a83bf95b48474696e448bee95631ef84fd3d0437ced2bf33cf73` |
| `B612-Bold.ttf` | Window titles, active annunciator emphasis | 100,932 | 2027-01-01 | `91749541ac7b2c328b58832b7e2c4df809d7e2ba38d62a3a5aa3f8e38b271814` |
| `B612Mono-Regular.ttf` | Tabular telemetry values, registers, units, timestamps | 140,292 | 2027-01-01 | `b98cb96cc8a6206dae08c063d60902df7e6d40f86139ebdb97256704253c9c69` |
| `B612Mono-Bold.ttf` | Primary numeric readouts, amber `XX`, master badges | 139,456 | 2027-01-01 | `b467b1d19fdabed42be51d87e38c86645ceeff2f828f294775188d00d1fd68ca` |
| `OFL.txt` | SIL Open Font License 1.1 notice | 4,470 | 2027-01-01 | `a815f65bc72d90494b01842d3171f7cb0f9f935e023d9cc260904d221ef1064a` |

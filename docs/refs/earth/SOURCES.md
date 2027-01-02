# Phase 14b — Earth Environment, VFX, Aero & Apollo CM Reference Sources

All raw upstream clones, Drive archives, attached mod zips, `.mu` meshes, `.dds`/`.mbm` textures, and shader bundles are **strictly gitignored** under `docs/refs/earth/upstream/` (or outside the repository). No closed-license shaders, proprietary textures, audio assets, or raw archives are committed to git.

## 1. Upstream Inputs & License Inventory

| Source | URL / Identifier | Version / Commit SHA | Local Staging (Gitignored) | Size (bytes) | SHA-256 | Exact License | Usage Classification |
| --- | --- | --- | --- | ---: | --- | --- | --- |
| **KSP-RO/ROCapsules** | `https://github.com/KSP-RO/ROCapsules` | `547e47b2bef49a413dd6264eecbdd7734af1e93a` (sparse shallow clone) | `docs/refs/earth/upstream/ROCapsules/` | Sparse subset (~27 MB assets + CFGs) | Git commit `547e47b2...` | **`CC-BY-SA`** (declared in `ROCapsules.netkan`; no root `LICENSE` file in repo) | **Local Asset Conversion Permitted** (with CC-BY-SA attribution for extracted Apollo CM `.mu`/`.dds` → `crafts/apollo_cm_test/model/model.gltf` + PNG PBR; note BDB attribution CobaltWolf / capkirk / pap1723 / KSP-RO) |
| **IshiakiZ/ksp-volumetric-explosions** | `https://github.com/IshiakiZ/ksp-volumetric-explosions` | `9b3a4d3142711b261faba66b342316821683f422` (shallow clone) | `docs/refs/earth/upstream/ksp-volumetric-explosions/` | Full repo | Git commit `9b3a4d31...` | **`CC BY 4.0`** (Copyright © 2026 Ishiaki; `LICENSE`) | **Clean-Room Reference** (architecture, atmospheric fireball/soot/shockwave vs. vacuum gas/fragment behavior reimplemented clean-room in WGSL/Rust; zero Unity shader bundles copied) |
| **blackrack True Volumetric Clouds v3** (`v3_01_07_2024.zip`) | `https://drive.google.com/file/d/1MSiBmZhujGy1XBOwnufidZtgMv_J6MW6/view` | `v3_01_07_2024` (modified `2024-07-01`) | `docs/refs/earth/upstream/v3_01_07_2024.zip` | `349,202,565` | `5834bb4a864b8d5a30df7ea7db81914b2e44c7e9ebd8dfac0313050574f1aced` | **`All rights reserved`** (`License.txt`; STBN licensed to NVIDIA; lightning SFX licensed from Epidemic Sounds) | **Clean-Room Reference ONLY** (do NOT extract, redistribute, or reuse shaders, textures, configs, DLLs, or audio; architectural/visual reference for clean-room WGSL raymarched clouds & weather maps) |
| **Firefly v1.0.6** (`Firefly-1.0.6.zip`) | Session upload (`/home/antigravity/upload/9482b21f-aa2a-4cb7-b82e-e6171701d8f5/Firefly-1.0.6.zip`) | `1.0.6` (`2026-03-26`) | Session upload (outside repo) | `1,412,574` | `27dfac2da215f9f2a83571720e71eed6857c5af445d57a99fe9fd52a8943360b` | **Dual:** `.mu`, `.png`, `.dds` assets = **`All Rights Reserved`**; code/configs = **`GPL-3.0`** | **Clean-Room Reference ONLY** (wind-frame bow-shock plasma envelope, color palette concepts from `Configs/RSS/Earth.cfg`, wakes & sparks reimplemented clean-room in WGSL/Rust; core concept inspired by Leah Lindner's atmospheric entry paper) |
| **RSSVE-Configs** (`RSSVE-Configs.zip`) | Session upload (`/home/antigravity/upload/9482b21f-aa2a-4cb7-b82e-e6171701d8f5/RSSVE-Configs.zip`) | Snapshot (`2024-05-28`) | Session upload (outside repo) | `111,919` | `753edad5a5c6c37b5860bb437a7ec301cf9f094a3d93e79a2b5852eff9303ebb` | **No license file inside zip** (treat as reference-only configs) | **Clean-Room Reference ONLY** (cross-check Earth Rayleigh/Mie/Ozone scale heights, ocean wave/Fresnel params, and multi-deck cloud altitude layers) |
| **Ferram Aerospace Research** (`Ferram-Aerospace-Research-master.zip`) | Session upload (`/home/antigravity/upload/9482b21f-aa2a-4cb7-b82e-e6171701d8f5/Ferram-Aerospace-Research-master.zip`) | Snapshot (`2018-04-02`) | Session upload (outside repo) | `857,409` | `97f6d440878773944462ccd8f0ef57904f51d1103c530db531cbda619a9e2a08` | **Dual:** `.png`, `.dds`, `.shader`, `.ksp` = **`All Rights Reserved`**; `StringBuilderExtNumeric.cs` = **`zlib`**; all other code/configs = **`GPL-3.0`** | **Clean-Room Reference ONLY** (voxelization / area-rule / coefficient-curve architecture reference; clean-room Rust implementation in `crates/sim/src/aero.rs`) |

## 2. `KSP-RO/ROCapsules` Apollo CM Subset Details

Fetched via `git sparse-checkout set --no-cone` from commit `547e47b2bef49a413dd6264eecbdd7734af1e93a`:

- **Meshes (`.mu`, real Unity/KSP binary files — NOT Git LFS pointers):**
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_CrewPod.mu` (692 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_Heatshield.mu` (77 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_ParachuteCover.mu` (197 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_DrogueChute.mu` (484 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_MainChute.mu` (2.6 MB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_ProbeDockingPort.mu` (452 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_ConeDockingPort.mu` (120 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_Block2_SM.mu` (753 KB)
  - `GameData/ROCapsules/Assets/BDB/Apollo/bluedog_Apollo_Decoupler.mu` (270 KB)
  - `GameData/ROCapsules/Assets/DECQ/Apollo/RCS.mu` (85 KB)
  - *(Note: `Source/DECQ/ApolloCM.blend` and `Source/DECQ/CM.mu` also exist in the repo, whereas the runtime `GameData/ROCapsules/PartConfigs/ApolloBDB/` configs use the BDB `.mu` suite above.)*
- **Textures (`.dds`, co-located inside `GameData/ROCapsules/Assets/BDB/Apollo/`):**
  - `bluedog_Apollo_CM.dds`, `_NRM.dds`, `_Emit.dds`
  - `bluedog_Apollo_Heatshield.dds`, `_NRM.dds`
  - `bluedog_Apollo_ParachuteBay.dds`, `_NRM.dds`
  - `bluedog_Apollo_Parachutes.dds`, `_NRM.dds`
  - `bluedog_Apollo_DockingPort.dds`, `_NRM.dds`
  - `bluedog_Apollo_SM_Block2.dds`, `_NRM.dds`
  - `bluedog_Apollo_MiscParts.dds`, `_NRM.dds`
  - `GameData/ROCapsules/Assets/DECQ/Apollo/APOLLO RCS.dds`
- **External Dependency Audit:**
  - Base BDB `.mu` meshes and primary diffuse/normal/emissive `.dds` maps are **self-contained** inside `Assets/BDB/Apollo/`.
  - `TU_Support_ApolloBDB_CM.cfg` (`:NEEDS[TexturesUnlimited]`) references optional metallic/mask textures (`Assets/BDB/Apollo/TU/bluedog_Apollo_CM_TU.dds`, `Assets/Textures/Smooth-METAL.dds`), which are **not required** for base geometry extraction; PBR roughness/metallic parameters can be authored directly in `model.toml` / glTF.
  - `ROLib`, `ModuleManager`, `B9PartSwitch`, `CommunityResourcePack`, `RealChute`, `RemoteTech`, `RasterPropMonitor`, and `ConnectedLivingSpace` are KSP runtime plugin/config dependencies only and are NOT needed offline.
- **Scale & Physics Specs Extracted from `PartConfigs/ApolloBDB/*.cfg` (JSC-26098 & NTRS 19690020179 citations):**
  - `rescaleFactor = 1.5646` (scales stock 2.5 m BDB model → `3.91 m` / `3.912 m` real Apollo OD)
  - `CoMOffset = (0.0, -0.54, 0.0)` m (KSP Y-up); `DescentModeCoM = (0, 0, 0.196)` m (`0.050 × D` radial offset for lifting reentry trim)
  - CM dry mass `3,778.24 kg` + CM ablator `184.84 kg` + Aft heatshield dry `191.0 kg` + Aft `Avcoat` ablator `421.66 kg` + Forward heatshield `260.68 kg` + Drogue chute pack `57.47 kg` + Main chute pack `195.95 kg` + Docking probe `112.26 kg` (`247.5 lb`) + RCS propellants `94.6 kg` (`208.6 lb`)
  - `12×` CM RCS thrusters at `0.411 kN` (`411 N` each)
  - SM Block II reference mass: `2,303.60 kg` dry (`node_stack_top = 1.1215`, `node_stack_bottom = -1.3274` before `rescaleFactor`)

## 3. Public-Domain Earth Datasets (`assets/earth/` Reused + Phase 14b.1b Real Downloads)

### 3a. Reused `assets/earth/` Maps (Kept Read-Only, `82.67 MiB` + `1.33 MiB` runtime cirrus)

| File | Format / Dimensions | Bytes | SHA-256 |
| --- | --- | ---: | --- |
| `assets/earth/albedo_8k.bc7` | `Bc7RgbaUnormSrgb` `8192×4096` | `44,739,324` | `ab680920bca9bf362aa48a70face44efbfb905f2e68a46eb507add3da9e557b1` |
| `assets/earth/clouds_8k.bc4` | `Bc4RUnorm` `8192×4096` | `22,369,668` | `300d59ce9deb611498a92bc1ccc2013bb67d424dfed9de3608f38adf22ac22b9` |
| `assets/earth/earth_clouds_8192x4096.png` | PNG `8192×4096` (weather-map source) | `10,200,668` | `ff4c304cbc756c5fcf904d15b242bc04cd29a161691085376773998a0e8b7dcc` |
| `assets/earth/land_normal_4k.bc5` | `Bc5RgUnorm` `4096×2048` | `11,184,904` | `5f219cf6fda3511224a0d4f7c58df7c24c9c5511909d99fe0a66b55a8d7a953e` |
| `assets/earth/land_water_mask_4k.bc4` | `Bc4RUnorm` `4096×2048` | `5,592,456` | `c8fb88008cf1bf4b6f236915d94b77fcaea047bab90e63fa20623fe385f16086` |
| `assets/earth/nightlights_2k.bc4` | `Bc4RUnorm` `2048×1024` | `1,398,120` | `4a2c75e2908ff1b4113030bf9c65fcf0b14f8c5746bb92e330a02759ace71925` |
| `assets/earth/MANIFEST.toml` | Manifest | `5,262` | `9499a75a2ef570707e6b035cb33da0e09ae6d69436160479bd618a0b030ed8dc` |

### 3b. Phase 14b.1b Downloaded Raw Sources (Gitignored under `docs/refs/earth/upstream/earth_real/`, Downloaded `2027-01-02`)

| File | URL | License | Bytes | SHA-256 |
| --- | --- | --- | ---: | --- |
| `ETOPO_2022_v1_60s_N90W180_surface.tif` | `https://www.ngdc.noaa.gov/mgg/global/relief/ETOPO2022/data/60s/60s_surface_elev_gtif/ETOPO_2022_v1_60s_N90W180_surface.tif` | Public Domain (NOAA NCEI) | `465,969,062` | `9d27d4b8ea8e76977e2988bca667d7c8fa68b927355feffcddd6b4875a7fd08e` |
| `N28W081.hgt.gz` | `https://elevation-tiles-prod.s3.amazonaws.com/skadi/N28/N28W081.hgt.gz` | Public Domain / Open Data (USGS 3DEP / Mapzen Skadi) | `1,135,302` | `87025feb0452b08d6c8872dc346074dda6b43d7ca1aea1feffbb03a971777d7c` |
| `N39W106.hgt.gz` | `https://elevation-tiles-prod.s3.amazonaws.com/skadi/N39/N39W106.hgt.gz` | Public Domain / Open Data (USGS 3DEP / Mapzen Skadi) | `13,932,588` | `a8c649da9b6ed73e87c920f73e6af6bc52e63d94df211ac088aa7fa9c776cfd4` |
| `N39W107.hgt.gz` | `https://elevation-tiles-prod.s3.amazonaws.com/skadi/N39/N39W107.hgt.gz` | Public Domain / Open Data (USGS 3DEP / Mapzen Skadi) | `14,975,803` | `170b0eb67caad0ef383db684da47a68d0eab24c756fc866f5437fb59089e7548` |
| `world.topo.bathy.200401.3x21600x10800.jpg` | `https://assets.science.nasa.gov/content/dam/science/esd/eo/images/bmng/bmng-topography-bathymetry/january/world.topo.bathy.200401.3x21600x10800.jpg` | Public Domain (NASA EO) | `29,698,041` | `5dbb5f101c3336f260506dcd574aaba4d5e9af2ff8533161367098affea86408` |
| `BlackMarble_2016_3km.jpg` | `https://assets.science.nasa.gov/content/dam/science/esd/eo/images/imagerecords/144000/144898/BlackMarble_2016_3km.jpg` | Public Domain (NASA EO) | `8,106,233` | `230aac448ae68c358be433dd518888cccb3a85ccf66f7b44326441c324ad6725` |

## 4. License & Usage Classification Summary

- **Local Asset Conversion Permitted (with attribution):**
  - `KSP-RO/ROCapsules` Apollo BDB `.mu` / `.dds` subset (`CC-BY-SA`) → convert locally to `crafts/apollo_cm_test/model/model.gltf` + PNG PBR; document exact provenance in `crafts/apollo_cm_test/SOURCES.md`.
  - NASA Earth Observatory BMNG / GEBCO_08 / Blue Marble Clouds / Black Marble 2016, NOAA NCEI ETOPO 2022, and Mapzen Skadi / USGS 3DEP SRTM (`Public Domain`).
- **Clean-Room Reference Only (Zero Code / Shader / Texture / Audio Reuse):**
  - `blackrack` True Volumetric Clouds v3 (`All rights reserved` + NVIDIA STBN + Epidemic Sounds)
  - `Firefly` v1.0.6 (`All Rights Reserved` assets + `GPL-3.0` code/configs)
  - `Ferram Aerospace Research` (`All Rights Reserved` assets + `GPL-3.0` code/configs + `zlib` string helper)
  - `RSSVE-Configs` (no license header; numeric atmospheric/ocean reference cross-check only)
  - `IshiakiZ/ksp-volumetric-explosions` (`CC BY 4.0` — still reimplemented clean-room in WGSL/Rust so zero Unity bundle/shader binaries enter the repository)

## 5. Built `assets/paks/earth_tiles.pak` Archive (Phase 14b.1b Real DEM + 8K Maps, Gitignored)

Built reproducibly via `./target/release/pack_earth_tiles --out assets/paks/earth_tiles.pak`:

| Artifact | Format | Tiles | Bytes | SHA-256 |
| --- | --- | ---: | ---: | --- |
| `assets/paks/earth_tiles.pak` | `NVPK v1` (`delta-R16` height pyramids + `BC4` 8K strip pyramids + `BC7` regional `EBCK` + `R8` mask) | `738` | `53,862,528` (`51.37 MiB`) | `738090bb83fd0762a63a0f4a0735777e1acc91c8f3aa6cfac6f65a493b2540c8` |

- **Contents & Real DEM Elevation Stats (exact-zero quantization: `35,200 → 0.0 m`, `0.3125 m/step`):**
  1. **Global ETOPO 2022 `L0..=L3` cube pyramid (`510` tiles, `264×264` w/ 4-texel overlap border):** `min = -10,752.1 m`, `max = +8,157.4 m`, `mean = -1,897.1 m`, `water = 66.0%` (ice-surface DEM).
  2. **`ksc_lc39a` (`face=10`, `L6..=L9`, `85` tiles, real `N28W081.hgt.gz` + `20,368` voids filled from ETOPO):** center `(28.608°, -80.604°) ± 0.38°`, `min = -49.0 m`, `max = +30.6 m`, `mean = -10.5 m`, `water = 66.2%` (`N28W081` tile raw `min = -272.0 m`, `max = +144.0 m`).
  3. **`pacific_splash` (`face=11`, `L6..=L8`, `21` tiles, real ETOPO 2022):** center `(13.3°, -169.1°) ± 2.0°`, `min = -6,172.8 m`, `max = -1,294.3 m`, `mean = -5,200.6 m`, `water = 100.0%`.
  4. **`rocky_mountains` (`face=12`, `L6..=L9`, `85` tiles, stitched `N39W106`+`N39W107`):** center `(39.6°, -106.0°) ± 0.40°`, `min = +2,239.0 m`, `max = +4,346.3 m`, `mean = +3,180.0 m`, `water = 0.0%`.
  5. **Global `8192×4096` BC4 Black Marble 2016 nightlights (`face=20`, `17` entries: 4× `8192×1024` mip-0 strips + mips `1..=13`):** masked to ETOPO `elev > 0` w/ 1-px port dilation; RGB warm-excess filter scrubs moonlit blue land/ice relief (`202,409` lit px = `0.603%` of Earth).
  6. **Global `8192×4096` BC4 sharp ETOPO 2022 land/water mask (`face=21`, `17` entries):** `land = 34.08%`, `ocean = 65.92%`.
  7. **Regional `1024×1024` BC7 `EBCK` mipchains & KSC water mask:** KSC `(0,22,0,0)` (BMNG base fused with SRTM water/elevation + subtle landmark concrete pads at documented LC-39A `(28.608389, -80.604333)`, LC-39B `(28.627222, -80.620833)`, VAB `(28.5861, -80.6514)`), KSC `R8` mask `(1,22,0,0)` (`land = 32.5%`, `lagoon = 10.8%`, `atlantic = 56.7%`), Rockies `(0,23,0,0)`.
- Explicit `--synthetic-fallback` retained strictly for opt-in stub unit tests; never used for captures `01`–`03`.



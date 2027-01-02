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

## 3. Existing Public-Domain Earth Sources (from `assets/earth/MANIFEST.toml`)

Already staged and compressed into `assets/earth/` (`82.67 MiB` total GPU VRAM):

| Source ID | License | Resolution | Bytes | SHA-256 |
| --- | --- | --- | ---: | --- |
| `nasa_bmng_jan_topo_bathy_21600` (NASA BMNG Jan 2004 Topo+Bathy) | Public Domain (NASA EO) | `21600×10800` → `albedo_8k.bc7` | `29,698,041` | `5dbb5f101c3336f260506dcd574aaba4d5e9af2ff8533161367098affea86408` |
| `nasa_bmng_jan_base_21600` (NASA BMNG Jan 2004 Base mask ref) | Public Domain (NASA EO) | `21600×10800` → `land_water_mask_4k.bc4` | `23,716,627` | `c2f2c80a352518cfea23d462dad6f6e778375ddd74bbec5786bcfc85cc49c61d` |
| `nasa_gebco_08_topography_21600` (NASA EO / GEBCO_08 elev) | Public Domain (NASA EO / GEBCO) | `21600×10800` → `land_normal_4k.bc5` | `14,107,764` | `aeecb1d0ae367f836e95f5fec8edcacf37df423f07f9ecaa1739debab8985b58` |
| `nasa_blue_marble_clouds_8192` (NASA Blue Marble Clouds) | Public Domain (NASA EO) | `8192×4096` → `clouds_8k.bc4` | `10,200,668` | `ff4c304cbc756c5fcf904d15b242bc04cd29a161691085376773998a0e8b7dcc` |
| `nasa_black_marble_2016` (NASA Black Marble 2016 VIIRS DNB) | Public Domain (NASA EO) | `13500×6750` → `nightlights_2k.bc4` | `8,162,792` | `230aac448ae68c358be433dd518888cccb3a85ccf66f7b44326441c324ad6725` |

## 4. License & Usage Classification Summary

- **Local Asset Conversion Permitted (with attribution):**
  - `KSP-RO/ROCapsules` Apollo BDB `.mu` / `.dds` subset (`CC-BY-SA`) → convert locally to `crafts/apollo_cm_test/model/model.gltf` + PNG PBR; document exact provenance in `crafts/apollo_cm_test/SOURCES.md`.
  - NASA Earth Observatory BMNG / GEBCO_08 / Blue Marble Clouds / Black Marble 2016 (`Public Domain`).
- **Clean-Room Reference Only (Zero Code / Shader / Texture / Audio Reuse):**
  - `blackrack` True Volumetric Clouds v3 (`All rights reserved` + NVIDIA STBN + Epidemic Sounds)
  - `Firefly` v1.0.6 (`All Rights Reserved` assets + `GPL-3.0` code/configs)
  - `Ferram Aerospace Research` (`All Rights Reserved` assets + `GPL-3.0` code/configs + `zlib` string helper)
  - `RSSVE-Configs` (no license header; numeric atmospheric/ocean reference cross-check only)
  - `IshiakiZ/ksp-volumetric-explosions` (`CC BY 4.0` — still reimplemented clean-room in WGSL/Rust so zero Unity bundle/shader binaries enter the repository)

## 5. Built `assets/paks/earth_tiles.pak` Archive (Stage 5, Gitignored)

Built reproducibly via `./target/release/pack_earth_tiles --out assets/paks/earth_tiles.pak`:

| Artifact | Format | Tiles | Bytes | SHA-256 |
| --- | --- | ---: | ---: | --- |
| `assets/paks/earth_tiles.pak` | `NVPK v1` (delta-R16 planar height) | `9` | `246,023` | `8324f4956342d154cf0911cdc8186bf2942e64bfc7b22064b8244bcd939338b9` |

- **6 global L0 cube faces** + **3 regional `264×264` terrain patches:**
  1. `ksc_lc39a` — Cape Canaveral / KSC `LC-39A` (`28.608° N, -80.604° E`)
  2. `pacific_splashdown` — Apollo 11 Pacific splashdown (`13.3° N, -169.1° E`, bathymetry `~−4,800 m`)
  3. `rocky_mountains` — Rugged continental mountain patch (`39.6° N, -106.0° E`) for land collision verification
- Synthetic procedural fallback (`AnalyticEarthTerrain`) retained when `earth_tiles.pak` is absent in `--offline` tests.


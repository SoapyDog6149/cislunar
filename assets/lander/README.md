# Lander model assets

Source: Nova-C Lunar IM-1 mission Sketchfab/export package (extracted locally).

## Included
- `Nova-C_Lunar_IM-1_MISSION.glb` — primary runtime mesh (~54 MB). Embeds materials; also embeds `Moon_Surface_*` images used by the ground quad in the export.
- `model.gltf` + `model.bin` — same lander as glTF + external buffer.
- `textures/M-1_A_*`, `textures/M-1_B_*` — lander PBR maps (base color, ORM, normals, etc.).

## Not the lunar-surface source
The GLB contains a flat ground node `Moon_Moon_0` and embedded `Moon_Surface_*` maps. **Do not use those for terrain.** Lunar surface data comes from NASA (SLDEM/LOLA, LROC WAC/NAC) or processed RSS-Textures Moon presets. See `../discarded-zip-lunar-ground/` for the loose zip copies archived only.

## Excluded from git (on purpose)
- Original `.zip` (~111 MB) — over GitHub's 100 MB single-file limit; contents are covered by the files above.
- `file.osgjs`, `model_file.bin`, `model_file_wireframe.bin`, `preview/` — duplicate/alternate exports.

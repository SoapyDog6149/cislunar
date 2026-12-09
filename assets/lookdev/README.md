# Look-dev frames (Phase 3)

## phase3_midalt_frame.png

Mid-altitude camera above Reiner Gamma (landing ref 7.585° N, 58.725° W).

- **Near patch:** NASA LROC NAC 2 m DTM heightfield, Moon-centered (radius =
  1,737,400 m + elevation), true 2 m horizontal spacing on a ~4 km patch.
- **Surround:** Preferred global LOLA sphere — **LDEM_64** when
  `assets/lunar/global/ldem_64/` chunks + manifest are present (else LDEM_16).
  Coarse mesh (~720×360); not a uniform 23040×11520 vertex sphere.
- **Bright-rectangle cause (fixed):** NAC orthophoto mean/border ~154 vs WAC at
  Reiner ~53 under the same exposure, with hard UV edges — a radiometric stamp,
  not the ~0..6 m height seam.
- **Mid-alt draw:** Descent keeps the coarse orbital sphere and puts extra detail
  in a local LDEM_64 collar. The Moon-centered NAC 2 m mesh is drawn again with
  gain-matched / thin-border-feathered albedo (+130 m radial bias so NAC stays in front of the collar). Whole-Moon LOD is deferred.
- **Altitude LOD:** orbital keeps the coarse globe; descent/near densify with a
  soft altitude blend (see docs/phase3-lookdev.md).
- **Albedo:** NAC orthophoto on the patch; LROC WAC 16 ppd (0–360° E) on the globe.
- Terrain continues past the NAC patch onto the curved Moon (no rectangular
  black-sky edge).

Seam (NAC − LOLA height at patch center/corners, measured at load): center +1.3 m,
nw +2.2 m, ne +5.7 m, sw −0.2 m, se −3.1 m. Simple overlap; no crop to hide a cliff.


```bash
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_midalt_frame.png assets near 1
```

## phase3_orbital_frame.png

Whole-Moon sphere look-dev. The **committed** PNG was rendered when the loader
already preferred **LDEM_64** (chunked under `assets/lunar/global/ldem_64/`) with
WAC albedo; an earlier README that said LDEM_16 was stale. Runtime still falls
back to LDEM_16 if LDEM_64 chunks are missing. Curved limb + global relief.
Not a spherical clipmap — lat/lon DEM-displaced sphere (~720×360 segments).

```bash
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_orbital_frame.png assets orbital
```

## phase3_heightfield_frame.png

Archived **flat tangent-plane** NAC 2 m heightfield + lander (local Y-up about
the origin). Superseded for Phase 3 by `phase3_midalt_frame.png` (Moon-centered
NAC on the LDEM globe). Kept for history.

```bash
# Historical; NearField now renders the Moon-centered composite.
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_heightfield_frame.png assets near 1
```

## phase3_first_frame.png

Archived flat-plane development frame. Flat plane remains only as a labeled
dev fallback in code.

## phase3_near_frame.png

Close approach below High Gate (~2.5 km AGL) at Reiner Gamma. Moon-centered NAC
2 m heightfield with gain-matched albedo and a **thin** UV border feather over
the coarse LDEM globe + dense local collar.

**Close-frame gray blobs (fixed):** two stacked causes —
1. `feather_uv=0.42` + `detail=a*a` left only a tiny opaque NAC core and lerped
   most of the patch toward flat WAC gray;
2. NAC crater floors sit up to ~120 m below LDEM_64 while the mesh was lifted
   only +1.5 m, so collar WAC won the reversed-Z depth test inside deep craters.

Fix: `feather_uv=0.06` (interior stays opaque NAC) and radial bias +130 m (past
worst NAC−LOLA deficit). Gain match that removed the mid-alt bright rectangle
is unchanged. KSA/KSP close-up rock/detail texturing and whole-Moon LOD stay
deferred.

```bash
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_near_frame.png assets close 2
```

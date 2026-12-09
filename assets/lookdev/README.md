# Look-dev frames (Phase 3)

## phase3_orbital_frame.png

Whole-Moon sphere displaced by **LOLA LDEM_16** (`assets/lunar/global/ldem_16.img`),
albedo from LROC WAC 16 ppd (rolled to 0–360° E). Curved limb + global relief.
Not a spherical clipmap — lat/lon DEM-displaced sphere.

```bash
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_orbital_frame.png assets orbital
```

## phase3_heightfield_frame.png

Near-field **NAC 2 m DTM** heightfield (~4 km, true 2 m/post) + co-registered
orthophoto + Nova-C lander.

```bash
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_heightfield_frame.png assets near 1
```

## phase3_first_frame.png

Archived flat-plane development frame. Flat plane remains only as a labeled
dev fallback in code.

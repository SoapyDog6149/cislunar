//! Dynamic overflown lunar geographic region & feature catalog.
//!
//! Computes the lunar mare, basin, crater, landing site, or highland currently directly beneath
//! the spacecraft's sub-satellite `(lat_deg, lon_east_deg)` coordinates.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LunarRegionCategory {
    Mare,
    Basin,
    Crater,
    Swirl,
    Massif,
    Site,
    Highlands,
}

impl LunarRegionCategory {
    pub const fn label(self) -> &'static str {
        match self {
            LunarRegionCategory::Mare => "Mare",
            LunarRegionCategory::Basin => "Basin",
            LunarRegionCategory::Crater => "Crater",
            LunarRegionCategory::Swirl => "Swirl",
            LunarRegionCategory::Massif => "Massif",
            LunarRegionCategory::Site => "Historic Site",
            LunarRegionCategory::Highlands => "Highlands",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LunarRegionEntry {
    pub name: &'static str,
    pub category: LunarRegionCategory,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub radius_deg: f64,
    /// Higher value wins when overlapping (e.g., crater/site inside a broader mare/basin).
    pub priority: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LunarRegionMatch {
    pub name: &'static str,
    pub category: LunarRegionCategory,
    pub dist_deg: f64,
}

/// Curated catalog of ~45 major lunar maria, basins, craters, swirls, massifs, and historic sites.
pub const LUNAR_REGIONS: &[LunarRegionEntry] = &[
    // Curated landing sites & notable features (highest priority inside maria/basins)
    LunarRegionEntry { name: "Reiner Gamma", category: LunarRegionCategory::Swirl, lat_deg: 7.59, lon_deg: -58.73, radius_deg: 4.5, priority: 3 },
    LunarRegionEntry { name: "Copernicus", category: LunarRegionCategory::Crater, lat_deg: 9.62, lon_deg: -20.08, radius_deg: 3.5, priority: 3 },
    LunarRegionEntry { name: "Tycho", category: LunarRegionCategory::Crater, lat_deg: -43.31, lon_deg: -11.36, radius_deg: 3.5, priority: 3 },
    LunarRegionEntry { name: "Kepler", category: LunarRegionCategory::Crater, lat_deg: 8.12, lon_deg: -38.01, radius_deg: 2.5, priority: 3 },
    LunarRegionEntry { name: "Aristarchus", category: LunarRegionCategory::Crater, lat_deg: 23.73, lon_deg: -47.49, radius_deg: 3.2, priority: 3 },
    LunarRegionEntry { name: "Plato", category: LunarRegionCategory::Crater, lat_deg: 51.6, lon_deg: -9.3, radius_deg: 2.8, priority: 3 },
    LunarRegionEntry { name: "Clavius", category: LunarRegionCategory::Crater, lat_deg: -58.4, lon_deg: -14.4, radius_deg: 4.5, priority: 3 },
    LunarRegionEntry { name: "Grimaldi", category: LunarRegionCategory::Crater, lat_deg: -5.2, lon_deg: -68.6, radius_deg: 4.0, priority: 3 },
    LunarRegionEntry { name: "Shackleton", category: LunarRegionCategory::Crater, lat_deg: -89.67, lon_deg: 0.0, radius_deg: 1.8, priority: 3 },
    LunarRegionEntry { name: "Malapert Massif", category: LunarRegionCategory::Massif, lat_deg: -86.0, lon_deg: 0.0, radius_deg: 2.2, priority: 3 },
    LunarRegionEntry { name: "Nobile Crater", category: LunarRegionCategory::Crater, lat_deg: -85.2, lon_deg: 53.5, radius_deg: 2.5, priority: 3 },
    LunarRegionEntry { name: "Tsiolkovskiy", category: LunarRegionCategory::Crater, lat_deg: -20.4, lon_deg: 129.1, radius_deg: 4.0, priority: 3 },
    LunarRegionEntry { name: "Korolev", category: LunarRegionCategory::Crater, lat_deg: -4.0, lon_deg: -157.4, radius_deg: 7.5, priority: 2 },
    LunarRegionEntry { name: "Hertzsprung", category: LunarRegionCategory::Basin, lat_deg: 1.5, lon_deg: -129.0, radius_deg: 9.5, priority: 2 },
    LunarRegionEntry { name: "Von Karman", category: LunarRegionCategory::Crater, lat_deg: -44.8, lon_deg: 175.9, radius_deg: 3.8, priority: 3 },
    LunarRegionEntry { name: "Apollo 11 (Statio Tranq.)", category: LunarRegionCategory::Site, lat_deg: 0.67, lon_deg: 23.47, radius_deg: 2.2, priority: 4 },
    LunarRegionEntry { name: "Apollo 12 (Oceanus Proc.)", category: LunarRegionCategory::Site, lat_deg: -3.01, lon_deg: -23.42, radius_deg: 2.2, priority: 4 },
    LunarRegionEntry { name: "Apollo 14 (Fra Mauro)", category: LunarRegionCategory::Site, lat_deg: -3.65, lon_deg: -17.47, radius_deg: 2.2, priority: 4 },
    LunarRegionEntry { name: "Apollo 15 (Hadley-Apennine)", category: LunarRegionCategory::Site, lat_deg: 26.13, lon_deg: 3.63, radius_deg: 2.4, priority: 4 },
    LunarRegionEntry { name: "Apollo 16 (Descartes)", category: LunarRegionCategory::Site, lat_deg: -8.97, lon_deg: 15.50, radius_deg: 2.2, priority: 4 },
    LunarRegionEntry { name: "Apollo 17 (Taurus-Littrow)", category: LunarRegionCategory::Site, lat_deg: 20.19, lon_deg: 30.77, radius_deg: 2.4, priority: 4 },
    LunarRegionEntry { name: "Ptolemaeus", category: LunarRegionCategory::Crater, lat_deg: -9.2, lon_deg: -1.8, radius_deg: 3.2, priority: 3 },
    LunarRegionEntry { name: "Petavius", category: LunarRegionCategory::Crater, lat_deg: -25.3, lon_deg: 60.4, radius_deg: 3.5, priority: 3 },
    LunarRegionEntry { name: "Langrenus", category: LunarRegionCategory::Crater, lat_deg: -8.9, lon_deg: 61.1, radius_deg: 3.0, priority: 3 },
    LunarRegionEntry { name: "Schroter's Valley", category: LunarRegionCategory::Basin, lat_deg: 26.2, lon_deg: -50.8, radius_deg: 3.2, priority: 3 },
    LunarRegionEntry { name: "Moscoviense", category: LunarRegionCategory::Mare, lat_deg: 27.3, lon_deg: 147.9, radius_deg: 8.0, priority: 2 },
    LunarRegionEntry { name: "Orientale Basin", category: LunarRegionCategory::Basin, lat_deg: -19.4, lon_deg: -92.8, radius_deg: 15.0, priority: 2 },
    // Major maria & broad basins
    LunarRegionEntry { name: "Oceanus Procellarum", category: LunarRegionCategory::Mare, lat_deg: 18.4, lon_deg: -57.4, radius_deg: 24.0, priority: 1 },
    LunarRegionEntry { name: "Mare Imbrium", category: LunarRegionCategory::Mare, lat_deg: 32.8, lon_deg: -15.6, radius_deg: 19.0, priority: 2 },
    LunarRegionEntry { name: "Mare Serenitatis", category: LunarRegionCategory::Mare, lat_deg: 28.0, lon_deg: 17.5, radius_deg: 12.0, priority: 2 },
    LunarRegionEntry { name: "Mare Tranquillitatis", category: LunarRegionCategory::Mare, lat_deg: 8.5, lon_deg: 31.4, radius_deg: 14.0, priority: 2 },
    LunarRegionEntry { name: "Mare Crisium", category: LunarRegionCategory::Mare, lat_deg: 17.0, lon_deg: 59.1, radius_deg: 9.5, priority: 2 },
    LunarRegionEntry { name: "Mare Fecunditatis", category: LunarRegionCategory::Mare, lat_deg: -7.8, lon_deg: 51.3, radius_deg: 13.5, priority: 2 },
    LunarRegionEntry { name: "Mare Nectaris", category: LunarRegionCategory::Mare, lat_deg: -15.2, lon_deg: 35.5, radius_deg: 7.5, priority: 2 },
    LunarRegionEntry { name: "Mare Nubium", category: LunarRegionCategory::Mare, lat_deg: -21.3, lon_deg: -16.6, radius_deg: 13.0, priority: 2 },
    LunarRegionEntry { name: "Mare Humorum", category: LunarRegionCategory::Mare, lat_deg: -24.4, lon_deg: -38.6, radius_deg: 8.0, priority: 2 },
    LunarRegionEntry { name: "Mare Cognitum", category: LunarRegionCategory::Mare, lat_deg: -10.5, lon_deg: -22.3, radius_deg: 7.0, priority: 2 },
    LunarRegionEntry { name: "Mare Frigoris", category: LunarRegionCategory::Mare, lat_deg: 56.0, lon_deg: 1.4, radius_deg: 14.0, priority: 2 },
    LunarRegionEntry { name: "Mare Insularum", category: LunarRegionCategory::Mare, lat_deg: 7.5, lon_deg: -30.9, radius_deg: 9.5, priority: 2 },
    LunarRegionEntry { name: "Mare Vaporum", category: LunarRegionCategory::Mare, lat_deg: 13.3, lon_deg: 3.6, radius_deg: 6.5, priority: 2 },
    LunarRegionEntry { name: "Mare Australe", category: LunarRegionCategory::Mare, lat_deg: -38.9, lon_deg: 93.0, radius_deg: 12.0, priority: 2 },
    LunarRegionEntry { name: "Mare Smythii", category: LunarRegionCategory::Mare, lat_deg: 1.3, lon_deg: 87.5, radius_deg: 7.0, priority: 2 },
    LunarRegionEntry { name: "Sinus Iridum", category: LunarRegionCategory::Mare, lat_deg: 44.1, lon_deg: -31.5, radius_deg: 5.5, priority: 3 },
    LunarRegionEntry { name: "South Pole-Aitken Basin", category: LunarRegionCategory::Basin, lat_deg: -53.0, lon_deg: -169.0, radius_deg: 40.0, priority: 1 },
];

fn angular_sep_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let p1 = lat1.to_radians();
    let p2 = lat2.to_radians();
    let dl = (lon2 - lon1).to_radians();
    let cos_d = (p1.sin() * p2.sin() + p1.cos() * p2.cos() * dl.cos()).clamp(-1.0, 1.0);
    cos_d.acos().to_degrees()
}

/// Return the specific lunar feature directly beneath `(lat_deg, lon_east_deg)`.
pub fn overflown_lunar_region(lat_deg: f64, lon_east_deg: f64) -> LunarRegionMatch {
    let lon = ((lon_east_deg + 180.0).rem_euclid(360.0)) - 180.0;
    let mut best: Option<(u8, f64, &LunarRegionEntry)> = None;
    for entry in LUNAR_REGIONS {
        let d = angular_sep_deg(lat_deg, lon, entry.lat_deg, entry.lon_deg);
        if d <= entry.radius_deg {
            let take = match best {
                None => true,
                Some((bp, bd, _)) => entry.priority > bp || (entry.priority == bp && d < bd),
            };
            if take {
                best = Some((entry.priority, d, entry));
            }
        }
    }
    if let Some((_, dist_deg, e)) = best {
        return LunarRegionMatch {
            name: e.name,
            category: e.category,
            dist_deg,
        };
    }
    if lat_deg <= -78.0 {
        LunarRegionMatch {
            name: "South Polar Highlands",
            category: LunarRegionCategory::Highlands,
            dist_deg: 90.0 + lat_deg,
        }
    } else if lat_deg >= 78.0 {
        LunarRegionMatch {
            name: "North Polar Highlands",
            category: LunarRegionCategory::Highlands,
            dist_deg: 90.0 - lat_deg,
        }
    } else if lon.abs() <= 90.0 {
        LunarRegionMatch {
            name: "Near-Side Highlands",
            category: LunarRegionCategory::Highlands,
            dist_deg: 0.0,
        }
    } else {
        LunarRegionMatch {
            name: "Far-Side Highlands",
            category: LunarRegionCategory::Highlands,
            dist_deg: 0.0,
        }
    }
}

/// Convenience helper extracting sub-satellite `(lat_deg, lon_east_deg)` from Moon-fixed MCI position.
pub fn overflown_region_from_mci(pos_mci: [f64; 3]) -> LunarRegionMatch {
    let r = (pos_mci[0] * pos_mci[0] + pos_mci[1] * pos_mci[1] + pos_mci[2] * pos_mci[2])
        .sqrt()
        .max(1.0);
    let lat_deg = (pos_mci[1] / r).clamp(-1.0, 1.0).asin().to_degrees();
    let lon_deg = pos_mci[2].atan2(pos_mci[0]).to_degrees();
    overflown_lunar_region(lat_deg, lon_deg)
}

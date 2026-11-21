//! Pressure altitude: the altitude the 1976 US Standard Atmosphere gives
//! for a pressure, for the mode machine when there is no GNSS fix.
//!
//! The table holds the standard pressure every 500 m of geometric
//! altitude from 0 to 50 km, in tenths of a pascal, computed from the
//! standard's layer formulas (base pressures 101325, 22632.06, 5474.889,
//! 868.0187 and 110.9063 Pa at geopotential 0, 11, 20, 32 and 47 km).
//! Between entries the altitude is interpolated linearly in pressure:
//! with a scale height of 6 km or more, that is off by under 6 m. The real
//! atmosphere differs from the standard by far more, so a pressure
//! altitude is good for telling climbing from falling, not for the
//! ceiling rule, which takes GNSS altitude only.
//!
//! The BME688 is specified from 300 hPa (about 9 km); above that its
//! readings are outside the data sheet, which is one more reason the
//! pressure path is the fallback.

/// Standard pressure every 500 m from 0 m, in tenths of a pascal.
const TABLE_DPA: [u32; 101] = [
    1013250, 954613, 898763, 845597, 795014, 746918, 701212, 657804,
    616604, 577526, 540483, 505393, 472176, 440755, 411053, 382997,
    356516, 331542, 308007, 285847, 264999, 245403, 227000, 209848,
    193995, 179341, 165796, 153276, 141704, 131007, 121118, 111978,
    103528, 95718, 88497, 81823, 75652, 69948, 64675, 59800,
    55293, 51130, 47289, 43746, 40475, 37456, 34669, 32095,
    29717, 27521, 25492, 23617, 21884, 20281, 18800, 17429,
    16162, 14989, 13904, 12900, 11970, 11110, 10313, 9574,
    8891, 8258, 7673, 7133, 6634, 6173, 5746, 5351,
    4985, 4646, 4332, 4041, 3771, 3521, 3288, 3072,
    2871, 2685, 2511, 2350, 2200, 2060, 1930, 1808,
    1695, 1589, 1491, 1399, 1313, 1233, 1159, 1089,
    1023, 961, 903, 849, 798,
];

const STEP_CM: i32 = 50_000;

/// Pressure altitude in cm for a pressure in Pa. Pressures above the
/// sea-level standard give negative altitudes (by extrapolating the first
/// step); below the 50 km entry it extrapolates the last step, which is
/// as good as the input is there.
pub fn altitude_cm(pressure_pa: u32) -> i32 {
    let p = i64::from(pressure_pa) * 10;
    // The first entry whose pressure is at or below p.
    let i = TABLE_DPA.iter().position(|&t| i64::from(t) <= p);
    let i = match i {
        Some(0) => 1,
        Some(i) => i,
        None => TABLE_DPA.len() - 1,
    };
    let (hi, lo) = (i64::from(TABLE_DPA[i - 1]), i64::from(TABLE_DPA[i]));
    let base = (i as i64 - 1) * i64::from(STEP_CM);
    let alt = base + (hi - p) * i64::from(STEP_CM) / (hi - lo);
    alt.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_entries_map_to_their_altitudes() {
        for (i, &t) in TABLE_DPA.iter().enumerate() {
            let alt = altitude_cm(t / 10);
            // The input is whole pascals, so the answer is good to one
            // pascal's worth of altitude there: 8 cm at sea level, 60 m at
            // 50 km.
            let hi = TABLE_DPA[i.saturating_sub(1)];
            let lo = TABLE_DPA[(i + 1).min(TABLE_DPA.len() - 1)];
            let cm_per_pa = (2 * STEP_CM as u32 * 10) / (hi - lo) + 1;
            assert!((alt - i as i32 * STEP_CM).unsigned_abs() <= cm_per_pa, "{i}: {alt}");
        }
    }

    #[test]
    fn known_points() {
        assert_eq!(altitude_cm(101_325), 0);
        // The 11 km geometric standard pressure is 22700 Pa.
        assert!((altitude_cm(22_700) - 1_100_000).abs() < 500);
        // 30 km: 1197 Pa.
        assert!((altitude_cm(1_197) - 3_000_000).abs() < 1_000);
        assert!(altitude_cm(103_000) < 0);
        assert!(altitude_cm(50) > 5_000_000);
    }

    #[test]
    fn altitude_falls_as_pressure_rises() {
        let mut last = i32::MAX;
        for p in (100..=105_000).step_by(97) {
            let a = altitude_cm(p);
            assert!(a <= last, "{p}");
            last = a;
        }
    }
}

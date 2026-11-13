//! Render colour helpers, identical to CloudReader's elevColor / scale8 so a
//! cloud looks the same whichever importer produced it.

/// `std::min(1.f, t)` then `std::max(0.f, ·)` with the C++ comparison forms,
/// so a NaN lands on the same end (1) as it does there.
fn clamp01(t: f32) -> f32 {
    let t = if t < 1.0 { t } else { 1.0 };
    if 0.0 < t {
        t
    } else {
        0.0
    }
}

/// Blue → green → red ramp over t ∈ [0,1].
pub fn elev_color(t: f32) -> (u8, u8, u8) {
    let t = clamp01(t);
    if t < 0.5 {
        let s = t * 2.0;
        (0, (200.0 * s) as u8, (200.0 * (1.0 - s)) as u8)
    } else {
        let s = (t - 0.5) * 2.0;
        ((200.0 * s) as u8, (200.0 * (1.0 - s)) as u8, 0)
    }
}

/// 16-bit → 8-bit, tolerating writers that store 0–255 in a uint16.
pub fn scale8(v: u16) -> u8 {
    if v > 255 {
        (v >> 8) as u8
    } else {
        v as u8
    }
}

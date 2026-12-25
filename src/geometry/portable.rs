//! Arithmetic that gives the same result on every system. `f64::hypot` comes
//! from the system's maths library and differs in the last digit between Linux
//! and Windows; a clearing path grows step by step from such distances and came
//! out up to 0.02 mm different (2026-12-25). Paths and what they are made from
//! use this module instead. The basic operations and the square root are exact
//! to the last digit everywhere.

/// Length of the vector (`self`, `other`) in the plane.
pub trait PlaneLength {
    fn plane_len(self, other: Self) -> Self;
}

impl PlaneLength for f64 {
    #[inline]
    fn plane_len(self, other: f64) -> f64 {
        (self * self + other * other).sqrt()
    }
}

/// Values this close below the middle between two steps [steps] count as the
/// middle. Small enough for the comparison of an exported program with its
/// path, which allows 1e-12 mm on top of half a step of 0.0001 mm.
const MIDDLE_STEPS: f64 = 4e-9;

/// `v` rounded to `decimals` places. The middle between two steps always goes
/// up, also when it is off by the last digits of a calculation.
pub fn round_to(v: f64, decimals: u32) -> f64 {
    if !v.is_finite() {
        return v;
    }
    let s = 10f64.powi(decimals as i32);
    (v * s + 0.5 + MIDDLE_STEPS).floor() / s
}

/// `v` rounded up to `decimals` places. A step passed only by the last digits
/// of a calculation (37.00000000000001) is not passed: at most
/// 4e-13 mm are left out at four places.
pub fn round_up_to(v: f64, decimals: u32) -> f64 {
    if !v.is_finite() {
        return v;
    }
    let s = 10f64.powi(decimals as i32);
    (v * s - MIDDLE_STEPS).ceil() / s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_middle_between_two_steps_always_goes_up() {
        for (middle, up) in [(0.00005, 0.0001), (63.18725, 63.1873), (-0.00005, 0.0), (-12.34565, -12.3456)] {
            for off in [0.0, 1e-14, -1e-14, 1e-13, -1e-13] {
                assert_eq!(round_to(middle + off, 4), up, "{middle} {off}");
            }
        }
        // Clearly beside the middle: to the nearest step.
        assert_eq!(round_to(1.23456, 4), 1.2346);
        assert_eq!(round_to(1.234549, 4), 1.2345);
        assert_eq!(round_to(-1.234551, 4), -1.2346);
        // A rounded value stays as it is.
        for i in -20_000..20_000 {
            let v = round_to(i as f64 * 0.00737, 4);
            assert_eq!(round_to(v, 4), v);
        }
    }

    /// The safe height of the gallery was 37.0000 on Linux and 37.0001 on
    /// Windows (2026-12-25).
    #[test]
    fn the_last_digits_do_not_raise_a_height_by_a_step() {
        for v in [37.0, 35.0, 152.0, 32.0, -5.0] {
            for off in [0.0, 1e-14, -1e-14, 1e-13, -1e-13] {
                assert_eq!(round_up_to(v + off, 4), v, "{v} {off}");
            }
            // Really above it: the next step.
            assert_eq!(round_up_to(v + 1e-9, 4), round_to(v + 1e-4, 4));
        }
    }

    #[test]
    fn plane_length() {
        assert_eq!(3.0_f64.plane_len(-4.0), 5.0);
        assert_eq!(0.0_f64.plane_len(0.0), 0.0);
    }
}

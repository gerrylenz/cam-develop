//! Tool length measured on a fixed tool length sensor (LinuxCNC).
//!
//! An option of the tool change by hand: after the stop the program itself
//! probes the clamped tool on the sensor (`G38.2`) and takes the length
//! over (`G43.1`). Z of the part is touched off once, with a measured tool;
//! every tool after it is measured the same way, so its tip stands where the
//! first one's stood.
//!
//! The length is the machine Z the tool trips the sensor at, minus the
//! machine Z the bare spindle would (`reference_z`; 0 is as good: only the
//! differences count). It is measured from a known machine Z
//! ([`Block::start_z`]), so neither the work offset nor `G92` takes part.
//!
//! Without contact `G38.2` stops the program at the control. The block is
//! always in mm (`G21`), also in a program in inches, which goes back to
//! `G20` after it. Its lines are known word for word: what reads the program
//! takes it as one step ([`Block::read`]).

use serde::{Deserialize, Serialize};

/// First and last line of the block.
pub const START: &str = "(CAMbene tool sensor: start)";
pub const END: &str = "(CAMbene tool sensor: end)";
/// Off the sensor before the slow second touch [mm].
const BACK_MM: f64 = 2.0;

/// Which way a wide cutter's edge points when it is put on the sensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeSide {
    #[default]
    XPlus,
    XMinus,
    YPlus,
    YMinus,
}

impl EdgeSide {
    pub const ALL: [Self; 4] = [Self::XPlus, Self::XMinus, Self::YPlus, Self::YMinus];

    pub fn label(self) -> &'static str {
        match self {
            Self::XPlus => "X+",
            Self::XMinus => "X-",
            Self::YPlus => "Y+",
            Self::YMinus => "Y-",
        }
    }

    fn dir(self) -> (f64, f64) {
        match self {
            Self::XPlus => (1.0, 0.0),
            Self::XMinus => (-1.0, 0.0),
            Self::YPlus => (0.0, 1.0),
            Self::YMinus => (0.0, -1.0),
        }
    }
}

/// The sensor as set up on the machine; off unless switched on.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ToolSensor {
    pub on: bool,
    /// Middle of the sensor in machine coordinates (G53) [mm]; 0/0: not entered.
    pub x: f64,
    pub y: f64,
    /// Down from the retract height in rapid before probing [mm].
    pub rapid_down: f64,
    /// Longest way probed [mm].
    pub reach: f64,
    /// Feeds of the first and the second touch [mm/min].
    pub fast: f64,
    pub slow: f64,
    /// Machine Z the spindle without a tool trips the sensor at.
    pub reference_z: f64,
    /// Tools at least this wide stand beside the sensor with an edge on it
    /// [mm]; 0: every tool in the middle.
    pub wide_from: f64,
    pub edge: EdgeSide,
}

impl Default for ToolSensor {
    fn default() -> Self {
        Self { on: false, x: 0.0, y: 0.0, rapid_down: 0.0, reach: 100.0, fast: 200.0, slow: 40.0, reference_z: 0.0, wide_from: 0.0, edge: EdgeSide::default() }
    }
}

impl ToolSensor {
    /// The tool is put beside the sensor, an edge on it.
    pub fn is_wide(&self, diameter: f64) -> bool {
        self.wide_from > 0.0 && diameter >= self.wide_from
    }

    /// The measuring of a tool, or what is wrong with the setup. `travel`:
    /// the machine's travel in machine coordinates, when it is known.
    pub fn block(&self, retract_z: f64, diameter: f64, corner_radius: f64, travel: Option<&crate::cam::tool_library::WorkEnvelope>) -> Result<Block, String> {
        let all = [self.x, self.y, self.rapid_down, self.reach, self.fast, self.slow, self.reference_z, retract_z];
        if self.x == 0.0 && self.y == 0.0 {
            return Err(t!("tool_sensor.no_position").into());
        }
        if !all.iter().all(|v| v.is_finite()) || self.rapid_down < 0.0 || self.reach <= 0.0 || self.fast <= 0.0 || self.slow <= 0.0 {
            return Err(t!("tool_sensor.bad_values").into());
        }
        // The edge points to `edge`: the axis stands the other way.
        let off = if self.is_wide(diameter) { (0.5 * diameter - corner_radius).max(0.0) } else { 0.0 };
        let (dx, dy) = self.edge.dir();
        let b = Block {
            retract_z,
            x: self.x - dx * off,
            y: self.y - dy * off,
            start_z: retract_z - self.rapid_down,
            reach: self.reach,
            fast: self.fast,
            slow: self.slow,
            reference_z: self.reference_z,
        }
        .as_written();
        if let Some(t) = travel {
            if b.x < t.x_min || b.x > t.x_max || b.y < t.y_min || b.y > t.y_max {
                return Err(t!("tool_sensor.outside", x = format!("{:.2}", b.x), y = format!("{:.2}", b.y)));
            }
            if b.start_z - b.reach < t.z_min - 1e-9 {
                return Err(t!("tool_sensor.too_deep", z = format!("{:.2}", b.start_z - b.reach), min = format!("{:.2}", t.z_min)));
            }
        }
        Ok(b)
    }
}

/// One measuring in the program.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Block {
    pub retract_z: f64,
    pub x: f64,
    pub y: f64,
    /// Machine Z the probing starts at.
    pub start_z: f64,
    pub reach: f64,
    pub fast: f64,
    pub slow: f64,
    pub reference_z: f64,
}

impl Block {
    /// Rounded as written.
    fn as_written(self) -> Self {
        let r = |v: f64, d: i32| (v * 10f64.powi(d)).round() / 10f64.powi(d) + 0.0;
        Self {
            retract_z: r(self.retract_z, 4),
            x: r(self.x, 4),
            y: r(self.y, 4),
            start_z: r(self.start_z, 4),
            reach: r(self.reach, 4),
            fast: r(self.fast, 3),
            slow: r(self.slow, 3),
            reference_z: r(self.reference_z, 4),
        }
    }

    pub fn lines(&self) -> Vec<String> {
        let mut l: Vec<String> = vec![START.into(), "M5".into(), "G21 G90 G94 G40 G49".into()];
        l.push(format!("G53 G0 Z{:.4}", self.retract_z));
        l.push(format!("G53 G0 X{:.4} Y{:.4}", self.x, self.y));
        l.push(format!("G53 G0 Z{:.4}", self.start_z));
        // Program Z of the known machine Z; the touch is read against it.
        l.push("#<_cam_sensor_z>=#5422".into());
        l.push("G91".into());
        l.push(format!("G38.2 Z-{:.4} F{:.3}", self.reach, self.fast));
        l.push(format!("G0 Z{BACK_MM:.4}"));
        l.push(format!("G38.2 Z-{:.4} F{:.3}", 2.0 * BACK_MM, self.slow));
        l.push("G90".into());
        l.push(format!("G43.1 Z[#5063-#<_cam_sensor_z>+[{:.4}]-[{:.4}]]", self.start_z, self.reference_z));
        l.push(format!("G53 G0 Z{:.4}", self.retract_z));
        l.push(END.into());
        l
    }

    pub fn text(&self) -> String {
        self.lines().iter().map(|l| format!("{l}\n")).collect()
    }

    /// The block at the start of `lines` and how many lines it takes; `None`
    /// when a word of it is not as written by [`Self::lines`].
    pub fn read(lines: &[&str]) -> Option<(Self, usize)> {
        let word = |i: usize, c: char| -> Option<f64> { lines.get(i)?.split_whitespace().find_map(|w| w.strip_prefix(c))?.parse().ok() };
        let b = Self {
            retract_z: word(3, 'Z')?,
            x: word(4, 'X')?,
            y: word(4, 'Y')?,
            start_z: word(5, 'Z')?,
            reach: -word(8, 'Z')?,
            fast: word(8, 'F')?,
            slow: word(10, 'F')?,
            reference_z: lines.get(12)?.trim().rsplit_once("]-[")?.1.strip_suffix("]]")?.parse().ok()?,
        };
        let own = b.lines();
        let same = lines.len() >= own.len() && own.iter().zip(lines).all(|(a, l)| a == l.trim());
        (same && b.reach > 0.0).then_some((b, own.len()))
    }

    /// A program of its own that measures the tool in the spindle: before Z
    /// is touched off at the part, or after a tool was clamped anew.
    pub fn program(&self) -> String {
        let c = crate::cam::export_fidelity::comment_text;
        format!(
            "({})\nG21 G17 G90 G94\nG40 G49 G80\nM5\nM9\n(MSG, {})\nM0\n{}(MSG, {})\nM2\n",
            c(t!("tool_sensor.program_title")),
            c(t!("tool_sensor.program_start")),
            self.text(),
            c(t!("tool_sensor.program_done")),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sensor() -> ToolSensor {
        ToolSensor { on: true, x: 410.5, y: -12.25, rapid_down: 30.0, reach: 80.0, reference_z: -200.0, ..Default::default() }
    }

    /// What LinuxCNC does with the block: the tip trips at machine Z
    /// `trip`; the length it sets, from any work offset.
    fn run(b: &Block, trip: f64, work_z: f64) -> f64 {
        let (mut z, mut var, mut probed, mut inc, mut len) = (-5.0, f64::NAN, f64::NAN, false, f64::NAN);
        for l in b.lines() {
            let num = |c: char| l.split_whitespace().find_map(|w| w.strip_prefix(c)).and_then(|v| v.parse::<f64>().ok());
            match l.as_str() {
                "G91" => inc = true,
                "G90" => inc = false,
                _ if l.starts_with("#<") => var = z - work_z,
                _ if l.starts_with("G53 G0 Z") => z = num('Z').unwrap(),
                _ if l.starts_with("G38.2") => {
                    assert!(inc && z > trip && z + num('Z').unwrap() <= trip, "{l}: contact on the way");
                    z = trip;
                    probed = z - work_z;
                }
                _ if l.starts_with("G0 Z") => z += num('Z').unwrap(),
                _ if l.starts_with("G43.1") => {
                    assert!(!inc);
                    len = probed - var + b.start_z - b.reference_z;
                }
                _ => {}
            }
        }
        assert_eq!(z, b.retract_z, "back at the top");
        len
    }

    #[test]
    fn the_length_is_the_tools_own_from_any_work_offset() {
        let b = sensor().block(0.0, 6.0, 0.0, None).unwrap();
        for work in [0.0, -73.5, 12.0] {
            assert!((run(&b, -80.0, work) - 120.0).abs() < 1e-9);
            // 15 mm longer: trips 15 mm higher.
            assert!((run(&b, -65.0, work) - 135.0).abs() < 1e-9);
        }
    }

    #[test]
    fn a_block_is_read_word_for_word() {
        let b = sensor().block(-1.5, 6.0, 0.0, None).unwrap();
        let text = b.text();
        let lines: Vec<&str> = text.lines().chain(["M3"]).collect();
        assert_eq!(Block::read(&lines), Some((b, lines.len() - 1)));
        for i in 0..lines.len() - 1 {
            let mut other = lines.clone();
            other[i] = "G0 X1";
            assert_eq!(Block::read(&other), None, "line {i}");
            assert_eq!(Block::read(&lines[..i]), None);
        }
    }

    #[test]
    fn a_wide_cutter_stands_beside_the_sensor() {
        let s = ToolSensor { wide_from: 20.0, edge: EdgeSide::XPlus, ..sensor() };
        assert_eq!(s.block(0.0, 12.0, 0.0, None).unwrap().x, 410.5);
        // Its edge at X+ of the axis, the lowest point inside the corner radius.
        assert_eq!(s.block(0.0, 50.0, 1.0, None).unwrap().x, 410.5 - 24.0);
        let y = ToolSensor { edge: EdgeSide::YMinus, ..s };
        assert_eq!(y.block(0.0, 50.0, 0.0, None).unwrap().y, -12.25 + 25.0);
    }

    #[test]
    fn what_does_not_fit_the_machine_is_refused() {
        assert!(!ToolSensor::default().on);
        assert!(ToolSensor { on: true, ..Default::default() }.block(0.0, 6.0, 0.0, None).is_err(), "no position");
        assert!(ToolSensor { slow: 0.0, ..sensor() }.block(0.0, 6.0, 0.0, None).is_err());
        let t = crate::cam::tool_library::WorkEnvelope { x_min: 0.0, x_max: 500.0, y_min: -20.0, y_max: 300.0, z_min: -110.0, z_max: 0.0 };
        assert!(sensor().block(0.0, 6.0, 0.0, Some(&t)).is_ok());
        assert!(ToolSensor { x: 501.0, ..sensor() }.block(0.0, 6.0, 0.0, Some(&t)).is_err());
        assert!(ToolSensor { reach: 81.0, ..sensor() }.block(0.0, 6.0, 0.0, Some(&t)).is_err());
    }

    #[test]
    fn the_measuring_program_is_ascii_and_ends() {
        let p = sensor().block(0.0, 6.0, 0.0, None).unwrap().program();
        assert!(p.is_ascii() && p.ends_with("M2\n") && p.contains("M0\n(CAMbene tool sensor: start)\nM5\n"), "{p}");
    }
}

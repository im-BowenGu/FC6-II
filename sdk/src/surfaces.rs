//! Movable-surface description used when creating a profile.
//!
//! A surface group names its kind (fin or canard), how many identical copies
//! are fitted, where the first hinge is attached in mesh coordinates, its hinge
//! axis and its deflection range. The SDK turns that into CFD fin states and
//! writes the same metadata into the generated simulator config, so a sweep
//! moves the parts the user actually described.

use crate::json::{self, Json};
use crate::stl;
use std::fs;
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Fin,
    Canard,
}

impl Kind {
    fn parse(text: &str) -> Result<Self, String> {
        match text.trim().to_ascii_lowercase().as_str() {
            "fin" | "fins" => Ok(Kind::Fin),
            "canard" | "canards" => Ok(Kind::Canard),
            other => Err(format!(
                "unknown surface kind '{other}'; expected fin or canard"
            )),
        }
    }

    fn as_str(self) -> &'static str {
        match self {
            Kind::Fin => "fin",
            Kind::Canard => "canard",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    pub name: String,
    pub kind: Kind,
    pub count: usize,
    pub hinge_m: [f64; 3],
    pub span_axis: [f64; 3],
    pub deflection_range_deg: [f64; 2],
    pub chord_m: f64,
    pub span_m: f64,
    pub thickness_m: f64,
    /// False for fixed fins: their geometry is retained but no CFD channel or
    /// sweep state is allocated for them.
    pub movable: bool,
    pub first_channel: usize,
}

impl Surface {
    pub fn max_deflection(&self) -> f64 {
        self.deflection_range_deg[1].abs().max(self.deflection_range_deg[0].abs())
    }

    fn from_json(value: &Json, first_channel: usize) -> Result<Self, String> {
        let name = value
            .get("name")
            .and_then(Json::text)
            .ok_or("surface needs a 'name'")?
            .to_string();
        let valid_name = !name.is_empty()
            && name
                .chars()
                .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_' || c == '-');
        if !valid_name {
            return Err(format!(
                "surface name '{name}' must use lowercase letters, digits, '_' or '-'"
            ));
        }
        let kind = Kind::parse(
            value
                .get("kind")
                .and_then(Json::text)
                .ok_or("surface needs a 'kind'")?,
        )?;
        let count = value
            .get("count")
            .and_then(Json::num)
            .map(|v| v as usize)
            .unwrap_or(4);
        if !(1..=4).contains(&count) {
            return Err(format!("surface '{name}' count must be between 1 and 4"));
        }
        let hinge = vec3(value, "attachment", [0.8, 0.038, 0.0])?;
        let axis = vec3(value, "span_axis", [0.0, 1.0, 0.0])?;
        let axis_norm = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
        if axis_norm < 1e-9 {
            return Err(format!("surface '{name}' span_axis must be non-zero"));
        }
        let axis = axis.map(|v| v / axis_norm);
        let range = value.get("deflection_range_deg").and_then(Json::items);
        let deflection_range_deg = match range {
            Some(items) if items.len() == 2 => [
                items[0]
                    .num()
                    .ok_or("deflection_range_deg[0] not a number")?,
                items[1]
                    .num()
                    .ok_or("deflection_range_deg[1] not a number")?,
            ],
            Some(_) => return Err("deflection_range_deg needs two numbers".to_string()),
            None => {
                let max = stl::length(value, "max_deflection_deg", 15.0)?;
                [-max.abs(), max.abs()]
            }
        };
        if !(deflection_range_deg[0] < 0.0 && deflection_range_deg[1] > 0.0) {
            return Err(format!(
                "surface '{name}' deflection range must include zero"
            ));
        }
        let movable = value.get("movable").and_then(Json::boolean).unwrap_or(true);
        Ok(Self {
            name,
            kind,
            count,
            hinge_m: hinge,
            span_axis: axis,
            deflection_range_deg,
            chord_m: stl::length(value, "chord", 0.075)?,
            span_m: stl::length(value, "span", 0.10)?,
            thickness_m: stl::length(value, "thickness", 0.004)?,
            movable,
            first_channel,
        })
    }

    pub fn as_json(&self) -> Json {
        Json::Obj(vec![
            ("name".to_string(), Json::Str(self.name.clone())),
            ("kind".to_string(), Json::Str(self.kind.as_str().to_string())),
            ("count".to_string(), Json::Num(self.count as f64)),
            (
                "attachment_m".to_string(),
                Json::Arr(self.hinge_m.iter().map(|v| Json::Num(*v)).collect()),
            ),
            (
                "span_axis".to_string(),
                Json::Arr(self.span_axis.iter().map(|v| Json::Num(*v)).collect()),
            ),
            (
                "deflection_range_deg".to_string(),
                Json::Arr(
                    self.deflection_range_deg
                        .iter()
                        .map(|v| Json::Num(*v))
                        .collect(),
                ),
            ),
            ("chord_m".to_string(), Json::Num(self.chord_m)),
            ("span_m".to_string(), Json::Num(self.span_m)),
            ("thickness_m".to_string(), Json::Num(self.thickness_m)),
            ("movable".to_string(), Json::Bool(self.movable)),
            ("first_channel".to_string(), Json::Num(self.first_channel as f64)),
        ])
    }
}

fn vec3(value: &Json, key: &str, default: [f64; 3]) -> Result<[f64; 3], String> {
    let candidates = [format!("{key}_m"), format!("{key}_mm"), key.to_string()];
    for candidate in candidates {
        if let Some(items) = value.get(&candidate).and_then(Json::items) {
            let scale = if candidate.ends_with("_mm") { 0.001 } else { 1.0 };
            if items.len() != 3 {
                return Err(format!("{candidate} needs 3 numbers"));
            }
            let mut out = [0.0; 3];
            for (i, item) in items.iter().enumerate() {
                out[i] = item
                    .num()
                    .ok_or_else(|| format!("{candidate}[{i}] not a number"))?
                    * scale;
            }
            return Ok(out);
        }
    }
    Ok(default)
}

/// One CFD sweep state: four channel angles in degrees plus fit flags.
/// Compact number formatting for state labels: `15` not `15.0`.
pub fn fmt_g(v: f64) -> String {
    if (v - v.round()).abs() < 1e-9 {
        format!("{}", v.round() as i64)
    } else {
        format!("{v}")
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct State {
    pub label: String,
    pub angles: [f64; 4],
    pub fit: bool,
    pub cfd: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Surfaces {
    pub groups: Vec<Surface>,
    pub channels: usize,
}

impl Surfaces {
    pub fn defaults() -> Self {
        Self {
            groups: vec![Surface {
                name: "fin".to_string(),
                kind: Kind::Fin,
                count: 4,
                hinge_m: [0.8, 0.038, 0.0],
                span_axis: [0.0, 1.0, 0.0],
                deflection_range_deg: [-15.0, 15.0],
                chord_m: 0.075,
                span_m: 0.10,
                thickness_m: 0.004,
                movable: true,
                first_channel: 0,
            }],
            channels: 4,
        }
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let raw = fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Self::from_json(&json::parse(&raw)?)
    }

    pub fn from_json(doc: &Json) -> Result<Self, String> {
        let items = doc
            .get("surfaces")
            .and_then(Json::items)
            .ok_or("surfaces config needs a 'surfaces' array")?;
        if items.is_empty() {
            return Err("surfaces config has no surface groups".to_string());
        }
        let mut groups = Vec::new();
        let mut channel = 0usize;
        for item in items {
            let surface = Surface::from_json(item, channel)?;
            if surface.movable {
                channel += surface.count;
            }
            if channel > 4 {
                return Err(format!(
                    "surface '{}' exceeds the 4-channel CFD limit; split the sweep",
                    surface.name
                ));
            }
            groups.push(surface);
        }
        Ok(Self {
            groups,
            channels: channel,
        })
    }

    pub fn as_json(&self) -> Json {
        Json::Obj(vec![
            (
                "surfaces".to_string(),
                Json::Arr(self.groups.iter().map(Surface::as_json).collect()),
            ),
            ("channels".to_string(), Json::Num(self.channels as f64)),
        ])
    }

    /// Generate the CFD sweep: neutral, modal ± states and two sub-voxel
    /// validation rows for the four-channel X-mix.
    pub fn states(&self) -> Vec<State> {
        let mut states = vec![State {
            label: "neutral".to_string(),
            angles: [0.0; 4],
            fit: true,
            cfd: true,
        }];
        let mut seen = std::collections::HashSet::new();
        seen.insert("neutral".to_string());
        {
            let mut push = |label: String, angles: [f64; 4], fit: bool, cfd: bool| {
                if seen.insert(label.clone()) {
                    states.push(State { label, angles, fit, cfd });
                }
            };
            for group in &self.groups {
                if !group.movable {
                    continue;
                }
                let deg = group.max_deflection();
                let label = |base: &str| -> String {
                    if group.name == "fin" {
                        base.to_string()
                    } else {
                        format!("{}_{}", group.name, base)
                    }
                };
                let angle_label = |base: &str, value: f64| -> String {
                    label(&format!("{base}{}", fmt_g(value.abs())))
                };
                if group.count == 4 {
                    let c = group.first_channel;
                    let set = |a: f64, b: f64, d: f64, angles: &mut [f64; 4]| {
                        angles[c] = a * d;
                        angles[c + 1] = b * d;
                        angles[c + 2] = -a * d;
                        angles[c + 3] = -b * d;
                    };
                    let mut angles = [0.0; 4];
                    set(1.0, 0.0, deg, &mut angles);
                    push(angle_label("pitch_p", deg), angles, true, true);
                    let mut angles = [0.0; 4];
                    set(-1.0, 0.0, deg, &mut angles);
                    push(angle_label("pitch_n", deg), angles, true, true);
                    let mut angles = [0.0; 4];
                    set(0.0, 1.0, deg, &mut angles);
                    push(angle_label("yaw_p", deg), angles, true, true);
                    let mut angles = [0.0; 4];
                    set(0.0, -1.0, deg, &mut angles);
                    push(angle_label("yaw_n", deg), angles, true, true);
                    let mut angles = [0.0; 4];
                    set(1.0, 1.0, deg, &mut angles);
                    push(angle_label("roll_p", deg), angles, true, true);
                    let mut angles = [0.0; 4];
                    set(-1.0, -1.0, deg, &mut angles);
                    push(angle_label("roll_n", deg), angles, true, true);
                    let mut angles = [0.0; 4];
                    set(1.0, -1.0, deg, &mut angles);
                    push(angle_label("xmix_p", deg), angles, true, true);
                    for fine in [4.0_f64, 8.0].into_iter().filter(|v| *v <= deg) {
                        let mut angles = [0.0; 4];
                        set(1.0, -1.0, fine, &mut angles);
                        push(label(&format!("xmix_p{}", fmt_g(fine))), angles, false, true);
                    }
                } else {
                    for channel in group.first_channel..group.first_channel + group.count {
                        let mut plus = [0.0; 4];
                        plus[channel] = deg;
                        push(angle_label(&format!("ch{channel}_p"), deg), plus, true, true);
                        let mut minus = [0.0; 4];
                        minus[channel] = -deg;
                        push(angle_label(&format!("ch{channel}_n"), deg), minus, true, true);
                    }
                }
            }
        }
        states
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_surfaces_produce_expected_states() {
        let surfaces = Surfaces::defaults();
        let states = surfaces.states();
        assert_eq!(surfaces.channels, 4);
        assert_eq!(states[0].label, "neutral");
        let pitch = states.iter().find(|s| s.label == "pitch_p15").unwrap();
        assert_eq!(pitch.angles, [15.0, 0.0, -15.0, 0.0]);
        let yaw = states.iter().find(|s| s.label == "yaw_p15").unwrap();
        assert_eq!(yaw.angles, [0.0, 15.0, 0.0, -15.0]);
        assert!(states.iter().any(|s| s.label == "xmix_p4" && !s.fit));
    }

    #[test]
    fn parses_fins_and_canards_with_attachment_points() {
        let doc = json::parse(
            r#"{"surfaces":[
                {"name":"fin","kind":"fin","count":2,
                 "attachment_mm":[800,38,0],"max_deflection_deg":12,
                 "chord_mm":75,"span_mm":100},
                {"name":"canard","kind":"canard","count":2,
                 "attachment_m":[0.15,0.033,0.0],"span_axis":[0,1,0],
                 "deflection_range_deg":[-10,10]}]}"#,
        )
        .unwrap();
        let surfaces = Surfaces::from_json(&doc).unwrap();
        assert_eq!(surfaces.channels, 4);
        assert_eq!(surfaces.groups[0].hinge_m, [0.8, 0.038, 0.0]);
        assert_eq!(surfaces.groups[1].name, "canard");
        assert!(surfaces.states().iter().any(|s| s.label == "canard_ch3_p10"));
    }

    #[test]
    fn movable_flags_control_channels_and_states() {
        let doc = json::parse(
            r#"{"surfaces":[
                {"name":"fixed","kind":"fin","count":4,"movable":false},
                {"name":"canard","kind":"canard","count":2,
                 "attachment_m":[0.15,0.033,0]}]}"#,
        )
        .unwrap();
        let surfaces = Surfaces::from_json(&doc).unwrap();
        assert_eq!(surfaces.channels, 2);
        assert_eq!(surfaces.groups[0].first_channel, 0);
        assert_eq!(surfaces.groups[1].first_channel, 0);
        let states = surfaces.states();
        assert_eq!(states.len(), 5);
        assert!(states.iter().any(|s| s.label == "canard_ch0_p15"));
        assert!(!states.iter().any(|s| s.label.starts_with("fixed_")));
        assert!(json::write(&surfaces.as_json()).contains("\"movable\": false"));
    }

    #[test]
    fn fixed_only_surfaces_have_neutral_state() {
        let doc = json::parse(
            r#"{"surfaces":[{"name":"fin","kind":"fin","count":4,
                             "movable":false}]}"#,
        )
        .unwrap();
        let surfaces = Surfaces::from_json(&doc).unwrap();
        assert_eq!(surfaces.channels, 0);
        assert_eq!(surfaces.states().len(), 1);
    }

    #[test]
    fn rejects_more_than_four_channels() {
        let doc = json::parse(
            r#"{"surfaces":[
                {"name":"fin","kind":"fin","count":4},
                {"name":"canard","kind":"canard","count":2}]}"#,
        )
        .unwrap();
        assert!(Surfaces::from_json(&doc).is_err());
    }
}

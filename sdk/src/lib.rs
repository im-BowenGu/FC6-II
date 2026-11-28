//! FC6-II rocket profile SDK.
//!
//! Creation and verification live in the same tool. `create` turns an STL mesh
//! plus a movable-surface description into a full profile and drives the
//! simulator's CFD sweep; `validate`, `predict` and `solve` tune the compact
//! text data; `simulate` closes the loop around the real C guidance core.
//! No STLs are versioned, no raw upstream C is edited, no external crates.

pub mod create;
pub mod ffi;
pub mod json;
pub mod ork;
pub mod simulate;
pub mod stl;
pub mod surfaces;

pub use create::{create, import_motion, Created, Options as CreateOptions};
pub use simulate::{
    events_jsonl, simulate, telemetry_csv, write_outputs, Event, Options as SimOptions,
    SimFrame, Simulation,
};
pub use stl::Mesh;
pub use surfaces::{Kind, State, Surface, Surfaces};

use std::fs;
use std::path::Path;

fn need_num(j: &json::Json, key: &str) -> Result<f64, String> {
    j.get(key)
        .and_then(json::Json::num)
        .ok_or_else(|| format!("missing numeric field '{key}'"))
}

fn need_str<'a>(j: &'a json::Json, key: &str) -> Result<&'a str, String> {
    j.get(key)
        .and_then(json::Json::text)
        .ok_or_else(|| format!("missing string field '{key}'"))
}

/// Everything the reduced-order model needs from a rocket profile.
#[derive(Clone, Debug)]
pub struct Profile {
    pub name: String,
    pub thrust: Vec<(f64, f64)>,
    pub burn_end_s: f64,
    pub mass_full_kg: f64,
    pub mass_empty_kg: f64,
    pub area_m2: f64,
    pub target_apogee_m: f64,
    pub tolerance_m: f64,
    pub max_fin_deg: f64,
    pub cd0: f64,
    pub kd: f64,
    pub effective_cd0: f64,
    pub q_ref_pa: f64,
    /// Moment rows (Ty, Tz, Tx); columns are pitch/yaw/roll modal degrees.
    pub linear: [[f64; 3]; 3],
    pub loop_hz: u32,
    pub cd_a_m2: f64,
    pub eject_s: f64,
}

impl Profile {
    pub fn load(path: &Path) -> Result<Self, String> {
        let raw = fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let doc = json::parse(&raw)?;

        let motor = doc.get("motor").ok_or("missing 'motor'")?;
        let airframe = doc.get("airframe").ok_or("missing 'airframe'")?;
        let aero = doc.get("aero").ok_or("missing 'aero'")?;
        let guidance = doc.get("guidance").ok_or("missing 'guidance'")?;
        let recovery = doc.get("recovery").ok_or("missing 'recovery'")?;

        let thrust = motor
            .get("thrust_n")
            .and_then(json::Json::items)
            .ok_or("missing 'motor.thrust_n'")?
            .iter()
            .map(|pair| {
                let values = pair.items().ok_or("thrust sample must be [t, N]")?;
                if values.len() != 2 {
                    return Err("thrust sample must be [t, N]".to_string());
                }
                Ok((values[0].num().ok_or("bad thrust time")?, values[1].num().ok_or("bad thrust N")?))
            })
            .collect::<Result<Vec<_>, String>>()?;
        if thrust.len() < 2 {
            return Err("thrust table needs at least two samples".to_string());
        }

        let linear_doc = aero.get("linear").ok_or("missing 'aero.linear'")?;
        let mut linear = [[0.0f64; 3]; 3];
        for (row, key) in ["Ty", "Tz", "Tx"].iter().enumerate() {
            let values = linear_doc
                .get(key)
                .and_then(json::Json::items)
                .ok_or_else(|| format!("missing 'aero.linear.{key}'"))?;
            if values.len() != 3 {
                return Err(format!("aero.linear.{key} must have 3 entries"));
            }
            for (col, value) in values.iter().enumerate() {
                linear[row][col] = value.num().ok_or("bad linear coefficient")?;
            }
        }

        let burn_end_s = thrust
            .iter()
            .filter(|(_, f)| *f > 0.0)
            .map(|(t, _)| *t)
            .fold(0.0f64, f64::max);

        Ok(Self {
            name: need_str(&doc, "name")?.to_string(),
            thrust,
            burn_end_s,
            mass_full_kg: need_num(motor, "mass_full_kg")?,
            mass_empty_kg: need_num(motor, "mass_empty_kg")?,
            area_m2: need_num(airframe, "reference_area_m2")?,
            target_apogee_m: need_num(airframe, "target_apogee_m")?,
            tolerance_m: need_num(airframe, "target_tolerance_m")?,
            max_fin_deg: need_num(airframe, "max_fin_deg")?,
            cd0: need_num(aero, "cd0")?,
            kd: need_num(aero, "kd")?,
            effective_cd0: need_num(aero, "effective_cd0")?,
            q_ref_pa: need_num(aero, "q_ref_pa")?,
            linear,
            loop_hz: need_num(guidance, "loop_hz")? as u32,
            cd_a_m2: need_num(recovery, "cd_a_m2")?,
            eject_s: need_num(recovery, "eject_s")?,
        })
    }

    pub fn thrust_at(&self, t: f64) -> f64 {
        if t <= self.thrust[0].0 || t >= self.thrust[self.thrust.len() - 1].0 {
            return 0.0;
        }
        for pair in self.thrust.windows(2) {
            if t >= pair[0].0 && t <= pair[1].0 {
                let span = pair[1].0 - pair[0].0;
                if span <= 0.0 {
                    return pair[1].1;
                }
                return pair[0].1 + (pair[1].1 - pair[0].1) * (t - pair[0].0) / span;
            }
        }
        0.0
    }

    pub fn mass_at(&self, t: f64) -> f64 {
        let fraction = (t / self.burn_end_s).clamp(0.0, 1.0);
        self.mass_full_kg - (self.mass_full_kg - self.mass_empty_kg) * fraction
    }
}

/// One CFD-derived fin state. Moments are N.m at Q_REF; `dCd` is the drag add.
#[derive(Clone, Debug)]
pub struct AeroSample {
    pub label: String,
    pub fins: [f64; 4],
    pub moments: [f64; 3],
    pub cd: f64,
    pub dcd: f64,
}

#[derive(Clone, Debug)]
pub struct AeroTable {
    pub samples: Vec<AeroSample>,
}

impl AeroTable {
    pub fn load(path: &Path) -> Result<Self, String> {
        let raw = fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let mut samples = Vec::new();
        for (line_no, line) in raw.lines().enumerate() {
            let line = line.trim_end_matches('\r');
            if line.is_empty() {
                continue;
            }
            let fields: Vec<&str> = line.split(',').collect();
            if line_no == 0 && fields.first() == Some(&"label") {
                continue;
            }
            if fields.len() < 13 {
                return Err(format!("{}:{}: expected 13 columns", path.display(), line_no + 1));
            }
            let number = |index: usize| -> Result<f64, String> {
                fields[index]
                    .trim()
                    .parse::<f64>()
                    .map_err(|_| format!("{}:{}: bad number '{}'", path.display(), line_no + 1, fields[index]))
            };
            samples.push(AeroSample {
                label: fields[0].trim().to_string(),
                fins: [number(1)?, number(2)?, number(3)?, number(4)?],
                moments: [number(8)?, number(9)?, number(10)?],
                cd: number(11)?,
                dcd: number(12)?,
            });
        }
        if samples.is_empty() {
            return Err(format!("{}: no fin states", path.display()));
        }
        Ok(Self { samples })
    }

    pub fn max_dcd(&self) -> f64 {
        self.samples.iter().map(|s| s.dcd).fold(0.0f64, f64::max)
    }

    pub fn by_label(&self, label: &str) -> Option<&AeroSample> {
        self.samples.iter().find(|s| s.label == label)
    }
}

#[derive(Clone, Debug)]
pub struct Frame {
    pub t_s: f64,
    pub alt_m: f64,
    pub vv_ms: f64,
    pub q_ratio: f64,
    pub cd: f64,
    pub thrust_n: f64,
    pub mass_kg: f64,
    pub fins_deg: [f64; 4],
    pub moments_nm: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct Prediction {
    pub frames: Vec<Frame>,
    pub apogee_m: f64,
    pub duration_s: f64,
    pub fin_deg: f64,
}

/// Reduced-order 100 Hz flight with the real C aerodynamic model behind FFI.
/// `fin_deg` is the pitch-modal deflection held during boost; the solver
/// varies it to hit the profile's target apogee.
///
/// # Safety
///
/// Links against the gcc-built `libslx_c` static archive produced by the SDK
/// Makefile. The FFI calls are thread-safe because they only read constants
/// and write caller-owned buffers.
pub fn predict(profile: &Profile, _aero: &AeroTable, fin_deg: f64) -> Prediction {
    let dt: f64 = 1.0 / profile.loop_hz as f64;
    let mut t: f64 = 0.0;
    let mut alt: f64 = 0.0;
    let mut vv: f64 = 0.0;
    let mut apogee: f64 = 0.0;
    let mut frames = Vec::new();
    let propellant = profile.mass_full_kg - profile.mass_empty_kg;

    while t < 90.0 {
        let altitude_fraction: f64 = (alt / 44330.0).clamp(0.0, 0.95);
        let density = 1.225 * (1.0 - altitude_fraction).powf(4.255);
        let thrust = profile.thrust_at(t);
        let mass = profile.mass_full_kg - propellant * (t / profile.burn_end_s).clamp(0.0, 1.0);

        // Pitch-modal fins: fin0 = +d, fin2 = -d, others centred.
        let fins_f32 = [fin_deg as f32, 0.0, -fin_deg as f32, 0.0];
        let q = unsafe { ffi::slx_aero_q_ratio(vv as f32, alt as f32) } as f64;
        let mut moments_f32 = [0.0f32; 3];
        unsafe { ffi::slx_aero_predict_moments(fins_f32.as_ptr(), q as f32, moments_f32.as_mut_ptr()); }
        let d_cd = unsafe { ffi::slx_aero_predict_drag_cd(fins_f32.as_ptr()) } as f64;

        let deployed = t >= profile.eject_s;
        let cd = profile.effective_cd0 + d_cd;
        let drag_area = if deployed {
            profile.cd_a_m2
        } else {
            profile.area_m2 * cd
        };
        let drag = 0.5 * density * vv * vv * drag_area;
        // Drag always opposes motion; without the sign flip descent diverges.
        let drag_signed = if vv >= 0.0 { drag } else { -drag };
        vv += ((thrust - drag_signed) / mass - 9.80665) * dt;
        alt += vv * dt;
        t += dt;
        if t < 0.3 && alt < 0.0 {
            // Rail hold: the motor has not yet exceeded weight.
            alt = 0.0;
            vv = 0.0;
        }
        if alt > apogee {
            apogee = alt;
        }
        frames.push(Frame {
            t_s: t,
            alt_m: alt,
            vv_ms: vv,
            q_ratio: q,
            cd,
            thrust_n: thrust,
            mass_kg: mass,
            fins_deg: [fins_f32[0] as f64, fins_f32[1] as f64, fins_f32[2] as f64, fins_f32[3] as f64],
            moments_nm: [moments_f32[0] as f64, moments_f32[1] as f64, moments_f32[2] as f64],
        });
        if deployed && alt <= 0.0 && vv < 0.0 {
            break;
        }
    }

    Prediction { frames, apogee_m: apogee, duration_s: t, fin_deg }
}

/// Bisect the fin deflection until predicted apogee matches the target.
pub fn solve(profile: &Profile, aero: &AeroTable) -> Result<Prediction, String> {
    let mut lo = 0.0;
    let mut hi = profile.max_fin_deg;
    let at_zero = predict(profile, aero, lo).apogee_m;
    let at_max = predict(profile, aero, hi).apogee_m;
    if profile.target_apogee_m > at_zero || profile.target_apogee_m < at_max {
        return Err(format!(
            "target {} m outside achievable [{:.2}, {:.2}] m for {}",
            profile.target_apogee_m, at_max, at_zero, profile.name
        ));
    }
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if predict(profile, aero, mid).apogee_m > profile.target_apogee_m {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Ok(predict(profile, aero, 0.5 * (lo + hi)))
}

pub fn csv(frames: &[Frame]) -> String {
    let mut out = String::from(
        "t_s,alt_m,vv_ms,q_ratio,cd,thrust_n,mass_kg,fin0,fin1,fin2,fin3,Ty_Nm,Tz_Nm,Tx_Nm\n",
    );
    for f in frames {
        out.push_str(&format!(
            "{:.3},{:.4},{:.4},{:.6},{:.6},{:.4},{:.6},{:.3},{:.3},{:.3},{:.3},{:.8},{:.8},{:.8}\n",
            f.t_s, f.alt_m, f.vv_ms, f.q_ratio, f.cd, f.thrust_n, f.mass_kg,
            f.fins_deg[0], f.fins_deg[1], f.fins_deg[2], f.fins_deg[3],
            f.moments_nm[0], f.moments_nm[1], f.moments_nm[2]
        ));
    }
    out
}

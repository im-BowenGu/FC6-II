//! Full profile creation from an STL mesh and a movable-surface description.
//!
//! The SDK writes the avionics-side text profile and the simulator-side CFD
//! inputs, then runs the simulator's `make cfd-record` itself. The recorded
//! lookup is imported back into the avionics repo as `data/aero.csv`. Meshes
//! are local inputs and are never copied into either repo.

use crate::json::{self, Json};
use crate::stl::{self, Mesh};
use crate::surfaces::{Kind, State, Surfaces};
use crate::AeroTable;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

pub struct Options<'a> {
    pub name: &'a str,
    pub stl: Option<&'a Path>,
    /// OpenRocket design converted to local STLs by the simulator's CAD tool.
    pub ork: Option<&'a Path>,
    /// `all`, `none`, `auto` or a comma-separated list of fin set names/indices.
    pub movable_fins: &'a str,
    pub surfaces: Option<&'a Path>,
    pub units: &'a str,
    pub workspace: &'a Path,
    pub simulator: Option<&'a Path>,
    pub run_cfd: bool,
    pub force: bool,
    pub target_apogee_m: f64,
    pub tolerance_m: f64,
}

#[derive(Clone, Debug)]
pub struct Created {
    pub profile_dir: PathBuf,
    pub simulator_dir: PathBuf,
    pub states: usize,
    pub cfd_ran: bool,
    pub aero_rows: usize,
    pub note: String,
}

fn ident(name: &str) -> String {
    name.replace('-', "_")
}

fn upper(name: &str) -> String {
    ident(name).to_ascii_uppercase()
}

fn valid_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 32
        && name
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_' || c == '-')
        && name.chars().next().unwrap().is_ascii_alphanumeric()
}

fn obj_mut<'a>(doc: &'a mut Json, key: &str) -> Result<&'a mut Json, String> {
    match doc {
        Json::Obj(entries) => entries
            .iter_mut()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v)
            .ok_or_else(|| format!("missing JSON key '{key}'")),
        _ => Err("expected a JSON object".to_string()),
    }
}

fn set(doc: &mut Json, key: &str, value: Json) -> Result<(), String> {
    match doc {
        Json::Obj(entries) => {
            if let Some((_, slot)) = entries.iter_mut().find(|(k, _)| k == key) {
                *slot = value;
            } else {
                entries.push((key.to_string(), value));
            }
            Ok(())
        }
        _ => Err("expected a JSON object".to_string()),
    }
}

fn num(value: f64) -> Json {
    Json::Num(value)
}

fn vector(values: impl IntoIterator<Item = f64>) -> Json {
    Json::Arr(values.into_iter().map(num).collect())
}

fn write_text(path: &Path, text: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
    }
    fs::write(path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn default_simulator(workspace: &Path) -> PathBuf {
    workspace
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join("FC6-II-simulator")
}

/// Run the simulator's pure-stdlib CAD converter on an OpenRocket design.
fn convert_ork(
    simulator: &Path,
    ork: &Path,
    out: &Path,
    units: &str,
    movable: &str,
) -> Result<(), String> {
    let script = simulator.join("shared").join("cad").join("ork_to_stl.py");
    if !script.is_file() {
        return Err(format!(
            "CAD converter not found at {} (expected in FC6-II-simulator/shared/cad)",
            script.display()
        ));
    }
    let python = std::env::var("PYTHON").unwrap_or_else(|_| "python3".to_string());
    let output = Command::new(&python)
        .arg(&script)
        .arg("--ork")
        .arg(ork)
        .arg("--out")
        .arg(out)
        .arg("--units")
        .arg(units)
        .arg("--movable-fins")
        .arg(movable)
        .current_dir(simulator)
        .output()
        .map_err(|e| format!("cannot run {python} CAD converter: {e}"))?;
    if !output.status.success() {
        return Err(format!(
            ".ork conversion failed ({}):\n{}{}",
            python,
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        ));
    }
    println!("{}", String::from_utf8_lossy(&output.stdout).trim_end());
    Ok(())
}

/// Create or refresh a complete profile and its CFD inputs.
pub fn create(options: &Options<'_>) -> Result<Created, String> {
    let name = options.name;
    if !valid_name(name) {
        return Err(format!(
            "invalid rocket name '{name}': use lowercase letters, digits, '_' or '-', starting with a letter or digit"
        ));
    }
    if options.target_apogee_m <= 0.0 || options.tolerance_m <= 0.0 {
        return Err("target apogee and tolerance must be positive".to_string());
    }
    let profile_dir = options.workspace.join("rockets").join(name);
    let simulator_dir = options
        .simulator
        .map(Path::to_path_buf)
        .unwrap_or_else(|| default_simulator(options.workspace));
    if profile_dir.exists() && !options.force {
        return Err(format!(
            "{} already exists; pass FORCE=1 to refresh generated files",
            profile_dir.display()
        ));
    }
    if !simulator_dir.is_dir() {
        return Err(format!(
            "simulator repo not found at {} (pass SIMULATOR=/path/to/FC6-II-simulator)",
            simulator_dir.display()
        ));
    }

    if options.ork.is_some() && options.stl.is_some() {
        return Err("use --ork or --stl, not both".to_string());
    }
    if options.ork.is_none() && options.movable_fins != "auto" {
        return Err("--movable-fins requires --ork".to_string());
    }

    // An .ork design is converted once into local CAD inputs inside the
    // simulator profile. Only compact text (components.json) is usable for
    // versioning; the STL files stay unversioned local artefacts.
    let cad_dir = simulator_dir.join("rockets").join(name).join("cad");
    let ork_info = match options.ork {
        Some(ork) => {
            convert_ork(&simulator_dir, ork, &cad_dir, options.units, options.movable_fins)?;
            let raw = fs::read_to_string(cad_dir.join("components.json"))
                .map_err(|e| format!("cannot read converted CAD manifest: {e}"))?;
            Some(json::parse(&raw)?)
        }
        None => None,
    };

    let mesh_path = match options.stl {
        Some(path) => Some(path.to_path_buf()),
        None if ork_info.is_some() => Some(cad_dir.join("body.stl")),
        None => None,
    };
    let mesh = match mesh_path {
        Some(path) => Some(stl::read(&path, options.units)?),
        None => None,
    };
    let surfaces = match options.surfaces {
        Some(path) => Surfaces::load(path)?,
        None => match &ork_info {
            Some(doc) => {
                let surfaces = doc
                    .get("surfaces")
                    .ok_or("converted CAD manifest has no 'surfaces'")?;
                Surfaces::from_json(surfaces)?
            }
            None => Surfaces::defaults(),
        },
    };
    let states = surfaces.states();
    if states.len() < 4 && surfaces.channels > 0 {
        return Err("surface configuration produced fewer than 4 CFD states".to_string());
    }

    write_profile(
        options,
        &profile_dir,
        mesh.as_ref(),
        &surfaces,
        &states,
        ork_info.as_ref(),
    )?;
    write_simulator(
        options,
        &simulator_dir,
        mesh.as_ref(),
        &surfaces,
        &states,
    )?;

    let mut cfd_ran = false;
    let mut note = if surfaces.channels == 0 {
        "no movable fins selected; neutral-only aero table (no CFD sweep needed)".to_string()
    } else {
        "CFD sweep skipped (--no-cfd); run it before using this profile".to_string()
    };
    if options.run_cfd && surfaces.channels > 0 {
        run_cfd(&simulator_dir, name)?;
        cfd_ran = true;
        let motion = simulator_dir
            .join("rockets")
            .join(name)
            .join("build")
            .join("cfd")
            .join("motion.json");
        let rows = import_motion(&motion, &profile_dir)?;
        note = format!("CFD sweep recorded and {rows} states imported into aero.csv");
        return Ok(Created {
            profile_dir,
            simulator_dir,
            states: states.len(),
            cfd_ran,
            aero_rows: rows,
            note,
        });
    }

    Ok(Created {
        profile_dir,
        simulator_dir,
        states: states.len(),
        cfd_ran,
        aero_rows: states.len(),
        note,
    })
}

fn seed_calibration() -> (f64, f64, [f64; 3], [f64; 3], [f64; 3]) {
    (
        1.01068,
        0.8438748125,
        [0.00972336, 0.00005037, -0.00066089],
        [0.00047788, 0.00943619, -0.00041821],
        [0.00007647, 0.00003353, -0.0037601],
    )
}

fn write_profile(
    options: &Options<'_>,
    dir: &Path,
    mesh: Option<&Mesh>,
    surfaces: &Surfaces,
    states: &[State],
    ork: Option<&Json>,
) -> Result<(), String> {
    let name = options.name;
    let id = ident(name);
    let (cd0, kd, ty, tz, tx) = seed_calibration();
    let motor_info = ork.and_then(|doc| doc.get("motor"));
    let text = |key: &str| -> Option<String> {
        motor_info
            .and_then(|m| m.get(key))
            .and_then(Json::text)
            .map(str::to_string)
    };
    let motor_num = |key: &str, default: f64| -> f64 {
        motor_info
            .and_then(|m| m.get(key))
            .and_then(Json::num)
            .unwrap_or(default)
    };
    let source = ork
        .and_then(|doc| doc.get("rocket"))
        .and_then(Json::text)
        .map(str::to_string)
        .or_else(|| mesh.map(|m| m.name.clone()))
        .unwrap_or_else(|| "defaults".to_string());
    let body_diameter = mesh
        .map(|m| {
            let cross = m.extent_m[1].min(m.extent_m[2]);
            if cross > 0.001 {
                cross
            } else {
                0.076
            }
        })
        .unwrap_or_else(|| {
            surfaces
                .groups
                .first()
                .map(|s| 2.0 * (s.hinge_m[1].hypot(s.hinge_m[2])))
                .filter(|v| *v > 0.001)
                .unwrap_or(0.076)
        });
    let max_deflection = surfaces
        .groups
        .iter()
        .filter(|s| s.movable)
        .map(|s| s.max_deflection())
        .fold(0.0f64, f64::max);

    let profile = Json::Obj(vec![
        ("name".to_string(), Json::Str(name.to_string())),
        (
            "description".to_string(),
            Json::Str(format!(
                "Created by rocket-profile from {source}; fill in thrust and mass before flying"
            )),
        ),
        (
            "motor".to_string(),
            Json::Obj(vec![
                (
                    "name".to_string(),
                    Json::Str(text("designation").unwrap_or_else(|| "FILL IN".to_string())),
                ),
                ("diameter_mm".to_string(), num(motor_num("diameter_mm", 24.0))),
                ("impulse_ns".to_string(), num(0.0)),
                ("propellant_g".to_string(), num(0.0)),
                ("delay_s".to_string(), num(motor_num("delay_s", 0.0))),
                ("digest".to_string(), Json::Str(text("digest").unwrap_or_default())),
                (
                    "thrust_n".to_string(),
                    Json::Arr(vec![vector([0.0, 0.0]), vector([0.1, 0.0])]),
                ),
                ("mass_full_kg".to_string(), num(0.0)),
                ("mass_empty_kg".to_string(), num(0.0)),
            ]),
        ),
        (
            "airframe".to_string(),
            Json::Obj(vec![
                ("body_diameter_m".to_string(), num(body_diameter)),
                (
                    "reference_area_m2".to_string(),
                    num(std::f64::consts::PI * (body_diameter / 2.0).powi(2)),
                ),
                (
                    "target_apogee_m".to_string(),
                    num(options.target_apogee_m),
                ),
                ("target_tolerance_m".to_string(), num(options.tolerance_m)),
                ("max_fin_deg".to_string(), num(max_deflection)),
                ("duration_min_s".to_string(), num(34.0)),
                ("duration_max_s".to_string(), num(37.0)),
            ]),
        ),
        (
            "aero".to_string(),
            Json::Obj(vec![
                ("q_ref_pa".to_string(), num(414.05)),
                ("rho_ref_kgm3".to_string(), num(1.225)),
                ("cd0".to_string(), num(cd0)),
                ("kd".to_string(), num(kd)),
                (
                    "linear".to_string(),
                    Json::Obj(vec![
                        ("Ty".to_string(), vector(ty)),
                        ("Tz".to_string(), vector(tz)),
                        ("Tx".to_string(), vector(tx)),
                    ]),
                ),
                ("samples".to_string(), Json::Str("aero.csv".to_string())),
                (
                    "source".to_string(),
                    Json::Str("template seed; replace with recorded CFD sweep".to_string()),
                ),
                ("effective_cd0".to_string(), num(cd0)),
            ]),
        ),
        (
            "guidance".to_string(),
            Json::Obj(vec![
                ("loop_hz".to_string(), num(100.0)),
                ("boost_tilt_deg".to_string(), num(1.9)),
                ("k_alt".to_string(), num(0.01)),
                ("k_apogee".to_string(), num(0.2)),
                ("apogee_drag_g".to_string(), num(1.55)),
                ("max_tilt_deg".to_string(), num(4.0)),
                ("no_radio".to_string(), Json::Bool(true)),
                ("no_gps".to_string(), Json::Bool(true)),
                ("no_pyro".to_string(), Json::Bool(true)),
                ("no_ground_control".to_string(), Json::Bool(true)),
            ]),
        ),
        (
            "c_backend".to_string(),
            Json::Obj(vec![
                ("core".to_string(), Json::Str(id.clone())),
                ("include".to_string(), Json::Str("../include".to_string())),
                (
                    "sources".to_string(),
                    Json::Arr(vec![Json::Str(format!("../src/{id}_profile.c"))]),
                ),
            ]),
        ),
        (
            "recovery".to_string(),
            Json::Obj(vec![
                ("type".to_string(), Json::Str("parachute".to_string())),
                ("cd_a_m2".to_string(), num(0.15)),
                ("eject_s".to_string(), num(6.62)),
            ]),
        ),
        (
            "geometry".to_string(),
            mesh.map(stl::as_json).unwrap_or(Json::Null),
        ),
        ("surfaces".to_string(), surfaces.as_json()),
        (
            "notes".to_string(),
            Json::Str(
                "Autonomous onboard guidance only: IMU/baro + preprogrammed path; no radio, GNSS, pyro or ground control."
                    .to_string(),
            ),
        ),
    ]);
    write_text(
        &dir.join("data").join("profile.json"),
        &json::write(&profile),
    )?;
    write_text(
        &dir.join("data").join("aero.csv"),
        &template_aero(states, cd0, kd, ty, tz, tx),
    )?;

    write_text(
        &dir.join("include").join(format!("{id}_profile.h")),
        &header_text(name),
    )?;
    write_text(
        &dir.join("src").join(format!("{id}_profile.c")),
        &source_text(name),
    )?;
    write_text(
        &dir.join("tests").join(format!("test_{id}_profile.c")),
        &test_text(name),
    )?;
    write_text(&dir.join("profile.mk"), &profile_mk(name))?;
    write_text(&dir.join("Makefile"), &rocket_makefile())?;
    write_text(&dir.join("README.md"), &rocket_readme(name, surfaces))?;
    write_text(&dir.join("data").join("README.md"), &data_readme())?;
    write_text(&dir.join("model.yaml"), &model_yaml(name, options))?;
    write_text(
        &dir.join("ci").join("run-local.sh"),
        &"#!/bin/sh\nset -eu\ncd \"$(CDPATH= cd -- \"$(dirname -- \"$0\")/../../..\" && pwd)\"\nmake -C \"rockets/@@NAME@@\" ci\n".replace("@@NAME@@", name),
    )?;
    Ok(())
}

fn template_aero(
    states: &[State],
    cd0: f64,
    kd: f64,
    ty: [f64; 3],
    tz: [f64; 3],
    tx: [f64; 3],
) -> String {
    let mut out = String::from(
        "label,fin0_deg,fin1_deg,fin2_deg,fin3_deg,pitch_deg,yaw_deg,roll_deg,Ty_Nm,Tz_Nm,Tx_Nm,Cd,dCd\n",
    );
    for state in states {
        let pitch = (state.angles[0] - state.angles[2]) / 2.0;
        let yaw = (state.angles[1] - state.angles[3]) / 2.0;
        let roll = state.angles.iter().sum::<f64>() / 4.0;
        let modal = [pitch, yaw, roll];
        let dot = |coeff: [f64; 3]| -> f64 {
            coeff
                .iter()
                .zip(modal.iter())
                .map(|(a, b)| a * b)
                .sum()
        };
        let sin2: f64 = state
            .angles
            .iter()
            .map(|d| (d.to_radians().sin()).powi(2))
            .sum::<f64>()
            / 15.0_f64.to_radians().sin().powi(2);
        let dcd = kd * sin2;
        out.push_str(&format!(
            "{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.8},{:.8},{:.8},{:.8},{:.8}\n",
            state.label,
            state.angles[0],
            state.angles[1],
            state.angles[2],
            state.angles[3],
            pitch,
            yaw,
            roll,
            dot(ty),
            dot(tz),
            dot(tx),
            cd0 + dcd,
            dcd
        ));
    }
    out
}

fn header_text(name: &str) -> String {
    let id = ident(name);
    let upper = upper(name);
    format!(
        r#"// Generated by `rocket-profile create`. Hardware-independent profile
// for {name}; flight code may include it but the SDK never edits upstream C.
#ifndef {upper}_PROFILE_H
#define {upper}_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

#define {upper}_LOOP_HZ 100U
#define {upper}_DT (1.0f / (float){upper}_LOOP_HZ)
#define {upper}_MAX_FIN_DEG 15.0f
#define {upper}_RAIL_CLEARANCE_MS 300U
#define {upper}_ARM_THRESHOLD_G 2.0f
#define {upper}_MAX_TILT_DEG 4.0f

typedef enum {{
    {id}_STATE_BOOT = 0,
    {id}_STATE_ARMED = 1,
    {id}_STATE_READY = 2,
    {id}_STATE_LAUNCH = 3,
    {id}_STATE_GUIDED = 4,
    {id}_STATE_DESCENT = 5,
    {id}_STATE_LANDED = 6,
    {id}_STATE_FAULT = 7
}} {id}_state_t;

typedef struct {{
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
}} {id}_imu_t;

typedef struct {{
    {id}_state_t state;
    uint32_t launch_ms;
    uint32_t land_ms;
    float sea_level_pa;
    float smoothed_alt;
    float peak_alt;
    float pitch_deg;
    float roll_deg;
    float fins_deg[4];
    float vv_est;
    float vv_prev;
    uint8_t sensor_faults;
}} {id}_guidance_t;

void {id}_guidance_init({id}_guidance_t *g);
void {id}_guidance_enter_armed({id}_guidance_t *g);
{id}_state_t {id}_guidance_tick({id}_guidance_t *g, uint32_t now_ms,
                                 bool arm_closed, float pressure_pa,
                                 {id}_imu_t imu);
void {id}_mix(float pitch_cmd, float roll_cmd, float yaw_damp, float out[4]);
float {id}_scheduled_tilt_deg(float t);
const char *{id}_state_name({id}_state_t state);

#endif /* {upper}_PROFILE_H */
"#
    )
}

fn source_text(name: &str) -> String {
    let id = ident(name);
    format!(
        r#"// Generated by `rocket-profile create`. Pure C99, no hardware headers.
// Replace the placeholder gains after tuning with `rocket-profile solve`.
#include "{id}_profile.h"

#include <math.h>
#include <string.h>

#ifndef {upper}_PI
#define {upper}_PI 3.14159265358979323846f
#endif

static float clampf(float v, float lo, float hi)
{{
    return v < lo ? lo : (v > hi ? hi : v);
}}

static float altitude_from_pressure(float p_pa, float sea_pa)
{{
    float ratio = p_pa / (sea_pa > 1.0f ? sea_pa : 101325.0f);
    if (ratio <= 0.0f) {{ ratio = 0.001f; }}
    return 44330.0f * (1.0f - powf(ratio, 1.0f / 5.255f));
}}

void {id}_guidance_init({id}_guidance_t *g)
{{
    if (g == NULL) {{ return; }}
    memset(g, 0, sizeof(*g));
    g->state = {id}_STATE_BOOT;
    g->sea_level_pa = 101325.0f;
}}

void {id}_guidance_enter_armed({id}_guidance_t *g)
{{
    if (g != NULL && g->state == {id}_STATE_BOOT) {{ g->state = {id}_STATE_ARMED; }}
}}

float {id}_scheduled_tilt_deg(float t)
{{
    return (t >= 0.30f && t < 2.20f) ? 1.9f : 0.0f;
}}

void {id}_mix(float pitch_cmd, float roll_cmd, float yaw_damp, float out[4])
{{
    if (out == NULL) {{ return; }}
    out[0] = clampf(pitch_cmd + roll_cmd, -{upper}_MAX_FIN_DEG, {upper}_MAX_FIN_DEG);
    out[1] = clampf(yaw_damp - roll_cmd, -{upper}_MAX_FIN_DEG, {upper}_MAX_FIN_DEG);
    out[2] = clampf(-pitch_cmd + roll_cmd, -{upper}_MAX_FIN_DEG, {upper}_MAX_FIN_DEG);
    out[3] = clampf(-yaw_damp - roll_cmd, -{upper}_MAX_FIN_DEG, {upper}_MAX_FIN_DEG);
}}

const char *{id}_state_name({id}_state_t state)
{{
    switch (state) {{
    case {id}_STATE_BOOT: return "BOOT";
    case {id}_STATE_ARMED: return "ARMED";
    case {id}_STATE_READY: return "READY";
    case {id}_STATE_LAUNCH: return "LAUNCH";
    case {id}_STATE_GUIDED: return "GUIDED";
    case {id}_STATE_DESCENT: return "DESCENT";
    case {id}_STATE_LANDED: return "LANDED";
    case {id}_STATE_FAULT: return "FAULT";
    default: return "UNKNOWN";
    }}
}}

{id}_state_t {id}_guidance_tick({id}_guidance_t *g, uint32_t now_ms,
                                 bool arm_closed, float pressure_pa,
                                 {id}_imu_t imu)
{{
    if (g == NULL) {{ return {id}_STATE_FAULT; }}
    float alt = altitude_from_pressure(pressure_pa, g->sea_level_pa);
    g->smoothed_alt += 0.20f * (alt - g->smoothed_alt);
    float accel_g = sqrtf(imu.ax_g * imu.ax_g + imu.ay_g * imu.ay_g +
                          imu.az_g * imu.az_g);
    if (imu.az_g > 0.5f) {{
        float accel_pitch = atan2f(-imu.ax_g, imu.az_g) * 180.0f / {upper}_PI;
        float accel_roll = atan2f(imu.ay_g, imu.az_g) * 180.0f / {upper}_PI;
        g->pitch_deg = 0.97f * (g->pitch_deg + imu.gx_dps * {upper}_DT) + 0.03f * accel_pitch;
        g->roll_deg = 0.97f * (g->roll_deg + imu.gy_dps * {upper}_DT) + 0.03f * accel_roll;
    }} else {{
        g->pitch_deg += imu.gx_dps * {upper}_DT;
        g->roll_deg += imu.gy_dps * {upper}_DT;
    }}

    switch (g->state) {{
    case {id}_STATE_ARMED:
        if (arm_closed) {{
            memset(g->fins_deg, 0, sizeof(g->fins_deg));
            g->smoothed_alt = 0.0f;
            g->state = {id}_STATE_READY;
        }}
        break;
    case {id}_STATE_READY:
        if (!arm_closed) {{
            g->state = {id}_STATE_ARMED;
        }} else if (accel_g > {upper}_ARM_THRESHOLD_G) {{
            g->launch_ms = now_ms;
            g->peak_alt = g->smoothed_alt;
            g->state = {id}_STATE_LAUNCH;
        }}
        break;
    case {id}_STATE_LAUNCH:
        if ((uint32_t)(now_ms - g->launch_ms) > {upper}_RAIL_CLEARANCE_MS) {{
            g->state = {id}_STATE_GUIDED;
        }}
        break;
    case {id}_STATE_GUIDED: {{
        float t = (float)(uint32_t)(now_ms - g->launch_ms) / 1000.0f;
        g->vv_est = 0.95f * g->vv_est +
                    0.05f * (g->smoothed_alt - g->vv_prev) / {upper}_DT;
        g->vv_prev = g->smoothed_alt;
        float target = {id}_scheduled_tilt_deg(t) +
                       0.08f * clampf(g->smoothed_alt - 2.0f * g->vv_est, -4.0f, 4.0f);
        target = clampf(target, 0.0f, {upper}_MAX_TILT_DEG);
        float pitch_cmd = clampf(2.0f * (target - g->pitch_deg) - 0.35f * imu.gx_dps,
                                 -{upper}_MAX_FIN_DEG, {upper}_MAX_FIN_DEG);
        float yaw_damp = clampf(0.25f * imu.gz_dps, -{upper}_MAX_FIN_DEG, {upper}_MAX_FIN_DEG);
        {id}_mix(pitch_cmd, 0.0f, yaw_damp, g->fins_deg);
        if (g->smoothed_alt > g->peak_alt) {{ g->peak_alt = g->smoothed_alt; }}
        if (g->smoothed_alt < g->peak_alt - 3.0f) {{
            memset(g->fins_deg, 0, sizeof(g->fins_deg));
            g->state = {id}_STATE_DESCENT;
        }}
        break;
    }}
    case {id}_STATE_DESCENT:
        if (accel_g < 0.3f) {{
            if (g->land_ms == 0U) {{ g->land_ms = now_ms; }}
            else if ((uint32_t)(now_ms - g->land_ms) > 2000U) {{ g->state = {id}_STATE_LANDED; }}
        }} else {{
            g->land_ms = 0U;
        }}
        break;
    default:
        break;
    }}
    return g->state;
}}
"#,
        upper = upper(name)
    )
}

fn test_text(name: &str) -> String {
    let id = ident(name);
    format!(
        r#"#include "{id}_profile.h"
#include <math.h>
#include <stdio.h>

int main(void)
{{
    {id}_guidance_t g;
    {id}_guidance_init(&g);
    if (g.state != {id}_STATE_BOOT) {{ return 1; }}
    {id}_guidance_enter_armed(&g);
    if (g.state != {id}_STATE_ARMED) {{ return 2; }}
    {id}_imu_t imu = {{0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f}};
    if ({id}_guidance_tick(&g, 0U, true, 101325.0f, imu) != {id}_STATE_READY) {{ return 3; }}
    float fins[4];
    {id}_mix(2.0f, 0.0f, 0.0f, fins);
    if (fabsf(fins[0] - 2.0f) > 1e-6f || fabsf(fins[2] + 2.0f) > 1e-6f) {{ return 4; }}
    printf("{id} profile OK\n");
    return 0;
}}
"#
    )
}

fn profile_mk(name: &str) -> String {
    format!(
        "# Generated by rocket-profile. Included only when ROCKET={name}.\n\
         ROCKET_PROFILE_DIR = $(TOPDIR)/../rockets/{name}\n\
         ROCKET_PROFILE_VPATH = $(ROCKET_PROFILE_DIR)/src:$(ROCKET_PROFILE_DIR)/include\n\
         ROCKET_PROFILE_CFLAGS = -I$(ROCKET_PROFILE_DIR)/include\n"
    )
}

fn rocket_makefile() -> &'static str {
    "CC ?= gcc\nCFLAGS ?= -std=c99 -O2 -Wall -Wextra -Werror\nCPPFLAGS += -Iinclude\n\
     ID ?=\n\n\
     .PHONY: all test ci clean\n\
     all: test\n\
     test ci:\n\
     \t$(CC) $(CFLAGS) $(CPPFLAGS) tests/test_*_profile.c src/*_profile.c -lm -o build-test\n\
     \t./build-test\n\n\
     clean:\n\
     \trm -f build-test\n"
}

fn rocket_readme(name: &str, surfaces: &Surfaces) -> String {
    let mut out = format!(
        "# {name} flight profile\n\nGenerated by `rocket-profile create`. The SDK owns creation,\n\
         tuning and verification; there is no HIL bench to maintain.\n\n\
         | Path | Purpose |\n|---|---|\n\
         | `data/profile.json` | motor, airframe, guidance rails, fitted aero coefficients |\n\
         | `data/aero.csv` | fin-state lookup imported from the CFD sweep |\n\
         | `include/`, `src/` | parameterised C99 guidance core (gcc-built, no upstream edits) |\n\
         | `tests/` | host C tests |\n\
         | `model.yaml` | systems-engineering manifest |\n\n\
         ## Movable surfaces\n\n"
    );
    for surface in &surfaces.groups {
        out.push_str(&format!(
            "* `{}`: {} x {}, first hinge at {:?} m, span axis {:?}, deflection {:?} deg, chord {:.3} m, span {:.3} m.\n",
            surface.name,
            surface.count,
            match surface.kind {
                Kind::Fin => "fins",
                Kind::Canard => "canards",
            },
            surface.hinge_m,
            surface.span_axis,
            surface.deflection_range_deg,
            surface.chord_m,
            surface.span_m
        ));
    }
    out.push_str(
        "\nThe mesh is a local, unversioned input. Only these numbers are committed.\n\n\
         ## Verify\n\n```sh\nmake -C rockets/NAME ci\nmake -C sdk simulate PROFILE=rockets/NAME/data/profile.json AERO=rockets/NAME/data/aero.csv\n```\n",
    );
    out.replace("NAME", name)
}

fn data_readme() -> &'static str {
    "# Profile data\n\nOnly text data is versioned: `profile.json` (manifest, fitted coefficients)\n\
     and `aero.csv` (CFD fin states). STL meshes and OpenRocket models stay local.\n"
}

fn model_yaml(name: &str, options: &Options<'_>) -> String {
    format!(
        "# Generated systems-engineering manifest for {name}.\n\
         rocket:\n\
         \x20\x20id: {name}\n\
         \x20\x20target:\n\
         \x20\x20\x20\x20apogee_m: {:.1}\n\
         \x20\x20\x20\x20apogee_tolerance_m: {:.1}\n\
         guidance:\n\
         \x20\x20onboard_only: true\n\
         \x20\x20no_radio: true\n\
         \x20\x20no_gps: true\n\
         \x20\x20no_pyro: true\n\
         \x20\x20no_ground_control: true\n\
         tooling:\n\
         \x20\x20sdk: make -C sdk create NAME={name}\n\
         \x20\x20c_f_compiler: gcc\n\
         \x20\x20simulator: ../FC6-II-simulator/rockets/{name}/\n\
         status: scaffold - fill motor thrust, mass, delay and digest before flight\n",
        options.target_apogee_m, options.tolerance_m
    )
}

fn write_simulator(
    options: &Options<'_>,
    simulator: &Path,
    mesh: Option<&Mesh>,
    surfaces: &Surfaces,
    states: &[State],
) -> Result<(), String> {
    let name = options.name;
    let root = simulator.join("rockets").join(name);
    let stl_path = if options.ork.is_some() {
        "cad/rocket.stl".to_string()
    } else {
        format!("cad/{name}.stl")
    };
    let (cd0, kd, ty, tz, tx) = seed_calibration();
    let primary = surfaces
        .groups
        .iter()
        .find(|s| s.movable)
        .or_else(|| surfaces.groups.first());
    let hinge = primary.map(|s| s.hinge_m[0]).unwrap_or(0.8);
    let body_radius = primary
        .map(|s| s.hinge_m[1].hypot(s.hinge_m[2]))
        .filter(|v| *v > 0.001)
        .or_else(|| mesh.map(|m| m.extent_m[1].min(m.extent_m[2]) / 2.0))
        .unwrap_or(0.038);
    let chord = primary.map(|s| s.chord_m).unwrap_or(0.075);
    let span = primary.map(|s| s.span_m).unwrap_or(0.10);
    let thickness = primary.map(|s| s.thickness_m).unwrap_or(0.004);
    let tail = mesh
        .map(|m| m.extent_m[0])
        .unwrap_or(0.0)
        .max(hinge + chord + 0.1)
        .max(0.92);
    let domain = tail + 0.4;
    let nx = ((domain / 0.00625).round() as usize).clamp(128, 256);
    let mut cfg = Json::Obj(vec![
        ("rocket".to_string(), Json::Str(name.to_string())),
        (
            "solver".to_string(),
            Json::Obj(vec![
                ("nx".to_string(), num(nx as f64)),
                ("ny".to_string(), num(64.0)),
                ("nz".to_string(), num(64.0)),
                ("u_lbm".to_string(), num(0.05)),
                ("tau".to_string(), num(0.53)),
                ("arch".to_string(), Json::Str("cuda".to_string())),
                ("steps".to_string(), num(600.0)),
            ]),
        ),
        (
            "geometry".to_string(),
            Json::Obj(vec![
                ("domain_x_m".to_string(), num(domain)),
                ("body_radius_m".to_string(), num(body_radius)),
                ("body_nose_m".to_string(), num(0.0)),
                ("body_tail_m".to_string(), num(tail)),
                ("fin_hinge_m".to_string(), num(hinge)),
                ("fin_chord_m".to_string(), num(chord)),
                ("fin_span_m".to_string(), num(span)),
                ("fin_thick_m".to_string(), num(thickness)),
                ("cg_m".to_string(), num(0.5 * tail)),
            ]),
        ),
        (
            "flow".to_string(),
            Json::Obj(vec![
                ("si_u_mps".to_string(), num(26.0)),
                ("si_rho_kgm3".to_string(), num(1.225)),
            ]),
        ),
        (
            "calibration".to_string(),
            Json::Obj(vec![
                ("cd0".to_string(), num(cd0)),
                ("kd".to_string(), num(kd)),
                (
                    "linear".to_string(),
                    Json::Obj(vec![
                        ("Fy_N".to_string(), vector(tz)),
                        ("Fz_N".to_string(), vector(ty)),
                        ("Tx_Nm".to_string(), vector(tx)),
                        ("Ty_Nm".to_string(), vector(ty)),
                        ("Tz_Nm".to_string(), vector(tz)),
                    ]),
                ),
            ]),
        ),
        (
            "states".to_string(),
            Json::Obj(
                states
                    .iter()
                    .map(|s| {
                        (
                            s.label.clone(),
                            Json::Obj(vec![
                                ("fin0".to_string(), num(s.angles[0])),
                                ("fin1".to_string(), num(s.angles[1])),
                                ("fin2".to_string(), num(s.angles[2])),
                                ("fin3".to_string(), num(s.angles[3])),
                                ("fit".to_string(), Json::Bool(s.fit)),
                                ("cfd".to_string(), Json::Bool(s.cfd)),
                            ]),
                        )
                    })
                    .collect(),
            ),
        ),
        (
            "paths".to_string(),
            Json::Obj(vec![
                (
                    "sim".to_string(),
                    Json::Str("../../shared/cfd/dump_lookup.py".to_string()),
                ),
                ("out".to_string(), Json::Str("build/cfd".to_string())),
                ("stl".to_string(), Json::Str(stl_path.clone())),
                (
                    "fields".to_string(),
                    Json::Str("build/cfd/fields".to_string()),
                ),
            ]),
        ),
        (
            "telemetry".to_string(),
            Json::Obj(vec![(
                "csv".to_string(),
                Json::Str("build/cfd/bridge.csv".to_string()),
            )]),
        ),
        ("surfaces".to_string(), surfaces.as_json()),
        (
            "hinge_axis".to_string(),
            Json::Str("x=0, span along +y".to_string()),
        ),
        ("units".to_string(), Json::Str("degrees".to_string())),
        (
            "simulation".to_string(),
            Json::Obj(vec![
                (
                    "domain".to_string(),
                    Json::Str("axis-aligned box around the rocket".to_string()),
                ),
                (
                    "precision".to_string(),
                    Json::Str("Taichi D3Q19/SRT LBM (CUDA, FP32)".to_string()),
                ),
                ("reference_speed_mps".to_string(), num(26.0)),
                (
                    "outputs".to_string(),
                    Json::Arr(vec![
                        Json::Str("force_N".to_string()),
                        Json::Str("torque_Nm".to_string()),
                        Json::Str("cd".to_string()),
                    ]),
                ),
                ("firmware_loop_hz".to_string(), num(100.0)),
            ]),
        ),
    ]);
    if mesh.is_some() {
        set(
            obj_mut(&mut cfg, "geometry")?,
            "mesh",
            Json::Str(format!("{stl_path} (local, unversioned)")),
        )?;
    }
    write_text(
        &root.join("config").join("cfd.json"),
        &json::write(&cfg),
    )?;

    let mut physics = match fs::read_to_string(
        simulator.join("rockets/s-lx/config/physics.json"),
    ) {
        Ok(text) => json::parse(&text)?,
        Err(_) => Json::Obj(vec![
            ("gravity".to_string(), Json::Str("0 0 0".to_string())),
            ("timestep".to_string(), num(0.01)),
        ]),
    };
    set(&mut physics, "model_name", Json::Str(name.to_string()))?;
    write_text(
        &root.join("config").join("physics.json"),
        &json::write(&physics),
    )?;

    let mut vis = match fs::read_to_string(simulator.join("rockets/s-lx/config/vis.json")) {
        Ok(text) => json::parse(&text)?,
        Err(_) => Json::Obj(Vec::new()),
    };
    set(&mut vis, "rocket_name", Json::Str(name.to_uppercase()))?;
    set(
        &mut vis,
        "title",
        Json::Str(format!("{name} CFD / telemetry")),
    )?;
    let vis_states = Json::Arr(
        states
            .iter()
            .filter(|s| s.fit)
            .map(|s| {
                Json::Obj(vec![
                    ("name".to_string(), Json::Str(s.label.clone())),
                    ("angles".to_string(), vector(s.angles)),
                ])
            })
            .collect(),
    );
    set(
        obj_mut(&mut vis, "paths")?,
        "stl",
        Json::Str(stl_path),
    )?;
    set(&mut vis, "fin_states", vis_states)?;
    if let Ok(geometry) = obj_mut(&mut vis, "geometry") {
        set(geometry, "cg_x", num(0.5 * tail))?;
        set(geometry, "hinge_x", num(hinge))?;
        set(geometry, "hinge_r", num(body_radius))?;
    }
    write_text(&root.join("config").join("vis.json"), &json::write(&vis))?;

    let mut states_yaml = format!(
        "# Generated movable-surface states for {name}.\n\
         # Angles are degrees; each state is a CFD solve of the recorded mesh.\n\
         surfaces:\n"
    );
    for surface in &surfaces.groups {
        states_yaml.push_str(&format!(
            "  - name: {}\n    kind: {}\n    count: {}\n    attachment_m: [{}, {}, {}]\n    span_axis: [{}, {}, {}]\n    deflection_range_deg: [{}, {}]\n    chord_m: {}\n    span_m: {}\n    thickness_m: {}\n    movable: {}\n",
            surface.name,
            match surface.kind {
                Kind::Fin => "fin",
                Kind::Canard => "canard",
            },
            surface.count,
            surface.hinge_m[0],
            surface.hinge_m[1],
            surface.hinge_m[2],
            surface.span_axis[0],
            surface.span_axis[1],
            surface.span_axis[2],
            surface.deflection_range_deg[0],
            surface.deflection_range_deg[1],
            surface.chord_m,
            surface.span_m,
            surface.thickness_m,
            surface.movable
        ));
    }
    states_yaml.push_str("states:\n");
    for state in states {
        states_yaml.push_str(&format!(
            "  {}: {{fin0: {}, fin1: {}, fin2: {}, fin3: {}, fit: {}, cfd: {}}}\n",
            state.label,
            fmt_num(state.angles[0]),
            fmt_num(state.angles[1]),
            fmt_num(state.angles[2]),
            fmt_num(state.angles[3]),
            state.fit,
            state.cfd
        ));
    }
    write_text(
        &root.join("cfd").join("fin_states.yaml"),
        &states_yaml,
    )?;
    let cad_readme = if options.ork.is_some() {
        format!(
            "# {name} local meshes\n\nGenerated from the OpenRocket design by\n\
             `shared/cad/ork_to_stl.py`: `body.stl`, `rocket.stl` and one\n\
             `fin_<set>_<copy>.stl` per fin, plus the compact `components.json`.\n\
             STLs are gitignored local inputs; only text manifests are versioned.\n"
        )
    } else {
        format!(
            "# {name} local meshes\n\nPlace `{name}.stl` here before running the CFD sweep.\n\
             Meshes are gitignored local inputs; only fitted numbers are versioned in FC6-II.\n"
        )
    };
    write_text(&root.join("cad").join("README.md"), &cad_readme)?;

    // New rockets need the same thin CFD wrapper as rockets/s-lx so that
    // `make cfd-record PROFILE=rockets/<name>` can find the shared recorder.
    let wrapper = "#!/usr/bin/env python3\n\
                   \"\"\"Compatibility wrapper for the shared CFD sweep recorder.\"\"\"\n\n\
                   import sys\n\
                   from pathlib import Path\n\n\
                   ROOT = Path(__file__).resolve().parents[3]\n\
                   sys.path.insert(0, str(ROOT / \"shared\"))\n\
                   sys.path.insert(0, str(ROOT))\n\n\
                   from shared.cfd.record import main\n\n\
                   if __name__ == \"__main__\":\n\
                   \tsys.exit(main())\n";
    write_text(&root.join("cfd").join("run_live_cfd.py"), wrapper)?;
    Ok(())
}

fn fmt_num(v: f64) -> String {
    if (v - v.round()).abs() < 1e-12 {
        format!("{}", v.round() as i64)
    } else {
        format!("{v}")
    }
}

fn run_cfd(simulator: &Path, name: &str) -> Result<(), String> {
    let profile = format!("rockets/{name}");
    // The simulator Makefile writes to its root `build/cfd` by default; the
    // importer reads the per-profile copy, so pin --out for this rocket.
    let cfd_args = format!("CFD_ARGS=--out {profile}/build/cfd");
    let output = Command::new("make")
        .arg("-C")
        .arg(simulator)
        .arg("cfd-record")
        .arg(format!("PROFILE={profile}"))
        .arg(cfd_args)
        .output()
        .map_err(|e| format!("cannot run make in {}: {e}", simulator.display()))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        return Err(format!(
            "CFD sweep failed (make cfd-record PROFILE={profile}):\n{}{}\n\
             Taichi/CUDA is required; rerun with --no-cfd to keep the scaffold only.",
            stdout, stderr
        ));
    }
    println!("{}", String::from_utf8_lossy(&output.stdout).trim_end());
    Ok(())
}

/// Import the recorded `motion.json` lookup into the profile's 13-column CSV
/// and refresh the manifest's fitted coefficients.
pub fn import_motion(motion: &Path, profile_dir: &Path) -> Result<usize, String> {
    let raw = fs::read_to_string(motion)
        .map_err(|e| format!("cannot read {}: {e}", motion.display()))?;
    let doc = json::parse(&raw)?;
    let samples = doc
        .get("samples")
        .and_then(Json::items)
        .ok_or("motion.json has no 'samples' array")?;
    if samples.is_empty() {
        return Err("motion.json has no samples".to_string());
    }
    let value = |sample: &Json, key: &str| -> Result<f64, String> {
        sample
            .get(key)
            .and_then(Json::num)
            .ok_or_else(|| format!("motion sample missing '{key}'"))
    };
    let mut csv = String::from(
        "label,fin0_deg,fin1_deg,fin2_deg,fin3_deg,pitch_deg,yaw_deg,roll_deg,Ty_Nm,Tz_Nm,Tx_Nm,Cd,dCd\n",
    );
    for sample in samples {
        let defs = sample
            .get("defs")
            .and_then(Json::items)
            .ok_or("motion sample missing 'defs'")?;
        if defs.len() != 4 {
            return Err("motion sample 'defs' must have 4 angles".to_string());
        }
        let angles = defs
            .iter()
            .map(|v| v.num().ok_or_else(|| "bad motion def".to_string()))
            .collect::<Result<Vec<_>, String>>()?;
        csv.push_str(&format!(
            "{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.8},{:.8},{:.8},{:.8},{:.8}\n",
            sample
                .get("name")
                .and_then(Json::text)
                .ok_or("motion sample missing 'name'")?,
            angles[0],
            angles[1],
            angles[2],
            angles[3],
            value(sample, "pitch")?,
            value(sample, "yaw")?,
            value(sample, "roll")?,
            value(sample, "Ty")?,
            value(sample, "Tz")?,
            value(sample, "Tx")?,
            value(sample, "Cd")?,
            value(sample, "dCd")?
        ));
    }
    write_text(&profile_dir.join("data").join("aero.csv"), &csv)?;
    AeroTable::load(&profile_dir.join("data").join("aero.csv"))?;

    let path = profile_dir.join("data").join("profile.json");
    let mut profile = json::parse(&fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?)?;
    let linear = doc
        .get("linear")
        .ok_or("motion.json missing fitted 'linear'")?;
    let mut aero = obj_mut(&mut profile, "aero")?;
    set(&mut aero, "cd0", num(value(&doc, "Cd0")?))?;
    set(&mut aero, "kd", num(value(&doc, "kd")?))?;
    set(&mut aero, "effective_cd0", num(value(&doc, "Cd0")?))?;
    let fitted = Json::Obj(
        ["Ty", "Tz", "Tx"]
            .iter()
            .map(|key| {
                let values = linear
                    .get(key)
                    .and_then(Json::items)
                    .ok_or_else(|| format!("motion.json linear.{key} missing"))?;
                Ok((
                    key.to_string(),
                    Json::Arr(values.iter().map(|v| num(v.num().unwrap_or(0.0))).collect()),
                ))
            })
            .collect::<Result<Vec<_>, String>>()?,
    );
    set(&mut aero, "linear", fitted)?;
    set(
        &mut aero,
        "source",
        Json::Str(format!("recorded CFD sweep: {}", motion.display())),
    )?;
    write_text(&path, &json::write(&profile))?;
    Ok(samples.len())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn valid_names() {
        assert!(valid_name("s-lx"));
        assert!(valid_name("rocket_2"));
        assert!(!valid_name("Bad"));
        assert!(!valid_name("-bad"));
        assert!(!valid_name("has space"));
    }

    #[test]
    fn imports_synthetic_motion_lookup() {
        let root = std::env::temp_dir().join("rocket-profile-import-test");
        let data = root.join("data");
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&data).unwrap();
        write_text(
            &data.join("profile.json"),
            r#"{"name":"t","motor":{"impulse_ns":1,"thrust_n":[[0,0]],"mass_full_kg":1,"mass_empty_kg":1,"diameter_mm":24,"propellant_g":1,"delay_s":0,"digest":"x"},"airframe":{"body_diameter_m":0.076,"reference_area_m2":0.0045,"target_apogee_m":229,"target_tolerance_m":5,"max_fin_deg":15,"duration_min_s":34,"duration_max_s":37},"aero":{"q_ref_pa":414.05,"rho_ref_kgm3":1.225,"cd0":0,"kd":0,"linear":{"Ty":[0,0,0],"Tz":[0,0,0],"Tx":[0,0,0]},"samples":"aero.csv","source":"seed","effective_cd0":0},"guidance":{"loop_hz":100,"boost_tilt_deg":0,"k_alt":0,"k_apogee":0,"apogee_drag_g":1.5,"max_tilt_deg":4},"recovery":{"type":"parachute","cd_a_m2":0.15,"eject_s":6.62}}"#,
        )
        .unwrap();
        let motion = root.join("motion.json");
        write_text(
            &motion,
            r#"{
              "samples": [
                {"name":"neutral","defs":[0,0,0,0],"pitch":0,"yaw":0,"roll":0,"Fx":10,"Fy":0,"Fz":0,"Tx":0,"Ty":0,"Tz":0,"Cd":1.0,"dCd":0},
                {"name":"pitch_p15","defs":[15,0,-15,0],"pitch":15,"yaw":0,"roll":0,"Fx":12,"Fy":0,"Fz":0,"Tx":0,"Ty":0.01,"Tz":0,"Cd":1.2,"dCd":0.2},
                {"name":"pitch_n15","defs":[-15,0,15,0],"pitch":-15,"yaw":0,"roll":0,"Fx":12,"Fy":0,"Fz":0,"Tx":0,"Ty":-0.01,"Tz":0,"Cd":1.2,"dCd":0.2},
                {"name":"yaw_p15","defs":[0,15,0,-15],"pitch":0,"yaw":15,"roll":0,"Fx":12,"Fy":0,"Fz":0,"Tx":0,"Ty":0,"Tz":0.01,"Cd":1.2,"dCd":0.2}
              ],
              "linear": {"Ty":[0.0007,0,0],"Tz":[0,0.0008,0],"Tx":[0,0,0.001]},
              "kd": 0.9, "Cd0": 1.05, "drag_rms": 0.01, "Q_REF": 414.05
            }"#,
        )
        .unwrap();
        let rows = import_motion(&motion, &root).unwrap();
        assert_eq!(rows, 4);
        let csv = fs::read_to_string(data.join("aero.csv")).unwrap();
        assert!(csv.contains("pitch_p15,15.000,0.000,-15.000,0.000"));
        let doc = json::parse(&fs::read_to_string(data.join("profile.json")).unwrap()).unwrap();
        let aero = doc.get("aero").unwrap();
        assert_eq!(aero.get("kd").unwrap().num().unwrap(), 0.9);
        assert_eq!(aero.get("cd0").unwrap().num().unwrap(), 1.05);
        let _ = fs::remove_dir_all(&root);
    }
}

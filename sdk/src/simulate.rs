//! Closed-loop profile simulation around the *real* C guidance core.
//!
//! This replaces the deleted HIL bench's useful part. Rust steps a small
//! 100 Hz plant (actuator lag, CFD-aero lookup, baro/IMU frames) and calls
//! `slx_guidance_tick` in-process each tick. There is no Verilator RTL, C++
//! bridge or `/dev/shm` transport: the C core is linked directly through the
//! SDK's gcc-built archive.

use crate::ffi::{self, Imu, Snapshot};
use crate::Profile;
use std::collections::VecDeque;
use std::fs;
use std::path::Path;

/// Same schema as `SLX_CSV_HEADER` in `slx_profile.h`.
pub const TELEMETRY_HEADER: &str =
    "t_ms,state,p_pa,alt_m,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,\
     pitch_deg,roll_deg,fin0,fin1,fin2,fin3,vbat_v,\
     vv_ms,pred_apo_m,ref_alt_m,ref_vv_ms,tilt_cmd_deg";

pub struct Options {
    pub max_t_s: f64,
    pub rail_tilt_deg: f64,
    pub wind_mps: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            max_t_s: 60.0,
            rail_tilt_deg: 0.0,
            wind_mps: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SimFrame {
    pub t_ms: u32,
    pub state: i32,
    pub alt_m: f32,
    pub vz_ms: f32,
    pub fins_deg: [f32; 4],
    pub row: String,
}

#[derive(Clone, Debug)]
pub struct Event {
    pub t_s: f64,
    pub kind: String,
    pub from: Option<String>,
    pub to: Option<String>,
    pub alt_m: f64,
}

#[derive(Clone, Debug)]
pub struct Simulation {
    pub profile: String,
    pub frames: Vec<SimFrame>,
    pub events: Vec<Event>,
    pub apogee_m: f64,
    pub duration_s: f64,
    pub final_state: String,
    pub landed: bool,
}

struct Plant {
    t: f64,
    alt: f64,
    vz: f64,
    vx: f64,
    vy: f64,
    pitch: f64,
    roll: f64,
    yaw: f64,
    pitch_rate: f64,
    roll_rate: f64,
    yaw_rate: f64,
    fin_act: [f64; 4],
    delayed: [f64; 4],
    latched: [f64; 4],
    pending: VecDeque<(u32, [f64; 4])>,
    pwm_tick: u32,
    aero_lp: [f64; 4],
    max_alt: f64,
    ejected: bool,
    apogee_logged: bool,
    tilt_applied: bool,
}

impl Plant {
    fn new(_tilt_deg: f64) -> Self {
        Self {
            t: 0.0,
            alt: 0.0,
            vz: 0.0,
            vx: 0.0,
            vy: 0.0,
            pitch: 0.0,
            roll: 0.0,
            yaw: 0.0,
            pitch_rate: 0.0,
            roll_rate: 0.0,
            yaw_rate: 0.0,
            fin_act: [0.0; 4],
            delayed: [0.0; 4],
            latched: [0.0; 4],
            pending: VecDeque::new(),
            pwm_tick: 0,
            aero_lp: [0.0; 4],
            max_alt: 0.0,
            ejected: false,
            apogee_logged: false,
            tilt_applied: false,
        }
    }
}

const DT: f64 = 0.01;
const G: f64 = 9.80665;
const SEA_LEVEL_PA: f64 = 101325.0;
const SERVO_TAU_S: f64 = 0.035;
const SERVO_RATE_DPS: f64 = 300.0;
const AERO_TAU_S: f64 = 0.020;
const I_PITCH: f64 = 0.038;
const I_ROLL: f64 = 0.00048;

fn pressure_at(alt: f64) -> f32 {
    let fraction = (1.0 - alt / 44330.0).max(0.05);
    (SEA_LEVEL_PA * fraction.powf(5.255)) as f32
}

fn air_density(alt: f64) -> f64 {
    let fraction = (alt / 44330.0).clamp(0.0, 0.95);
    1.225 * (1.0 - fraction).powf(4.255)
}

/// Advance the guidance core and the plant together for one flight.
pub fn simulate(profile: &Profile, options: &Options) -> Result<Simulation, String> {
    if profile.loop_hz != 100 {
        return Err(format!(
            "simulate needs a 100 Hz guidance profile, got {} Hz",
            profile.loop_hz
        ));
    }
    let dt = DT;
    let alpha_servo = dt / (SERVO_TAU_S + dt);
    let alpha_aero = dt / (AERO_TAU_S + dt);
    let mut plant = Plant::new(options.rail_tilt_deg);
    let mut guidance = unsafe {
        let mut g: ffi::Guidance = std::mem::zeroed();
        ffi::slx_guidance_init(&mut g);
        ffi::slx_guidance_set_sea_level_pressure(&mut g, SEA_LEVEL_PA as f32);
        ffi::slx_guidance_enter_armed(&mut g);
        g
    };

    let mut frames = Vec::new();
    let mut events = Vec::new();
    let mut last_state: Option<String> = None;
    let mut landed = false;

    while plant.t <= options.max_t_s {
        // 10 ms transport delay -> 50 Hz PCA9685 latch -> slew-limited servo.
        plant.pending.push_back((plant.pwm_tick + 1, [0.0; 4]));
        while plant
            .pending
            .front()
            .map(|(due, _)| *due <= plant.pwm_tick)
            .unwrap_or(false)
        {
            let (_, angles) = plant.pending.pop_front().unwrap();
            plant.delayed = angles;
        }
        // PCA9685 latches at 50 Hz: the servo sees a new target only on every
        // other 100 Hz tick, even though transport deliveries arrive at 100 Hz.
        if plant.pwm_tick % 2 == 0 && plant.delayed != plant.latched {
            plant.latched = plant.delayed;
        }
        plant.pwm_tick += 1;
        for i in 0..4 {
            let target = plant.fin_act[i]
                + (plant.latched[i] - plant.fin_act[i]) * alpha_servo;
            let delta = (target - plant.fin_act[i])
                .clamp(-SERVO_RATE_DPS * dt, SERVO_RATE_DPS * dt);
            plant.fin_act[i] += delta;
        }

        let vz_air = plant.vz - options.wind_mps;
        let speed = (plant.vx * plant.vx + plant.vy * plant.vy + vz_air * vz_air).sqrt();
        let q_ratio = unsafe { ffi::slx_aero_q_ratio(speed as f32, plant.alt as f32) } as f64;
        let fins_f32 = plant.fin_act.map(|v| v as f32);
        let mut moments_f32 = [0.0f32; 3];
        let d_cd = unsafe {
            ffi::slx_aero_predict_moments(fins_f32.as_ptr(), q_ratio as f32, moments_f32.as_mut_ptr());
            ffi::slx_aero_predict_drag_cd(fins_f32.as_ptr())
        } as f64;

        let alpha = [moments_f32[0] as f64, moments_f32[1] as f64, moments_f32[2] as f64, d_cd];
        for (lp, raw) in plant.aero_lp.iter_mut().zip(alpha.iter()) {
            *lp += alpha_aero * (raw - *lp);
        }

        if !plant.tilt_applied && options.rail_tilt_deg != 0.0 && plant.t >= 0.3 {
            plant.pitch = options.rail_tilt_deg.to_radians();
            plant.tilt_applied = true;
        }

        let thrust = profile.thrust_at(plant.t);
        let mass = profile.mass_at(plant.t).max(0.35);
        let rho = air_density(plant.alt);
        let deployed = plant.t >= profile.eject_s;
        let drag_area = if deployed {
            profile.cd_a_m2
        } else {
            profile.area_m2 * (profile.effective_cd0 + plant.aero_lp[3])
        };
        let drag = 0.5 * rho * speed * speed * drag_area;
        let drag_signed = if plant.vz >= 0.0 { drag } else { -drag };

        let p = plant.pitch;
        let r = plant.roll;
        let bx = [p.sin(), r.sin(), p.cos() * r.cos()];
        let bx_norm = bx.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-9);
        let bx = bx.map(|v| v / bx_norm);
        let ax = (thrust * bx[0]) / mass;
        let ay = (thrust * bx[1]) / mass;
        let az = (thrust * bx[2] - drag_signed) / mass - G;

        let alpha_p = if plant.vz > 1.0 {
            p - plant.vx.atan2(plant.vz)
        } else {
            p
        };
        let alpha_r = if plant.vz > 1.0 {
            r - plant.vy.atan2(plant.vz)
        } else {
            r
        };
        let k_static = 2.4 * q_ratio;
        let c_damp = 0.24 * q_ratio;
        let c_roll = 0.10 * q_ratio;
        if plant.t < 0.3 {
            plant.pitch = 0.0;
            plant.roll = 0.0;
            plant.yaw = 0.0;
            plant.pitch_rate = 0.0;
            plant.roll_rate = 0.0;
            plant.yaw_rate = 0.0;
            plant.vx = 0.0;
            plant.vy = 0.0;
            plant.vz = plant.vz.max(0.0);
        } else {
            let mp = plant.aero_lp[0] - k_static * alpha_p - c_damp * plant.pitch_rate;
            let mr = plant.aero_lp[1] - k_static * alpha_r - c_damp * plant.roll_rate;
            let mroll = plant.aero_lp[2] - c_roll * plant.yaw_rate;
            plant.pitch_rate += mp / I_PITCH * dt;
            plant.roll_rate += mr / I_PITCH * dt;
            plant.yaw_rate = (plant.yaw_rate + mroll / I_ROLL * dt)
                / (1.0 + c_roll / I_ROLL * dt);
            plant.pitch += plant.pitch_rate * dt;
            plant.roll += plant.roll_rate * dt;
            plant.yaw += plant.yaw_rate * dt;
        }

        plant.vx += ax * dt;
        plant.vy += ay * dt;
        plant.vz += az * dt;
        plant.alt += plant.vz * dt;
        if plant.alt < 0.0 && plant.t > 1.0 {
            plant.alt = 0.0;
            plant.vz = 0.0;
        }
        plant.t += dt;
        plant.max_alt = plant.max_alt.max(plant.alt);

        let pressure = pressure_at(plant.alt);
        let accel_up = (az + G) / G;
        let imu = Imu {
            ax_g: (-accel_up * p.sin()) as f32,
            ay_g: (accel_up * r.sin()) as f32,
            az_g: (accel_up * p.cos() * r.cos()) as f32,
            gx_dps: plant.pitch_rate.to_degrees() as f32,
            gy_dps: plant.roll_rate.to_degrees() as f32,
            gz_dps: plant.yaw_rate.to_degrees() as f32,
        };
        let snap: Snapshot = unsafe {
            ffi::slx_guidance_tick(
                &mut guidance,
                (plant.t * 1000.0).round() as u32,
                true,
                pressure,
                imu,
            )
        };

        // The C core's fin commands are the plant's next (delayed) input.
        plant.pending.back_mut().unwrap().1 = snap.fins_deg.map(f64::from);

        let state_name = ffi::state_name(snap.state);
        if last_state.as_deref() != Some(state_name.as_str()) {
            events.push(Event {
                t_s: plant.t,
                kind: "state".to_string(),
                from: last_state.clone(),
                to: Some(state_name.clone()),
                alt_m: plant.alt,
            });
            last_state = Some(state_name.clone());
        }
        if !plant.apogee_logged && plant.vz < 0.0 && plant.max_alt > 20.0 {
            events.push(Event {
                t_s: plant.t,
                kind: "apogee".to_string(),
                from: None,
                to: None,
                alt_m: plant.max_alt,
            });
            plant.apogee_logged = true;
        }
        if !plant.ejected && plant.t >= profile.eject_s {
            events.push(Event {
                t_s: plant.t,
                kind: "ejection".to_string(),
                from: None,
                to: None,
                alt_m: plant.alt,
            });
            plant.ejected = true;
        }

        let mut row = [0u8; 512];
        let len = unsafe {
            ffi::slx_format_csv_row(
                row.as_mut_ptr() as *mut std::os::raw::c_char,
                row.len(),
                &snap,
                4.0,
            )
        };
        let text = String::from_utf8_lossy(&row[..len.min(row.len())])
            .trim_end()
            .to_string();
        frames.push(SimFrame {
            t_ms: snap.t_ms,
            state: snap.state,
            alt_m: snap.alt_m,
            vz_ms: plant.vz as f32,
            fins_deg: snap.fins_deg,
            row: text,
        });

        if snap.close_log || matches!(snap.state, 6 | 7) {
            landed = snap.state == 6;
            break;
        }
    }

    let final_state = last_state.unwrap_or_else(|| "BOOT".to_string());
    Ok(Simulation {
        profile: profile.name.clone(),
        frames,
        events,
        apogee_m: plant.max_alt,
        duration_s: plant.t,
        final_state,
        landed,
    })
}

pub fn telemetry_csv(run: &Simulation) -> String {
    let mut out = format!("{TELEMETRY_HEADER}\n");
    for frame in &run.frames {
        out.push_str(&frame.row);
        out.push('\n');
    }
    out
}

pub fn events_jsonl(run: &Simulation) -> String {
    let mut out = String::new();
    for event in &run.events {
        let from = event
            .from
            .as_ref()
            .map(|s| format!("\"{s}\""))
            .unwrap_or_else(|| "null".to_string());
        let to = event
            .to
            .as_ref()
            .map(|s| format!("\"{s}\""))
            .unwrap_or_else(|| "null".to_string());
        out.push_str(&format!(
            "{{\"t_s\":{:.3},\"kind\":\"{}\",\"from\":{},\"to\":{},\"alt_m\":{:.2}}}\n",
            event.t_s, event.kind, from, to, event.alt_m
        ));
    }
    out
}

pub fn write_outputs(run: &Simulation, csv: &Path, events: &Path) -> Result<(), String> {
    if let Some(parent) = csv.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
    }
    if let Some(parent) = events.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
    }
    fs::write(csv, telemetry_csv(run)).map_err(|e| format!("cannot write {}: {e}", csv.display()))?;
    fs::write(events, events_jsonl(run))
        .map_err(|e| format!("cannot write {}: {e}", events.display()))?;
    Ok(())
}

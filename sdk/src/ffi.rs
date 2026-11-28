//! Rust <-> C interop. The C guidance core stays untouched and is compiled by
//! gcc into `build/libslx_c.a`; Rust calls its stable, hardware-independent
//! functions through `extern "C"`. No clang and no C source edits are used.
//!
//! The struct layouts below mirror `rockets/s-lx/include/slx_profile.h`. Keep
//! them in sync with that header: they are the only ABI contract in the SDK.

/// `slx_imu_t`: specific force in g and angular rates in deg/s.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Imu {
    pub ax_g: f32,
    pub ay_g: f32,
    pub az_g: f32,
    pub gx_dps: f32,
    pub gy_dps: f32,
    pub gz_dps: f32,
}

/// `slx_snapshot_t`: one 100 Hz guidance output frame.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Snapshot {
    pub t_ms: u32,
    pub state: i32,
    pub pressure_pa: f32,
    pub alt_m: f32,
    pub imu: Imu,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub fins_deg: [f32; 4],
    pub vv_ms: f32,
    pub pred_apo_m: f32,
    pub ref_alt_m: f32,
    pub ref_vv_ms: f32,
    pub tilt_cmd_deg: f32,
    pub close_log: bool,
}

/// `slx_guidance_t`: opaque-to-Rust state of the real C control law.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Guidance {
    pub state: i32,
    pub fault: i32,
    pub launch_ms: u32,
    pub land_ms: u32,
    pub sea_level_pa: f32,
    pub smoothed_alt: f32,
    pub peak_alt: f32,
    pub pitch_deg: f32,
    pub roll_deg: f32,
    pub fins_deg: [f32; 4],
    pub sensor_faults: u8,
    pub vv_est: f32,
    pub prev_alt_for_vv: f32,
    pub pred_apogee: f32,
    pub ref_alt: f32,
    pub ref_vv: f32,
    pub tilt_cmd_deg: f32,
}

#[link(name = "slx_c", kind = "static")]
unsafe extern "C" {
    /// Dynamic-pressure ratio at the given speed and altitude.
    pub fn slx_aero_q_ratio(speed_mps: f32, altitude_m: f32) -> f32;
    /// Modal fin deflections -> (Ty, Tz, Tx) moments at `q_ratio`.
    pub fn slx_aero_predict_moments(fins_deg: *const f32, q_ratio: f32, moments_nm: *mut f32);
    /// Extra drag coefficient caused by the four fin deflections.
    pub fn slx_aero_predict_drag_cd(fins_deg: *const f32) -> f32;
    /// Command mixer used by the flight core.
    pub fn slx_mix(pitch_cmd: f32, roll_cmd: f32, yaw_damp: f32, out: *mut f32);
    /// Scheduled boost tilt used by the flight core.
    pub fn slx_scheduled_tilt_deg(t: f32) -> f32;

    /// Barometric altitude from the current and sea-level pressures.
    pub fn slx_altitude_from_pressure(pressure_pa: f32, sea_level_pa: f32) -> f32;
    /// Preprogrammed reference trajectory altitude and vertical speed.
    pub fn slx_reference_at(t: f32, alt: *mut f32, vv: *mut f32);

    /// Initialise / arm the hardware-independent guidance state machine.
    pub fn slx_guidance_init(g: *mut Guidance);
    pub fn slx_guidance_set_sea_level_pressure(g: *mut Guidance, pressure_pa: f32);
    pub fn slx_guidance_enter_armed(g: *mut Guidance);
    /// Advance the real C core by one 10 ms sensor frame.
    pub fn slx_guidance_tick(
        g: *mut Guidance,
        now_ms: u32,
        arm_closed: bool,
        pressure_pa: f32,
        imu: Imu,
    ) -> Snapshot;
    /// Format one snapshot in the flight CSV schema.
    pub fn slx_format_csv_row(
        buf: *mut std::os::raw::c_char,
        len: usize,
        snap: *const Snapshot,
        vbat_v: f32,
    ) -> usize;
    pub fn slx_state_name(state: i32) -> *const std::os::raw::c_char;
}

/// Human-readable state name from the C core.
pub fn state_name(state: i32) -> String {
    unsafe {
        let ptr = slx_state_name(state);
        if ptr.is_null() {
            return format!("state_{state}");
        }
        std::ffi::CStr::from_ptr(ptr)
            .to_string_lossy()
            .into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{align_of, size_of};

    #[test]
    fn layouts_match_the_c_header() {
        // slx_imu_t: 6 floats. slx_snapshot_t has no implicit padding beyond
        // the trailing bool; slx_guidance_t pads 3 bytes after sensor_faults.
        assert_eq!(size_of::<Imu>(), 24);
        assert_eq!(align_of::<Snapshot>(), 4);
        assert_eq!(size_of::<Guidance>(), 80);
    }

    #[test]
    fn guidance_starts_in_boot_and_can_be_armed() {
        let mut g = Guidance {
            state: 0,
            fault: 0,
            launch_ms: 0,
            land_ms: 0,
            sea_level_pa: 0.0,
            smoothed_alt: 0.0,
            peak_alt: 0.0,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            fins_deg: [0.0; 4],
            sensor_faults: 0,
            vv_est: 0.0,
            prev_alt_for_vv: 0.0,
            pred_apogee: 0.0,
            ref_alt: 0.0,
            ref_vv: 0.0,
            tilt_cmd_deg: 0.0,
        };
        unsafe { slx_guidance_init(&mut g) };
        assert_eq!(g.state, 0);
        unsafe {
            slx_guidance_set_sea_level_pressure(&mut g, 101325.0);
            slx_guidance_enter_armed(&mut g);
        }
        assert_eq!(g.state, 1);
        let snap = unsafe {
            slx_guidance_tick(
                &mut g,
                0,
                true,
                101325.0,
                Imu {
                    ax_g: 0.0,
                    ay_g: 0.0,
                    az_g: 1.0,
                    gx_dps: 0.0,
                    gy_dps: 0.0,
                    gz_dps: 0.0,
                },
            )
        };
        assert_eq!(snap.state, 2); // READY after an armed tick
    }
}

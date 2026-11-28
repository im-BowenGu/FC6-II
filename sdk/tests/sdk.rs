use rocket_profile_sdk::{predict, solve, AeroTable, Profile};
use std::path::Path;

const PROFILE: &str = "../rockets/s-lx/data/profile.json";
const AERO: &str = "../rockets/s-lx/data/aero.csv";

#[test]
fn loads_s_lx_profile_and_aero_data() {
    let profile = Profile::load(Path::new(PROFILE)).expect("profile loads");
    let aero = AeroTable::load(Path::new(AERO)).expect("aero loads");
    assert_eq!(profile.name, "s-lx");
    assert_eq!(profile.loop_hz, 100);
    assert_eq!(aero.samples.len(), 8);
    assert!(aero.by_label("pitch_p15").is_some());
    assert!(aero.max_dcd() > 1.0);
}

#[test]
fn neutral_flight_matches_reference_apogee() {
    let profile = Profile::load(Path::new(PROFILE)).unwrap();
    let aero = AeroTable::load(Path::new(AERO)).unwrap();
    let run = predict(&profile, &aero, 0.0);
    assert!((run.apogee_m - 239.56).abs() < 0.5, "apogee {}", run.apogee_m);
    assert!(!run.frames.is_empty());
    assert!(run.frames.iter().all(|f| f.q_ratio >= 0.0));
}

#[test]
fn solve_hits_target_apogee() {
    let profile = Profile::load(Path::new(PROFILE)).unwrap();
    let aero = AeroTable::load(Path::new(AERO)).unwrap();
    let run = solve(&profile, &aero).expect("solver converges");
    assert!((run.apogee_m - profile.target_apogee_m).abs() <= profile.tolerance_m);
    assert!(run.fin_deg > 0.0 && run.fin_deg <= profile.max_fin_deg);
    assert!(run.duration_s >= 34.0 && run.duration_s <= 37.0, "duration {}", run.duration_s);
}

use rocket_profile_sdk::json;
use rocket_profile_sdk::{
    create, simulate, solve, write_outputs, AeroTable, CreateOptions, Profile, SimOptions,
};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

fn usage() -> ! {
    eprintln!("usage: rocket-profile <command> [args]");
    eprintln!("  validate <profile.json> <aero.csv>");
    eprintln!("  predict  <profile.json> <aero.csv> [--fin <deg>] [--out <csv>]");
    eprintln!("  solve    <profile.json> <aero.csv> [--out <csv>]");
    eprintln!("  simulate <profile.json> <aero.csv> [--out <csv>] [--events <jsonl>]");
    eprintln!("           [--max-t <s>] [--tilt <deg>] [--wind <m/s>]");
    eprintln!("  create   <name> [--ork <model.ork>] [--stl <model.stl>]");
    eprintln!("           [--movable-fins <all|none|auto|name,name,...>]");
    eprintln!("           [--surfaces <surfaces.json>] [--units <mm|cm|m|in>]");
    eprintln!("           [--simulator <dir>] [--no-cfd] [--force]");
    eprintln!("           [--target <m>] [--tolerance <m>]");
    std::process::exit(2)
}

fn value(iter: &mut impl Iterator<Item = String>, _flag: &str) -> String {
    iter.next().unwrap_or_else(|| usage())
}

fn number(iter: &mut impl Iterator<Item = String>, flag: &str) -> f64 {
    let text = value(iter, flag);
    text.parse::<f64>()
        .unwrap_or_else(|_| usage())
}

fn main() -> ExitCode {
    let mut args = env::args().skip(1);
    let command = args.next().unwrap_or_else(|| usage());
    let result = if command == "create" {
        create_command(&mut args)
    } else {
        profile_command(&command, &mut args)
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("error: {message}");
            ExitCode::FAILURE
        }
    }
}

fn create_command(args: &mut impl Iterator<Item = String>) -> Result<(), String> {
    let name = args.next().unwrap_or_else(|| usage());
    let mut stl: Option<PathBuf> = None;
    let mut ork: Option<PathBuf> = None;
    let mut movable_fins = "auto".to_string();
    let mut surfaces: Option<PathBuf> = None;
    let mut units = "mm".to_string();
    let mut simulator: Option<PathBuf> = None;
    let mut run_cfd = true;
    let mut force = false;
    let mut target = 229.0;
    let mut tolerance = 5.0;
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--stl" => stl = Some(PathBuf::from(value(args, "--stl"))),
            "--ork" => ork = Some(PathBuf::from(value(args, "--ork"))),
            "--movable-fins" => movable_fins = value(args, "--movable-fins"),
            "--surfaces" => surfaces = Some(PathBuf::from(value(args, "--surfaces"))),
            "--units" => units = value(args, "--units"),
            "--simulator" => simulator = Some(PathBuf::from(value(args, "--simulator"))),
            "--target" => target = number(args, "--target"),
            "--tolerance" => tolerance = number(args, "--tolerance"),
            "--no-cfd" => run_cfd = false,
            "--force" => force = true,
            _ => usage(),
        }
    }
    let workspace = env::current_dir()
        .map_err(|e| format!("cannot read working directory: {e}"))?;
    let options = CreateOptions {
        name: &name,
        stl: stl.as_deref(),
        ork: ork.as_deref(),
        movable_fins: &movable_fins,
        surfaces: surfaces.as_deref(),
        units: &units,
        workspace: &workspace,
        simulator: simulator.as_deref(),
        run_cfd,
        force,
        target_apogee_m: target,
        tolerance_m: tolerance,
    };
    let created = create(&options)?;
    println!(
        "created {} ({} fin states); {}",
        created.profile_dir.display(),
        created.states,
        created.note
    );
    println!("simulator inputs: {}", created.simulator_dir.display());
    Ok(())
}

fn profile_command(
    command: &str,
    args: &mut impl Iterator<Item = String>,
) -> Result<(), String> {
    let profile_path = PathBuf::from(args.next().unwrap_or_else(|| usage()));
    let aero_path = PathBuf::from(args.next().unwrap_or_else(|| usage()));

    let mut fin: Option<f64> = None;
    let mut out: Option<PathBuf> = None;
    let mut events: Option<PathBuf> = None;
    let mut max_t = 60.0;
    let mut tilt = 0.0;
    let mut wind = 0.0;
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--fin" => fin = Some(number(args, "--fin")),
            "--out" => out = Some(PathBuf::from(value(args, "--out"))),
            "--events" => events = Some(PathBuf::from(value(args, "--events"))),
            "--max-t" => max_t = number(args, "--max-t"),
            "--tilt" => tilt = number(args, "--tilt"),
            "--wind" => wind = number(args, "--wind"),
            _ => usage(),
        }
    }

    let profile = Profile::load(&profile_path)?;
    let aero = AeroTable::load(&aero_path)?;
    println!(
        "profile={} fin_states={} target={:.2}m tolerance={:.1}m q_ref={:.2}Pa",
        profile.name,
        aero.samples.len(),
        profile.target_apogee_m,
        profile.tolerance_m,
        profile.q_ref_pa
    );

    match command {
        "validate" => {
            assert_safety_rails(&profile_path)?;
            println!(
                "validate OK: motor {:.1}Ns, cd0={:.5}, kd={:.5}, dCd_max={:.5}",
                motor_impulse(&profile_path)?,
                profile.cd0,
                profile.kd,
                aero.max_dcd()
            );
        }
        "predict" => {
            let fin_deg = fin.unwrap_or(0.0);
            let run = rocket_profile_sdk::predict(&profile, &aero, fin_deg);
            println!(
                "predict fin={:.3}deg apogee={:.2}m duration={:.2}s frames={}",
                fin_deg,
                run.apogee_m,
                run.duration_s,
                run.frames.len()
            );
            if let Some(path) = out {
                fs::write(&path, rocket_profile_sdk::csv(&run.frames))
                    .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
                println!("wrote {}", path.display());
            }
        }
        "solve" => {
            let run = solve(&profile, &aero)?;
            let error = (run.apogee_m - profile.target_apogee_m).abs();
            println!(
                "solve fin={:.3}deg apogee={:.2}m duration={:.2}s error={:.3}m",
                run.fin_deg, run.apogee_m, run.duration_s, error
            );
            if error > profile.tolerance_m {
                return Err(format!("solver error {error:.3}m exceeds tolerance"));
            }
            if let Some(path) = out {
                fs::write(&path, rocket_profile_sdk::csv(&run.frames))
                    .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
                println!("wrote {}", path.display());
            }
        }
        "simulate" => {
            let options = SimOptions {
                max_t_s: max_t,
                rail_tilt_deg: tilt,
                wind_mps: wind,
            };
            let run = simulate(&profile, &options)?;
            println!(
                "simulate frames={} apogee={:.2}m duration={:.2}s state={} landed={}",
                run.frames.len(),
                run.apogee_m,
                run.duration_s,
                run.final_state,
                run.landed
            );
            let csv_path = out.unwrap_or_else(|| PathBuf::from("build/simulate.csv"));
            let events_path = events.unwrap_or_else(|| PathBuf::from("build/simulate.events.jsonl"));
            write_outputs(&run, &csv_path, &events_path)?;
            println!("wrote {} and {}", csv_path.display(), events_path.display());
        }
        _ => usage(),
    }
    Ok(())
}

fn motor_impulse(path: &Path) -> Result<f64, String> {
    let raw = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let doc = json::parse(&raw)?;
    let motor = doc.get("motor").ok_or("missing motor")?;
    Ok(motor
        .get("impulse_ns")
        .and_then(json::Json::num)
        .ok_or("missing impulse_ns")?)
}

fn assert_safety_rails(path: &Path) -> Result<(), String> {
    let raw = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let doc = json::parse(&raw)?;
    let guidance = doc.get("guidance").ok_or("missing guidance")?;
    for key in ["no_radio", "no_gps", "no_pyro", "no_ground_control"] {
        if guidance.get(key).and_then(json::Json::boolean) != Some(true) {
            return Err(format!("guidance.{key} must be true"));
        }
    }
    Ok(())
}

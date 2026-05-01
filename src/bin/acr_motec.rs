//! Direct-to-MoTeC live recorder for ACC / AC Rally.
//!
//! Records physics (and optionally graphics) data straight from ACC shared memory
//! and writes a MoTeC LD file when stopped. No intermediate rkyv files are created.
//!
//! Run `acr_motec --help` for full usage.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use acc_shared_memory_rs::ACCSharedMemory;
use acr_recorder::{
    config,
    export::motec_ld,
    record::{PhysicsRecord, StaticsRecord},
    recorder::{poll_interval, TARGET_HZ},
};

static RUNNING: AtomicBool = AtomicBool::new(true);

fn main() -> Result<(), Box<dyn std::error::Error>> {
    ctrlc_handler();

    let args: Vec<String> = std::env::args().collect();

    if args.iter().any(|a| a == "--help" || a == "-h") {
        print_help();
        return Ok(());
    }

    let out_dir_arg = parse_out_dir(&args);

    let cfg = config::load_config();

    let out_dir = match out_dir_arg {
        Some(d) => {
            std::fs::create_dir_all(&d)?;
            d
        }
        None => {
            let d = config::resolve_path(&cfg.recorder.raw_output_dir);
            std::fs::create_dir_all(&d)?;
            d
        }
    };

    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)?
        .as_secs();
    let ld_path = out_dir.join(format!("acr_motec_{}.ld", secs));

    let mut stop_path = config::resolve_stop_file_path(&cfg.recorder);
    if stop_path.is_relative() {
        if let Ok(cwd) = std::env::current_dir() {
            stop_path = cwd.join(stop_path);
        }
    }
    if stop_path.exists() {
        let _ = std::fs::remove_file(&stop_path);
    }

    eprintln!("acr_motec: output → {}", ld_path.display());
    eprintln!("Ctrl+C or create '{}' to stop.", stop_path.display());

    let mut acc = ACCSharedMemory::new()?;

    let mut statics: Option<StaticsRecord> = acc
        .read_shared_memory()?
        .map(|data| StaticsRecord::from_statics(&data.statics));

    let mut physics_records: Vec<PhysicsRecord> = Vec::new();

    let poll = poll_interval();
    let idle_sleep = Duration::from_millis(16);
    const IDLE_THRESHOLD: u32 = 20;
    let mut consecutive_none = 0u32;
    let mut last_print = std::time::Instant::now();
    let mut last_statics_debug = std::time::Instant::now();

    while RUNNING.load(Ordering::Relaxed) && !stop_requested(&stop_path) {
        if let Some(data) = acc.read_shared_memory()? {
            let statics_missing = statics.is_none();
            let track_missing = statics.as_ref().map_or(true, |s| s.track.trim().is_empty());
            let incoming_has_content = !data.statics.car_model.trim().is_empty();
            let incoming_has_track = !data.statics.track.trim().is_empty();

            if (statics_missing && incoming_has_content) || (track_missing && incoming_has_track) {
                statics = Some(StaticsRecord::from_statics(&data.statics));
                let track = data.statics.track.trim();
                if track.is_empty() {
                    eprintln!("Captured statics (no track yet, car={})", data.statics.car_model);
                } else {
                    eprintln!("Track: {}", track);
                }
            } else if track_missing && last_statics_debug.elapsed() >= Duration::from_secs(10) {
                eprintln!(
                    "Waiting for track (raw='{}', car='{}')",
                    data.statics.track, data.statics.car_model
                );
                last_statics_debug = std::time::Instant::now();
            }

            consecutive_none = 0;
            physics_records.push(PhysicsRecord::from_physics(&data.physics));

            if last_print.elapsed() >= Duration::from_secs(5) {
                let elapsed = physics_records.len() as f64 / TARGET_HZ as f64;
                eprintln!(
                    "{:.0}s | {} samples | {:.0} Hz",
                    elapsed,
                    physics_records.len(),
                    physics_records.len() as f64 / elapsed.max(0.001),
                );
                last_print = std::time::Instant::now();
            }
        } else {
            consecutive_none = consecutive_none.saturating_add(1);
            let sleep = if consecutive_none >= IDLE_THRESHOLD {
                idle_sleep
            } else {
                poll
            };
            std::thread::sleep(sleep);
        }
    }

    eprintln!("Stopped. {} samples — writing LD…", physics_records.len());

    if physics_records.is_empty() {
        eprintln!("No samples recorded — nothing to write.");
        return Ok(());
    }

    motec_ld::write_ld(&ld_path, &physics_records, TARGET_HZ)?;

    eprintln!("Wrote {}", ld_path.display());
    Ok(())
}

fn parse_out_dir(args: &[String]) -> Option<PathBuf> {
    for i in 0..args.len() {
        if args[i] == "--out" {
            return args.get(i + 1).map(PathBuf::from);
        }
        if let Some(val) = args[i].strip_prefix("--out=") {
            return Some(PathBuf::from(val));
        }
    }
    None
}

fn stop_requested(stop_path: &Path) -> bool {
    if stop_path.exists() {
        let _ = std::fs::remove_file(stop_path);
        true
    } else {
        false
    }
}

fn ctrlc_handler() {
    ctrlc::set_handler(|| {
        RUNNING.store(false, Ordering::Relaxed);
    })
    .expect("could not set Ctrl+C handler");
}

fn print_help() {
    println!("acr_motec — Direct-to-MoTeC live recorder for ACC / AC Rally");
    println!();
    println!("Records physics data live from ACC shared memory and writes a MoTeC LD");
    println!("file on stop. No intermediate rkyv files are created.");
    println!();
    println!("USAGE:");
    println!("    acr_motec [OPTIONS]");
    println!();
    println!("OPTIONS:");
    println!("    --out <dir>      Output directory for the LD file");
    println!("                     Default: raw_output_dir from acr_recorder.toml");
    println!("    --out=<dir>      Same as --out <dir>");
    println!("    --help, -h       Show this help message and exit");
    println!();
    println!("OUTPUT:");
    println!("    acr_motec_<unix_timestamp>.ld   MoTeC LD file, openable in MoTeC i2");
    println!();
    println!("STOPPING:");
    println!("    Ctrl+C                          Send SIGINT to stop recording");
    println!("    Create the stop file            Default: acr_stop (see config)");
    println!();
    println!("EXAMPLES:");
    println!("    acr_motec                       Record to default output dir");
    println!("    acr_motec --out C:\\Telemetry    Record to a custom directory");
}

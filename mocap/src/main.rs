use clap::{Parser, Subcommand, ValueEnum};
use jm_mocap::{export, landmarks::LandmarkDoc, Options, RootMotion};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

#[derive(Parser)]
#[command(name = "jm-mocap", version, about = "Reference video -> cleaned, editable jm.ref/1 motion")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Video file -> jm.ref/1 (runs the Python landmark extractor, then solves).
    Video {
        video: PathBuf,
        /// Start/end of the part of the video to use, seconds.
        #[arg(long)]
        start: Option<f64>,
        #[arg(long)]
        end: Option<f64>,
        /// Python interpreter that has mediapipe and opencv installed.
        #[arg(long, env = "JM_PYTHON", default_value = "python3")]
        python: String,
        /// Path to extract_landmarks.py (default: next to this crate, or JM_MOCAP_EXTRACTOR).
        #[arg(long, env = "JM_MOCAP_EXTRACTOR")]
        extractor: Option<PathBuf>,
        /// Pose model file (.task); downloaded to the cache if omitted.
        #[arg(long)]
        model: Option<PathBuf>,
        #[command(flatten)]
        solve: SolveArgs,
    },
    /// No video needed: run the solver on a built-in synthetic side-stepping walk (4 s).
    /// Useful as a smoke test and as a sample jm.ref/1 file.
    Demo {
        #[command(flatten)]
        solve: SolveArgs,
    },
    /// Landmarks JSON (jm-landmarks/1) -> jm.ref/1.
    Solve {
        landmarks: PathBuf,
        #[command(flatten)]
        solve: SolveArgs,
    },
}

#[derive(Clone, Copy, ValueEnum)]
enum RootArg {
    Full,
    NoDepth,
    None,
}

#[derive(clap::Args)]
struct SolveArgs {
    /// Output file for the jm.ref/1 document. `<stem>.keys.json` and `<stem>.report.json` are written next to it.
    #[arg(short, long)]
    out: PathBuf,
    /// Name of the reference (default: output file stem).
    #[arg(long)]
    name: Option<String>,
    #[arg(long, default_value_t = 30.0)]
    fps: f64,
    /// Body smoothing cutoff in Hz (lower = smoother).
    #[arg(long, default_value_t = 7.0)]
    cutoff: f64,
    /// Assumed horizontal field of view of the camera, degrees.
    #[arg(long, default_value_t = 60.0)]
    fov: f64,
    /// How much root travel to recover.
    #[arg(long, value_enum, default_value = "full")]
    root: RootArg,
    /// Keep the performer's facing relative to the camera instead of turning them to face forward at frame 0.
    #[arg(long)]
    keep_camera_facing: bool,
    /// Do not undo the estimator's front/back (left/right swap) confusions.
    #[arg(long)]
    no_flip_repair: bool,
    /// Do not repair short rotation glitches.
    #[arg(long)]
    no_despike: bool,
    /// Do not estimate and remove ground tilt (camera pitch/roll).
    #[arg(long)]
    no_level: bool,
    /// Do not pin planted feet and hands.
    #[arg(long)]
    no_foot_lock: bool,
    /// Leave out rotations (points only).
    #[arg(long)]
    no_rotations: bool,
    /// Emit only fields defined by CONTRACT.md v1 (drops `contacts` and `keys`).
    #[arg(long)]
    strict: bool,
    /// Key reduction: largest joint position error allowed, as a fraction of hips height.
    #[arg(long, default_value_t = 0.05)]
    key_tol: f64,
    /// Key reduction: largest per-bone rotation error allowed, degrees.
    #[arg(long, default_value_t = 20.0)]
    key_rot_tol: f64,
    #[arg(long, default_value_t = 40)]
    max_keys: usize,
    /// Print the report as JSON instead of text.
    #[arg(long)]
    json: bool,
}

fn main() -> ExitCode {
    match real_main() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn real_main() -> Result<(), String> {
    match Cli::parse().cmd {
        Cmd::Solve { landmarks, solve } => run_solve(&landmarks, &solve),
        Cmd::Demo { solve } => {
            let truth = jm_mocap::synth::planted_walk(120, 30.0);
            let doc = jm_mocap::synth::landmarks_from_motion(&truth, 1280, 720, 60.0);
            solve_doc(&doc, &solve)
        }
        Cmd::Video { video, start, end, python, extractor, model, solve } => {
            let extractor = extractor.unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("extract_landmarks.py"));
            if !extractor.is_file() {
                return Err(format!("landmark extractor not found at {} (set --extractor)", extractor.display()));
            }
            let lm_path = solve.out.with_extension("landmarks.json");
            let mut cmd = Command::new(&python);
            cmd.arg(&extractor).arg(&video).arg("-o").arg(&lm_path);
            if let Some(s) = start {
                cmd.arg("--start").arg(s.to_string());
            }
            if let Some(e) = end {
                cmd.arg("--end").arg(e.to_string());
            }
            if let Some(m) = &model {
                cmd.arg("--model").arg(m);
            }
            let status = cmd.status().map_err(|e| format!("could not run {python}: {e}"))?;
            if !status.success() {
                return Err(format!("landmark extraction failed ({status})"));
            }
            run_solve(&lm_path, &solve)
        }
    }
}

fn run_solve(landmarks: &Path, a: &SolveArgs) -> Result<(), String> {
    let text = std::fs::read_to_string(landmarks).map_err(|e| format!("{}: {e}", landmarks.display()))?;
    let doc: LandmarkDoc = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", landmarks.display()))?;
    solve_doc(&doc, a)
}

fn solve_doc(doc: &LandmarkDoc, a: &SolveArgs) -> Result<(), String> {
    let mut o = Options { fps: a.fps, cutoff_hz: a.cutoff, fov_deg: a.fov, foot_lock: !a.no_foot_lock, face_forward: !a.keep_camera_facing, level_ground: !a.no_level, despike: !a.no_despike, repair_flips: !a.no_flip_repair, ..Options::default() };
    o.root_motion = match a.root {
        RootArg::Full => RootMotion::Full,
        RootArg::NoDepth => RootMotion::NoDepth,
        RootArg::None => RootMotion::None,
    };
    o.key.pos_tol_frac = a.key_tol;
    o.key.rot_tol_deg = a.key_rot_tol;
    o.key.max_keys = a.max_keys.max(2);
    let s = jm_mocap::run(doc, &o)?;

    let name = a
        .name
        .clone()
        .or_else(|| a.out.file_stem().map(|s| s.to_string_lossy().into_owned()))
        .unwrap_or_else(|| "ref".into());
    let notes = format!(
        "source {}; monocular estimate; assumed fov {} deg; root motion {}; contact lock {}; body smoothing {} Hz; turned {:.0} deg about vertical to face forward; removed {:.1} deg ground tilt",
        doc.source,
        a.fov,
        match a.root { RootArg::Full => "full", RootArg::NoDepth => "no-depth", RootArg::None => "none" },
        if o.foot_lock { "on" } else { "off" },
        a.cutoff,
        s.yaw_applied_deg,
        s.ground.tilt_deg
    );
    let ref_doc = export::ref_doc(
        &s.motion,
        &s.track,
        &s.contacts,
        &s.keys,
        &export::RefOptions { name: &name, estimator: &doc.backend, notes: &notes, rotations: !a.no_rotations, extensions: !a.strict },
    );
    let keys_doc = export::keys_doc(&s.motion, &s.contacts, &s.keys, &name);
    let report = export::report(&name, &s.motion, &s.track, &s.track.stats, &s.contacts, &s.ground, &s.cleanup, &s.keys, o.foot_lock, s.yaw_applied_deg, s.despiked_bone_frames);

    if let Some(dir) = a.out.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let write = |path: &Path, v: &serde_json::Value| -> Result<(), String> {
        std::fs::write(path, serde_json::to_string(v).unwrap()).map_err(|e| format!("{}: {e}", path.display()))
    };
    write(&a.out, &ref_doc)?;
    write(&a.out.with_extension("keys.json"), &keys_doc)?;
    write(&a.out.with_extension("report.json"), &report.json)?;
    if a.json {
        println!("{}", serde_json::to_string_pretty(&report.json).unwrap());
    } else {
        println!("{}", report.text);
    }
    Ok(())
}

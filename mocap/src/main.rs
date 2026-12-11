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
    /// BVH motion capture file -> jm.ref/1, through the same ground, contact and key cleanup.
    /// For clips from mocap libraries or from any other capture tool that exports BVH.
    Bvh {
        bvh: PathBuf,
        /// Name a joint by hand when it is not recognised: --map upper_arm.L=JointName (repeatable).
        #[arg(long = "map", value_name = "CANONICAL=JOINT")]
        map: Vec<String>,
        /// Start/end of the part to use, seconds.
        #[arg(long)]
        start: Option<f64>,
        #[arg(long)]
        end: Option<f64>,
        /// Also pin planted feet and hands (off by default for mocap, which is already clean;
        /// contacts are detected and exported either way).
        #[arg(long)]
        lock: bool,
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
    /// How many of the most important key poses to write into `<stem>.jm`, a script in the
    /// motion language (pose/at/contact statements) for the LLM to edit.
    #[arg(long, default_value_t = 12)]
    script_keys: usize,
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
        Cmd::Bvh { bvh, map, start, end, lock, solve } => {
            let text = std::fs::read_to_string(&bvh).map_err(|e| format!("{}: {e}", bvh.display()))?;
            let mut parsed = jm_mocap::bvh::Bvh::parse(&text).map_err(|e| format!("{}: {e}", bvh.display()))?;
            // Trim to the requested time range.
            let to_frame = |t: f64| ((t / parsed.frame_time).round().max(0.0) as usize).min(parsed.frames.len());
            let (a, b) = (start.map(to_frame).unwrap_or(0), end.map(to_frame).unwrap_or(parsed.frames.len()));
            if b <= a + 1 {
                return Err("--start/--end leave fewer than 2 frames".into());
            }
            parsed.frames = parsed.frames[a..b].to_vec();
            let mut overrides = std::collections::HashMap::new();
            for m in &map {
                let (k, v) = m.split_once('=').ok_or_else(|| format!("--map expects CANONICAL=JOINT, got '{m}'"))?;
                overrides.insert(k.to_string(), v.to_string());
            }
            let mut o = options(&solve);
            // Mocap is recorded on a level floor; the tilt fit is only for tilted cameras.
            o.level_ground = false;
            o.foot_lock = lock && !solve.no_foot_lock;
            let m = jm_mocap::bvh::to_motion(&parsed, o.fps, &overrides)?;
            let conf = vec![[1.0; jm_mocap::skeleton::BONE_COUNT]; m.root.len()];
            let s = jm_mocap::finish(m.global, m.root, m.skeleton, conf, m.input, 0, &o);
            let used: Vec<String> = m.mapping.iter().map(|(c, j)| format!("{c}={j}")).collect();
            let notes = format!(
                "source {}; BVH mocap, units scaled by {:.4}; joints used: {}; contact lock {}; turned {:.0} deg about vertical to face forward; removed {:.1} deg ground tilt",
                bvh.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
                m.scale,
                used.join(" "),
                if o.foot_lock { "on" } else { "off" },
                s.yaw_applied_deg,
                s.ground.tilt_deg
            );
            write_outputs(&s, &solve, &o, "mocap", "bvh", &notes, &m.warnings)
        }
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

fn options(a: &SolveArgs) -> Options {
    let mut o = Options {
        fps: a.fps,
        cutoff_hz: a.cutoff,
        fov_deg: a.fov,
        foot_lock: !a.no_foot_lock,
        face_forward: !a.keep_camera_facing,
        level_ground: !a.no_level,
        despike: !a.no_despike,
        repair_flips: !a.no_flip_repair,
        ..Options::default()
    };
    o.root_motion = match a.root {
        RootArg::Full => RootMotion::Full,
        RootArg::NoDepth => RootMotion::NoDepth,
        RootArg::None => RootMotion::None,
    };
    o.key.pos_tol_frac = a.key_tol;
    o.key.rot_tol_deg = a.key_rot_tol;
    o.key.max_keys = a.max_keys.max(2);
    o
}

fn solve_doc(doc: &LandmarkDoc, a: &SolveArgs) -> Result<(), String> {
    let o = options(a);
    let s = jm_mocap::run(doc, &o)?;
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
    write_outputs(&s, a, &o, "video", &doc.backend, &notes, &[])
}

fn write_outputs(s: &jm_mocap::Solved, a: &SolveArgs, o: &Options, kind: &str, estimator: &str, notes: &str, extra_warnings: &[String]) -> Result<(), String> {
    let name = a
        .name
        .clone()
        .or_else(|| a.out.file_stem().map(|s| s.to_string_lossy().into_owned()))
        .unwrap_or_else(|| "ref".into());
    let ref_doc = export::ref_doc(
        &s.motion,
        &s.conf,
        &s.contacts,
        &s.keys,
        &export::RefOptions { name: &name, estimator, notes, kind, rotations: !a.no_rotations, extensions: !a.strict },
    );
    let keys_doc = export::keys_doc(&s.motion, &s.contacts, &s.keys, &name);
    let mut report = export::report(&name, &s.motion, &s.conf, &s.input, &s.contacts, &s.ground, &s.cleanup, &s.keys, o.foot_lock, s.yaw_applied_deg, s.despiked_bone_frames);
    if !extra_warnings.is_empty() {
        let joined = extra_warnings.join("; ");
        report.text = if report.text.ends_with("warn: none") {
            format!("{}warn: {joined}", report.text.strip_suffix("warn: none").unwrap())
        } else {
            format!("{}; {joined}", report.text)
        };
        if let Some(w) = report.json["warnings"].as_array_mut() {
            w.extend(extra_warnings.iter().map(|x| serde_json::Value::String(x.clone())));
        }
    }

    if let Some(dir) = a.out.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let write = |path: &Path, v: &serde_json::Value| -> Result<(), String> {
        std::fs::write(path, serde_json::to_string(v).unwrap()).map_err(|e| format!("{}: {e}", path.display()))
    };
    write(&a.out, &ref_doc)?;
    write(&a.out.with_extension("keys.json"), &keys_doc)?;
    let script = jm_mocap::script::script(&s.motion, &s.contacts, &s.keys, &name, a.script_keys, &format!("{kind} capture via {estimator}"));
    std::fs::write(a.out.with_extension("jm"), &script.text).map_err(|e| format!("{}: {e}", a.out.with_extension("jm").display()))?;
    report.json["script"] = serde_json::json!({
        "file": a.out.with_extension("jm").file_name().map(|n| n.to_string_lossy().into_owned()),
        "poses": a.script_keys.max(2).min(s.keys.frames.len()),
        "worst_rotation_not_expressible_deg": (script.worst_lost_deg * 10.0).round() / 10.0,
        "at_bone": script.worst_lost_bone,
    });
    report.text.push_str(&format!(
        "\nscript: {} poses -> {} (joint values cannot express up to {:.0}deg at {})",
        a.script_keys.max(2).min(s.keys.frames.len()),
        a.out.with_extension("jm").file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
        script.worst_lost_deg,
        if script.worst_lost_bone.is_empty() { "-" } else { script.worst_lost_bone }
    ));
    write(&a.out.with_extension("report.json"), &report.json)?;
    if a.json {
        println!("{}", serde_json::to_string_pretty(&report.json).unwrap());
    } else {
        println!("{}", report.text);
    }
    Ok(())
}

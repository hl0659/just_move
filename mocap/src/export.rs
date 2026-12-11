//! Output: `jm.ref/1` (CONTRACT.md section 7), a reference-key file and a report.
//!
//! Internal space is +Y up / facing +Z; contract ("jm") space is +Z up /
//! facing -Y, left = +X in both. The change of basis is a rotation of +90
//! degrees about X: (x, y, z) -> (x, -z, y).

use crate::cleanup::{CleanupStats, Contact, GroundStats, Motion};
use crate::keys::KeyResult;
use crate::landmarks::{self as lmk, InputStats, Track};
use crate::skeleton::{to_local, Bone, BONES, BONE_COUNT, EFFECTORS, FOOT_L, FOOT_R};
use glam::{DQuat, DVec3};
use serde_json::{json, Map, Value};

pub fn canonical(b: Bone) -> &'static str {
    use Bone::*;
    match b {
        Hips => "hips",
        Spine => "spine",
        Chest => "chest",
        Neck => "neck",
        Head => "head",
        LeftUpperArm => "upper_arm.L",
        LeftLowerArm => "lower_arm.L",
        LeftHand => "hand.L",
        RightUpperArm => "upper_arm.R",
        RightLowerArm => "lower_arm.R",
        RightHand => "hand.R",
        LeftUpperLeg => "upper_leg.L",
        LeftLowerLeg => "lower_leg.L",
        LeftFoot => "foot.L",
        RightUpperLeg => "upper_leg.R",
        RightLowerLeg => "lower_leg.R",
        RightFoot => "foot.R",
    }
}

pub fn vec_to_jm(v: DVec3) -> [f64; 3] {
    [r(v.x), r(-v.z), r(v.y)]
}

/// [w, x, y, z] in jm space.
pub fn quat_to_jm(q: DQuat) -> [f64; 4] {
    [r(q.w), r(q.x), r(-q.z), r(q.y)]
}

fn r(x: f64) -> f64 {
    (x * 1e5).round() / 1e5
}

/// Landmarks whose visibility stands in for each bone's confidence.
fn confidence_sources(b: Bone) -> &'static [usize] {
    use lmk::*;
    use Bone::*;
    match b {
        Hips | Spine => &[L_HIP, R_HIP],
        Chest | Neck => &[L_SHOULDER, R_SHOULDER],
        Head => &[L_EAR, R_EAR, NOSE],
        LeftUpperArm => &[L_SHOULDER],
        LeftLowerArm => &[L_ELBOW],
        LeftHand => &[L_WRIST],
        RightUpperArm => &[R_SHOULDER],
        RightLowerArm => &[R_ELBOW],
        RightHand => &[R_WRIST],
        LeftUpperLeg => &[L_HIP],
        LeftLowerLeg => &[L_KNEE],
        LeftFoot => &[L_ANKLE],
        RightUpperLeg => &[R_HIP],
        RightLowerLeg => &[R_KNEE],
        RightFoot => &[R_ANKLE],
    }
}

pub fn bone_confidence(track: &Track, b: Bone, f: usize) -> f64 {
    let src = confidence_sources(b);
    src.iter().map(|&i| track.vis[f][i]).sum::<f64>() / src.len() as f64
}

/// Per frame, per bone confidence for a landmark track.
pub fn track_confidence(track: &Track) -> Vec<[f64; BONE_COUNT]> {
    (0..track.len()).map(|f| std::array::from_fn(|i| bone_confidence(track, BONES[i], f))).collect()
}

pub struct RefOptions<'a> {
    pub name: &'a str,
    pub estimator: &'a str,
    pub notes: &'a str,
    /// `source.kind`: "video" or "mocap".
    pub kind: &'a str,
    /// Include world-space rotations (they carry twist, which points cannot).
    pub rotations: bool,
    /// Include the `contacts` and `keys` fields, which CONTRACT.md v1 does not define.
    pub extensions: bool,
}

/// Build the `jm.ref/1` document. The hips start above the origin; the floor is z = 0.
pub fn ref_doc(motion: &Motion, confidence: &[[f64; BONE_COUNT]], contacts: &[Contact], keys: &KeyResult, o: &RefOptions) -> Value {
    let n = motion.len();
    let origin = DVec3::new(motion.root[0].x, 0.0, motion.root[0].z);
    let mut points: Map<String, Value> = Map::new();
    let mut conf: Map<String, Value> = Map::new();
    let mut rots: Map<String, Value> = Map::new();
    let mut series: Vec<Vec<[f64; 3]>> = vec![Vec::with_capacity(n); BONE_COUNT];
    let mut toes: [Vec<[f64; 3]>; 2] = [Vec::with_capacity(n), Vec::with_capacity(n)];
    for f in 0..n {
        let pos = motion.skeleton.fk(motion.root[f] - origin, &motion.global[f]);
        for b in BONES {
            series[b.idx()].push(vec_to_jm(pos[b.idx()]));
        }
        for side in [FOOT_L, FOOT_R] {
            let fb = EFFECTORS[side].chain.2;
            let [_, toe] = motion.skeleton.effector_points(side, pos[fb.idx()], motion.global[f][fb.idx()]);
            toes[side].push(vec_to_jm(toe));
        }
    }
    for b in BONES {
        points.insert(canonical(b).into(), json!(series[b.idx()]));
        let c: Vec<f64> = (0..n).map(|f| (confidence[f][b.idx()] * 1e3).round() / 1e3).collect();
        conf.insert(canonical(b).into(), json!(c));
        if o.rotations {
            // Tracks are sign-continuous already; start each with w >= 0.
            let sign = if motion.global[0][b.idx()].w < 0.0 { -1.0 } else { 1.0 };
            let q: Vec<[f64; 4]> = (0..n).map(|f| quat_to_jm(motion.global[f][b.idx()] * sign)).collect();
            rots.insert(canonical(b).into(), json!(q));
        }
    }
    let [toe_l, toe_r] = toes;
    points.insert("toe_tip.L".into(), json!(toe_l));
    points.insert("toe_tip.R".into(), json!(toe_r));

    let mut doc = json!({
        "format": "jm.ref/1",
        "name": o.name,
        "fps": motion.fps,
        "frame_count": n,
        "space": "jm",
        "points": points,
        "confidence": conf,
        "source": {"kind": o.kind, "estimator": o.estimator, "notes": o.notes},
    });
    if o.rotations {
        doc["rotations"] = Value::Object(rots);
    }
    if o.extensions {
        doc["contacts"] = contacts_json(contacts);
        doc["keys"] = json!(keys.frames);
    }
    doc
}

pub fn contacts_json(contacts: &[Contact]) -> Value {
    Value::Array(
        contacts
            .iter()
            .map(|c| json!({"effector": EFFECTORS[c.effector].name, "start": c.start, "end": c.end}))
            .collect(),
    )
}

/// Sparse reference keys: the poses an LLM would re-author from. Rotations
/// are local (relative to the parent), in jm space, relative to the T-pose.
pub fn keys_doc(motion: &Motion, contacts: &[Contact], keys: &KeyResult, name: &str) -> Value {
    let mut local: Vec<[DQuat; BONE_COUNT]> = motion.global.iter().map(to_local).collect();
    // Sign-continuous over time, starting with w >= 0.
    for b in 0..BONE_COUNT {
        if local[0][b].w < 0.0 {
            local[0][b] = -local[0][b];
        }
        for f in 1..local.len() {
            if local[f][b].dot(local[f - 1][b]) < 0.0 {
                local[f][b] = -local[f][b];
            }
        }
    }
    let origin = DVec3::new(motion.root[0].x, 0.0, motion.root[0].z);
    let hh = motion.skeleton.standing_hips_height();
    let mut out = Vec::new();
    for (i, &f) in keys.frames.iter().enumerate() {
        let mut rot = Map::new();
        for b in BONES {
            rot.insert(canonical(b).into(), json!(quat_to_jm(local[f][b.idx()])));
        }
        // Which body parts changed most since the previous key.
        let mut movers: Vec<(f64, &str)> = Vec::new();
        if i > 0 {
            let p = keys.frames[i - 1];
            for b in BONES {
                let d = local[p][b.idx()].angle_between(local[f][b.idx()]).to_degrees();
                if d >= 10.0 {
                    movers.push((d, canonical(b)));
                }
            }
            movers.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
            movers.truncate(5);
        }
        let down: Vec<&str> = contacts
            .iter()
            .filter(|c| c.start <= f && f <= c.end)
            .map(|c| EFFECTORS[c.effector].name)
            .collect();
        out.push(json!({
            "frame": f,
            "rank": keys.by_importance.iter().position(|&k| k == f),
            "time_s": r(f as f64 / motion.fps),
            "hips_pos": vec_to_jm(motion.root[f] - origin),
            "hips_height_frac": r(motion.root[f].y / hh),
            "contacts": down,
            "movers_since_prev": movers.iter().map(|(d, n)| json!({"bone": n, "deg": d.round()})).collect::<Vec<_>>(),
            "local_rot": rot,
        }));
    }
    json!({
        "format": "jm-mocap.keys/1",
        "name": name,
        "fps": motion.fps,
        "frame_count": motion.len(),
        "space": "jm",
        "interp": "smooth: cubic Hermite through the keys with finite-difference tangents (non-uniform Catmull-Rom), quaternion components then normalised; errors below are for this interpolation",
        "max_rot_err_deg": r(keys.max_rot_err_deg),
        "max_pos_err_m": r(keys.max_pos_err_m),
        "hit_key_limit": keys.hit_key_limit,
        "rank_note": "rank 0 and 1 are the clip ends; then lower rank = more important. The keys with rank < N are the best N-key summary; `levels` gives the error of each summary size",
        "levels": keys.levels.iter().map(|(k, p, d)| json!({"keys": k, "max_pos_err_m": r(*p), "max_rot_err_deg": (d * 10.0).round() / 10.0})).collect::<Vec<_>>(),
        "keys": out,
    })
}

pub struct Report {
    pub json: Value,
    pub text: String,
}

#[allow(clippy::too_many_arguments)]
pub fn report(
    name: &str,
    motion: &Motion,
    confidence: &[[f64; BONE_COUNT]],
    input: &InputStats,
    contacts: &[Contact],
    ground: &GroundStats,
    cleanup: &CleanupStats,
    keys: &KeyResult,
    foot_lock: bool,
    yaw_applied_deg: f64,
    despiked_bone_frames: usize,
) -> Report {
    let n = motion.len();
    let mut warnings: Vec<String> = Vec::new();
    let mut low: Vec<String> = Vec::new();
    let mut conf = Map::new();
    for b in BONES {
        let mean = (0..n).map(|f| confidence[f][b.idx()]).sum::<f64>() / n as f64;
        conf.insert(canonical(b).into(), json!((mean * 100.0).round() / 100.0));
        if mean < 0.5 {
            low.push(canonical(b).to_string());
        }
    }
    if !low.is_empty() {
        warnings.push(format!("low visibility (occluded or out of frame, treat as guesses): {}", low.join(", ")));
    }
    if input.flipped_frames_upper + input.flipped_frames_lower > 0 {
        warnings.push(format!(
            "estimator confused front/back on {} upper-body and {} lower-body frames; mirrored back for continuity, check turns there",
            input.flipped_frames_upper, input.flipped_frames_lower
        ));
    }
    if input.longest_gap_s > 0.25 {
        warnings.push(format!("no person detected for up to {:.2}s; bridged by interpolation", input.longest_gap_s));
    }
    if ground.tilt_clamped {
        warnings.push("ground tilt estimate exceeded 25deg and was clamped; check the result's lean".into());
    }
    if contacts.is_empty() {
        warnings.push("no floor contacts detected; floor height and contact locking are unreliable".into());
    }
    if cleanup.reach_clamped_frames > 0 {
        warnings.push(format!(
            "{} frames where a planted foot/hand was out of reach by up to {:.3}m (it was pulled in)",
            cleanup.reach_clamped_frames, cleanup.max_reach_error_m
        ));
    }
    if keys.hit_key_limit {
        warnings.push(format!(
            "key limit reached: keys rebuild the motion to within {:.1}deg / {:.3}m only",
            keys.max_rot_err_deg, keys.max_pos_err_m
        ));
    }
    let travel = motion.root[n - 1] - motion.root[0];
    let json = json!({
        "format": "jm-mocap.report/1",
        "name": name,
        "frames": n,
        "fps": motion.fps,
        "seconds": r((n - 1) as f64 / motion.fps),
        "input": input,
        "performer": {
            "standing_hips_height_m": r(motion.skeleton.standing_hips_height()),
            "thigh_m": r(motion.skeleton.thigh()),
            "shin_m": r(motion.skeleton.shin()),
        },
        "root_travel": vec_to_jm(travel),
        "yaw_applied_deg": r(yaw_applied_deg),
        "despiked_bone_frames": despiked_bone_frames,
        "contacts": contacts_json(contacts),
        "foot_lock": foot_lock,
        "ground": ground,
        "cleanup": cleanup,
        "keys": {"count": keys.frames.len(), "frames": keys.frames, "by_importance": keys.by_importance, "max_rot_err_deg": r(keys.max_rot_err_deg), "max_pos_err_m": r(keys.max_pos_err_m)},
        "mean_confidence": conf,
        "warnings": warnings,
    });
    let text = format!(
        "ok ref {name} | {n}f@{fps} {secs:.2}s\n\
         input: {src} src frames @{sfps:.1}fps, {miss} without person, longest gap {gap:.2}s, {spikes} glitch bone-frames repaired\n\
         root: travel left {tx:+.2} fwd {tf:+.2} up {tu:+.2} m | standing hips height {hh:.2}m | turned {yaw:+.0}deg to face fwd\n\
         ground: tilt removed {tilt:.1}deg from {sup} support samples\n\
         contacts: {nc} ({who}) | slide {sb:.3}->{sa:.3} m/s | pen {pb:.3}->{pa:.3} m | lock {fl}\n\
         keys: {nk} (max err {re:.1}deg {pe:.3}m){coarse}\n\
         warn: {warn}",
        fps = motion.fps,
        secs = (n - 1) as f64 / motion.fps,
        src = input.source_frames,
        sfps = input.source_fps,
        miss = input.frames_without_person,
        spikes = despiked_bone_frames,
        gap = input.longest_gap_s,
        yaw = yaw_applied_deg,
        tilt = ground.tilt_deg,
        sup = ground.support_samples,
        tx = travel.x,
        tf = travel.z,
        tu = travel.y,
        hh = motion.skeleton.standing_hips_height(),
        nc = contacts.len(),
        who = {
            let mut names: Vec<&str> = EFFECTORS.iter().enumerate().filter(|(e, _)| contacts.iter().any(|c| c.effector == *e)).map(|(_, x)| x.name).collect();
            if names.is_empty() {
                names.push("none");
            }
            names.join(" ")
        },
        sb = cleanup.foot_slide_before_m_s,
        sa = cleanup.foot_slide_after_m_s,
        pb = cleanup.penetration_before_m,
        pa = cleanup.penetration_after_m,
        fl = if foot_lock { "on" } else { "off" },
        nk = keys.frames.len(),
        coarse = {
            // Error of the coarse summaries, so the reader knows what a handful of poses captures.
            let parts: Vec<String> = [4usize, 8, 16]
                .iter()
                .filter(|&&k| k < keys.frames.len())
                .filter_map(|&k| keys.levels.iter().find(|l| l.0 == k).map(|l| format!("top {k}: {:.2}m", l.1)))
                .collect();
            if parts.is_empty() { String::new() } else { format!(" | {}", parts.join(", ")) }
        },
        re = keys.max_rot_err_deg,
        pe = keys.max_pos_err_m,
        warn = if warnings.is_empty() { "none".to_string() } else { warnings.join("; ") },
    );
    Report { json, text }
}

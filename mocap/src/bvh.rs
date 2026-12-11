//! BVH motion capture -> the same cleanup and `jm.ref/1` output as video.
//!
//! This opens two doors: clips from open motion-capture libraries, and the
//! output of any other capture tool that can export BVH (which is nearly all
//! of them), including better video-mocap systems than the built-in one.
//!
//! BVH gives each joint's rotation relative to the file's own rest pose. The
//! contract wants rotations relative to a normalized T-pose (arms along the
//! shoulder line, legs straight down, the rest as in the rest pose), so each
//! arm and leg bone gets a fixed correction: the shortest rotation from its
//! T-pose direction to its direction in the BVH rest pose.

use crate::landmarks::InputStats;
use crate::skeleton::{Bone, Skeleton, BONE_COUNT};
use glam::{DMat3, DQuat, DVec3};
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Chan {
    Xp,
    Yp,
    Zp,
    Xr,
    Yr,
    Zr,
}

#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub parent: Option<usize>,
    pub offset: DVec3,
    channels: Vec<Chan>,
    chan_start: usize,
    /// Offset of the End Site, for leaf joints.
    pub end_site: Option<DVec3>,
}

#[derive(Clone, Debug)]
pub struct Bvh {
    pub joints: Vec<Joint>,
    pub frame_time: f64,
    pub frames: Vec<Vec<f64>>,
}

impl Bvh {
    pub fn parse(text: &str) -> Result<Bvh, String> {
        let mut tok = text.split_whitespace().peekable();
        let mut next = |what: &str| tok.next().ok_or_else(|| format!("BVH ended early, expected {what}"));
        if !next("HIERARCHY")?.eq_ignore_ascii_case("HIERARCHY") {
            return Err("not a BVH file (no HIERARCHY)".into());
        }
        let mut joints: Vec<Joint> = Vec::new();
        let mut stack: Vec<usize> = Vec::new();
        let mut in_end_site = false;
        let mut chan_total = 0usize;
        let num = |s: &str| s.parse::<f64>().map_err(|_| format!("bad number '{s}' in BVH"));
        loop {
            let t = next("MOTION")?;
            match t.to_ascii_uppercase().as_str() {
                "ROOT" | "JOINT" => {
                    let name = next("joint name")?.to_string();
                    joints.push(Joint { name, parent: stack.last().copied(), offset: DVec3::ZERO, channels: Vec::new(), chan_start: 0, end_site: None });
                }
                "END" => {
                    next("Site")?;
                    in_end_site = true;
                }
                "{" => {
                    if !in_end_site {
                        stack.push(joints.len() - 1);
                    }
                }
                "}" => {
                    if in_end_site {
                        in_end_site = false;
                    } else {
                        stack.pop();
                    }
                }
                "OFFSET" => {
                    let v = DVec3::new(num(next("offset")?)?, num(next("offset")?)?, num(next("offset")?)?);
                    let cur = *stack.last().ok_or("OFFSET outside a joint")?;
                    if in_end_site {
                        joints[cur].end_site = Some(v);
                    } else {
                        joints[cur].offset = v;
                    }
                }
                "CHANNELS" => {
                    let n: usize = next("channel count")?.parse().map_err(|_| "bad channel count")?;
                    let cur = *stack.last().ok_or("CHANNELS outside a joint")?;
                    joints[cur].chan_start = chan_total;
                    for _ in 0..n {
                        let c = next("channel name")?;
                        joints[cur].channels.push(match c.to_ascii_lowercase().as_str() {
                            "xposition" => Chan::Xp,
                            "yposition" => Chan::Yp,
                            "zposition" => Chan::Zp,
                            "xrotation" => Chan::Xr,
                            "yrotation" => Chan::Yr,
                            "zrotation" => Chan::Zr,
                            other => return Err(format!("unknown BVH channel '{other}'")),
                        });
                    }
                    chan_total += n;
                }
                "MOTION" => break,
                other => return Err(format!("unexpected '{other}' in BVH hierarchy")),
            }
        }
        if joints.is_empty() {
            return Err("BVH has no joints".into());
        }
        let mut frame_count = 0usize;
        let mut frame_time = 0.0;
        // "Frames: N" and "Frame Time: T" in either order.
        for _ in 0..2 {
            let t = next("Frames")?;
            if t.eq_ignore_ascii_case("Frames:") {
                frame_count = next("frame count")?.parse().map_err(|_| "bad frame count")?;
            } else if t.eq_ignore_ascii_case("Frame") {
                next("Time:")?;
                frame_time = num(next("frame time")?)?;
            } else {
                return Err(format!("unexpected '{t}' in BVH motion header"));
            }
        }
        if !(frame_time > 0.0) {
            return Err("BVH frame time must be positive".into());
        }
        let mut frames = Vec::with_capacity(frame_count);
        for f in 0..frame_count {
            let mut row = Vec::with_capacity(chan_total);
            for _ in 0..chan_total {
                row.push(num(tok.next().ok_or_else(|| format!("BVH motion data ends in frame {f}"))?)?);
            }
            frames.push(row);
        }
        Ok(Bvh { joints, frame_time, frames })
    }

    /// Rest positions (all rotations zero) in file space.
    pub fn rest_positions(&self) -> Vec<DVec3> {
        let mut pos = vec![DVec3::ZERO; self.joints.len()];
        for (i, j) in self.joints.iter().enumerate() {
            pos[i] = j.parent.map(|p| pos[p]).unwrap_or(DVec3::ZERO) + j.offset;
        }
        pos
    }

    /// World positions and rotations of every joint at a frame, in file space.
    pub fn pose(&self, frame: usize) -> (Vec<DVec3>, Vec<DQuat>) {
        let row = &self.frames[frame];
        let n = self.joints.len();
        let mut pos = vec![DVec3::ZERO; n];
        let mut rot = vec![DQuat::IDENTITY; n];
        for (i, j) in self.joints.iter().enumerate() {
            let mut t = j.offset;
            let mut r = DQuat::IDENTITY;
            for (k, c) in j.channels.iter().enumerate() {
                let v = row[j.chan_start + k];
                match c {
                    Chan::Xp => t.x += v,
                    Chan::Yp => t.y += v,
                    Chan::Zp => t.z += v,
                    Chan::Xr => r *= DQuat::from_rotation_x(v.to_radians()),
                    Chan::Yr => r *= DQuat::from_rotation_y(v.to_radians()),
                    Chan::Zr => r *= DQuat::from_rotation_z(v.to_radians()),
                }
            }
            match j.parent {
                None => {
                    pos[i] = t;
                    rot[i] = r;
                }
                Some(p) => {
                    pos[i] = pos[p] + rot[p] * t;
                    rot[i] = (rot[p] * r).normalize();
                }
            }
        }
        (pos, rot)
    }
}

/// Lower-case letters and digits only, with any `prefix:` namespace removed.
fn clean(name: &str) -> String {
    let base = name.rsplit(':').next().unwrap_or(name);
    base.chars().filter(|c| c.is_ascii_alphanumeric()).collect::<String>().to_ascii_lowercase()
}

/// Which canonical bone a joint name means, if any. `side` forms tried:
/// leftX, lX, Xleft, Xl (and the same for right).
fn classify(name: &str) -> Option<&'static str> {
    let n = clean(name);
    let centre: [(&[&str], &str); 4] = [
        (&["hips", "hip", "pelvis"], "hips"),
        (&["neck", "neck1"], "neck"),
        (&["head"], "head"),
        (&["chest", "spine2", "upperchest"], "chest_hint"),
    ];
    for (names, bone) in centre {
        if names.contains(&n.as_str()) {
            return Some(bone);
        }
    }
    let limb: [(&[&str], [&str; 2]); 9] = [
        (&["upleg", "thigh", "upperleg", "femur"], ["upper_leg.L", "upper_leg.R"]),
        (&["leg", "shin", "lowerleg", "calf", "tibia", "knee"], ["lower_leg.L", "lower_leg.R"]),
        (&["foot", "ankle"], ["foot.L", "foot.R"]),
        (&["toebase", "toe", "toes", "ball"], ["toe.L", "toe.R"]),
        (&["arm", "upperarm", "uparm", "shldr", "humerus"], ["upper_arm.L", "upper_arm.R"]),
        (&["forearm", "lowerarm", "elbow", "radius"], ["lower_arm.L", "lower_arm.R"]),
        (&["hand", "wrist"], ["hand.L", "hand.R"]),
        (&["shoulder", "collar", "clavicle"], ["clavicle.L", "clavicle.R"]),
        (&["handindex1", "index1", "fingerbase", "handmiddle1", "middle1"], ["finger.L", "finger.R"]),
    ];
    for (stems, bones) in limb {
        for stem in stems {
            for (side, words) in [(0, ["left", "l"]), (1, ["right", "r"])] {
                for w in words {
                    if n == format!("{w}{stem}") || n == format!("{stem}{w}") {
                        return Some(bones[side]);
                    }
                }
            }
        }
    }
    None
}

pub struct BvhMotion {
    pub fps: f64,
    pub skeleton: Skeleton,
    pub root: Vec<DVec3>,
    pub global: Vec<[DQuat; BONE_COUNT]>,
    pub input: InputStats,
    /// Canonical bone -> BVH joint name actually used.
    pub mapping: Vec<(String, String)>,
    /// Factor applied to convert file units to metres.
    pub scale: f64,
    pub warnings: Vec<String>,
}

/// Convert a BVH clip to this crate's motion representation at `fps_out`.
/// `overrides` maps canonical names (e.g. "upper_arm.L") to BVH joint names.
pub fn to_motion(bvh: &Bvh, fps_out: f64, overrides: &HashMap<String, String>) -> Result<BvhMotion, String> {
    if bvh.frames.len() < 2 {
        return Err("BVH has fewer than 2 frames".into());
    }
    let mut warnings = Vec::new();

    // ---- Map joints.
    let mut map: HashMap<&'static str, usize> = HashMap::new();
    for (i, j) in bvh.joints.iter().enumerate() {
        if let Some(c) = classify(&j.name) {
            map.entry(c).or_insert(i);
        }
    }
    const KNOWN: [&str; 21] = [
        "hips", "neck", "head", "chest_hint", "upper_leg.L", "upper_leg.R", "lower_leg.L", "lower_leg.R", "foot.L", "foot.R",
        "toe.L", "toe.R", "upper_arm.L", "upper_arm.R", "lower_arm.L", "lower_arm.R", "hand.L", "hand.R", "clavicle.L",
        "clavicle.R", "finger.L",
    ];
    for (canon, joint) in overrides {
        let key = if canon == "chest" { "chest_hint" } else { canon.as_str() };
        let key = KNOWN.iter().chain(["finger.R"].iter()).find(|k| **k == key).ok_or_else(|| format!("--map: unknown canonical bone '{canon}'"))?;
        let idx = bvh.joints.iter().position(|j| &j.name == joint).ok_or_else(|| format!("--map: no joint named '{joint}' in the BVH"))?;
        map.insert(key, idx);
    }
    // Some skeletons call the upper arm "Shoulder" and have no separate arm joint.
    for (arm, clav) in [("upper_arm.L", "clavicle.L"), ("upper_arm.R", "clavicle.R")] {
        if !map.contains_key(arm) {
            if let Some(&c) = map.get(clav) {
                map.insert(arm, c);
            }
        }
    }
    if !map.contains_key("hips") {
        map.insert("hips", 0); // the root joint
    }
    let required = [
        "head", "upper_leg.L", "upper_leg.R", "lower_leg.L", "lower_leg.R", "foot.L", "foot.R", "upper_arm.L", "upper_arm.R",
        "lower_arm.L", "lower_arm.R", "hand.L", "hand.R",
    ];
    let missing: Vec<&str> = required.iter().copied().filter(|r| !map.contains_key(r)).collect();
    if !missing.is_empty() {
        let names: Vec<&str> = bvh.joints.iter().map(|j| j.name.as_str()).collect();
        return Err(format!(
            "could not find joints for: {}. Joints in the file: {}. Name them with --map, e.g. --map upper_arm.L=JointName",
            missing.join(", "),
            names.join(" ")
        ));
    }
    // Spine: the joints on the way from the hips up to the arms.
    let hips = map["hips"];
    let mut chain = Vec::new();
    let mut cur = bvh.joints[map["upper_arm.L"]].parent;
    while let Some(c) = cur {
        if c == hips {
            break;
        }
        if classify(&bvh.joints[c].name).map_or(true, |k| !k.starts_with("clavicle")) {
            chain.push(c);
        }
        cur = bvh.joints[c].parent;
    }
    chain.reverse(); // hips-side first
    let spine_j = chain.first().copied().unwrap_or(hips);
    let chest_j = map.get("chest_hint").copied().filter(|c| chain.contains(c)).or(chain.last().copied()).unwrap_or(hips);
    if chain.is_empty() {
        warnings.push("no spine joints between hips and arms; spine and chest follow the hips".into());
    }

    // ---- File space -> internal space (+Y up, facing +Z, left +X), from the rest pose.
    let rest = bvh.rest_positions();
    let up_hint = rest[map["head"]] - rest[hips];
    let up = if up_hint.y.abs() >= up_hint.z.abs() { DVec3::Y * up_hint.y.signum() } else { DVec3::Z * up_hint.z.signum() };
    let lat = rest[map["upper_leg.L"]] - rest[map["upper_leg.R"]];
    let lat = (lat - up * lat.dot(up)).try_normalize().ok_or("rest pose has both hips at the same point; cannot tell left from right")?;
    let fwd = lat.cross(up);
    let basis = DMat3::from_cols(lat, up, fwd).transpose(); // rows = lat, up, fwd
    let basis_q = DQuat::from_mat3(&basis);

    // ---- Units: rescale implausible statures to 1.7 m.
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for (i, j) in bvh.joints.iter().enumerate() {
        for p in [Some(rest[i]), j.end_site.map(|e| rest[i] + e)].into_iter().flatten() {
            lo = lo.min(p.dot(up));
            hi = hi.max(p.dot(up));
        }
    }
    let stature = hi - lo;
    let scale = if (1.2..=2.3).contains(&stature) { 1.0 } else { 1.7 / stature };
    let rest_i: Vec<DVec3> = rest.iter().map(|p| basis * *p * scale).collect();
    let floor_rest = lo * scale;

    // ---- Proportions from the rest pose.
    let d = |a: &str, b: &str| (rest_i[map[a]] - rest_i[map[b]]).length();
    let sh_mid = 0.5 * (rest_i[map["upper_arm.L"]] + rest_i[map["upper_arm.R"]]);
    let hip_mid = rest_i[hips];
    let ankle_h = (0.5 * (rest_i[map["foot.L"]].y + rest_i[map["foot.R"]].y) - floor_rest).max(0.02);
    let toe_point = |side: &str| -> Option<DVec3> {
        let foot = map[if side == "L" { "foot.L" } else { "foot.R" }];
        let toe = map.get(if side == "L" { "toe.L" } else { "toe.R" }).copied();
        match toe {
            Some(t) => Some(rest_i[t] + bvh.joints[t].end_site.map(|e| basis * e * scale).unwrap_or(DVec3::ZERO)),
            None => bvh.joints[foot].end_site.map(|e| rest_i[foot] + basis * e * scale),
        }
    };
    let foot_fwd = |side: &str| -> Option<DVec3> {
        let foot = map[if side == "L" { "foot.L" } else { "foot.R" }];
        toe_point(side).map(|t| t - rest_i[foot]).map(|v| DVec3::new(v.x, 0.0, v.z))
    };
    let foot_len = match (foot_fwd("L"), foot_fwd("R")) {
        (Some(a), Some(b)) => 0.5 * (a.length() + b.length()),
        _ => {
            warnings.push("no toe joints; foot length and direction are assumed".into());
            0.15 * scale.max(1.0).min(1.0)
        }
    };
    let hand_len = map.get("finger.L").map(|&f| (rest_i[f] - rest_i[map["hand.L"]]).length()).filter(|l| *l > 0.01).unwrap_or(0.09);
    let mut skeleton = Skeleton::from_measurements(
        (sh_mid - hip_mid).length(),
        d("upper_arm.L", "upper_arm.R"),
        d("upper_leg.L", "upper_leg.R"),
        0.5 * (d("lower_arm.L", "upper_arm.L") + d("lower_arm.R", "upper_arm.R")),
        0.5 * (d("hand.L", "lower_arm.L") + d("hand.R", "lower_arm.R")),
        0.5 * (d("lower_leg.L", "upper_leg.L") + d("lower_leg.R", "upper_leg.R")),
        0.5 * (d("foot.L", "lower_leg.L") + d("foot.R", "lower_leg.R")),
        (rest_i[map["head"]] - sh_mid).length(),
        DVec3::new(0.0, -ankle_h, -0.3 * foot_len),
        1.3 * foot_len,
        hand_len,
    );

    // ---- Per-bone source joint and T-pose correction.
    use Bone::*;
    let arc = |from: DVec3, to: DVec3| match to.try_normalize() {
        Some(t) => DQuat::from_rotation_arc(from, t),
        None => DQuat::IDENTITY,
    };
    let dir = |a: &str, b: &str| rest_i[map[b]] - rest_i[map[a]];
    let hand_dir = |side: &str, arm: &str| -> DVec3 {
        let (hand, finger) = if side == "L" { ("hand.L", "finger.L") } else { ("hand.R", "finger.R") };
        match map.get(finger) {
            Some(&f) if (rest_i[f] - rest_i[map[hand]]).length() > 1e-6 => rest_i[f] - rest_i[map[hand]],
            _ => dir(arm, hand),
        }
    };
    let neck_j = map.get("neck").copied();
    let src: [(Bone, usize, DQuat); BONE_COUNT] = [
        (Hips, hips, DQuat::IDENTITY),
        (Spine, spine_j, DQuat::IDENTITY),
        (Chest, chest_j, DQuat::IDENTITY),
        (Neck, neck_j.unwrap_or(chest_j), DQuat::IDENTITY),
        (Head, map["head"], DQuat::IDENTITY),
        (LeftUpperArm, map["upper_arm.L"], arc(DVec3::X, dir("upper_arm.L", "lower_arm.L"))),
        (LeftLowerArm, map["lower_arm.L"], arc(DVec3::X, dir("lower_arm.L", "hand.L"))),
        (LeftHand, map["hand.L"], arc(DVec3::X, hand_dir("L", "lower_arm.L"))),
        (RightUpperArm, map["upper_arm.R"], arc(-DVec3::X, dir("upper_arm.R", "lower_arm.R"))),
        (RightLowerArm, map["lower_arm.R"], arc(-DVec3::X, dir("lower_arm.R", "hand.R"))),
        (RightHand, map["hand.R"], arc(-DVec3::X, hand_dir("R", "lower_arm.R"))),
        (LeftUpperLeg, map["upper_leg.L"], arc(-DVec3::Y, dir("upper_leg.L", "lower_leg.L"))),
        (LeftLowerLeg, map["lower_leg.L"], arc(-DVec3::Y, dir("lower_leg.L", "foot.L"))),
        (LeftFoot, map["foot.L"], foot_fwd("L").map(|f| arc(DVec3::Z, f)).unwrap_or(DQuat::IDENTITY)),
        (RightUpperLeg, map["upper_leg.R"], arc(-DVec3::Y, dir("upper_leg.R", "lower_leg.R"))),
        (RightLowerLeg, map["lower_leg.R"], arc(-DVec3::Y, dir("lower_leg.R", "foot.R"))),
        (RightFoot, map["foot.R"], foot_fwd("R").map(|f| arc(DVec3::Z, f)).unwrap_or(DQuat::IDENTITY)),
    ];
    // Use the file's own joint offsets (taken back to the T-pose) rather than
    // the generic layout, so rebuilt joint positions match the file. Joints
    // this crate does not model (clavicles, extra spine joints) are folded
    // into fixed offsets, so their own motion is lost.
    for (b, j, _) in src {
        if let Some(p) = b.parent() {
            let (_, pj, pfix) = src[p.idx()];
            skeleton.offset[b.idx()] = pfix.inverse() * (rest_i[j] - rest_i[pj]);
        }
    }

    // Rest poses far from a T-pose make the twist assumption (palms down) shakier.
    let arm_off = dir("upper_arm.L", "lower_arm.L").try_normalize().map(|v| v.dot(DVec3::X).clamp(-1.0, 1.0).acos().to_degrees()).unwrap_or(0.0);
    if arm_off > 60.0 {
        warnings.push(format!("rest pose arms are {arm_off:.0} deg from a T-pose; forearm and hand twist may be off"));
    }

    // ---- Sample at the output rate.
    let src_fps = 1.0 / bvh.frame_time;
    let duration = (bvh.frames.len() - 1) as f64 * bvh.frame_time;
    // Frame times in files are rounded (e.g. 0.0333333), so allow a little slack.
    let n = (duration * fps_out + 1e-3).floor() as usize + 1;
    let convert = |frame: usize| -> (DVec3, [DQuat; BONE_COUNT]) {
        let (pos, rot) = bvh.pose(frame);
        let mut g = [DQuat::IDENTITY; BONE_COUNT];
        for (b, j, fix) in src {
            // Change of basis for the rotation, then the T-pose correction.
            g[b.idx()] = (basis_q * rot[j] * basis_q.inverse() * fix).normalize();
        }
        (basis * pos[hips] * scale, g)
    };
    let mut root = Vec::with_capacity(n);
    let mut global: Vec<[DQuat; BONE_COUNT]> = Vec::with_capacity(n);
    for k in 0..n {
        let t = k as f64 / fps_out * src_fps;
        let f0 = (t.floor() as usize).min(bvh.frames.len() - 2);
        let a = (t - f0 as f64).clamp(0.0, 1.0);
        let (p0, g0) = convert(f0);
        let (p1, g1) = convert(f0 + 1);
        let mut g = [DQuat::IDENTITY; BONE_COUNT];
        for b in 0..BONE_COUNT {
            let q1 = if g0[b].dot(g1[b]) < 0.0 { -g1[b] } else { g1[b] };
            g[b] = g0[b].slerp(q1, a);
            if let Some(prev) = global.last() {
                if g[b].dot(prev[b]) < 0.0 {
                    g[b] = -g[b];
                }
            }
        }
        if neck_j.is_none() {
            g[Neck.idx()] = g[Chest.idx()].slerp(g[Head.idx()], 0.5);
        }
        root.push(p0.lerp(p1, a));
        global.push(g);
    }

    let name = |j: usize| bvh.joints[j].name.clone();
    let mut mapping: Vec<(String, String)> = src.iter().map(|(b, j, _)| (crate::export::canonical(*b).to_string(), name(*j))).collect();
    if neck_j.is_none() {
        mapping[Neck.idx()].1 = "(none: halfway between chest and head)".into();
    }
    Ok(BvhMotion {
        fps: fps_out,
        skeleton,
        root,
        global,
        input: InputStats { source_frames: bvh.frames.len(), source_fps: src_fps, ..Default::default() },
        mapping,
        scale,
        warnings,
    })
}

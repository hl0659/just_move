//! Landmarks -> bone rotations (global, relative to the T-pose), root
//! trajectory and performer proportions.

use crate::landmarks::*;
use crate::skeleton::{Bone, Skeleton, BONE_COUNT};
use glam::{DMat3, DQuat, DVec3};

const X: DVec3 = DVec3::X;
const Y: DVec3 = DVec3::Y;
const Z: DVec3 = DVec3::Z;

/// Rotation R with R*primary_rest = primary_obs (exactly) and R*secondary_rest
/// as close to secondary_obs as possible. None if an input is degenerate.
pub fn frame_from(primary_rest: DVec3, secondary_rest: DVec3, primary_obs: DVec3, secondary_obs: DVec3) -> Option<DQuat> {
    let basis = |p: DVec3, s: DVec3| -> Option<DMat3> {
        let a = p.try_normalize()?;
        let b = perp(s, a)?;
        Some(DMat3::from_cols(a, b, a.cross(b)))
    };
    let rest = basis(primary_rest, secondary_rest)?;
    let obs = basis(primary_obs, secondary_obs)?;
    Some(DQuat::from_mat3(&(obs * rest.transpose())).normalize())
}

/// Unit component of `v` perpendicular to unit `axis`; None if (nearly) parallel.
fn perp(v: DVec3, axis: DVec3) -> Option<DVec3> {
    let p = v - axis * v.dot(axis);
    if p.length() < 1e-4 * v.length().max(1e-9) || p.length() < 1e-9 {
        None
    } else {
        Some(p.normalize())
    }
}

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Twist reference for the upper segment of a hinge limb (upper arm, thigh).
/// The bend plane defines twist when the joint is bent; near full extension
/// that plane is ill-defined, so blend toward `fallback` (a hint from the
/// distal segment) and finally the previous frame's solution.
fn hinge_hint(upper: DVec3, lower: DVec3, bend_sign: f64, fallback: Option<DVec3>) -> Option<DVec3> {
    let u = upper.try_normalize()?;
    let l = lower.try_normalize()?;
    let sin_bend = u.cross(l).length();
    let w = smoothstep(0.12, 0.35, sin_bend); // ~7 deg .. ~20 deg of flexion
    let bend = perp(l, u).map(|p| p * bend_sign);
    let fb = fallback.and_then(|f| perp(f, u));
    match (bend, fb) {
        (Some(b), Some(f)) => (b * w + f * (1.0 - w)).try_normalize().or(Some(b)),
        (Some(b), None) => (w > 0.0).then_some(b),
        (None, f) => f,
    }
}

/// One frame of landmarks -> global rotations. `prev` supplies continuity
/// when a frame is degenerate for some bone.
pub fn solve_frame(lm: &[DVec3; LM], prev: Option<&[DQuat; BONE_COUNT]>) -> [DQuat; BONE_COUNT] {
    use Bone::*;
    let mut g = [DQuat::IDENTITY; BONE_COUNT];
    let keep = |b: Bone| prev.map(|p| p[b.idx()]).unwrap_or(DQuat::IDENTITY);

    let hip_mid = 0.5 * (lm[L_HIP] + lm[R_HIP]);
    let sh_mid = 0.5 * (lm[L_SHOULDER] + lm[R_SHOULDER]);
    let spine_up = sh_mid - hip_mid;

    // Torso: pelvis follows the hip line, chest follows the shoulder line,
    // both share the hip->shoulder direction as "up". The spine bone takes
    // half of the difference.
    g[Hips.idx()] = frame_from(X, Y, lm[L_HIP] - lm[R_HIP], spine_up).unwrap_or(keep(Hips));
    g[Chest.idx()] = frame_from(X, Y, lm[L_SHOULDER] - lm[R_SHOULDER], spine_up).unwrap_or(keep(Chest));
    g[Spine.idx()] = g[Hips.idx()].slerp(g[Chest.idx()], 0.5);

    // Head from ears (lateral axis) and nose (forward).
    let ear_mid = 0.5 * (lm[L_EAR] + lm[R_EAR]);
    g[Head.idx()] = frame_from(X, Z, lm[L_EAR] - lm[R_EAR], lm[NOSE] - ear_mid).unwrap_or(keep(Head));
    g[Neck.idx()] = g[Chest.idx()].slerp(g[Head.idx()], 0.5);

    // Arms. Rest: along +/-X, palms down, so the elbow flexes the forearm
    // toward +Z and the index knuckle is in front (+Z) of the pinky knuckle.
    let arms = [
        (LeftUpperArm, LeftLowerArm, LeftHand, L_SHOULDER, L_ELBOW, L_WRIST, L_INDEX, L_PINKY, X),
        (RightUpperArm, RightLowerArm, RightHand, R_SHOULDER, R_ELBOW, R_WRIST, R_INDEX, R_PINKY, -X),
    ];
    for (ub, lb, hb, s, e, w, ix, pk, rest_dir) in arms {
        let upper = lm[e] - lm[s];
        let lower = lm[w] - lm[e];
        let knuckles = lm[ix] - lm[pk];
        let hand_dir = 0.5 * (lm[ix] + lm[pk]) - lm[w];
        g[ub.idx()] = hinge_hint(upper, lower, 1.0, Some(knuckles))
            .and_then(|h| frame_from(rest_dir, Z, upper, h))
            .unwrap_or(keep(ub));
        g[lb.idx()] = frame_from(rest_dir, Z, lower, knuckles)
            .or_else(|| frame_from(rest_dir, Z, lower, g[ub.idx()] * Z))
            .unwrap_or(keep(lb));
        g[hb.idx()] = frame_from(rest_dir, Z, hand_dir, knuckles).unwrap_or(g[lb.idx()]);
    }

    // Legs. Rest: along -Y, toes forward (+Z); the knee flexes the shin backward.
    let legs = [
        (LeftUpperLeg, LeftLowerLeg, LeftFoot, L_HIP, L_KNEE, L_ANKLE, L_HEEL, L_TOE),
        (RightUpperLeg, RightLowerLeg, RightFoot, R_HIP, R_KNEE, R_ANKLE, R_HEEL, R_TOE),
    ];
    for (ub, lb, fb, h, k, a, heel, toe) in legs {
        let upper = lm[k] - lm[h];
        let lower = lm[a] - lm[k];
        let foot_fwd = lm[toe] - lm[heel];
        g[ub.idx()] = hinge_hint(upper, lower, -1.0, Some(foot_fwd))
            .and_then(|hint| frame_from(-Y, Z, upper, hint))
            .unwrap_or(keep(ub));
        g[lb.idx()] = frame_from(-Y, Z, lower, foot_fwd)
            .or_else(|| frame_from(-Y, Z, lower, g[ub.idx()] * Z))
            .unwrap_or(keep(lb));
        g[fb.idx()] = frame_from(Z, Y, foot_fwd, -lower).unwrap_or(g[lb.idx()]);
    }
    g
}

/// Solve every frame and make quaternion signs continuous over time.
pub fn solve_rotations(track: &Track) -> Vec<[DQuat; BONE_COUNT]> {
    let mut out: Vec<[DQuat; BONE_COUNT]> = Vec::with_capacity(track.len());
    for f in 0..track.len() {
        let mut g = solve_frame(&track.world[f], out.last());
        if let Some(p) = out.last() {
            for b in 0..BONE_COUNT {
                if g[b].dot(p[b]) < 0.0 {
                    g[b] = -g[b];
                }
            }
        }
        out.push(g);
    }
    out
}

fn median(mut v: Vec<f64>) -> f64 {
    v.retain(|x| x.is_finite());
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[v.len() / 2]
}

/// Performer proportions as medians over the clip (left/right averaged).
pub fn measure_skeleton(track: &Track, global: &[[DQuat; BONE_COUNT]]) -> Skeleton {
    let seg = |a: usize, b: usize| median(track.world.iter().map(|l| (l[a] - l[b]).length()).collect());
    let both = |a: (usize, usize), b: (usize, usize)| 0.5 * (seg(a.0, a.1) + seg(b.0, b.1));
    let torso = median(
        track.world.iter().map(|l| (0.5 * (l[L_SHOULDER] + l[R_SHOULDER]) - 0.5 * (l[L_HIP] + l[R_HIP])).length()).collect(),
    );
    let neck_to_head = median(
        track.world.iter().map(|l| (0.5 * (l[L_EAR] + l[R_EAR]) - 0.5 * (l[L_SHOULDER] + l[R_SHOULDER])).length()).collect(),
    );
    // Heel position in the foot frame, and heel->toe length.
    let mut heel = [Vec::new(), Vec::new(), Vec::new()];
    for (f, l) in track.world.iter().enumerate() {
        for (fb, a, h) in [(Bone::LeftFoot, L_ANKLE, L_HEEL), (Bone::RightFoot, R_ANKLE, R_HEEL)] {
            let v = global[f][fb.idx()].inverse() * (l[h] - l[a]);
            heel[0].push(v.x);
            heel[1].push(v.y);
            heel[2].push(v.z);
        }
    }
    let [hx, hy, hz] = heel;
    let _ = hx; // lateral heel offset is averaged out to zero (left/right symmetric)
    let heel_off = DVec3::new(0.0, median(hy).min(-0.01), median(hz));
    Skeleton::from_measurements(
        torso,
        seg(L_SHOULDER, R_SHOULDER),
        seg(L_HIP, R_HIP),
        both((L_SHOULDER, L_ELBOW), (R_SHOULDER, R_ELBOW)),
        both((L_ELBOW, L_WRIST), (R_ELBOW, R_WRIST)),
        both((L_HIP, L_KNEE), (R_HIP, R_KNEE)),
        both((L_KNEE, L_ANKLE), (R_KNEE, R_ANKLE)),
        neck_to_head,
        heel_off,
        both((L_HEEL, L_TOE), (R_HEEL, R_TOE)),
        median(
            track
                .world
                .iter()
                .flat_map(|l| [(0.5 * (l[L_INDEX] + l[L_PINKY]) - l[L_WRIST]).length(), (0.5 * (l[R_INDEX] + l[R_PINKY]) - l[R_WRIST]).length()])
                .collect(),
        ),
    )
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RootMotion {
    /// Recover the full camera-space trajectory (depth from apparent size).
    Full,
    /// Keep sideways and vertical travel, drop the (noisy) depth estimate.
    NoDepth,
    /// Keep the hips at a fixed point; only the pose moves.
    None,
}

/// Hips trajectory in internal space (camera-relative, metres).
///
/// For each frame, finds the translation T that best explains the 2D
/// landmarks as a pinhole projection of the hip-centred 3D landmarks
/// (weighted linear least squares over the main body joints):
///   focal * (X + Tx) = du * (Z + Tz),  focal * (Y + Ty) = dv * (Z + Tz)
/// The focal length comes from an assumed horizontal field of view; a wrong
/// assumption scales depth (and with it sideways travel) but not the pose.
pub fn solve_root(track: &Track, fov_deg: f64, mode: RootMotion) -> Vec<DVec3> {
    let n = track.len();
    if mode == RootMotion::None {
        return vec![DVec3::ZERO; n];
    }
    const JOINTS: [usize; 12] = [
        L_SHOULDER, R_SHOULDER, L_ELBOW, R_ELBOW, L_WRIST, R_WRIST, L_HIP, R_HIP, L_KNEE, R_KNEE, L_ANKLE, R_ANKLE,
    ];
    let focal = 0.5 * track.width / (0.5 * fov_deg.to_radians()).tan();
    let (cx, cy) = (0.5 * track.width, 0.5 * track.height);
    // Camera coordinates: x right, y down, z = depth. Internal = (x, -y, -z).
    let cam = |f: usize, j: usize| {
        let p = track.world[f][j];
        (p.x, -p.y, -p.z, track.image[f][j].x - cx, track.image[f][j].y - cy, track.vis[f][j].max(0.05))
    };
    let full = |f: usize| -> Option<DVec3> {
        let mut ata = DMat3::ZERO;
        let mut atb = DVec3::ZERO;
        for j in JOINTS {
            let (x, y, z, du, dv, w) = cam(f, j);
            for (row, rhs) in [(DVec3::new(focal, 0.0, -du), du * z - focal * x), (DVec3::new(0.0, focal, -dv), dv * z - focal * y)] {
                ata += DMat3::from_cols(row * row.x, row * row.y, row * row.z) * w;
                atb += row * rhs * w;
            }
        }
        (ata.determinant().abs() > 1e-9).then(|| ata.inverse() * atb).filter(|t| t.is_finite() && t.z > 0.0)
    };
    let mut t_cam: Vec<Option<DVec3>> = (0..n).map(full).collect();
    let typical = median(t_cam.iter().flatten().map(|t| t.z).collect());
    if mode == RootMotion::NoDepth || typical <= 0.0 {
        let depth = if typical > 0.0 { typical } else { 3.0 };
        for (f, t) in t_cam.iter_mut().enumerate() {
            // With depth fixed, sideways/vertical offsets follow directly.
            let (mut sx, mut sy, mut sw) = (0.0, 0.0, 0.0);
            for j in JOINTS {
                let (x, y, z, du, dv, w) = cam(f, j);
                sx += w * (du * (z + depth) / focal - x);
                sy += w * (dv * (z + depth) / focal - y);
                sw += w;
            }
            *t = Some(DVec3::new(sx / sw, sy / sw, depth));
        }
    }
    // Bridge frames where the solve failed with the nearest good value.
    let mut last = t_cam.iter().flatten().next().copied().unwrap_or(DVec3::new(0.0, 0.0, 3.0));
    t_cam
        .into_iter()
        .map(|t| {
            last = t.unwrap_or(last);
            DVec3::new(last.x, -last.y, -last.z)
        })
        .collect()
}

pub fn smooth_vec3(v: &mut [DVec3], fps: f64, cutoff_hz: [f64; 3]) {
    let mut buf = vec![0.0; v.len()];
    for axis in 0..3 {
        for (i, p) in v.iter().enumerate() {
            buf[i] = p[axis];
        }
        crate::filter::lowpass_zero_phase(&mut buf, fps, cutoff_hz[axis]);
        for (i, p) in v.iter_mut().enumerate() {
            p[axis] = buf[i];
        }
    }
}

/// Remove short rotation glitches: runs of up to `max_run` frames where a
/// bone snaps far away from both the frame before and the frame after the
/// run, while those two agree with each other. Typical causes are a
/// left/right or front/back flip in the estimator for a frame or two, or a
/// twist reference passing through a degenerate configuration. The run is
/// replaced by interpolation. A change that persists is a real move and is
/// left alone. Returns the number of bone-frames repaired.
pub fn despike(global: &mut [[DQuat; BONE_COUNT]], max_run: usize, min_jump_deg: f64) -> usize {
    let n = global.len();
    let mut repaired = 0;
    for b in 0..BONE_COUNT {
        for run in 1..=max_run {
            let mut f = 1;
            while f + run < n {
                let (before, after) = (global[f - 1][b], global[f + run][b]);
                let span = before.angle_between(after).to_degrees();
                let smallest_jump = (0..run)
                    .map(|i| {
                        let expect = before.slerp(after, (i + 1) as f64 / (run + 1) as f64);
                        global[f + i][b].angle_between(expect).to_degrees()
                    })
                    .fold(f64::INFINITY, f64::min);
                if smallest_jump > min_jump_deg.max(2.0 * span) {
                    for i in 0..run {
                        global[f + i][b] = before.slerp(after, (i + 1) as f64 / (run + 1) as f64);
                    }
                    repaired += run;
                    f += run;
                }
                f += 1;
            }
        }
    }
    repaired
}

/// Glitch repair for the first and last frames of a clip, where [`despike`]
/// has no second neighbour to compare with: if a bone turns faster than
/// `max_step_deg` per frame within `max_run` frames of an edge, the frames
/// from that step out to the edge hold the last trusted rotation. Returns the
/// number of bone-frames replaced.
pub fn despike_edges(global: &mut [[DQuat; BONE_COUNT]], max_run: usize, max_step_deg: f64) -> usize {
    let n = global.len();
    if n < 2 * max_run + 2 {
        return 0;
    }
    let mut repaired = 0;
    for b in 0..BONE_COUNT {
        // Tail: the earliest too-fast step among the last `max_run` steps.
        if let Some(k) = (n - max_run..n).find(|&k| global[k - 1][b].angle_between(global[k][b]).to_degrees() > max_step_deg) {
            let hold = global[k - 1][b];
            for f in k..n {
                global[f][b] = hold;
            }
            repaired += n - k;
        }
        // Head: the latest too-fast step among the first `max_run` steps.
        if let Some(k) = (1..=max_run).rev().find(|&k| global[k - 1][b].angle_between(global[k][b]).to_degrees() > max_step_deg) {
            let hold = global[k][b];
            for f in 0..k {
                global[f][b] = hold;
            }
            repaired += k;
        }
    }
    repaired
}

/// Zero-phase low-pass on rotations (component-wise on sign-continuous
/// quaternions, then renormalised).
pub fn smooth_rotations(global: &mut [[DQuat; BONE_COUNT]], fps: f64, cutoff_hz: f64) {
    let n = global.len();
    let mut buf = vec![0.0; n];
    for b in 0..BONE_COUNT {
        for f in 1..n {
            if global[f][b].dot(global[f - 1][b]) < 0.0 {
                global[f][b] = -global[f][b];
            }
        }
        let mut comps = vec![[0.0; 4]; n];
        for c in 0..4 {
            for f in 0..n {
                buf[f] = global[f][b].to_array()[c];
            }
            crate::filter::lowpass_zero_phase(&mut buf, fps, cutoff_hz);
            for f in 0..n {
                comps[f][c] = buf[f];
            }
        }
        for f in 0..n {
            global[f][b] = DQuat::from_array(comps[f]).normalize();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn despike_removes_glitches_and_keeps_real_moves() {
        let n = 60;
        let truth = |f: usize| DQuat::from_rotation_y(0.02 * f as f64) * DQuat::from_rotation_x(if f >= 40 { 1.2 } else { 0.0 });
        let mut track: Vec<[DQuat; BONE_COUNT]> = (0..n).map(|f| [truth(f); BONE_COUNT]).collect();
        // A two-frame 100 degree glitch on one bone; frame 40 is a real, lasting 69 degree snap on all.
        for f in [10, 11] {
            track[f][3] = truth(f) * DQuat::from_rotation_z(100f64.to_radians());
        }
        let repaired = despike(&mut track, 3, 25.0);
        assert_eq!(repaired, 2);
        for f in 0..n {
            for b in 0..BONE_COUNT {
                let err = track[f][b].angle_between(truth(f)).to_degrees();
                assert!(err < 1.0, "frame {f} bone {b}: {err} deg");
            }
        }
    }

    #[test]
    fn edge_glitches_are_held_and_fast_real_edges_are_kept() {
        let n = 30;
        // 20 deg per frame (600 deg/s at 30 fps) is fast but real: it must survive at both ends.
        let truth = |f: usize| DQuat::from_rotation_y((20.0 * f as f64).to_radians());
        let mut track: Vec<[DQuat; BONE_COUNT]> = (0..n).map(|f| [truth(f); BONE_COUNT]).collect();
        track[n - 1][5] = truth(n - 1) * DQuat::from_rotation_z(110f64.to_radians());
        track[0][7] = truth(0) * DQuat::from_rotation_x(90f64.to_radians());
        track[1][7] = truth(1) * DQuat::from_rotation_x(90f64.to_radians());
        let repaired = despike_edges(&mut track, 3, 1500.0 / 30.0);
        assert_eq!(repaired, 3);
        assert!(track[n - 1][5].angle_between(truth(n - 2)) < 1e-6);
        assert!(track[0][7].angle_between(truth(2)) < 1e-6 && track[1][7].angle_between(truth(2)) < 1e-6);
        for f in 0..n {
            for b in (0..BONE_COUNT).filter(|b| *b != 5 && *b != 7) {
                assert!(track[f][b].angle_between(truth(f)) < 1e-6);
            }
        }
    }
}

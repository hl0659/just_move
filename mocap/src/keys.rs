//! Key reduction: pick the few frames ("reference keys") from which the
//! dense motion can be rebuilt within a tolerance. This is what lets an LLM
//! treat captured motion as a short list of timed poses to re-author, rather
//! than an opaque wall of baked samples. Keys are ranked, so the first few
//! are a coarse summary (the main poses) and later ones add detail.

use crate::cleanup::{Contact, Motion};
use crate::skeleton::{to_global, to_local, BONE_COUNT};
use glam::{DQuat, DVec3};

#[derive(Clone, Debug)]
pub struct KeyParams {
    /// Largest allowed per-bone rotation error between keys, degrees. Loose
    /// by default: it mainly guards twist, which moves no joint.
    pub rot_tol_deg: f64,
    /// Largest allowed position error of any joint (including the hips), as
    /// a fraction of standing hips height. This is the main criterion: it is
    /// what the eye sees, and it is insensitive to jittery hand orientation.
    pub pos_tol_frac: f64,
    pub max_keys: usize,
}

impl Default for KeyParams {
    fn default() -> Self {
        KeyParams { rot_tol_deg: 20.0, pos_tol_frac: 0.05, max_keys: 40 }
    }
}

#[derive(Clone, Debug)]
pub struct KeyResult {
    pub frames: Vec<usize>,
    /// Worst remaining errors when the motion is rebuilt from the keys with
    /// smooth (Catmull-Rom style) interpolation: per-bone rotation, and
    /// position of any joint.
    pub max_rot_err_deg: f64,
    pub max_pos_err_m: f64,
    /// True if `max_keys` was hit before the tolerances were met.
    pub hit_key_limit: bool,
    /// Key frames in order of importance: the two ends first, then each
    /// frame in the order the reduction added it (biggest error first). The
    /// first N entries are the best N-key summary this method finds.
    pub by_importance: Vec<usize>,
    /// (key count, worst joint position error m, worst rotation error deg)
    /// after each key was added, so a reader can pick a level of detail.
    pub levels: Vec<(usize, f64, f64)>,
}

/// Smooth interpolation through keys: cubic Hermite with finite-difference
/// tangents (non-uniform Catmull-Rom), i.e. roughly what "auto" handles give
/// an animator. `keys` are sorted frame numbers; `value(k)` is the sample at
/// key index k. Returns the value at frame `f`, which lies in segment `seg`
/// (between keys[seg] and keys[seg + 1]).
fn hermite<const N: usize>(keys: &[usize], value: &dyn Fn(usize) -> [f64; N], seg: usize, f: usize) -> [f64; N] {
    let t = |k: usize| keys[k] as f64;
    let (p0, p1) = (value(seg), value(seg + 1));
    let tangent = |k: usize| -> [f64; N] {
        let (lo, hi) = (k.saturating_sub(1), (k + 1).min(keys.len() - 1));
        let (a, b) = (value(lo), value(hi));
        let dt = t(hi) - t(lo);
        std::array::from_fn(|i| if dt > 0.0 { (b[i] - a[i]) / dt } else { 0.0 })
    };
    let (m0, m1) = (tangent(seg), tangent(seg + 1));
    let h = t(seg + 1) - t(seg);
    let u = (f as f64 - t(seg)) / h;
    let (u2, u3) = (u * u, u * u * u);
    let (h00, h10, h01, h11) = (2.0 * u3 - 3.0 * u2 + 1.0, u3 - 2.0 * u2 + u, -2.0 * u3 + 3.0 * u2, u3 - u2);
    std::array::from_fn(|i| h00 * p0[i] + h10 * h * m0[i] + h01 * p1[i] + h11 * h * m1[i])
}

/// Rebuild every frame from the key frames (local rotations and hips position).
pub fn rebuild(local: &[[DQuat; BONE_COUNT]], root: &[DVec3], keys: &[usize]) -> (Vec<[DQuat; BONE_COUNT]>, Vec<DVec3>) {
    let n = local.len();
    let mut out_local = Vec::with_capacity(n);
    let mut out_root = Vec::with_capacity(n);
    let mut seg = 0;
    for f in 0..n {
        while seg + 2 < keys.len() && keys[seg + 1] < f {
            seg += 1;
        }
        let mut pose = [DQuat::IDENTITY; BONE_COUNT];
        for (b, q) in pose.iter_mut().enumerate() {
            let v = hermite::<4>(keys, &|k| local[keys[k]][b].to_array(), seg, f);
            *q = DQuat::from_array(v).normalize();
        }
        out_local.push(pose);
        out_root.push(DVec3::from_array(hermite::<3>(keys, &|k| root[keys[k]].to_array(), seg, f)));
    }
    (out_local, out_root)
}

pub fn reduce(motion: &Motion, contacts: &[Contact], p: &KeyParams) -> KeyResult {
    let n = motion.len();
    let mut local: Vec<[DQuat; BONE_COUNT]> = motion.global.iter().map(to_local).collect();
    for f in 1..n {
        for b in 0..BONE_COUNT {
            if local[f][b].dot(local[f - 1][b]) < 0.0 {
                local[f][b] = -local[f][b];
            }
        }
    }
    let pos_tol = p.pos_tol_frac * motion.skeleton.standing_hips_height();
    let truth: Vec<[DVec3; BONE_COUNT]> = (0..n).map(|f| motion.skeleton.fk(motion.root[f], &motion.global[f])).collect();

    // Start from the two ends. Contact timing is carried separately (the
    // `contacts` list), so contact changes are not forced to be keys.
    let _ = contacts;
    let mut keys: Vec<usize> = vec![0, n - 1];

    let mut result = KeyResult {
        frames: Vec::new(),
        max_rot_err_deg: 0.0,
        max_pos_err_m: 0.0,
        hit_key_limit: false,
        by_importance: vec![0, n - 1],
        levels: Vec::new(),
    };
    loop {
        // Rebuild the clip from the current keys and find the worst frame,
        // scored relative to the tolerances.
        let (re_local, re_root) = rebuild(&local, &motion.root, &keys);
        let (mut worst, mut worst_score) = (None, 1.0);
        let (mut max_rot, mut max_pos) = (0.0f64, 0.0f64);
        for f in 0..n {
            let mut rot: f64 = 0.0;
            for b in 0..BONE_COUNT {
                rot = rot.max(re_local[f][b].angle_between(local[f][b]).to_degrees());
            }
            let joints = motion.skeleton.fk(re_root[f], &to_global(&re_local[f]));
            let pos = joints.iter().zip(&truth[f]).map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max);
            max_rot = max_rot.max(rot);
            max_pos = max_pos.max(pos);
            let score = (rot / p.rot_tol_deg).max(pos / pos_tol);
            if score > worst_score && keys.binary_search(&f).is_err() {
                worst_score = score;
                worst = Some(f);
            }
        }
        result.max_rot_err_deg = max_rot;
        result.max_pos_err_m = max_pos;
        result.levels.push((keys.len(), max_pos, max_rot));
        match worst {
            None => break,
            Some(_) if keys.len() >= p.max_keys => {
                result.hit_key_limit = true;
                break;
            }
            Some(f) => {
                let at = keys.partition_point(|&k| k < f);
                keys.insert(at, f);
                result.by_importance.push(f);
            }
        }
    }
    result.frames = keys;
    result
}

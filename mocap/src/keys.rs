//! Key reduction: pick the few frames ("reference keys") from which the
//! dense motion can be rebuilt within a tolerance. This is what lets an LLM
//! treat captured motion as a short list of timed poses to re-author, rather
//! than an opaque wall of baked samples.

use crate::cleanup::{Contact, Motion};
use crate::skeleton::{to_local, BONE_COUNT};
use glam::{DQuat, DVec3};

#[derive(Clone, Debug)]
pub struct KeyParams {
    /// Largest allowed per-bone rotation error between keys, degrees.
    pub rot_tol_deg: f64,
    /// Largest allowed hips position error, as a fraction of standing hips height.
    pub pos_tol_frac: f64,
    pub max_keys: usize,
}

impl Default for KeyParams {
    fn default() -> Self {
        KeyParams { rot_tol_deg: 8.0, pos_tol_frac: 0.03, max_keys: 40 }
    }
}

#[derive(Clone, Debug)]
pub struct KeyResult {
    pub frames: Vec<usize>,
    /// Worst remaining errors when the motion is rebuilt from the keys with
    /// linear interpolation (slerp for rotations).
    pub max_rot_err_deg: f64,
    pub max_pos_err_m: f64,
    /// True if `max_keys` was hit before the tolerances were met.
    pub hit_key_limit: bool,
}

pub fn reduce(motion: &Motion, contacts: &[Contact], p: &KeyParams) -> KeyResult {
    let n = motion.len();
    let local: Vec<[DQuat; BONE_COUNT]> = motion.global.iter().map(to_local).collect();
    let pos_tol = p.pos_tol_frac * motion.skeleton.standing_hips_height();

    // Errors of rebuilding frame f from keys a..b, as (rotation deg, position m).
    let err = |a: usize, b: usize, f: usize| -> (f64, f64) {
        let t = (f - a) as f64 / (b - a) as f64;
        let mut rot: f64 = 0.0;
        for i in 0..BONE_COUNT {
            rot = rot.max(local[a][i].slerp(local[b][i], t).angle_between(local[f][i]).to_degrees());
        }
        let pos: DVec3 = motion.root[a].lerp(motion.root[b], t) - motion.root[f];
        (rot, pos.length())
    };

    // Always key the ends and every contact change, so timing of footfalls survives.
    let mut keys: Vec<usize> = vec![0, n - 1];
    for c in contacts {
        keys.push(c.start);
        keys.push(c.end);
    }
    keys.sort_unstable();
    keys.dedup();

    let mut result = KeyResult { frames: Vec::new(), max_rot_err_deg: 0.0, max_pos_err_m: 0.0, hit_key_limit: false };
    loop {
        // Find the worst frame overall, scored relative to the tolerances.
        let (mut worst, mut worst_score) = (None, 1.0);
        let (mut max_rot, mut max_pos) = (0.0f64, 0.0f64);
        for w in keys.windows(2) {
            for f in w[0] + 1..w[1] {
                let (r, d) = err(w[0], w[1], f);
                max_rot = max_rot.max(r);
                max_pos = max_pos.max(d);
                let score = (r / p.rot_tol_deg).max(d / pos_tol);
                if score > worst_score {
                    worst_score = score;
                    worst = Some(f);
                }
            }
        }
        result.max_rot_err_deg = max_rot;
        result.max_pos_err_m = max_pos;
        match worst {
            None => break,
            Some(_) if keys.len() >= p.max_keys => {
                result.hit_key_limit = true;
                break;
            }
            Some(f) => {
                let at = keys.partition_point(|&k| k < f);
                keys.insert(at, f);
            }
        }
    }
    result.frames = keys;
    result
}

//! jm-mocap: the video-to-motion fallback for Just Move.
//!
//! Pipeline: pose landmarks (from `extract_landmarks.py`) -> resample and
//! smooth -> bone rotations and root trajectory -> floor levelling, foot
//! contacts and foot locking -> key reduction -> `jm.ref/1`.

pub mod bvh;
pub mod cleanup;
pub mod export;
pub mod filter;
pub mod keys;
pub mod landmarks;
pub mod script;
pub mod skeleton;
pub mod solve;
pub mod synth;

use cleanup::{CleanupStats, Contact, ContactParams, GroundStats, Motion};
use glam::DQuat;
use keys::{KeyParams, KeyResult};
use landmarks::{InputStats, LandmarkDoc, Track};
use skeleton::{Skeleton, BONE_COUNT};
pub use solve::RootMotion;

#[derive(Clone, Debug)]
pub struct Options {
    /// Output frame rate.
    pub fps: f64,
    /// Low-pass cutoff for body landmarks, Hz. Lower = smoother but mushier hits.
    pub cutoff_hz: f64,
    /// Low-pass cutoff for sideways/vertical root travel, Hz.
    pub root_cutoff_hz: f64,
    /// Low-pass cutoff for root depth (toward/away from camera), Hz. Depth
    /// from a single camera is the noisiest quantity, so this is low.
    pub depth_cutoff_hz: f64,
    /// Assumed horizontal field of view of the camera, degrees.
    pub fov_deg: f64,
    pub root_motion: RootMotion,
    /// Undo stretches where the estimator confused front and back (see `Track::repair_flips`).
    pub repair_flips: bool,
    /// Repair rotation glitches of up to three frames.
    pub despike: bool,
    /// Turn the result so the performer starts out facing forward (the
    /// contract's -Y), whatever direction they faced relative to the camera.
    pub face_forward: bool,
    /// Estimate and remove ground tilt (camera pitch/roll) from planted feet and hands.
    pub level_ground: bool,
    /// Pin planted feet and hands.
    pub foot_lock: bool,
    pub contact: ContactParams,
    pub key: KeyParams,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            fps: 30.0,
            cutoff_hz: 7.0,
            root_cutoff_hz: 4.0,
            depth_cutoff_hz: 1.5,
            fov_deg: 60.0,
            root_motion: RootMotion::Full,
            repair_flips: true,
            despike: true,
            face_forward: true,
            level_ground: true,
            foot_lock: true,
            contact: ContactParams::default(),
            key: KeyParams::default(),
        }
    }
}

pub struct Solved {
    /// Per frame, per bone confidence (0..1).
    pub conf: Vec<[f64; BONE_COUNT]>,
    pub input: InputStats,
    pub motion: Motion,
    pub contacts: Vec<Contact>,
    pub ground: GroundStats,
    pub cleanup: CleanupStats,
    pub keys: KeyResult,
    /// Turn about the vertical applied to make the performer face forward, degrees.
    pub yaw_applied_deg: f64,
    /// Bone-frames replaced by the glitch repair.
    pub despiked_bone_frames: usize,
}

/// Direction the performer faces on the ground plane at a frame: the pelvis'
/// forward axis, or, when lying down (that axis points at the floor or the
/// sky), the direction of the head end of the pelvis.
fn heading(hips: DQuat) -> Option<glam::DVec3> {
    use glam::DVec3;
    let flat = |v: DVec3| DVec3::new(v.x, 0.0, v.z);
    let fwd = flat(hips * DVec3::Z);
    let h = if fwd.length() >= 0.5 { fwd } else { flat(hips * DVec3::Y) };
    h.try_normalize()
}

pub fn run(doc: &LandmarkDoc, o: &Options) -> Result<Solved, String> {
    let mut track = Track::from_doc(doc, o.fps)?;
    if o.repair_flips {
        track.repair_flips();
    }
    let mut root = solve::solve_root(&track, o.fov_deg, o.root_motion);
    track.smooth(o.cutoff_hz);
    solve::smooth_vec3(&mut root, o.fps, [o.root_cutoff_hz, o.root_cutoff_hz, o.depth_cutoff_hz]);

    let mut global = solve::solve_rotations(&track);
    // Edges: no second neighbour, so only steps faster than 1500 deg/s count as glitches there.
    let despiked_bone_frames = if o.despike { solve::despike(&mut global, 3, 25.0) + solve::despike_edges(&mut global, 3, 1500.0 / o.fps) } else { 0 };
    solve::smooth_rotations(&mut global, o.fps, o.cutoff_hz);
    let skeleton = solve::measure_skeleton(&track, &global);

    let conf = export::track_confidence(&track);
    Ok(finish(global, root, skeleton, conf, track.stats.clone(), despiked_bone_frames, o))
}

/// The back half of the pipeline, shared by every input kind: face forward,
/// level the ground, find and lock contacts, reduce to keys.
pub fn finish(
    mut global: Vec<[DQuat; BONE_COUNT]>,
    mut root: Vec<glam::DVec3>,
    skeleton: Skeleton,
    conf: Vec<[f64; BONE_COUNT]>,
    input: InputStats,
    despiked_bone_frames: usize,
    o: &Options,
) -> Solved {
    let mut yaw_applied_deg = 0.0;
    if o.face_forward {
        if let Some(h) = heading(global[0][skeleton::Bone::Hips.idx()]) {
            let yaw = h.x.atan2(h.z);
            let turn = DQuat::from_rotation_y(-yaw);
            let pivot = root[0];
            for (g, r) in global.iter_mut().zip(root.iter_mut()) {
                for q in g.iter_mut() {
                    *q = (turn * *q).normalize();
                }
                *r = pivot + turn * (*r - pivot);
            }
            yaw_applied_deg = -yaw.to_degrees();
        }
    }
    let mut motion = Motion { fps: o.fps, skeleton, root, global };

    let limb_conf: Vec<[f64; 4]> = conf.iter().map(|c| std::array::from_fn(|e| c[skeleton::EFFECTORS[e].chain.2.idx()])).collect();
    let ground = motion.level_ground(&limb_conf, &o.contact, o.level_ground);
    let contacts = motion.detect_contacts(&o.contact);
    let cleanup = if o.foot_lock { motion.lock_feet(&contacts, &o.contact) } else { CleanupStats::default() };
    let keys = keys::reduce(&motion, &contacts, &o.key);
    Solved { conf, input, motion, contacts, ground, cleanup, keys, yaw_applied_deg, despiked_bone_frames }
}

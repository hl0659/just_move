//! Synthetic landmarks from a known motion, in the extractor's schema. Used
//! by the tests to check the solver against ground truth (and handy for
//! trying the pipeline without a video or a pose model).

use crate::cleanup::{two_bone_ik, Motion};
use crate::landmarks::*;
use crate::skeleton::{Bone, Skeleton, BONE_COUNT};
use crate::solve::frame_from;
use glam::{DQuat, DVec3};

/// Project `motion` (internal space; the performer should be a few metres
/// down -Z, in front of a camera at the origin looking along -Z) through a
/// level pinhole camera.
pub fn landmarks_from_motion(motion: &Motion, width: u32, height: u32, fov_deg: f64) -> LandmarkDoc {
    use Bone::*;
    let focal = 0.5 * width as f64 / (0.5 * fov_deg.to_radians()).tan();
    let mut frames = Vec::new();
    for f in 0..motion.len() {
        let g = &motion.global[f];
        let pos = motion.skeleton.fk(motion.root[f], g);
        let mut p = [DVec3::ZERO; LM];
        p[L_SHOULDER] = pos[LeftUpperArm.idx()];
        p[R_SHOULDER] = pos[RightUpperArm.idx()];
        p[L_ELBOW] = pos[LeftLowerArm.idx()];
        p[R_ELBOW] = pos[RightLowerArm.idx()];
        p[L_WRIST] = pos[LeftHand.idx()];
        p[R_WRIST] = pos[RightHand.idx()];
        p[L_INDEX] = p[L_WRIST] + g[LeftHand.idx()] * DVec3::new(0.08, 0.0, 0.03);
        p[L_PINKY] = p[L_WRIST] + g[LeftHand.idx()] * DVec3::new(0.08, 0.0, -0.03);
        p[R_INDEX] = p[R_WRIST] + g[RightHand.idx()] * DVec3::new(-0.08, 0.0, 0.03);
        p[R_PINKY] = p[R_WRIST] + g[RightHand.idx()] * DVec3::new(-0.08, 0.0, -0.03);
        p[L_HIP] = pos[LeftUpperLeg.idx()];
        p[R_HIP] = pos[RightUpperLeg.idx()];
        p[L_KNEE] = pos[LeftLowerLeg.idx()];
        p[R_KNEE] = pos[RightLowerLeg.idx()];
        p[L_ANKLE] = pos[LeftFoot.idx()];
        p[R_ANKLE] = pos[RightFoot.idx()];
        let [lh, lt] = motion.skeleton.effector_points(0, p[L_ANKLE], g[LeftFoot.idx()]);
        let [rh, rt] = motion.skeleton.effector_points(1, p[R_ANKLE], g[RightFoot.idx()]);
        p[L_HEEL] = lh;
        p[L_TOE] = lt;
        p[R_HEEL] = rh;
        p[R_TOE] = rt;
        let head = pos[Head.idx()];
        p[L_EAR] = head + g[Head.idx()] * DVec3::new(0.07, 0.1, 0.0);
        p[R_EAR] = head + g[Head.idx()] * DVec3::new(-0.07, 0.1, 0.0);
        p[NOSE] = head + g[Head.idx()] * DVec3::new(0.0, 0.1, 0.1);
        for i in 0..LM {
            if p[i] == DVec3::ZERO {
                p[i] = p[NOSE]; // face and thumb landmarks are not used by the solver
            }
        }
        let hip_mid = 0.5 * (p[L_HIP] + p[R_HIP]);
        let mut world = Vec::with_capacity(LM);
        let mut image = Vec::with_capacity(LM);
        for q in p {
            let w = q - hip_mid;
            world.push([w.x, -w.y, -w.z, 1.0]);
            // camera coords: x right, y down, z forward (depth)
            let (xc, yc, zc) = (q.x, -q.y, -q.z);
            let u = focal * xc / zc + 0.5 * width as f64;
            let v = focal * yc / zc + 0.5 * height as f64;
            image.push([u / width as f64, v / height as f64, 0.0, 1.0]);
        }
        frames.push(RawFrame { t: f as f64 / motion.fps, world: Some(world), image: Some(image) });
    }
    LandmarkDoc {
        schema: "jm-landmarks/1".into(),
        backend: "synthetic".into(),
        source: "synthetic".into(),
        fps: motion.fps,
        width,
        height,
        frames,
    }
}

/// A side-stepping walk whose stance foot is truly planted.
pub fn planted_walk(n: usize, fps: f64) -> Motion {
    use Bone::*;
    let sk = Skeleton::default_adult();
    let (l1, l2) = (sk.thigh(), sk.shin());
    let ankle_h = -sk.contact_points[0][0].y;
    let speed = 0.4; // m/s along +X
    let period = 1.0;
    let mut root = Vec::new();
    let mut global = Vec::new();
    for f in 0..n {
        let t = f as f64 / fps;
        let hips = DVec3::new(speed * t, 0.85 + 0.01 * (2.0 * std::f64::consts::TAU * t / period).cos(), -4.0);
        let mut g = [DQuat::IDENTITY; BONE_COUNT];
        for (side, (ub, lb, off)) in [(LeftUpperLeg, LeftLowerLeg, 0.1), (RightUpperLeg, RightLowerLeg, -0.1)].into_iter().enumerate() {
            // Left foot is planted in the first half of each cycle, right in the second.
            let shifted = t / period + if side == 0 { 0.0 } else { 0.5 };
            let cycle = shifted.floor();
            let phase = shifted - cycle;
            let plant = speed * period * (cycle - if side == 0 { 0.0 } else { 0.5 }) + off + speed * period * 0.25;
            let (x, lift) = if phase < 0.5 {
                (plant, 0.0)
            } else {
                let s = (phase - 0.5) / 0.5;
                let e = s * s * (3.0 - 2.0 * s);
                (plant + speed * period * e, 0.08 * (std::f64::consts::PI * s).sin())
            };
            let ankle = DVec3::new(x, ankle_h + lift, -4.0);
            let hip = hips + sk.offset[ub.idx()];
            let (knee, ankle) = two_bone_ik(hip, hip + DVec3::new(0.0, -0.4, 0.2), ankle, l1, l2);
            g[ub.idx()] = frame_from(-DVec3::Y, DVec3::Z, knee - hip, DVec3::Z).unwrap();
            g[lb.idx()] = frame_from(-DVec3::Y, DVec3::Z, ankle - knee, DVec3::Z).unwrap();
        }
        root.push(hips);
        global.push(g);
    }
    Motion { fps, skeleton: sk, root, global }
}

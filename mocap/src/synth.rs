//! Synthetic landmarks from a known motion, in the extractor's schema. Used
//! by the tests to check the solver against ground truth (and handy for
//! trying the pipeline without a video or a pose model).

use crate::cleanup::Motion;
use crate::landmarks::*;
use crate::skeleton::Bone;
use glam::DVec3;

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

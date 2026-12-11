//! Ground-truth tests: build a motion we know, turn it into the landmarks a
//! pose estimator would report, run the solver, compare.

use glam::{DQuat, DVec3};
use jm_mocap::cleanup::{two_bone_ik, Motion};
use jm_mocap::export;
use jm_mocap::landmarks::Track;
use jm_mocap::skeleton::{Bone, Skeleton, BONES, BONE_COUNT};
use jm_mocap::solve::{frame_from, solve_frame, solve_root, RootMotion};
use jm_mocap::synth::landmarks_from_motion;
use jm_mocap::{run, Options};

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
    fn rot(&mut self, max_angle: f64) -> DQuat {
        let axis = DVec3::new(self.range(-1.0, 1.0), self.range(-1.0, 1.0), self.range(-1.0, 1.0)).normalize_or(DVec3::Y);
        DQuat::from_axis_angle(axis, self.range(-max_angle, max_angle))
    }
}

/// A random pose built so that every twist the solver reports is observable:
/// elbows and knees bent, rigid torso.
fn random_pose(rng: &mut Rng) -> [DQuat; BONE_COUNT] {
    use Bone::*;
    let mut g = [DQuat::IDENTITY; BONE_COUNT];
    let torso = rng.rot(1.2);
    g[Hips.idx()] = torso;
    g[Spine.idx()] = torso;
    g[Chest.idx()] = torso;
    g[Head.idx()] = torso * rng.rot(0.6);
    g[Neck.idx()] = g[Chest.idx()].slerp(g[Head.idx()], 0.5);
    for (ub, lb, hb, sign) in [(LeftUpperArm, LeftLowerArm, LeftHand, 1.0), (RightUpperArm, RightLowerArm, RightHand, -1.0)] {
        g[ub.idx()] = torso * rng.rot(1.3);
        let flex = DQuat::from_rotation_y(-sign * rng.range(0.5, 1.6));
        let pronate = DQuat::from_rotation_x(rng.range(-1.0, 1.0));
        g[lb.idx()] = g[ub.idx()] * flex * pronate;
        g[hb.idx()] = g[lb.idx()] * DQuat::from_rotation_z(rng.range(-0.4, 0.4));
    }
    for (ub, lb, fb) in [(LeftUpperLeg, LeftLowerLeg, LeftFoot), (RightUpperLeg, RightLowerLeg, RightFoot)] {
        g[ub.idx()] = torso * rng.rot(1.0);
        g[lb.idx()] = g[ub.idx()] * DQuat::from_rotation_x(rng.range(0.5, 1.6));
        g[fb.idx()] = g[lb.idx()] * DQuat::from_rotation_x(rng.range(-0.4, 0.4));
    }
    g
}

#[test]
fn rotations_round_trip_exactly_on_clean_landmarks() {
    let mut rng = Rng(7);
    let n = 200;
    let global: Vec<_> = (0..n).map(|_| random_pose(&mut rng)).collect();
    let motion = Motion {
        fps: 30.0,
        skeleton: Skeleton::default_adult(),
        root: vec![DVec3::new(0.2, 1.0, -4.0); n],
        global: global.clone(),
    };
    let doc = landmarks_from_motion(&motion, 1280, 720, 60.0);
    let track = Track::from_doc(&doc, 30.0).unwrap();
    assert_eq!(track.len(), n);
    let mut worst: f64 = 0.0;
    for f in 0..n {
        let solved = solve_frame(&track.world[f], None);
        for b in BONES {
            let err = solved[b.idx()].angle_between(global[f][b.idx()]).to_degrees();
            assert!(err < 0.01, "frame {f} bone {}: {err} deg off", b.name());
            worst = worst.max(err);
        }
    }
    println!("worst rotation error over {n} random poses: {worst:.6} deg");
}

#[test]
fn root_trajectory_is_recovered_from_the_image() {
    let n = 90;
    let root: Vec<DVec3> = (0..n)
        .map(|f| {
            let t = f as f64 / 30.0;
            DVec3::new(-1.0 + 0.6 * t, 0.9 + 0.1 * (3.0 * t).sin(), -4.0 - 0.5 * t)
        })
        .collect();
    let mut rng = Rng(3);
    let global: Vec<_> = (0..n).map(|_| random_pose(&mut rng)).collect();
    let motion = Motion { fps: 30.0, skeleton: Skeleton::default_adult(), root: root.clone(), global };
    let doc = landmarks_from_motion(&motion, 1920, 1080, 50.0);
    let track = Track::from_doc(&doc, 30.0).unwrap();
    let solved = solve_root(&track, 50.0, RootMotion::Full);
    for f in 0..n {
        let err = (solved[f] - root[f]).length();
        assert!(err < 1e-6, "frame {f}: root off by {err:.6} m");
    }
    // A wrong field-of-view assumption scales depth but must not break sideways direction.
    let wrong = solve_root(&track, 70.0, RootMotion::Full);
    assert!((wrong[n - 1].x - wrong[0].x) > 0.0);
}

/// A side-stepping walk whose stance foot is truly planted.
fn planted_walk(n: usize, fps: f64) -> Motion {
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

#[test]
fn noisy_walk_gets_contacts_and_planted_feet() {
    let truth = planted_walk(120, 30.0);
    let mut doc = landmarks_from_motion(&truth, 1280, 720, 60.0);
    // Estimator-like jitter: about 1.5 cm in 3D, 1.5 px in the image.
    let mut rng = Rng(11);
    for fr in doc.frames.iter_mut() {
        for p in fr.world.as_mut().unwrap().iter_mut() {
            for v in p.iter_mut().take(3) {
                *v += rng.range(-0.015, 0.015);
            }
        }
        for p in fr.image.as_mut().unwrap().iter_mut() {
            p[0] += rng.range(-1.5, 1.5) / 1280.0;
            p[1] += rng.range(-1.5, 1.5) / 720.0;
        }
    }
    // Drop a few frames to exercise gap bridging.
    for f in 40..44 {
        doc.frames[f].world = None;
        doc.frames[f].image = None;
    }

    let locked = run(&doc, &Options::default()).unwrap();
    let unlocked = run(&doc, &Options { foot_lock: false, ..Options::default() }).unwrap();
    assert_eq!(locked.motion.len(), 120);
    assert_eq!(locked.track.stats.frames_without_person, 4);

    // Both feet get contacts, roughly two each over four half-cycles each.
    for side in 0..2 {
        let count = locked.contacts.iter().filter(|c| c.effector == side).count();
        assert!((2..=5).contains(&count), "side {side}: {count} contacts");
    }
    // Sideways travel recovered within 10 % (truth: 0.4 m/s for 119 frames).
    let travel = locked.motion.root[119].x - locked.motion.root[0].x;
    let expect = 0.4 * 119.0 / 30.0;
    assert!((travel - expect).abs() < 0.1 * expect, "travel {travel:.3} vs {expect:.3}");

    let c = &locked.cleanup;
    println!("slide {:.4} -> {:.4} m/s, penetration {:.4} -> {:.4} m", c.foot_slide_before_m_s, c.foot_slide_after_m_s, c.penetration_before_m, c.penetration_after_m);
    assert!(c.foot_slide_before_m_s > 0.02, "test should start with visible slide");
    assert!(c.foot_slide_after_m_s < 0.005, "feet still slide {:.4} m/s", c.foot_slide_after_m_s);
    assert!(c.penetration_after_m < 1e-6);
    assert_eq!(unlocked.cleanup.foot_slide_after_m_s, 0.0); // stats only filled when locking runs
    assert!(locked.contacts.iter().all(|c| c.effector < 2), "hanging hands must not count as floor contacts");

    // Locking must not wreck the pose: knees stay within a few cm of the unlocked solve.
    for f in 0..120 {
        let a = locked.motion.skeleton.fk(locked.motion.root[f], &locked.motion.global[f]);
        let b = unlocked.motion.skeleton.fk(unlocked.motion.root[f], &unlocked.motion.global[f]);
        for bone in [Bone::LeftLowerLeg, Bone::RightLowerLeg] {
            let d = (a[bone.idx()] - b[bone.idx()]).length();
            assert!(d < 0.08, "frame {f}: knee moved {d:.3} m");
        }
    }

    // Keys rebuild the motion within tolerance and are a real reduction.
    let k = &locked.keys;
    assert!(k.frames.len() < 40, "{} keys for 120 frames", k.frames.len());
    println!("{} keys for 120 frames, max err {:.1} deg {:.3} m", k.frames.len(), k.max_rot_err_deg, k.max_pos_err_m);
    assert!(!k.hit_key_limit, "a 4 s walk should not need 40 keys");
    assert!(k.max_rot_err_deg <= 20.0 + 1e-9 && k.max_pos_err_m <= 0.05 * locked.motion.skeleton.standing_hips_height() + 1e-9);
    assert!(k.frames.windows(2).all(|w| w[0] < w[1]) && k.frames[0] == 0 && *k.frames.last().unwrap() == 119);
    // Ranked keys: same set as `frames`, and adding keys never makes the summary much worse.
    let mut ranked = k.by_importance.clone();
    ranked.sort_unstable();
    assert_eq!(ranked, k.frames);
    assert_eq!(k.levels.first().unwrap().0, 2);
    assert!(k.levels.last().unwrap().1 < 0.5 * k.levels.first().unwrap().1);
}

#[test]
fn ref_document_follows_the_contract() {
    let truth = planted_walk(60, 30.0);
    let doc = landmarks_from_motion(&truth, 1280, 720, 60.0);
    let s = run(&doc, &Options::default()).unwrap();
    let opts = export::RefOptions { name: "walk", estimator: "synthetic", notes: "", rotations: true, extensions: false };
    let v = export::ref_doc(&s.motion, &s.track, &s.contacts, &s.keys, &opts);
    assert_eq!(v["format"], "jm.ref/1");
    assert_eq!(v["space"], "jm");
    assert_eq!(v["frame_count"], 60);
    assert!(v.get("contacts").is_none() && v.get("keys").is_none(), "strict output has only contract fields");
    let p = |name: &str, f: usize| -> [f64; 3] { serde_json::from_value(v["points"][name][f].clone()).unwrap() };
    for name in ["hips", "spine", "chest", "neck", "head", "upper_arm.L", "lower_arm.R", "hand.L", "upper_leg.R", "lower_leg.L", "foot.R", "toe_tip.L"] {
        assert_eq!(v["points"][name].as_array().unwrap().len(), 60, "{name}");
    }
    // Z up, left is +X, facing -Y, floor at z = 0, hips start over the origin.
    assert!(p("head", 0)[2] > p("hips", 0)[2] && p("hips", 0)[2] > p("foot.L", 0)[2]);
    assert!(p("upper_leg.L", 0)[0] > p("upper_leg.R", 0)[0]);
    assert!(p("toe_tip.L", 0)[1] < p("foot.L", 0)[1], "toes point toward -Y");
    assert!(p("hips", 0)[0].abs() < 1e-9 && p("hips", 0)[1].abs() < 1e-9);
    assert!(p("toe_tip.L", 5)[2] > -1e-6 && p("toe_tip.L", 5)[2] < 0.05);
    // Rotations are [w, x, y, z]; an upright torso is near identity.
    let q: [f64; 4] = serde_json::from_value(v["rotations"]["hips"][0].clone()).unwrap();
    assert!(q[0].abs() > 0.99, "hips rotation {q:?}");
    assert_eq!(v["confidence"]["hand.L"].as_array().unwrap().len(), 60);
}

#[test]
fn space_conversion_is_a_proper_rotation() {
    assert_eq!(export::vec_to_jm(DVec3::Y), [0.0, 0.0, 1.0]); // up
    assert_eq!(export::vec_to_jm(DVec3::Z), [0.0, -1.0, 0.0]); // forward
    assert_eq!(export::vec_to_jm(DVec3::X), [1.0, 0.0, 0.0]); // left
    // Turning to the character's left (about internal +Y) is a turn about jm +Z.
    let q = export::quat_to_jm(DQuat::from_rotation_y(0.5));
    let expect = DQuat::from_rotation_z(0.5);
    assert!((q[0] - expect.w).abs() < 1e-5 && (q[3] - expect.z).abs() < 1e-5 && q[1].abs() < 1e-9 && q[2].abs() < 1e-9);
}

#[test]
fn result_faces_forward_whatever_the_camera_angle() {
    let truth = planted_walk(60, 30.0);
    // The same performance filmed from a different side: turn it about the performer's start point.
    let turn = DQuat::from_rotation_y(1.2);
    let pivot = truth.root[0];
    let mut turned = truth.clone();
    for f in 0..turned.len() {
        turned.root[f] = pivot + turn * (truth.root[f] - pivot);
        for q in turned.global[f].iter_mut() {
            *q = turn * *q;
        }
    }
    let opts = export::RefOptions { name: "t", estimator: "synthetic", notes: "", rotations: true, extensions: true };
    let solve = |m: &Motion| {
        let s = run(&landmarks_from_motion(m, 1280, 720, 60.0), &Options::default()).unwrap();
        (export::ref_doc(&s.motion, &s.track, &s.contacts, &s.keys, &opts), s.yaw_applied_deg)
    };
    let (a, yaw_a) = solve(&truth);
    let (b, yaw_b) = solve(&turned);
    assert!(yaw_a.abs() < 1.0, "already facing the camera: {yaw_a}");
    assert!((yaw_b + 1.2f64.to_degrees()).abs() < 1.0, "turned back by {yaw_b}");
    for name in ["hand.L", "foot.R", "head", "toe_tip.L", "hips"] {
        for f in [0usize, 29, 59] {
            let pa: [f64; 3] = serde_json::from_value(a["points"][name][f].clone()).unwrap();
            let pb: [f64; 3] = serde_json::from_value(b["points"][name][f].clone()).unwrap();
            let d = ((pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2) + (pa[2] - pb[2]).powi(2)).sqrt();
            assert!(d < 0.01, "{name} frame {f}: {pa:?} vs {pb:?}");
        }
    }
    assert_eq!(a["contacts"], b["contacts"]);
}

#[test]
fn tilted_camera_is_levelled_from_footprints() {
    // Walk diagonally (so footprints spread in two directions), filmed by a camera pitched 12 degrees down.
    let truth = planted_walk(150, 30.0);
    let pivot = truth.root[0];
    let view = |yaw: f64, pitch: f64| {
        let turn = DQuat::from_rotation_y(yaw);
        let tilt = DQuat::from_rotation_x(pitch);
        let mut m = truth.clone();
        for f in 0..m.len() {
            m.root[f] = tilt * (pivot + turn * (truth.root[f] - pivot));
            for q in m.global[f].iter_mut() {
                *q = tilt * turn * *q;
            }
        }
        run(&landmarks_from_motion(&m, 1280, 720, 60.0), &Options::default()).unwrap()
    };
    let level = view(0.7, 0.0);
    let pitched = view(0.7, 12f64.to_radians());
    println!("tilt found: level camera {:.2} deg, pitched camera {:.2} deg", level.ground.tilt_deg, pitched.ground.tilt_deg);
    assert!(level.ground.tilt_deg < 1.0);
    assert!((pitched.ground.tilt_deg - 12.0).abs() < 1.5, "found {:.2}", pitched.ground.tilt_deg);
    // After levelling, planted feet are on the floor and the hips stay at walking height throughout.
    for f in [0usize, 75, 149] {
        let dy = pitched.motion.root[f].y - level.motion.root[f].y;
        assert!(dy.abs() < 0.03, "frame {f}: hips height differs by {dy:.3} m");
    }
    assert!(pitched.contacts.len() >= 4);
}

#[test]
fn front_back_confusion_is_mirrored_back() {
    // Corrupt a stretch the way a pose estimator does when it mistakes front for back:
    // swap left/right labels of the upper body and invert its depth.
    let truth = planted_walk(90, 30.0);
    let clean = landmarks_from_motion(&truth, 1280, 720, 60.0);
    let mut bad = clean.clone();
    let pairs = [(1, 4), (2, 5), (3, 6), (7, 8), (9, 10), (11, 12), (13, 14), (15, 16), (17, 18), (19, 20), (21, 22)];
    for f in 30..42 {
        let fr = &mut bad.frames[f];
        let (w, im) = (fr.world.as_mut().unwrap(), fr.image.as_mut().unwrap());
        let zref = 0.5 * (w[11][2] + w[12][2]);
        for (a, b) in pairs {
            w.swap(a, b);
            im.swap(a, b);
        }
        for p in w.iter_mut().take(23) {
            p[2] = 2.0 * zref - p[2];
        }
    }
    let reference = Track::from_doc(&clean, 30.0).unwrap();
    let mut track = Track::from_doc(&bad, 30.0).unwrap();
    assert_eq!(track.repair_flips(), (12, 0));
    for f in 0..90 {
        for i in 0..33 {
            assert!((track.world[f][i] - reference.world[f][i]).length() < 1e-9, "frame {f} landmark {i}");
            assert!((track.image[f][i] - reference.image[f][i]).length() < 1e-9);
        }
    }
    // A clean clip is left alone.
    let mut untouched = Track::from_doc(&clean, 30.0).unwrap();
    assert_eq!(untouched.repair_flips(), (0, 0));
}

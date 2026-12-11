//! BVH import against ground truth: write a known motion out as a BVH file
//! (in centimetres, with a rest pose that is NOT a T-pose), read it back,
//! and compare with what went in.

use glam::{DQuat, DVec3, EulerRot};
use jm_mocap::bvh::{to_motion, Bvh};
use jm_mocap::skeleton::{Bone, Skeleton, BONES, BONE_COUNT};
use std::collections::HashMap;

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
    fn rot(&mut self, max: f64) -> DQuat {
        let axis = DVec3::new(self.unit() - 0.5, self.unit() - 0.5, self.unit() - 0.5).normalize_or(DVec3::Y);
        DQuat::from_axis_angle(axis, (self.unit() * 2.0 - 1.0) * max)
    }
}

const NAMES: [&str; BONE_COUNT] = [
    "Hips", "Spine", "Spine1", "Neck", "Head", "LeftArm", "LeftForeArm", "LeftHand", "RightArm", "RightForeArm", "RightHand",
    "LeftUpLeg", "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot",
];

/// Rest-pose correction per bone: arms hang 40 degrees below horizontal, legs splay 12 degrees.
fn rest_fix(b: Bone) -> DQuat {
    use Bone::*;
    match b {
        LeftUpperArm | LeftLowerArm | LeftHand => DQuat::from_rotation_z(-40f64.to_radians()),
        RightUpperArm | RightLowerArm | RightHand => DQuat::from_rotation_z(40f64.to_radians()),
        LeftUpperLeg | LeftLowerLeg => DQuat::from_rotation_z(12f64.to_radians()),
        RightUpperLeg | RightLowerLeg => DQuat::from_rotation_z(-12f64.to_radians()),
        _ => DQuat::IDENTITY,
    }
}

/// Write `global` (rotations relative to the T-pose) and `root` (metres) as BVH text in centimetres.
fn write_bvh(sk: &Skeleton, root: &[DVec3], global: &[[DQuat; BONE_COUNT]], fps: f64) -> String {
    let children = |b: Option<Bone>| -> Vec<Bone> { BONES.iter().copied().filter(|c| c.parent() == b).collect() };
    // Rest offset of a bone's head from its parent's head, in the BVH rest pose.
    let offset = |b: Bone| -> DVec3 {
        match b.parent() {
            None => DVec3::ZERO,
            Some(p) => rest_fix(p) * sk.offset[b.idx()] * 100.0,
        }
    };
    fn emit(out: &mut String, b: Bone, depth: usize, offset: &dyn Fn(Bone) -> DVec3, children: &dyn Fn(Option<Bone>) -> Vec<Bone>, sk: &Skeleton) {
        let pad = "\t".repeat(depth);
        let o = offset(b);
        out.push_str(&format!("{pad}{} {}\n{pad}{{\n", if depth == 0 { "ROOT" } else { "JOINT" }, NAMES[b.idx()]));
        out.push_str(&format!("{pad}\tOFFSET {:.6} {:.6} {:.6}\n", o.x, o.y, o.z));
        if depth == 0 {
            out.push_str(&format!("{pad}\tCHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation\n"));
        } else {
            out.push_str(&format!("{pad}\tCHANNELS 3 Zrotation Xrotation Yrotation\n"));
        }
        let kids = children(Some(b));
        for k in &kids {
            emit(out, *k, depth + 1, offset, children, sk);
        }
        if kids.is_empty() {
            use Bone::*;
            // End sites: hand continues along the forearm, head goes up, the foot gets a toe point forward and down.
            let e = match b {
                LeftHand | RightHand => rest_fix(b) * DVec3::new(if b == LeftHand { 9.0 } else { -9.0 }, 0.0, 0.0),
                LeftFoot | RightFoot => (sk.contact_points[0][1]) * 100.0,
                _ => DVec3::new(0.0, 18.0, 0.0),
            };
            out.push_str(&format!("{pad}\tEnd Site\n{pad}\t{{\n{pad}\t\tOFFSET {:.6} {:.6} {:.6}\n{pad}\t}}\n", e.x, e.y, e.z));
        }
        out.push_str(&format!("{pad}}}\n"));
    }
    let mut out = String::from("HIERARCHY\n");
    emit(&mut out, Bone::Hips, 0, &offset, &children, sk);
    out.push_str(&format!("MOTION\nFrames: {}\nFrame Time: {:.8}\n", root.len(), 1.0 / fps));
    for f in 0..root.len() {
        // BVH world rotation of a joint = truth * fix^-1, so that rest-pose offsets land where the truth puts them.
        let world: Vec<DQuat> = BONES.iter().map(|b| global[f][b.idx()] * rest_fix(*b).inverse()).collect();
        let r = root[f] * 100.0;
        let mut line = format!("{:.6} {:.6} {:.6}", r.x, r.y, r.z);
        // Channel order must match the hierarchy's depth-first order.
        fn order(b: Bone, out: &mut Vec<Bone>) {
            out.push(b);
            for c in BONES.iter().copied().filter(|c| c.parent() == Some(b)) {
                order(c, out);
            }
        }
        let mut dfs = Vec::new();
        order(Bone::Hips, &mut dfs);
        for b in dfs {
            let local = match b.parent() {
                None => world[b.idx()],
                Some(p) => world[p.idx()].inverse() * world[b.idx()],
            };
            let (z, x, y) = local.to_euler(EulerRot::ZXY);
            line.push_str(&format!(" {:.8} {:.8} {:.8}", z.to_degrees(), x.to_degrees(), y.to_degrees()));
        }
        out.push_str(&line);
        out.push('\n');
    }
    out
}

#[test]
fn bvh_round_trip_from_a_non_t_pose_rest() {
    let sk = Skeleton::default_adult();
    let mut rng = Rng(5);
    let n = 40;
    let root: Vec<DVec3> = (0..n).map(|f| DVec3::new(0.01 * f as f64, 0.9, 0.02 * f as f64)).collect();
    let global: Vec<[DQuat; BONE_COUNT]> = (0..n).map(|_| std::array::from_fn(|_| rng.rot(1.0))).collect();
    let text = write_bvh(&sk, &root, &global, 30.0);
    let bvh = Bvh::parse(&text).unwrap();
    assert_eq!(bvh.joints.len(), BONE_COUNT);
    assert_eq!(bvh.frames.len(), n);

    let m = to_motion(&bvh, 30.0, &HashMap::new()).unwrap();
    assert!(m.warnings.is_empty(), "{:?}", m.warnings);
    assert_eq!(m.global.len(), n);
    // File is in centimetres: the importer must have rescaled to a 1.7 m stature.
    assert!(m.scale > 0.005 && m.scale < 0.02, "scale {}", m.scale);
    let mut worst: f64 = 0.0;
    for f in 0..n {
        assert!((m.root[f] - root[f] * 100.0 * m.scale).length() < 1e-6, "frame {f} root");
        for b in BONES {
            let err = m.global[f][b.idx()].angle_between(global[f][b.idx()]).to_degrees();
            assert!(err < 0.01, "frame {f} {}: {err} deg (rest pose correction wrong?)", b.name());
            worst = worst.max(err);
        }
    }
    println!("worst rotation error {worst:.6} deg");
    // Proportions come back in metres at the importer's scale.
    let k = 100.0 * m.scale;
    assert!((m.skeleton.thigh() - sk.thigh() * k).abs() < 1e-6);
    assert!((m.skeleton.offset[Bone::LeftLowerArm.idx()].length() - sk.offset[Bone::LeftLowerArm.idx()].length() * k).abs() < 1e-6);
}

#[test]
fn bvh_reports_unmapped_joints_and_accepts_overrides() {
    let sk = Skeleton::default_adult();
    let root = vec![DVec3::new(0.0, 0.9, 0.0); 3];
    let global = vec![[DQuat::IDENTITY; BONE_COUNT]; 3];
    let text = write_bvh(&sk, &root, &global, 30.0).replace("LeftForeArm", "Bone_17");
    let bvh = Bvh::parse(&text).unwrap();
    let err = to_motion(&bvh, 30.0, &HashMap::new()).err().expect("should fail without a mapping");
    assert!(err.contains("lower_arm.L") && err.contains("Bone_17") && err.contains("--map"), "{err}");
    let fix = HashMap::from([("lower_arm.L".to_string(), "Bone_17".to_string())]);
    assert!(to_motion(&bvh, 30.0, &fix).is_ok());
}

#[test]
fn bvh_parse_errors_are_clear() {
    assert!(Bvh::parse("hello").unwrap_err().contains("not a BVH"));
    let cut = "HIERARCHY\nROOT Hips\n{\nOFFSET 0 0 0\nCHANNELS 3 Zrotation Xrotation Yrotation\n}\nMOTION\nFrames: 2\nFrame Time: 0.033\n0 0 0\n0 0\n";
    assert!(Bvh::parse(cut).unwrap_err().contains("ends in frame 1"));
}

/// Optional check on a real file: set JM_BVH_SAMPLE=/path/to/file.bvh.
/// Compares joint positions rebuilt from the imported rotations on this
/// crate's simplified skeleton with the positions the BVH itself defines.
#[test]
fn real_bvh_positions_match_when_a_sample_is_given() {
    let Ok(path) = std::env::var("JM_BVH_SAMPLE") else { return };
    let bvh = Bvh::parse(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let fps = 1.0 / bvh.frame_time;
    let m = to_motion(&bvh, fps, &HashMap::new()).unwrap();
    let find = |name: &str| bvh.joints.iter().position(|j| j.name == name).unwrap();
    let joint_of: HashMap<String, usize> = m.mapping.iter().filter(|(_, j)| !j.starts_with('(')).map(|(c, j)| (c.clone(), find(j))).collect();
    // Rebuild the importer's change of basis from the rest pose to compare in the same space.
    let rest = bvh.rest_positions();
    let lat = (rest[joint_of["upper_leg.L"]] - rest[joint_of["upper_leg.R"]]).normalize();
    let up = DVec3::Y;
    let lat = (lat - up * lat.dot(up)).normalize();
    let fwd = lat.cross(up);
    let to_internal = |p: DVec3| DVec3::new(p.dot(lat), p.dot(up), p.dot(fwd)) * m.scale;
    let mut worst: HashMap<&str, f64> = HashMap::new();
    for f in (0..m.root.len()).step_by(7) {
        let (pos, _) = bvh.pose(f);
        let mine = m.skeleton.fk(m.root[f], &m.global[f]);
        for b in BONES {
            let c = jm_mocap::export::canonical(b);
            if let Some(&j) = joint_of.get(c) {
                let d = (mine[b.idx()] - to_internal(pos[j])).length();
                let e = worst.entry(c).or_insert(0.0);
                *e = e.max(d);
            }
        }
    }
    let mut rows: Vec<_> = worst.into_iter().collect();
    rows.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
    for (c, d) in &rows {
        println!("{c:14} worst position difference {d:.3} m");
    }
    // The head can be off by several cm when the file has two neck joints (only one is modelled).
    assert!(rows[0].1 < 0.10, "joint positions differ by up to {:.3} m at {}", rows[0].1, rows[0].0);
}

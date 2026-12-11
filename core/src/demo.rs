//! Synthetic test rigs. These stand in for real Blender exports in tests; see SHORTCUTS.md.
use crate::rig::{RigBoneJson, RigJson};
use glam::{DMat3, DQuat, DVec3};

fn rest_matrix(head: DVec3, tail: DVec3, roll: f64) -> [[f64; 3]; 3] {
    let y = (tail - head).normalize();
    let up = if y.z.abs() > 0.99 { DVec3::Y } else { DVec3::Z };
    let x0 = y.cross(up).normalize();
    let x = DQuat::from_axis_angle(y, roll) * x0;
    let z = x.cross(y).normalize();
    let m = DMat3::from_cols(x, y, z);
    [[m.x_axis.x, m.y_axis.x, m.z_axis.x], [m.x_axis.y, m.y_axis.y, m.z_axis.y], [m.x_axis.z, m.y_axis.z, m.z_axis.z]]
}

/// style: "mixamo" (T-pose, Mixamo names) or "ue" (A-pose, Unreal-style names, root bone,
/// twist bones, jaw, tail, rolled bones).
pub fn demo_rig(style: &str) -> Result<RigJson, String> {
    let ue = match style { "mixamo" => false, "ue" => true, _ => return Err("demo rig style must be 'mixamo' or 'ue'".into()) };
    let v = DVec3::new;
    // (key, parent, head, tail, sided)
    let mut spec: Vec<(String, Option<String>, DVec3, DVec3, bool)> = vec![];
    let mut add = |k: &str, p: Option<&str>, h: DVec3, t: DVec3, sided: bool| spec.push((k.into(), p.map(|s| s.into()), h, t, sided));
    add("hips", None, v(0.0, 0.0, 1.0), v(0.0, 0.0, 1.1), false);
    add("spine", Some("hips"), v(0.0, 0.0, 1.1), v(0.0, 0.0, 1.22), false);
    add("spine1", Some("spine"), v(0.0, 0.0, 1.22), v(0.0, 0.0, 1.34), false);
    add("spine2", Some("spine1"), v(0.0, 0.0, 1.34), v(0.0, 0.0, 1.5), false);
    add("neck", Some("spine2"), v(0.0, 0.0, 1.5), v(0.0, 0.0, 1.58), false);
    add("head", Some("neck"), v(0.0, 0.0, 1.58), v(0.0, 0.0, 1.78), false);
    add("head_end", Some("head"), v(0.0, 0.0, 1.78), v(0.0, 0.0, 1.8), false);
    add("shoulder", Some("spine2"), v(0.03, 0.0, 1.46), v(0.16, 0.0, 1.46), true);
    // arm, optionally rotated down 45 degrees about the shoulder joint (A-pose)
    let pivot = v(0.16, 0.0, 1.46);
    let rot = if ue { DQuat::from_axis_angle(DVec3::Y, 45f64.to_radians()) } else { DQuat::IDENTITY };
    let a = |p: DVec3| pivot + rot * (p - pivot);
    add("upper_arm", Some("shoulder"), a(v(0.16, 0.0, 1.46)), a(v(0.44, 0.0, 1.46)), true);
    if ue { add("upper_arm_twist", Some("upper_arm"), a(v(0.30, 0.0, 1.46)), a(v(0.44, 0.0, 1.46)), true); }
    add("lower_arm", Some("upper_arm"), a(v(0.44, 0.0, 1.46)), a(v(0.70, 0.0, 1.46)), true);
    add("hand", Some("lower_arm"), a(v(0.70, 0.0, 1.46)), a(v(0.78, 0.0, 1.46)), true);
    for (fi, (f, y)) in [("index", -0.03), ("middle", -0.01), ("ring", 0.01), ("little", 0.03)].iter().enumerate() {
        let _ = fi;
        let mut parent = "hand".to_string();
        for j in 0..4 {
            let k = format!("{f}{}", j + 1);
            let x0 = 0.79 + 0.03 * j as f64;
            add(&k, Some(&parent), a(v(x0, *y, 1.46)), a(v(x0 + 0.03, *y, 1.46)), true);
            parent = k;
        }
    }
    let mut parent = "hand".to_string();
    for j in 0..4 {
        let k = format!("thumb{}", j + 1);
        let d = v(0.7, -0.7, 0.0).normalize() * 0.03;
        let h = v(0.72, -0.025, 1.455) + d * j as f64;
        add(&k, Some(&parent), a(h), a(h + d), true);
        parent = k;
    }
    add("upper_leg", Some("hips"), v(0.09, 0.0, 0.95), v(0.09, 0.0, 0.5), true);
    add("lower_leg", Some("upper_leg"), v(0.09, 0.0, 0.5), v(0.09, 0.0, 0.08), true);
    add("foot", Some("lower_leg"), v(0.09, 0.0, 0.08), v(0.09, -0.13, 0.01), true);
    add("toes", Some("foot"), v(0.09, -0.13, 0.01), v(0.09, -0.2, 0.01), true);
    add("toes_end", Some("toes"), v(0.09, -0.2, 0.01), v(0.09, -0.22, 0.01), true);
    if ue {
        add("jaw", Some("head"), v(0.0, -0.02, 1.62), v(0.0, -0.1, 1.585), false);
        for j in 0..4 {
            let h = v(0.0, 0.08 + 0.1 * j as f64, 0.98 - 0.05 * j as f64);
            let p = if j == 0 { "hips".to_string() } else { format!("tail{j}") };
            add(&format!("tail{}", j + 1), Some(&p), h, h + v(0.0, 0.1, -0.05), false);
        }
    }
    let name = |key: &str, side: Option<&str>| -> String {
        let digits: String = key.chars().filter(|c| c.is_ascii_digit()).collect();
        let stem: String = key.chars().filter(|c| !c.is_ascii_digit()).collect();
        if !ue {
            let s = match side { Some("L") => "Left", Some("R") => "Right", _ => "" };
            let n = match stem.as_str() {
                "hips" => "Hips".into(), "spine" => format!("Spine{digits}"), "neck" => "Neck".into(), "head" => "Head".into(), "head_end" => "HeadTop_End".into(),
                "shoulder" => "Shoulder".into(), "upper_arm" => "Arm".into(), "lower_arm" => "ForeArm".into(), "hand" => "Hand".into(),
                "upper_leg" => "UpLeg".into(), "lower_leg" => "Leg".into(), "foot" => "Foot".into(), "toes" => "ToeBase".into(), "toes_end" => "Toe_End".into(),
                "little" => format!("HandPinky{digits}"),
                f => { let mut c = f.chars(); let cap: String = c.next().unwrap().to_uppercase().chain(c).collect(); format!("Hand{cap}{digits}") }
            };
            format!("mixamorig:{s}{n}")
        } else {
            let s = match side { Some("L") => "_l", Some("R") => "_r", _ => "" };
            let n = match stem.as_str() {
                "hips" => "pelvis".into(), "spine" => format!("spine_0{}", digits.parse::<u32>().unwrap_or(0) + 1), "neck" => "neck_01".into(), "head" => "head".into(), "head_end" => "head_end".into(),
                "shoulder" => "clavicle".into(), "upper_arm" => "upperarm".into(), "upper_arm_twist" => "upperarm_twist_01".into(), "lower_arm" => "lowerarm".into(), "hand" => "hand".into(),
                "upper_leg" => "thigh".into(), "lower_leg" => "calf".into(), "foot" => "foot".into(), "toes" => "ball".into(), "toes_end" => "ball_end".into(),
                "jaw" => "jaw".into(), "tail" => format!("tail_0{digits}"), "little" => format!("pinky_0{digits}"),
                f => format!("{f}_0{digits}"),
            };
            format!("{n}{s}")
        }
    };
    let mut bones = vec![];
    if ue {
        bones.push(RigBoneJson { name: "root".into(), parent: None, head: [0.0; 3], tail: [0.0, 0.2, 0.0], rest: rest_matrix(DVec3::ZERO, v(0.0, 0.2, 0.0), 0.0), deform: false, connected: false, inherit_rotation: true });
    }
    let sided_keys: Vec<String> = spec.iter().filter(|s| s.4).map(|s| s.0.clone()).collect();
    for (i, (k, p, h, t, sided)) in spec.iter().enumerate() {
        let sides: Vec<Option<&str>> = if *sided { vec![Some("L"), Some("R")] } else { vec![None] };
        for side in sides {
            let mx = |p: DVec3| if side == Some("R") { DVec3::new(-p.x, p.y, p.z) } else { p };
            let (h, t) = (mx(*h), mx(*t));
            let roll = if ue { 0.7 + i as f64 * 0.37 } else { 0.0 }; // arbitrary rolls: mapping must not depend on them
            let parent = match p { Some(p) => Some(name(p, if sided_keys.contains(p) { side } else { None })), None => if ue { Some("root".to_string()) } else { None } };
            bones.push(RigBoneJson { name: name(k, side), parent, head: h.to_array(), tail: t.to_array(), rest: rest_matrix(h, t, roll), deform: true, connected: false, inherit_rotation: true });
        }
    }
    Ok(RigJson { format: "jm.rig/1".into(), name: format!("demo_{style}"), ground_z: Some(0.0), bones })
}

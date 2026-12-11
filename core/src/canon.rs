//! Canonical skeleton: VRM humanoid bones, their joint DOFs, limits and the built-in base poses.
use glam::DVec3;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Side { C, L, R }

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Kind {
    Hips, Spine, Chest, UpperChest, Neck, Head, Jaw, Eye,
    Shoulder, UpperArm, LowerArm, Hand,
    UpperLeg, LowerLeg, Foot, Toes,
    Thumb(u8), Finger(u8, u8), // Finger(which 0=index..3=little, phalanx 0..2); Thumb(0..2)
    Chain,
}

pub const FINGERS: [&str; 4] = ["index", "middle", "ring", "little"];
pub const PHAL: [&str; 3] = ["proximal", "intermediate", "distal"];
pub const THUMB: [&str; 3] = ["metacarpal", "proximal", "distal"];

/// (base name, kind, sided, required)
pub fn canon_table() -> Vec<(String, Kind, bool, bool)> {
    let mut v: Vec<(String, Kind, bool, bool)> = vec![
        ("hips".into(), Kind::Hips, false, true),
        ("spine".into(), Kind::Spine, false, true),
        ("chest".into(), Kind::Chest, false, false),
        ("upper_chest".into(), Kind::UpperChest, false, false),
        ("neck".into(), Kind::Neck, false, false),
        ("head".into(), Kind::Head, false, true),
        ("jaw".into(), Kind::Jaw, false, false),
        ("eye".into(), Kind::Eye, true, false),
        ("shoulder".into(), Kind::Shoulder, true, false),
        ("upper_arm".into(), Kind::UpperArm, true, true),
        ("lower_arm".into(), Kind::LowerArm, true, true),
        ("hand".into(), Kind::Hand, true, true),
        ("upper_leg".into(), Kind::UpperLeg, true, true),
        ("lower_leg".into(), Kind::LowerLeg, true, true),
        ("foot".into(), Kind::Foot, true, true),
        ("toes".into(), Kind::Toes, true, false),
    ];
    for (i, t) in THUMB.iter().enumerate() {
        v.push((format!("thumb_{t}"), Kind::Thumb(i as u8), true, false));
    }
    for (f, fname) in FINGERS.iter().enumerate() {
        for (p, pname) in PHAL.iter().enumerate() {
            v.push((format!("{fname}_{pname}"), Kind::Finger(f as u8, p as u8), true, false));
        }
    }
    v
}

/// Every canonical bone name with side suffix applied.
pub fn all_canon_names() -> Vec<(String, Kind, Side, bool)> {
    let mut out = vec![];
    for (n, k, sided, req) in canon_table() {
        if sided {
            out.push((format!("{n}.L"), k, Side::L, req));
            out.push((format!("{n}.R"), k, Side::R, req));
        } else {
            out.push((n, k, Side::C, req));
        }
    }
    out
}

pub fn kind_of(canon: &str) -> Option<(Kind, Side)> {
    all_canon_names().into_iter().find(|(n, ..)| n == canon).map(|(_, k, s, _)| (k, s))
}

/// DOFs for a bone kind, in application order (first listed is outermost):
/// D = R(axis0, v0) * R(axis1, v1) * R(axis2, v2). Axes are in character space at the
/// normalized T-pose (X = character left, -Y = forward, Z = up). Mirrored for the right side so
/// that the same value is the symmetric motion.
pub fn dofs(kind: Kind, side: Side) -> Vec<(&'static str, DVec3)> {
    let s = if side == Side::R { -1.0 } else { 1.0 };
    let x = DVec3::X; let y = DVec3::Y; let z = DVec3::Z;
    match kind {
        Kind::Hips | Kind::Spine | Kind::Chest | Kind::UpperChest | Kind::Neck | Kind::Head =>
            vec![("twist", z), ("bend", x), ("side", y)],
        Kind::Shoulder => vec![("raise", -y * s), ("swing", -z * s)],
        Kind::UpperArm => vec![("raise", -y * s), ("swing", -z * s), ("twist", x)],
        Kind::LowerArm => vec![("bend", -z * s), ("twist", x)],
        Kind::Hand => vec![("side", -z * s), ("bend", y * s), ("twist", x)],
        Kind::UpperLeg => vec![("swing", -x), ("spread", -y * s), ("twist", z * s)],
        Kind::LowerLeg => vec![("bend", x)],
        Kind::Foot => vec![("twist", z * s), ("bend", -x), ("side", y * s)],
        Kind::Toes => vec![("bend", -x)],
        Kind::Jaw => vec![("open", x)],
        Kind::Eye => vec![("twist", z), ("bend", x)],
        Kind::Thumb(_) => vec![
            ("spread", -z * s),
            ("curl", DVec3::new(1.0, s, s).normalize()),
        ],
        Kind::Finger(..) => vec![("spread", -z * s), ("curl", y * s)],
        Kind::Chain => vec![("side", z), ("bend", x), ("twist", y)], // twist axis replaced per bone
    }
}

/// Anatomical limits in degrees (min, max). None = unchecked.
pub fn limit(kind: Kind, dof: &str) -> Option<(f64, f64)> {
    Some(match (kind, dof) {
        (Kind::Hips, "bend") => (-90.0, 90.0),
        (Kind::Hips, "side") => (-45.0, 45.0),
        (Kind::Hips, "twist") => (-180.0, 180.0),
        (Kind::Spine | Kind::Chest | Kind::UpperChest, "bend") => (-25.0, 45.0),
        (Kind::Spine | Kind::Chest | Kind::UpperChest, "side") => (-25.0, 25.0),
        (Kind::Spine | Kind::Chest | Kind::UpperChest, "twist") => (-30.0, 30.0),
        (Kind::Neck, "bend") => (-40.0, 40.0),
        (Kind::Neck, "side") => (-35.0, 35.0),
        (Kind::Neck, "twist") => (-50.0, 50.0),
        (Kind::Head, "bend") => (-45.0, 45.0),
        (Kind::Head, "side") => (-30.0, 30.0),
        (Kind::Head, "twist") => (-60.0, 60.0),
        (Kind::Shoulder, "raise") => (-10.0, 40.0),
        (Kind::Shoulder, "swing") => (-25.0, 35.0),
        (Kind::UpperArm, "raise") => (-100.0, 100.0),
        (Kind::UpperArm, "swing") => (-60.0, 140.0),
        (Kind::UpperArm, "twist") => (-90.0, 90.0),
        (Kind::LowerArm, "bend") => (0.0, 150.0),
        (Kind::LowerArm, "twist") => (-90.0, 90.0),
        (Kind::Hand, "bend") => (-80.0, 80.0),
        (Kind::Hand, "side") => (-30.0, 30.0),
        (Kind::Hand, "twist") => (-20.0, 20.0),
        (Kind::UpperLeg, "swing") => (-30.0, 125.0),
        (Kind::UpperLeg, "spread") => (-30.0, 60.0),
        (Kind::UpperLeg, "twist") => (-45.0, 45.0),
        (Kind::LowerLeg, "bend") => (0.0, 150.0),
        (Kind::Foot, "bend") => (-50.0, 30.0),
        (Kind::Foot, "side") => (-25.0, 25.0),
        (Kind::Foot, "twist") => (-30.0, 30.0),
        (Kind::Toes, "bend") => (-40.0, 60.0),
        (Kind::Jaw, "open") => (0.0, 40.0),
        (Kind::Thumb(_) | Kind::Finger(..), "curl") => (-20.0, 100.0),
        (Kind::Thumb(_) | Kind::Finger(..), "spread") => (-30.0, 30.0),
        _ => return None,
    })
}

/// Direction a bone points in the normalized T-pose, for bones that are normalized.
pub fn tpose_dir(kind: Kind, side: Side) -> Option<DVec3> {
    let s = if side == Side::R { -1.0 } else { 1.0 };
    match kind {
        Kind::UpperArm | Kind::LowerArm | Kind::Hand => Some(DVec3::X * s),
        Kind::UpperLeg | Kind::LowerLeg => Some(-DVec3::Z),
        _ => None,
    }
}

/// Built-in base poses, as (selector, dof, value) triples. "tpose" is all zeros.
pub fn builtin_pose(name: &str) -> Option<Vec<(&'static str, &'static str, f64)>> {
    match name {
        "tpose" => Some(vec![]),
        "stand" => Some(vec![
            ("upper_arm", "raise", -76.0),
            ("upper_arm", "swing", 4.0),
            ("lower_arm", "bend", 14.0),
            ("fingers", "curl", 18.0),
            ("thumb", "curl", 8.0),
        ]),
        _ => None,
    }
}

/// Segment mass fractions for the centre-of-mass estimate (Dempster-style, rounded).
pub const MASS: [(&str, &str, f64); 14] = [
    ("hips", "head", 0.497),       // trunk, hips to base of skull
    ("head", "@tail", 0.081),
    ("upper_arm.L", "lower_arm.L", 0.028), ("upper_arm.R", "lower_arm.R", 0.028),
    ("lower_arm.L", "hand.L", 0.016), ("lower_arm.R", "hand.R", 0.016),
    ("hand.L", "@tail", 0.006), ("hand.R", "@tail", 0.006),
    ("upper_leg.L", "lower_leg.L", 0.100), ("upper_leg.R", "lower_leg.R", 0.100),
    ("lower_leg.L", "foot.L", 0.0465), ("lower_leg.R", "foot.R", 0.0465),
    ("foot.L", "@tail", 0.0145), ("foot.R", "@tail", 0.0145),
];

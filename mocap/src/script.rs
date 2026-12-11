//! Key poses -> a script in the core's motion language (`pose` + `at` +
//! `contact` statements), so an LLM can open the captured motion as a short,
//! named, editable list of poses instead of layering opaque samples.
//!
//! Joint values follow `core/src/canon.rs` (`dofs`): a bone's rotation
//! relative to its parent is D = R(axis0, v0) * R(axis1, v1) * R(axis2, v2),
//! axes in character space at the T-pose (X left, -Y forward, Z up), mirrored
//! on the right side. The axis table below is a copy of the core's; if the
//! core changes its table this file must follow (see SHORTCUTS.md).

use crate::cleanup::{Contact, Motion};
use crate::keys::KeyResult;
use crate::skeleton::{to_local, Bone, BONES, EFFECTORS};
use glam::{DMat3, DQuat, DVec3};

/// Hips height as a fraction of stature for a typical rig. Root offsets in
/// the language are fractions of rig height; this converts from the
/// performer's hips height, which is what the capture measures reliably.
const HIPS_HEIGHT_FRACTION: f64 = 0.53;

/// (name, axis in jm space) per joint value, in the core's order.
fn dofs(b: Bone) -> Vec<(&'static str, DVec3)> {
    use Bone::*;
    let (x, y, z) = (DVec3::X, DVec3::Y, DVec3::Z);
    let s = match b {
        RightUpperArm | RightLowerArm | RightHand | RightUpperLeg | RightLowerLeg | RightFoot => -1.0,
        _ => 1.0,
    };
    match b {
        Hips | Spine | Chest | Neck | Head => vec![("twist", z), ("bend", x), ("side", y)],
        LeftUpperArm | RightUpperArm => vec![("raise", -y * s), ("swing", -z * s), ("twist", x)],
        LeftLowerArm | RightLowerArm => vec![("bend", -z * s), ("twist", x)],
        LeftHand | RightHand => vec![("side", -z * s), ("bend", y * s), ("twist", x)],
        LeftUpperLeg | RightUpperLeg => vec![("swing", -x), ("spread", -y * s), ("twist", z * s)],
        LeftLowerLeg | RightLowerLeg => vec![("bend", x)],
        LeftFoot | RightFoot => vec![("twist", z * s), ("bend", -x), ("side", y * s)],
    }
}

/// Internal-space rotation -> jm-space rotation (same change of basis as export).
fn to_jm(q: DQuat) -> DQuat {
    DQuat::from_xyzw(q.x, -q.z, q.y, q.w)
}

/// Joint values (degrees) for a local rotation `d` given in jm space, and
/// the part of the rotation the bone's values cannot express (degrees).
pub fn decompose(b: Bone, d: DQuat) -> (Vec<(&'static str, f64)>, f64) {
    let axes = dofs(b);
    let vals: Vec<f64> = match axes.len() {
        1 => {
            // Hinge: the rotation's twist about the axis.
            let a = axes[0].1;
            let v = DVec3::new(d.x, d.y, d.z);
            vec![2.0 * v.dot(a).atan2(d.w)]
        }
        2 => {
            // D = R(a0, v0) * R(a1, v1): the first turn is where a1 ends up, the second is the spin left over.
            // (Done directly so the second value keeps its full +/-180 range.)
            let (a0, a1) = (axes[0].1, axes[1].1);
            let moved = d * a1;
            let flat = moved - a0 * moved.dot(a0);
            let v0 = if flat.length() < 1e-9 { 0.0 } else { a1.cross(flat).dot(a0).atan2(a1.dot(flat)) };
            let rest = DQuat::from_axis_angle(a0, v0).inverse() * d;
            vec![v0, 2.0 * DVec3::new(rest.x, rest.y, rest.z).dot(a1).atan2(rest.w)]
        }
        n => {
            let (a0, a1) = (axes[0].1, axes[1].1);
            let a2 = if n == 3 { axes[2].1 } else { a0.cross(a1) };
            let basis = DMat3::from_cols(a0, a1, a2);
            let sign = basis.determinant().signum();
            // In the axes' own frame the rotation is Rx(a) * Ry(b) * Rz(c).
            let m = basis.transpose() * DMat3::from_quat(d) * basis;
            let e = |row: usize, col: usize| m.col(col)[row];
            let beta = e(0, 2).clamp(-1.0, 1.0).asin();
            let alpha = (-e(1, 2)).atan2(e(2, 2));
            let gamma = (-e(0, 1)).atan2(e(0, 0));
            let mut v = vec![sign * alpha, sign * beta];
            if n == 3 {
                v.push(sign * gamma);
            }
            v
        }
    };
    let rebuilt = axes.iter().zip(&vals).fold(DQuat::IDENTITY, |q, ((_, a), v)| q * DQuat::from_axis_angle(*a, *v));
    let lost = rebuilt.angle_between(d).to_degrees();
    (axes.iter().zip(&vals).map(|((n, _), v)| (*n, wrap(v.to_degrees()))).collect(), lost)
}

/// Re-express a limb so the language's joints can hold it exactly.
///
/// The language gives the elbow bend + forearm twist and the knee bend only,
/// so the capture's local rotations must be redistributed: any spin of the
/// lower segment about the upper segment's long axis becomes extra twist of
/// the upper bone, the middle joint becomes a pure non-negative bend, and
/// (for legs) the shin's own spin moves down into the foot's twist. Joint
/// positions and the hand/foot orientation are unchanged; only how the twist
/// is shared along the limb changes, which is also anatomically truer (the
/// hinge axis defines the upper bone's twist).
///
/// `long` is the limb's long axis and `bend` the hinge axis, both in jm
/// space; `[upper, lower, end]` are local rotations in jm space.
fn redistribute(limb: [&mut DQuat; 3], long: DVec3, bend: DVec3, lower_has_twist: bool) {
    let [upper, lower, end] = limb;
    let d = *lower;
    let v = d * long;
    let beta = long.dot(v).clamp(-1.0, 1.0).acos();
    if beta.to_degrees() < 3.0 {
        // Nearly straight: which way the tiny bend points is noise, so do not
        // chase it with opposite twists up and down the limb. Keep the upper
        // bone as it is, split the lower rotation into spin about the long
        // axis and the hinge's share of the rest; up to 3 degrees of
        // off-hinge bend is dropped.
        let t = 2.0 * DVec3::new(d.x, d.y, d.z).dot(long).atan2(d.w);
        let spin = DQuat::from_axis_angle(long, t);
        let swing = d * spin.inverse();
        let b = (2.0 * DVec3::new(swing.x, swing.y, swing.z).dot(bend).atan2(swing.w)).max(0.0);
        let hinge = DQuat::from_axis_angle(bend, b);
        if lower_has_twist {
            *lower = (hinge * spin).normalize();
        } else {
            *lower = hinge;
            *end = (spin * *end).normalize();
        }
        return;
    }
    // R(bend, beta) takes `long` toward bend x long; find the spin tau about `long` that turns that into v.
    let reference = bend.cross(long);
    let perp = (v - long * long.dot(v)).normalize();
    let tau = reference.cross(perp).dot(long).atan2(reference.dot(perp));
    let hinge = DQuat::from_axis_angle(bend, beta);
    let rest = (DQuat::from_axis_angle(long, tau) * hinge).inverse() * d; // a spin about `long`
    let t = 2.0 * DVec3::new(rest.x, rest.y, rest.z).dot(long).atan2(rest.w);
    *upper = (*upper * DQuat::from_axis_angle(long, tau)).normalize();
    if lower_has_twist {
        *lower = (hinge * DQuat::from_axis_angle(long, t)).normalize();
    } else {
        *lower = hinge;
        *end = (DQuat::from_axis_angle(long, t) * *end).normalize();
    }
}

/// Local rotations in jm space, redistributed along the limbs for the language.
pub fn language_locals(global: &[DQuat; crate::skeleton::BONE_COUNT]) -> [DQuat; crate::skeleton::BONE_COUNT] {
    use Bone::*;
    let mut l = to_local(global).map(to_jm);
    for (u, lo, e, right) in [(LeftUpperArm, LeftLowerArm, LeftHand, false), (RightUpperArm, RightLowerArm, RightHand, true)] {
        let [a, b, c] = l.get_disjoint_mut([u.idx(), lo.idx(), e.idx()]).unwrap();
        redistribute([a, b, c], DVec3::X, if right { DVec3::Z } else { -DVec3::Z }, true);
    }
    for (u, lo, e) in [(LeftUpperLeg, LeftLowerLeg, LeftFoot), (RightUpperLeg, RightLowerLeg, RightFoot)] {
        let [a, b, c] = l.get_disjoint_mut([u.idx(), lo.idx(), e.idx()]).unwrap();
        redistribute([a, b, c], DVec3::Z, DVec3::X, false);
    }
    l
}

fn wrap(deg: f64) -> f64 {
    let mut d = deg % 360.0;
    if d > 180.0 {
        d -= 360.0;
    }
    if d < -180.0 {
        d += 360.0;
    }
    d
}

pub struct Script {
    pub text: String,
    /// Largest rotation (degrees) that the language's joint values could not express, and where.
    pub worst_lost_deg: f64,
    pub worst_lost_bone: &'static str,
}

/// Write the `count` most important keys (plus contacts) as a script.
pub fn script(motion: &Motion, contacts: &[Contact], keys: &KeyResult, name: &str, count: usize, source_note: &str) -> Script {
    let n = motion.len();
    let fps = motion.fps;
    let mut frames: Vec<usize> = keys.by_importance.iter().copied().take(count.max(2)).collect();
    frames.sort_unstable();
    let level = keys.levels.iter().find(|l| l.0 == frames.len());
    let hips_h = motion.skeleton.rest_hips_height();
    let origin = DVec3::new(motion.root[0].x, hips_h, motion.root[0].z);
    let clip_name: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '_' { c } else { '_' }).collect();

    let mut out = String::new();
    out.push_str(&format!("# Reference motion \"{name}\": {source_note}\n"));
    out.push_str(&format!(
        "# {} key poses out of {} frames, most important first in {name}.keys.json (rank).\n",
        frames.len(),
        n
    ));
    if let Some((_, pos, rot)) = level {
        out.push_str(&format!(
            "# Rebuilding the capture from these poses with smooth interpolation is off by up to {pos:.2} m at the worst joint ({rot:.0} deg).\n"
        ));
    }
    out.push_str("# Body only: fingers, jaw, toes and shoulders are left at the base pose for you to author.\n");
    out.push_str("# Edit freely: rename poses, drop keys, exaggerate values, change eases, add overshoot, shake, lag.\n");
    out.push_str(&format!("clip {clip_name} fps {} len {:.3}s base stand\n", trim(fps), (n - 1) as f64 / fps));

    let (mut worst, mut worst_bone) = (0.0f64, "");
    // Previous key's values, to keep angles continuous from key to key (no 350 degree detours).
    let mut prev: Vec<Vec<f64>> = Vec::new();
    for (i, &f) in frames.iter().enumerate() {
        let local = language_locals(&motion.global[f]);
        let off = (motion.root[f] - origin) / hips_h * HIPS_HEIGHT_FRACTION;
        // internal (x left, y up, z forward) -> root x / fwd / up
        let mut line = format!("pose k{i} {{ root x {} fwd {} up {}", num(off.x, 3), num(off.z, 3), num(off.y, 3));
        let mut now: Vec<Vec<f64>> = Vec::new();
        for b in BONES {
            let (vals, lost) = decompose(b, local[b.idx()]);
            if lost > worst {
                worst = lost;
                worst_bone = crate::export::canonical(b);
            }
            line.push_str(&format!("; {}", crate::export::canonical(b)));
            let mut row = Vec::new();
            for (k, (dof, mut v)) in vals.into_iter().enumerate() {
                if let Some(p) = prev.get(b.idx()).and_then(|r| r.get(k)) {
                    // Only the hips may wind past a half turn (a spinning character). On
                    // every other joint a value past 180 is never a real pose, so keep it
                    // in range even if that makes this joint take the long way round.
                    let u = v + 360.0 * ((p - v) / 360.0).round();
                    if b == Bone::Hips || u.abs() <= 180.0 {
                        v = u;
                    }
                }
                line.push_str(&format!(" {dof} {}", num(v, 0)));
                row.push(v);
            }
            now.push(row);
        }
        prev = now;
        line.push_str(" }\n");
        out.push_str(&line);
    }
    for (i, &f) in frames.iter().enumerate() {
        let t = f as f64 / fps;
        // Linear between keys: with many keys, eased segments would stop and start at each one.
        out.push_str(&format!("at {}s k{i}{}\n", num(t, 3), if i == 0 { "" } else { " ease linear" }));
    }
    for c in contacts {
        out.push_str(&format!("contact {} {}s..{}s\n", EFFECTORS[c.effector].name, num(c.start as f64 / fps, 3), num(c.end as f64 / fps, 3)));
    }
    Script { text: out, worst_lost_deg: worst, worst_lost_bone: worst_bone }
}

fn trim(v: f64) -> String {
    num(v, 3)
}

/// Fixed decimals, without trailing zeros or a negative zero.
fn num(v: f64, decimals: usize) -> String {
    let s = format!("{v:.decimals$}");
    let s = if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_string() } else { s };
    if s == "-0" { "0".into() } else { s }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decompose_inverts_the_core_formula() {
        // Build D = R(a0,v0) R(a1,v1) R(a2,v2) the way core/src/compile.rs does and recover the values.
        let cases: [(Bone, [f64; 3]); 8] = [
            (Bone::Hips, [120.0, 30.0, -20.0]),
            (Bone::Head, [-40.0, 25.0, 10.0]),
            (Bone::LeftUpperArm, [-70.0, 35.0, 20.0]),
            (Bone::RightUpperArm, [45.0, -50.0, -30.0]),
            (Bone::RightHand, [15.0, -40.0, 10.0]),
            (Bone::LeftUpperLeg, [80.0, 20.0, -15.0]),
            (Bone::RightFoot, [-20.0, 25.0, 10.0]),
            (Bone::RightLowerArm, [95.0, -60.0, 0.0]),
        ];
        for (b, vals) in cases {
            let axes = dofs(b);
            let d = axes.iter().zip(vals).fold(DQuat::IDENTITY, |q, ((_, a), v)| q * DQuat::from_axis_angle(*a, v.to_radians()));
            let (got, lost) = decompose(b, d);
            assert!(lost < 1e-4, "{b:?}: lost {lost}");
            for ((name, v), want) in got.iter().zip(vals) {
                assert!((v - want).abs() < 1e-6, "{b:?} {name}: got {v}, want {want}");
            }
        }
        // A whole limb goes through the language's joints without loss once twist is redistributed.
        let mut rng = 12345u64;
        let mut unit = || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((rng >> 11) as f64) / ((1u64 << 53) as f64) * 2.0 - 1.0
        };
        let (mut exact, mut checked) = (0usize, 0usize);
        for _ in 0..200 {
            let mut g = [DQuat::IDENTITY; crate::skeleton::BONE_COUNT];
            for q in g.iter_mut() {
                let axis = DVec3::new(unit(), unit(), unit()).normalize();
                *q = DQuat::from_axis_angle(axis, unit() * 2.5);
            }
            let local = language_locals(&g);
            // World rotations rebuilt from the language values.
            let mut world = [DQuat::IDENTITY; crate::skeleton::BONE_COUNT];
            for b in BONES {
                let (vals, _) = decompose(b, local[b.idx()]);
                let d = dofs(b).iter().zip(&vals).fold(DQuat::IDENTITY, |q, ((_, a), (_, v))| q * DQuat::from_axis_angle(*a, v.to_radians()));
                world[b.idx()] = b.parent().map_or(DQuat::IDENTITY, |p| world[p.idx()]) * d;
            }
            let truth = g.map(to_jm);
            use Bone::*;
            // Hands, feet, torso and head come back (exactly, unless a limb is within 3 degrees of
            // straight, where up to 3 degrees of off-hinge bend is dropped); so does the direction of every limb segment.
            for b in [Hips, Chest, Head, LeftHand, RightHand, LeftFoot, RightFoot, LeftLowerArm, RightLowerArm] {
                let err = world[b.idx()].angle_between(truth[b.idx()]).to_degrees();
                assert!(err < 3.1, "{b:?}: {err} deg");
                exact += (err < 1e-3) as usize;
                checked += 1;
            }
            for (b, long) in [(LeftUpperArm, DVec3::X), (RightUpperArm, DVec3::X), (LeftUpperLeg, DVec3::Z), (LeftLowerLeg, DVec3::Z), (RightLowerLeg, DVec3::Z)] {
                let err = (world[b.idx()] * long).angle_between(truth[b.idx()] * long).to_degrees();
                assert!(err < 3.1, "{b:?} direction: {err} deg");
            }
        }
        assert!(exact as f64 > 0.97 * checked as f64, "{exact} of {checked} exact");
        // On its own, a knee is a hinge: side-bend is reported as lost, not hidden.
        let bent = DQuat::from_axis_angle(DVec3::X, 1.0) * DQuat::from_axis_angle(DVec3::Y, 0.3);
        let (got, lost) = decompose(Bone::LeftLowerLeg, bent);
        assert!((got[0].1 - 1f64.to_degrees()).abs() < 3.0 && lost > 10.0);
    }
}

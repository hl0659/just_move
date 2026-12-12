//! Limbs and limb states.
//!
//! The tool finds the rig's limbs itself (legs, arms, tails, free limbs such as wings), works out
//! which way every limb joint folds from the rig's own rest pose (or, on a humanoid, from the joint
//! limits table), and turns a limb state such as `tuck` or `reach` into joint values. Nothing here
//! is specific to one creature: see docs/LANGUAGE.md, "Limbs", and SHORTCUTS.md, section "Limbs".
use crate::canon::{self, Side};
use crate::compile::{ChanId, Solver};
use glam::{DQuat, DVec3};
use std::collections::BTreeMap;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum LimbKind { Leg, Arm, Tail, Free }
impl LimbKind {
    pub fn word(self) -> &'static str { match self { LimbKind::Leg => "leg", LimbKind::Arm => "arm", LimbKind::Tail => "tail", LimbKind::Free => "free" } }
}

#[derive(Clone, Debug)]
pub struct Joint {
    /// driven index of the bone below the joint
    pub d: usize,
    /// index of the value (dof) that folds it
    pub dof: usize,
    /// +1 when a positive value folds the joint, -1 when a negative one does
    pub sign: f64,
    /// degrees already folded with every value at zero (negative: bent the other way)
    pub rest_fold: f64,
    /// how far it may fold, in degrees from straight
    pub max_fold: f64,
    /// how far it may bend the other way, in degrees past straight
    pub max_ext: f64,
    /// the last joint (paw, foot, hand, tail tip)
    pub end: bool,
}

#[derive(Clone, Debug)]
pub struct Limb {
    /// effector name: foot.L, hand.R or chain:NAME
    pub name: String,
    pub kind: LimbKind,
    pub side: Side,
    /// legs only: in the front half of the body
    pub fore: bool,
    /// driven bones, root to tip
    pub bones: Vec<usize>,
    /// values on bones[0] that aim the limb, with the range searched
    pub aim: Vec<(usize, f64, f64)>,
    pub joints: Vec<Joint>,
    /// how the fold directions were found
    pub source: String,
    /// root-to-tip length when straight (m)
    pub length: f64,
    /// the limb's tip is the head of its last bone (ankle, wrist) rather than its tail
    pub tip_is_head: bool,
}

fn signed_angle(a: DVec3, b: DVec3, axis: DVec3) -> f64 {
    let pa = a - axis * a.dot(axis);
    let pb = b - axis * b.dot(axis);
    if pa.length() < 1e-9 || pb.length() < 1e-9 { return 0.0; }
    axis.dot(pa.cross(pb)).atan2(pa.dot(pb)).to_degrees()
}

/// Find every limb on the rig and how its joints fold.
pub fn find(s: &Solver) -> Vec<Limb> {
    let mut out: Vec<Limb> = vec![];
    let h = s.rig.height.max(1e-6);
    // humanoid arms and legs: fold directions come from the joint limits table (the wide side folds)
    for sfx in [".L", ".R"] {
        for (kind, names, name) in [(LimbKind::Leg, ["upper_leg", "lower_leg", "foot"], "foot"), (LimbKind::Arm, ["upper_arm", "lower_arm", "hand"], "hand")] {
            let Some(ds) = names.iter().map(|n| s.canon.get(&format!("{n}{sfx}")).copied()).collect::<Option<Vec<usize>>>() else { continue };
            let mut joints = vec![];
            for (i, &d) in ds.iter().enumerate().skip(1) {
                let kd = s.driven[d].kind;
                let Some(k) = s.dof_index(d, "bend") else { continue };
                let (lo, hi) = canon::limit(kd, "bend").unwrap_or((-90.0, 90.0));
                let sign = if hi.abs() >= lo.abs() { 1.0 } else { -1.0 };
                joints.push(Joint { d, dof: k, sign, rest_fold: 0.0, max_fold: hi.abs().max(lo.abs()), max_ext: hi.abs().min(lo.abs()), end: i == ds.len() - 1 });
            }
            let (a0, a1) = if kind == LimbKind::Leg { ("swing", "spread") } else { ("raise", "swing") };
            let mut aim = vec![];
            for a in [a0, a1] {
                if let Some(k) = s.dof_index(ds[0], a) {
                    let (lo, hi) = canon::limit(s.driven[ds[0]].kind, a).unwrap_or((-90.0, 90.0));
                    aim.push((k, lo - 15.0, hi + 15.0));
                }
            }
            let b = |i: usize| s.driven[ds[i]].bone;
            let length = (s.rig.bones[b(1)].head - s.rig.bones[b(0)].head).length() + (s.rig.bones[b(2)].head - s.rig.bones[b(1)].head).length();
            out.push(Limb { name: format!("{name}{sfx}"), kind, side: if sfx == ".L" { Side::L } else { Side::R }, fore: false, bones: ds, aim, joints,
                source: "joint limits".into(), length, tip_is_head: true });
        }
    }
    // chains: legs reach the floor; tails trail behind the body; other side chains are free limbs
    let root_y = s.root_bone.map_or(0.0, |b| s.rig.bones[b].head.y);
    for (cname, ds) in &s.chains {
        if ds.len() < 2 { continue; }
        let side = s.driven[ds[0]].side;
        let first = s.driven[ds[0]].bone;
        let last = s.driven[*ds.last().unwrap()].bone;
        let length: f64 = ds.iter().map(|&d| s.rig.len(s.driven[d].bone)).sum();
        let ground = s.rig.bones[last].tail.z.min(s.rig.bones[last].head.z) - s.rig.ground_z < 0.06 * h;
        let lname = cname.to_ascii_lowercase();
        let kind = if ground { LimbKind::Leg }
            else if side == Side::C && (lname.contains("tail") || (s.rig.bones[first].head.y > root_y && s.rig.bones[last].tail.y > s.rig.bones[first].head.y + 0.1 * h)) { LimbKind::Tail }
            else if side != Side::C && length >= 0.15 * h { LimbKind::Free }
            else { continue };
        // fold plane: the joints whose bend axis lines up with the first joint's
        let dirs: Vec<DVec3> = ds.iter().map(|&d| (s.driven[d].n * s.rig.dir(s.driven[d].bone)).normalize_or_zero()).collect();
        let bend_axis = |d: usize| s.dof_index(d, "bend").map(|k| (k, s.driven[d].axes[k].1.normalize_or_zero()));
        let Some((_, refax)) = bend_axis(ds[1]) else { continue };
        let mut cand: Vec<(usize, usize, f64, f64)> = vec![]; // (chain index, dof, sigma, phi)
        for i in 1..ds.len() {
            let Some((k, ax)) = bend_axis(ds[i]) else { continue };
            let dot = ax.dot(refax);
            if dot.abs() < 0.8 { continue; }
            let sigma = dot.signum();
            cand.push((i, k, sigma, signed_angle(dirs[i - 1], dirs[i], ax) * sigma));
        }
        if cand.is_empty() { continue; }
        let nj = cand.len();
        // Limb joints fold in a zigzag: each folds the other way from its neighbour. The middle joints'
        // rest bends vote for the zigzag's phase. The end joint (paw, foot) is left out: it rests flat on
        // the floor, often bent the "wrong" way.
        let mut vote = 0.0;
        for (j, c) in cand.iter().enumerate() {
            if kind != LimbKind::Tail && j == nj - 1 && nj >= 2 { continue; }
            if c.3.abs() < 8.0 { continue; }
            let alt = if j % 2 == 0 { 1.0 } else { -1.0 };
            vote += if kind == LimbKind::Tail { c.3 } else { c.3 * alt };
        }
        let (phase, source) = if vote.abs() > 1e-6 { (vote.signum(), if kind == LimbKind::Tail { "rest curl" } else { "rest-pose zigzag" }) } else {
            // nothing bent at rest: guess that the joint nearest the body folds the next bone backward (legs)
            // or downward (tails, free limbs)
            let (i, k, sigma, _) = cand[0];
            let ax = s.driven[ds[i]].axes[k].1.normalize_or_zero();
            let delta = ax.cross(dirs[i]) * sigma; // motion of the bone for a positive phi
            let pos = if kind == LimbKind::Leg { delta.y > 0.0 } else { delta.z < 0.0 };
            (if pos { 1.0 } else { -1.0 }, "guessed (no bend at rest)")
        };
        let mut joints = vec![];
        for (j, &(i, k, sigma, phi)) in cand.iter().enumerate() {
            let sphi = if kind == LimbKind::Tail { phase } else { phase * if j % 2 == 0 { 1.0 } else { -1.0 } };
            let end = i == ds.len() - 1;
            let rest_fold = phi * sphi;
            let (max_fold, max_ext) = if kind == LimbKind::Tail { (60.0, 60.0) } else {
                (if j == 0 { 90.0 } else if end { 70.0 } else { 150.0 }, rest_fold.min(0.0).abs() + if end { 30.0 } else { 15.0 })
            };
            joints.push(Joint { d: ds[i], dof: k, sign: sphi * sigma, rest_fold, max_fold, max_ext, end });
        }
        let mut aim = vec![];
        for (a, r) in [("bend", 120.0), ("side", 60.0)] { if let Some(k) = s.dof_index(ds[0], a) { aim.push((k, -r, r)); } }
        out.push(Limb { name: format!("chain:{cname}"), kind, side, fore: false, bones: ds.clone(), aim, joints, source: source.into(), length, tip_is_head: false });
    }
    // front or hind: legs whose root sits ahead of the legs' average (solver space faces -Y)
    let ys: Vec<f64> = out.iter().filter(|l| l.kind == LimbKind::Leg).map(|l| s.rig.bones[s.driven[l.bones[0]].bone].head.y).collect();
    if ys.len() >= 3 {
        let mid = ys.iter().sum::<f64>() / ys.len() as f64;
        for l in out.iter_mut().filter(|l| l.kind == LimbKind::Leg) { l.fore = s.rig.bones[s.driven[l.bones[0]].bone].head.y < mid; }
    }
    out
}

/// Limbs named by a selector: legs fore hind arms tail free limbs (optionally .L / .R), a limb
/// name (foot.L, hand.R, chain:NAME) or chain:NAME.* for both sides.
pub fn select(limbs: &[Limb], sel: &str) -> Result<Vec<usize>, String> {
    let (base, side) = if let Some(b) = sel.strip_suffix(".L") { (b, Some(Side::L)) } else if let Some(b) = sel.strip_suffix(".R") { (b, Some(Side::R)) } else { (sel, None) };
    let group: Option<&dyn Fn(&Limb) -> bool> = match base {
        "limbs" => Some(&|_| true),
        "legs" => Some(&|l| l.kind == LimbKind::Leg),
        "fore" => Some(&|l| l.kind == LimbKind::Leg && l.fore),
        "hind" => Some(&|l| l.kind == LimbKind::Leg && !l.fore),
        "arms" => Some(&|l| l.kind == LimbKind::Arm),
        "tail" | "tails" => Some(&|l| l.kind == LimbKind::Tail),
        "free" => Some(&|l| l.kind == LimbKind::Free),
        _ => None,
    };
    if let Some(g) = group {
        return Ok(limbs.iter().enumerate().filter(|(_, l)| g(l) && side.map_or(true, |s| l.side == s)).map(|(i, _)| i).collect());
    }
    if let Some(b) = sel.strip_suffix(".*") {
        let v: Vec<usize> = limbs.iter().enumerate().filter(|(_, l)| l.name == format!("{b}.L") || l.name == format!("{b}.R")).map(|(i, _)| i).collect();
        if !v.is_empty() { return Ok(v); }
    }
    match limbs.iter().position(|l| l.name == sel) {
        Some(i) => Ok(vec![i]),
        None => Err(format!("'{sel}' is not a limb on this rig (limbs: {}; groups: legs fore hind arms tail free limbs)", limbs.iter().map(|l| l.name.as_str()).collect::<Vec<_>>().join(" "))),
    }
}

/// Root-to-tip vector of a limb with the given values (one list per bone, in its dof order),
/// in the frame of the limb's parent as it is at rest.
pub fn reach_vec(s: &Solver, l: &Limb, vals: &[Vec<f64>]) -> DVec3 {
    let mut g = DQuat::IDENTITY;
    let mut pos = DVec3::ZERO;
    let mut prev: Option<(DQuat, DVec3)> = None;
    for (j, &d) in l.bones.iter().enumerate() {
        let dr = &s.driven[d];
        let mut dl = DQuat::IDENTITY;
        for (k, (_, ax)) in dr.axes.iter().enumerate() { let v = vals[j][k]; if v != 0.0 { dl = dl * DQuat::from_axis_angle(*ax, v.to_radians()); } }
        g = (g * dl).normalize();
        let w = (g * dr.n).normalize();
        let b = &s.rig.bones[dr.bone];
        if let Some((pw, ph)) = prev { pos += pw * (b.head - ph); }
        prev = Some((w, b.head));
    }
    let (w, _) = prev.unwrap();
    let b = &s.rig.bones[s.driven[*l.bones.last().unwrap()].bone];
    if l.tip_is_head { pos } else { pos + w * (b.tail - b.head) }
}

/// Fold share now: root-to-tip distance as a share of the limb's straight length, from posed heads.
pub fn share_in_frame(s: &Solver, l: &Limb, heads: &[DVec3], w: &[DQuat]) -> f64 {
    let root = heads[s.driven[l.bones[0]].bone];
    let lb = s.driven[*l.bones.last().unwrap()].bone;
    let tip = if l.tip_is_head { heads[lb] } else { heads[lb] + w[lb] * (s.rig.bones[lb].tail - s.rig.bones[lb].head) };
    (tip - root).length() / l.length.max(1e-9)
}

/// Joint values for a limb shape: `fold` is the root-to-tip distance as a share of the limb's straight
/// length (0.3 tucked tight, 1 straight), `aim` the direction from the limb's root to its tip as
/// (out fwd up) in the body's frame (out = away from the body's midline; left for a centre limb),
/// `curl` folds the end joint too. Returns the values and notes on anything it could not reach.
pub fn solve(s: &Solver, l: &Limb, fold: f64, aim: Option<DVec3>, curl: bool) -> (BTreeMap<ChanId, f64>, Vec<String>) {
    let mut notes = vec![];
    let mut vals: Vec<Vec<f64>> = l.bones.iter().map(|&d| vec![0.0; s.driven[d].axes.len()]).collect();
    let jpos = |d: usize| l.bones.iter().position(|&x| x == d).unwrap();
    let set_fold = |vals: &mut Vec<Vec<f64>>, k: f64| {
        for j in &l.joints {
            let f = if j.end && !curl { j.rest_fold } else if k >= 0.0 { k * j.max_fold } else { (k * j.max_fold).max(-j.max_ext) };
            vals[jpos(j.d)][j.dof] = j.sign * (f - j.rest_fold);
        }
    };
    let share = |vals: &Vec<Vec<f64>>| reach_vec(s, l, vals).length() / l.length.max(1e-9);
    let target = fold.clamp(0.05, 1.0);
    // the share shrinks as k grows; bisect
    let (mut lo, mut hi) = (0.0, 1.0); // never past straight: a planted leg's IK would fold it backward
    set_fold(&mut vals, lo);
    let s_lo = share(&vals);
    set_fold(&mut vals, hi);
    let s_hi = share(&vals);
    let k = if target >= s_lo { lo } else if target <= s_hi {
        if target < s_hi - 0.12 && l.kind != LimbKind::Tail { notes.push(format!("{}: fold {target:.2} is tighter than this limb folds (tightest {s_hi:.2})", l.name)); }
        hi
    } else {
        for _ in 0..40 { let m = 0.5 * (lo + hi); set_fold(&mut vals, m); if share(&vals) > target { lo = m; } else { hi = m; } }
        0.5 * (lo + hi)
    };
    set_fold(&mut vals, k);
    if let Some(a) = aim {
        // `out` is added to the splay the limb has at rest, so 0 keeps a leg as far from the midline as it stands
        let mirror = if l.side == Side::R { -1.0 } else { 1.0 };
        let zero: Vec<Vec<f64>> = l.bones.iter().map(|&d| vec![0.0; s.driven[d].axes.len()]).collect();
        let splay = if l.side == Side::C { 0.0 } else { reach_vec(s, l, &zero).normalize_or_zero().x };
        let want = DVec3::new(a.x * mirror + splay, -a.y, a.z).normalize_or_zero();
        if want.length() > 0.5 && l.aim.len() == 2 {
            let ((ka, alo, ahi), (kb, blo, bhi)) = (l.aim[0], l.aim[1]);
            let cost = |vals: &mut Vec<Vec<f64>>, x: f64, y: f64| {
                vals[0][ka] = x; vals[0][kb] = y;
                let v = reach_vec(s, l, vals).normalize_or_zero();
                v.dot(want).clamp(-1.0, 1.0).acos() + 0.02 * (x.abs() + y.abs()).to_radians()
            };
            let (mut bx, mut by, mut bc) = (0.0, 0.0, cost(&mut vals, 0.0, 0.0));
            let mut x = alo;
            while x <= ahi { let mut y = blo; while y <= bhi { let c = cost(&mut vals, x, y); if c < bc { bc = c; bx = x; by = y; } y += 10.0; } x += 10.0; }
            let mut step = 5.0;
            while step > 0.05 {
                let mut moved = false;
                for (dx, dy) in [(step, 0.0), (-step, 0.0), (0.0, step), (0.0, -step)] {
                    let (nx, ny) = ((bx + dx).clamp(alo, ahi), (by + dy).clamp(blo, bhi));
                    let c = cost(&mut vals, nx, ny);
                    if c < bc { bc = c; bx = nx; by = ny; moved = true; }
                }
                if !moved { step *= 0.5; }
            }
            vals[0][ka] = bx; vals[0][kb] = by;
            let err = reach_vec(s, l, &vals).normalize_or_zero().dot(want).clamp(-1.0, 1.0).acos().to_degrees();
            if err > 10.0 { notes.push(format!("{}: cannot aim there within its joint range (off by {err:.0} deg)", l.name)); }
        }
    }
    let mut out = BTreeMap::new();
    for (j, &d) in l.bones.iter().enumerate() {
        // a limb shape without an aim leaves the limb's root to the poses
        for k in 0..vals[j].len() { if j == 0 && aim.is_none() { continue; } out.insert((d, k), vals[j][k]); }
    }
    (out, notes)
}

/// Contact a limb state puts on the limb.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Contact { None, Planted, Gripping, Sliding }
/// How the limb's muscles act: following the poses, held stiff (no lag or spring), or loose.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Drive { Active, Braced, Limp }

#[derive(Clone, Debug)]
pub enum Alt { Aim(DVec3), State(String), Mirror }

#[derive(Clone, Debug)]
pub struct Preset { pub contact: Contact, pub drive: Drive, pub fold: Option<f64>, pub aim: Option<DVec3>, pub curl: bool, pub alt: Option<Alt>, pub freq: f64, pub ease: &'static str, pub what: &'static str }

/// The named limb states. Each is a set of parameters; any parameter can be overridden in the
/// statement, and `free` starts from none.
pub fn preset(name: &str) -> Option<Preset> {
    use Contact as C; use Drive as D;
    let v = |o: f64, f: f64, u: f64| Some(DVec3::new(o, f, u));
    let p = |contact, drive, fold: Option<f64>, aim: Option<DVec3>, curl, alt, freq, ease, what| Preset { contact, drive, fold, aim, curl, alt, freq, ease, what };
    Some(match name {
        "plant" => p(C::Planted, D::Active, None, None, false, None, 0.0, "inout", "planted on the floor, bearing weight"),
        "support" => p(C::Planted, D::Braced, None, None, false, None, 0.0, "inout", "planted and held stiff (hands on the ground, propping)"),
        "push" => p(C::Planted, D::Active, Some(0.97), v(0.0, -0.7, -1.0), false, None, 0.0, "inout", "planted and driving: the limb leaves the floor straight and behind"),
        "grip" => p(C::Gripping, D::Active, None, None, false, None, 0.0, "inout", "holding where the pose puts it"),
        "hang" => p(C::Gripping, D::Limp, None, None, false, None, 0.0, "inout", "holding on with the limb slack (hanging from it)"),
        "drag" => p(C::Sliding, D::Limp, None, None, false, None, 0.0, "inout", "touching the floor and sliding with the body"),
        "tuck" => p(C::None, D::Active, Some(0.5), v(0.0, -0.25, -1.0), true, None, 0.0, "out", "folded up under the body"),
        "curl" => p(C::None, D::Active, Some(0.3), v(0.0, 0.3, -1.0), true, None, 0.0, "inout", "folded tight"),
        "stow" => p(C::None, D::Active, Some(0.3), v(0.0, -1.0, 0.0), true, None, 0.0, "inout", "folded flat along the body (a folded wing)"),
        "reach" => p(C::None, D::Active, Some(0.92), v(0.0, 1.0, -0.7), false, None, 0.0, "inout", "unfolded forward and down, ready to land or grab"),
        "strike" => p(C::None, D::Braced, Some(1.0), v(0.0, 1.0, -0.2), false, None, 0.0, "snap", "thrown straight out forward, stiff"),
        "swing" => p(C::None, D::Active, Some(0.75), v(0.0, 0.25, -1.0), false, None, 0.0, "inout", "bent and passing under the body (recovery stroke)"),
        "trail" => p(C::None, D::Active, Some(0.9), v(0.0, -1.0, -0.8), false, None, 0.0, "out", "left behind after pushing off"),
        "brace" => p(C::None, D::Braced, Some(0.85), v(0.0, 0.5, -1.0), false, None, 0.0, "inout", "set under the body for an impact, stiff"),
        "relax" => p(C::None, D::Limp, Some(0.85), v(0.0, 0.05, -1.0), false, None, 0.0, "inout", "hanging loosely, slightly bent"),
        "dangle" => p(C::None, D::Limp, Some(0.97), v(0.0, 0.0, -1.0), false, None, 0.0, "inout", "hanging straight down, slack"),
        "limp" => p(C::None, D::Limp, None, None, false, None, 0.0, "inout", "slack: swings and settles on its own, shape unchanged"),
        "flail" => p(C::None, D::Limp, Some(0.8), v(0.3, 0.6, -0.6), false, Some(Alt::Aim(DVec3::new(0.1, -0.6, -0.8))), 3.5, "inout", "thrashing back and forth, slack"),
        "dig" => p(C::None, D::Active, Some(0.9), v(0.0, 1.0, -0.8), false, Some(Alt::State("curl".into())), 3.0, "inout", "pawing: reach and curl back, repeated"),
        "whip" => p(C::None, D::Active, Some(0.95), v(0.7, -1.0, 0.1), false, Some(Alt::Mirror), 2.5, "inout", "lashing side to side (tails)"),
        "flap" => p(C::None, D::Active, Some(0.95), v(1.0, 0.0, 0.6), false, Some(Alt::Aim(DVec3::new(1.0, 0.0, -0.5))), 2.5, "inout", "beating up and down (wings)"),
        "glide" => p(C::None, D::Braced, Some(1.0), v(1.0, 0.0, 0.0), false, None, 0.0, "inout", "spread straight out, stiff (wings)"),
        "free" => p(C::None, D::Active, None, None, false, None, 0.0, "inout", "no preset: give fold and aim yourself"),
        _ => return None,
    })
}
pub const PRESETS: [&str; 23] = ["plant", "support", "push", "grip", "hang", "drag", "tuck", "curl", "stow", "reach", "strike", "swing", "trail", "brace",
    "relax", "dangle", "limp", "flail", "dig", "whip", "flap", "glide", "free"];

/// The limb states and their parameters, for `jm limbs`.
pub fn states_table() -> String {
    let mut out = String::from("states (contact, drive, fold, aim out/fwd/up):\n");
    for n in PRESETS {
        let p = preset(n).unwrap();
        let aim = p.aim.map_or("-".to_string(), |a| format!("({} {} {})", a.x, a.y, a.z));
        out += &format!("  {n:<8} {:?}, {:?}, {}, {aim}{} - {}\n", p.contact, p.drive, p.fold.map_or("-".into(), |f| f.to_string()), if p.alt.is_some() { format!(", alternates at {} Hz", p.freq) } else { String::new() }, p.what);
    }
    out
}

/// One line per limb for the session summary.
pub fn summary(s: &Solver, limbs: &[Limb]) -> String {
    if limbs.is_empty() { return "limbs: none found\n".into(); }
    let mut out = String::new();
    for l in limbs {
        let role = match l.kind { LimbKind::Leg if !s.canon.is_empty() => "leg".into(), LimbKind::Leg => format!("{} leg", if l.fore { "fore" } else { "hind" }), k => k.word().into() };
        let folds: Vec<String> = l.joints.iter().map(|j| format!("{}{}", s.driven[j.d].label.rsplit_once('[').map(|x| format!("[{}", x.1)).unwrap_or(s.driven[j.d].label.clone()), if j.sign > 0.0 { "+" } else { "-" })).collect();
        out += &format!("limb {} = {role}, {} bones, {:.2}m; folds with bend {} ({})\n", l.name, l.bones.len(), l.length, folds.join(" "), l.source);
    }
    out
}

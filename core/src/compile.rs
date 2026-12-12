//! Compiles a script against a rig + profile into dense per-frame poses (FK, then IK for contacts
//! and reaches), and exports jm.clip/1.
use crate::canon::{self, Kind, Side};
use crate::lang::{Assign, Len, PoseRef, Stmt, Time};
use crate::rig::{Profile, Rig};
use glam::{DQuat, DVec3};
use std::collections::{BTreeMap, BTreeSet};

pub const ROOT: usize = usize::MAX;
/// Default `stagger` (seconds per skeleton level); `stagger 0s` turns it off.
pub const DEFAULT_STAGGER: f64 = 0.02;
pub type ChanId = (usize, usize); // (driven index or ROOT, dof index)
pub const ROOT_DOFS: [&str; 3] = ["x", "fwd", "up"];

pub struct Driven {
    pub bone: usize,
    pub label: String, // canonical name or chain:name[i]
    pub kind: Kind,
    pub side: Side,
    pub parent: Option<usize>,
    pub n: DQuat,
    pub axes: Vec<(&'static str, DVec3)>,
    #[allow(dead_code)]
    pub chain_pos: Option<(usize, usize)>, // (index in chain, chain length)
}

pub struct Solver {
    pub rig: Rig,
    pub driven: Vec<Driven>,
    pub of_bone: Vec<Option<usize>>,
    pub canon: BTreeMap<String, usize>,
    pub chains: BTreeMap<String, Vec<usize>>,
    pub warnings: Vec<String>,
    pub root_bone: Option<usize>,
    /// Where `ref ... from "file"` paths are resolved.
    pub ref_dir: std::path::PathBuf,
    /// The rig faces +Y in its file and was turned 180 degrees about Z on load. Anything handed
    /// back in the file's own space (verify heads, meshes from Blender) is turned with `to_file`.
    pub turned: bool,
    /// Legs, arms, tails and free limbs, with how each joint folds (limbs.rs).
    pub limbs: Vec<crate::limbs::Limb>,
}

impl Solver {
    pub fn new(mut rig: Rig, profile: &Profile) -> Result<Solver, String> {
        let turned = profile.facing.trim().eq_ignore_ascii_case("+Y");
        if turned { rig.turn_around(); }
        let mut role: Vec<Option<(String, Kind, Side, Option<(usize, usize)>)>> = vec![None; rig.bones.len()];
        let mut warnings = vec![];
        for (c, e) in &profile.map {
            let Some((k, s)) = canon::kind_of(c) else { warnings.push(format!("profile maps unknown canonical bone '{c}'; ignored")); continue };
            let Some(b) = rig.find(&e.bone) else { return Err(format!("profile maps {c} to '{}', which is not in the rig", e.bone)); };
            role[b] = Some((c.clone(), k, s, None));
        }
        for (name, bones) in &profile.chains {
            for (i, bn) in bones.iter().enumerate() {
                let Some(b) = rig.find(bn) else { return Err(format!("chain {name} names '{bn}', which is not in the rig")); };
                let side = if name.ends_with(".L") { Side::L } else if name.ends_with(".R") { Side::R } else { Side::C };
                if role[b].is_none() { role[b] = Some((format!("chain:{name}[{i}]"), Kind::Chain, side, Some((i, bones.len())))); }
            }
        }
        let mut driven: Vec<Driven> = vec![];
        let mut of_bone = vec![None; rig.bones.len()];
        let mut canon_ix = BTreeMap::new();
        let mut chains: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for b in 0..rig.bones.len() {
            let Some((label, kind, side, chain_pos)) = role[b].clone() else { continue };
            let mut parent = None;
            let mut p = rig.bones[b].parent;
            while let Some(pp) = p { if let Some(d) = of_bone[pp] { parent = Some(d); break; } p = rig.bones[pp].parent; }
            of_bone[b] = Some(driven.len());
            if kind == Kind::Chain { chains.entry(label[6..label.find('[').unwrap()].to_string()).or_default().push(driven.len()); }
            else { canon_ix.insert(label.clone(), driven.len()); }
            driven.push(Driven { bone: b, label, kind, side, parent, n: DQuat::IDENTITY, axes: canon::dofs(kind, side), chain_pos });
        }
        // T-pose normalization
        for d in 0..driven.len() {
            let (kind, side, b) = (driven[d].kind, driven[d].side, driven[d].bone);
            let sfx = match side { Side::L => ".L", Side::R => ".R", Side::C => "" };
            let n = if let Some(t) = canon::tpose_dir(kind, side) {
                let child = match kind { Kind::UpperArm => "lower_arm", Kind::LowerArm => "hand", Kind::UpperLeg => "lower_leg", Kind::LowerLeg => "foot", _ => "middle_proximal" };
                let dir = canon_ix.get(&format!("{child}{sfx}")).map(|&c| rig.bones[driven[c].bone].head - rig.bones[b].head)
                    .filter(|v: &DVec3| v.length() > 1e-6).unwrap_or(rig.bones[b].tail - rig.bones[b].head).normalize_or_zero();
                if dir.length() < 0.5 { DQuat::IDENTITY } else { DQuat::from_rotation_arc(dir, t) }
            } else { driven[d].parent.map_or(DQuat::IDENTITY, |p| driven[p].n) };
            driven[d].n = n;
            if matches!(kind, Kind::Finger(..) | Kind::Thumb(_)) {
                // Finger joints are hinges: keep curl and spread axes square to the bone's own
                // length, so neither asks the joint to twist (Rigify finger bases cannot).
                let a = (n * rig.dir(b)).normalize_or_zero();
                if a.length() > 0.5 { for ax in driven[d].axes.iter_mut() { let p = ax.1 - a * ax.1.dot(a); if p.length() > 0.2 { ax.1 = p.normalize(); } } }
            }
            if kind == Kind::Chain {
                // Chain axes follow the bone's own direction, so "bend" and "side" mean the same
                // thing on a tail, an ear, a wing or a leg. See docs/LANGUAGE.md.
                let a = { let a = (n * rig.dir(b)).normalize_or_zero(); if a.length() > 0.5 { a } else { DVec3::Z } };
                let (bend, sidea) = if a.z.abs() > 0.7 { (DVec3::X * a.z.signum(), DVec3::Y * a.z.signum()) } else {
                    let target = if side == Side::C { DVec3::X } else { -DVec3::Y };
                    let sg = if DVec3::Z.cross(a).dot(target) >= 0.0 { 1.0 } else { -1.0 };
                    (a.cross(DVec3::Z).normalize(), DVec3::Z * sg)
                };
                driven[d].axes = vec![("side", sidea), ("bend", bend), ("twist", a)];
            }
        }
        let root_bone = profile.root_bone.as_ref().and_then(|n| rig.find(n)).or(canon_ix.get("hips").map(|&d| driven[d].bone));
        let mut sv = Solver { rig, driven, of_bone, canon: canon_ix, chains, warnings, root_bone, ref_dir: std::path::PathBuf::from("."), turned, limbs: vec![] };
        sv.limbs = crate::limbs::find(&sv);
        Ok(sv)
    }

    /// A point in the solver's space, in the rig file's space (they differ when the rig was turned).
    pub fn to_file(&self, p: DVec3) -> DVec3 { if self.turned { DVec3::new(-p.x, -p.y, p.z) } else { p } }
    /// The other way: a point from the rig file (or Blender) into the solver's space.
    pub fn from_file(&self, p: DVec3) -> DVec3 { self.to_file(p) }

    pub fn dof_index(&self, d: usize, dof: &str) -> Option<usize> {
        if d == ROOT { ROOT_DOFS.iter().position(|x| *x == dof).or(if dof == "drop" { Some(2) } else { None }) }
        else { self.driven[d].axes.iter().position(|(n, _)| *n == dof) }
    }
    pub fn chan_name(&self, c: ChanId) -> String {
        if c.0 == ROOT { format!("root.{}", ROOT_DOFS[c.1]) } else { format!("{}.{}", self.driven[c.0].label, self.driven[c.0].axes[c.1].0) }
    }

    /// Selector -> (driven index or ROOT, weight). `group` tells whether per-finger weights apply.
    pub fn resolve(&self, sel: &str, warn: &mut Vec<String>) -> Result<(Vec<(usize, f64)>, bool), String> {
        if sel == "root" { return Ok((vec![(ROOT, 1.0)], false)); }
        if sel == "all" { return Ok(((0..self.driven.len()).map(|d| (d, 1.0)).collect(), true)); }
        if let Some(name) = sel.strip_prefix("bone:") {
            return match self.rig.find(name).and_then(|b| self.of_bone[b]) {
                Some(d) => Ok((vec![(d, 1.0)], false)),
                None => Err(format!("'{name}' is not an animatable bone on this rig (see the profile's map and chains)")),
            };
        }
        if let Some(name) = sel.strip_prefix("chain:") {
            // chain:leg.*[1] = that bone of both sides
            if let Some((base, idx)) = name.strip_suffix(']').and_then(|n| n.split_once('[')).and_then(|(b, i)| b.strip_suffix(".*").map(|b| (b, i))) {
                let mut out = vec![];
                for sfx in [".L", ".R"] { out.extend(self.resolve(&format!("chain:{base}{sfx}[{idx}]"), warn)?.0); }
                return Ok((out, true));
            }
            if let Some(base) = name.strip_suffix(".*") {
                let mut out = vec![];
                for sfx in [".L", ".R"] { out.extend(self.resolve(&format!("chain:{base}{sfx}"), warn)?.0); }
                return Ok((out, true));
            }
            if let Some((base, idx)) = name.strip_suffix(']').and_then(|n| n.split_once('[')) {
                let i: usize = idx.parse().map_err(|_| format!("bad chain index in '{sel}'"))?;
                return match self.chains.get(base).and_then(|v| v.get(i)) { Some(&d) => Ok((vec![(d, 1.0)], false)), None => Err(format!("'{sel}': no such chain bone")) };
            }
            return match self.chains.get(name) {
                Some(v) => Ok((v.iter().map(|&d| (d, 1.0 / v.len() as f64)).collect(), true)),
                None => { warn.push(format!("chain '{name}' is not on this rig; ignored (chains: {})", self.chains.keys().cloned().collect::<Vec<_>>().join(" "))); Ok((vec![], true)) }
            };
        }
        let (base, sides): (&str, Vec<Side>) = if let Some(b) = sel.strip_suffix(".L") { (b, vec![Side::L]) }
            else if let Some(b) = sel.strip_suffix(".R") { (b, vec![Side::R]) }
            else if let Some(b) = sel.strip_suffix(".*") { (b, vec![Side::L, Side::R]) } else { (sel, vec![Side::L, Side::R, Side::C]) };
        let pick = |f: &dyn Fn(&Driven) -> Option<f64>| -> Vec<(usize, f64)> {
            self.driven.iter().enumerate().filter(|(_, d)| sides.contains(&d.side) || d.side == Side::C && sides.len() == 3).filter_map(|(i, d)| f(d).map(|w| (i, w))).collect()
        };
        let group: Option<Vec<(usize, f64)>> = match base {
            "torso" => { let v = pick(&|d| matches!(d.kind, Kind::Spine | Kind::Chest | Kind::UpperChest).then_some(1.0)); let n = v.len().max(1) as f64; Some(v.into_iter().map(|(i, _)| (i, 1.0 / n)).collect()) }
            "arms" => Some(pick(&|d| matches!(d.kind, Kind::UpperArm | Kind::LowerArm | Kind::Hand).then_some(1.0))),
            "legs" => Some(pick(&|d| matches!(d.kind, Kind::UpperLeg | Kind::LowerLeg | Kind::Foot).then_some(1.0))),
            "fingers" => Some(pick(&|d| matches!(d.kind, Kind::Finger(..)).then_some(1.0))),
            "thumb" => Some(pick(&|d| matches!(d.kind, Kind::Thumb(_)).then_some(1.0))),
            "index" | "middle" | "ring" | "little" => { let fi = canon::FINGERS.iter().position(|f| *f == base).unwrap() as u8; Some(pick(&|d| matches!(d.kind, Kind::Finger(f, _) if f == fi).then_some(1.0))) }
            _ => None,
        };
        if let Some(g) = group {
            if g.is_empty() { warn.push(format!("'{sel}' matches no mapped bones on this rig; ignored")); }
            return Ok((g, true));
        }
        // canonical bone(s)
        let names: Vec<(String, Kind, Side, bool)> = canon::all_canon_names().into_iter().filter(|(n, _, s, _)| {
            let b = n.strip_suffix(".L").or(n.strip_suffix(".R")).unwrap_or(n);
            b == base && sides.contains(s)
        }).collect();
        if names.is_empty() {
            return Err(format!("unknown selector '{sel}' (canonical bone, torso arms legs fingers thumb index middle ring little all root, or chain:NAME)"));
        }
        let mut out = vec![];
        for (n, ..) in names { match self.canon.get(&n) { Some(&d) => out.push((d, 1.0)), None => warn.push(format!("{n} is not mapped on this rig; ignored")) } }
        Ok((out, false))
    }

    /// Resolve assignments into channel values (degrees, or metres for root).
    pub fn assigns(&self, assigns: &[Assign], warn: &mut Vec<String>) -> Result<BTreeMap<ChanId, f64>, String> {
        let mut out = BTreeMap::new();
        for a in assigns {
            let (targets, group) = self.resolve(&a.sel, warn)?;
            for (dof, len) in &a.vals {
                let mut hit = targets.is_empty();
                for &(d, w) in &targets {
                    let Some(k) = self.dof_index(d, dof) else { continue };
                    hit = true;
                    let v = if d == ROOT {
                        let v = if len.meters { len.v } else { len.v * self.rig.height };
                        if dof == "drop" { -v } else { v }
                    } else {
                        if len.meters { return Err(format!("'{} {dof}' is an angle in degrees; 'm' is only for root", a.sel)); }
                        len.v * w * if group { finger_weight(self.driven[d].kind, dof) } else { 1.0 }
                    };
                    out.insert((d, k), v);
                }
                if !hit {
                    let avail: BTreeSet<&str> = targets.iter().flat_map(|&(d, _)| if d == ROOT { ROOT_DOFS.to_vec() } else { self.driven[d].axes.iter().map(|a| a.0).collect() }).collect();
                    return Err(format!("'{}' has no value '{dof}' (has: {})", a.sel, avail.into_iter().collect::<Vec<_>>().join(" ")));
                }
            }
        }
        Ok(out)
    }
}

fn finger_weight(kind: Kind, dof: &str) -> f64 {
    match (kind, dof) {
        (Kind::Finger(_, p), "curl") => [1.0, 1.0, 0.8][p as usize],
        (Kind::Finger(f, 0), "spread") => [1.0, 0.2, -0.6, -1.0][f as usize],
        (Kind::Finger(..), "spread") => 0.0,
        (Kind::Thumb(p), "curl") => [0.4, 0.8, 1.0][p as usize],
        (Kind::Thumb(p), "spread") => if p == 0 { 1.0 } else { 0.0 },
        _ => 1.0,
    }
}

#[derive(Clone)]
struct Key { t: f64, v: f64, ease: String, overshoot: f64, settle: f64 }

/// One `curve` on a channel, in seconds: amount, start, end, rise, rise ease, fall, fall ease, hold.
#[derive(Clone)]
struct CurveC { amp: f64, t0: f64, t1: f64, rise: f64, rise_ease: String, fall: f64, fall_ease: String, hold: bool }
impl CurveC {
    fn at(&self, t: f64) -> f64 {
        if t <= self.t0 { return 0.0; }
        let up = ease(&self.rise_ease, (t - self.t0) / self.rise);
        let down = if self.hold { 0.0 } else { ease(&self.fall_ease, (t - (self.t1 - self.fall)) / self.fall) };
        self.amp * (up - down)
    }
}

#[derive(Default, Clone)]
struct Chan { keys: Vec<Key>, lag: f64, lag_set: bool, curves: Vec<CurveC>, osc: Vec<(f64, f64, f64, f64, f64)>, shake: Vec<(f64, f64, f64, f64, u64)>, spring: Option<(f64, f64)> }

fn ease(name: &str, u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    match name {
        "linear" => u, "in" => u * u, "out" => 1.0 - (1.0 - u).powi(2),
        "in3" => u.powi(3), "out3" => 1.0 - (1.0 - u).powi(3),
        "inout3" => if u < 0.5 { 4.0 * u.powi(3) } else { 1.0 - (-2.0 * u + 2.0).powi(3) / 2.0 },
        "step" => if u < 1.0 { 0.0 } else { 1.0 },
        "snap" => 1.0 - (1.0 - u).powi(5),
        _ => u * u * (3.0 - 2.0 * u),
    }
}

fn envelope(t: f64, t0: f64, t1: f64) -> f64 {
    if t < t0 || t > t1 { return 0.0; }
    let fade = ((t1 - t0) * 0.15).min(0.12).max(1e-6);
    let a = ((t - t0) / fade).min(1.0); let b = ((t1 - t) / fade).min(1.0);
    let s = |x: f64| x * x * (3.0 - 2.0 * x);
    s(a) * s(b)
}

fn noise(x: f64, seed: u64) -> f64 {
    let ph = |k: u64| { let h = (seed.wrapping_mul(0x9E3779B97F4A7C15).wrapping_add(k.wrapping_mul(0xBF58476D1CE4E5B9))) >> 11; (h as f64 / (1u64 << 53) as f64) * std::f64::consts::TAU };
    let tau = std::f64::consts::TAU;
    ((x * tau + ph(1)).sin() + 0.6 * (x * tau * 1.93 + ph(2)).sin() + 0.35 * (x * tau * 3.11 + ph(3)).sin()) / 1.6
}

impl Chan {
    fn keys_at(&self, t: f64, base: f64) -> f64 {
        let mut v = base;
        let (mut pt, mut pv) = (0.0, base);
        let mut done = false;
        let mut ring = 0.0;
        for k in &self.keys {
            if !done {
                if t >= k.t { v = k.v; } else {
                    let u = if k.t - pt > 1e-9 { (t - pt) / (k.t - pt) } else { 1.0 };
                    v = pv + (k.v - pv) * ease(&k.ease, u);
                    done = true;
                }
            }
            if k.overshoot != 0.0 && t > k.t {
                let x = (t - k.t) / k.settle;
                if x < 4.0 { ring += k.overshoot * (k.v - pv) * (-4.0 * x).exp() * (std::f64::consts::TAU * x).sin() / 0.445; }
            }
            pt = k.t; pv = k.v;
        }
        v + ring
    }
    fn sample(&self, t: f64, base: f64) -> f64 {
        let mut v = self.keys_at((t - self.lag).max(0.0), base);
        for c in &self.curves { v += c.at(t); }
        for &(amp, freq, phase, t0, t1) in &self.osc { v += amp * envelope(t, t0, t1) * (std::f64::consts::TAU * freq * (t - t0) + phase.to_radians()).sin(); }
        for &(amp, freq, t0, t1, seed) in &self.shake { v += amp * envelope(t, t0, t1) * noise(t * freq, seed); }
        v
    }
}

fn spring_filter(x: &[f64], fps: f64, f: f64, z: f64) -> Vec<f64> {
    let w = std::f64::consts::TAU * f;
    let sub = 8;
    let dt = 1.0 / fps / sub as f64;
    let (mut y, mut vel) = (x[0], 0.0);
    let mut out = Vec::with_capacity(x.len());
    out.push(y);
    for i in 1..x.len() {
        for s in 0..sub {
            let target = x[i - 1] + (x[i] - x[i - 1]) * (s + 1) as f64 / sub as f64;
            vel += (w * w * (target - y) - 2.0 * z * w * vel) * dt;
            y += vel * dt;
        }
        out.push(y);
    }
    out
}

/// Reference motion (jm.ref/1) turned into per-bone world rotations relative to the normalized T-pose.
pub struct RefData {
    pub fps: f64,
    pub n: usize,
    pub g: BTreeMap<String, Vec<DQuat>>,
    pub foot_dir: BTreeMap<String, Vec<DVec3>>,
    pub hips: Vec<DVec3>,
    /// Height of the hip joints (mid of the two thigh heads) above the floor.
    pub hip_joint_z: Vec<f64>,
    pub leg_len: f64,
    pub contacts: Vec<(String, usize, usize)>,
    pub notes: Vec<String>,
}

pub fn load_ref(path: &std::path::Path) -> Result<RefData, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read reference {}: {e}", path.display()))?;
    let v: serde_json::Value = serde_json::from_str(&text).map_err(|e| format!("{}: invalid JSON: {e}", path.display()))?;
    if v["format"] != "jm.ref/1" { return Err(format!("{}: format is not jm.ref/1", path.display())); }
    let fps = v["fps"].as_f64().ok_or("reference has no fps")?;
    let n = v["frame_count"].as_u64().ok_or("reference has no frame_count")? as usize;
    if n == 0 { return Err("reference has no frames".into()); }
    let mut pts: BTreeMap<String, Vec<DVec3>> = BTreeMap::new();
    if let Some(o) = v["points"].as_object() { for (k, arr) in o {
        let p: Vec<DVec3> = arr.as_array().map(|a| a.iter().filter_map(|x| { let c = x.as_array()?; Some(DVec3::new(c.first()?.as_f64()?, c.get(1)?.as_f64()?, c.get(2)?.as_f64()?)) }).collect()).unwrap_or_default();
        if p.len() != n { return Err(format!("reference point '{k}' has {} samples, expected {n}", p.len())); }
        pts.insert(k.clone(), p);
    } }
    let mut g: BTreeMap<String, Vec<DQuat>> = BTreeMap::new();
    let mut notes = vec![];
    let given: Vec<String> = v["rotations"].as_object().map(|o| o.keys().cloned().collect()).unwrap_or_default();
    let frame = |x: DVec3, up: DVec3| -> Option<DQuat> {
        let x = x.normalize_or_zero();
        let z = (up - x * up.dot(x)).normalize_or_zero();
        if x.length() < 0.5 || z.length() < 0.5 { return None; }
        Some(DQuat::from_mat3(&glam::DMat3::from_cols(x, z.cross(x), z)).normalize())
    };
    let has = |k: &str| pts.contains_key(k);
    let series = |f: &dyn Fn(usize) -> Option<DQuat>| -> Option<Vec<DQuat>> { (0..n).map(f).collect() };
    let up_of = |keys: &[&str]| -> Option<String> { keys.iter().find(|k| has(k)).map(|k| k.to_string()) };
    if has("hips") && has("upper_leg.L") && has("upper_leg.R") {
        if let Some(up) = up_of(&["spine", "chest", "neck", "head"]) {
            if let Some(s) = series(&|i| frame(pts["upper_leg.L"][i] - pts["upper_leg.R"][i], pts[&up][i] - pts["hips"][i])) { g.insert("hips".into(), s); }
        }
    }
    if has("upper_arm.L") && has("upper_arm.R") {
        let lo = up_of(&["chest", "spine", "hips"]); let hi = up_of(&["neck", "head"]);
        if let (Some(lo), Some(hi)) = (lo, hi) {
            if let Some(s) = series(&|i| frame(pts["upper_arm.L"][i] - pts["upper_arm.R"][i], pts[&hi][i] - pts[&lo][i])) {
                if let Some(h) = g.get("hips") { g.insert("spine".into(), (0..n).map(|i| h[i].slerp(s[i], 0.5)).collect()); }
                g.insert("chest".into(), s.clone()); g.insert("upper_chest".into(), s);
            }
        }
    }
    // neck and head: the chest frame, re-aimed along neck->head (and head->head_top when given)
    if let (Some(c), true, true) = (g.get("chest").cloned(), has("neck"), has("head")) {
        let aim = |i: usize, a: &str, b: &str| -> DQuat { let d = (pts[b][i] - pts[a][i]).normalize_or_zero(); let cur = c[i] * DVec3::Z; if d.length() < 0.5 { c[i] } else { (DQuat::from_rotation_arc(cur, d) * c[i]).normalize() } };
        let neck: Vec<DQuat> = (0..n).map(|i| aim(i, "neck", "head")).collect();
        g.insert("head".into(), if has("head_top") { (0..n).map(|i| aim(i, "head", "head_top")).collect() } else { if !given.iter().any(|k| k == "head") { notes.push("no head_top point: the head follows the neck direction".to_string()); } neck.clone() });
        g.insert("neck".into(), neck);
    }
    for sfx in [".L", ".R"] {
        let sx = if sfx == ".L" { 1.0 } else { -1.0 };
        for (b, child, t) in [("upper_arm", "lower_arm", DVec3::X * sx), ("lower_arm", "hand", DVec3::X * sx), ("upper_leg", "lower_leg", -DVec3::Z), ("lower_leg", "foot", -DVec3::Z)] {
            let (kb, kc) = (format!("{b}{sfx}"), format!("{child}{sfx}"));
            if !(has(&kb) && has(&kc)) { continue; }
            let s: Vec<DQuat> = (0..n).map(|i| { let d = (pts[&kc][i] - pts[&kb][i]).normalize_or_zero(); if d.length() < 0.5 { DQuat::IDENTITY } else { DQuat::from_rotation_arc(t, d) } }).collect();
            if b == "lower_arm" { g.insert(format!("hand{sfx}"), s.clone()); }
            g.insert(kb, s);
        }
    }
    let mut foot_dir = BTreeMap::new();
    for sfx in [".L", ".R"] { let (f, t) = (format!("foot{sfx}"), format!("toe_tip{sfx}")); if has(&f) && has(&t) { foot_dir.insert(f.clone(), (0..n).map(|i| (pts[&t][i] - pts[&f][i]).normalize_or_zero()).collect()); } }
    if g.keys().any(|k| (k.contains("_arm") || k.contains("_leg")) && !given.contains(k)) { notes.push("limb twist is not recoverable from points; limbs use the shortest rotation from the T-pose".into()); }
    // explicit rotations win
    if let Some(o) = v["rotations"].as_object() { for (k, arr) in o {
        let q: Vec<DQuat> = arr.as_array().map(|a| a.iter().filter_map(|x| { let c = x.as_array()?; Some(DQuat::from_xyzw(c.get(1)?.as_f64()?, c.get(2)?.as_f64()?, c.get(3)?.as_f64()?, c.first()?.as_f64()?).normalize()) }).collect()).unwrap_or_default();
        if q.len() != n { return Err(format!("reference rotation '{k}' has {} samples, expected {n}", q.len())); }
        g.insert(k.clone(), q);
    } }
    let hips = pts.get("hips").cloned().unwrap_or(vec![DVec3::ZERO; n]);
    let hip_joint_z: Vec<f64> = if has("upper_leg.L") && has("upper_leg.R") { (0..n).map(|i| (pts["upper_leg.L"][i].z + pts["upper_leg.R"][i].z) * 0.5).collect() } else { hips.iter().map(|p| p.z).collect() };
    let mut leg_len = 0.0;
    if has("upper_leg.L") && has("lower_leg.L") && has("foot.L") {
        let mut ls: Vec<f64> = (0..n).map(|i| (pts["lower_leg.L"][i] - pts["upper_leg.L"][i]).length() + (pts["foot.L"][i] - pts["lower_leg.L"][i]).length()).collect();
        ls.sort_by(|a, b| a.partial_cmp(b).unwrap()); leg_len = ls[n / 2];
    }
    let contacts = v["contacts"].as_array().map(|a| a.iter().filter_map(|c| Some((c["effector"].as_str()?.to_string(), c["start"].as_u64()? as usize, c["end"].as_u64()? as usize))).collect()).unwrap_or_default();
    if g.is_empty() { return Err("reference has no usable points or rotations".into()); }
    Ok(RefData { fps, n, g, foot_dir, hips, hip_joint_z, leg_len, contacts, notes })
}

struct LayerC { data: std::rc::Rc<RefData>, t0: f64, t1: f64, from: f64, speed: f64, gain: f64, scale: f64 }

#[derive(Clone)]
enum Goal { Pin { rest: bool }, Step { off: DVec3, lift: f64, peak: Option<f64> }, Reach { anchor: Option<usize>, off: DVec3 }, Slide }
#[derive(Clone)]
struct Interval { t0: f64, t1: f64, goal: Goal, blend: f64, p0: DVec3, p1: DVec3, joined_prev: bool, joined_next: bool }
impl Interval {
    fn new(t0: f64, t1: f64, goal: Goal, blend: f64) -> Interval { Interval { t0, t1, goal, blend, p0: DVec3::ZERO, p1: DVec3::ZERO, joined_prev: false, joined_next: false } }
    /// Where a pinned or stepping effector should be at time t.
    fn at(&self, t: f64) -> DVec3 {
        match &self.goal {
            Goal::Step { lift, peak, .. } => {
                let u = ((t - self.t0) / (self.t1 - self.t0)).clamp(0.0, 1.0);
                let e = u * u * (3.0 - 2.0 * u);
                let h = match peak {
                    // symmetric arc
                    None => (std::f64::consts::PI * u).sin(),
                    // rise easing out to the top at `p`, then fall like a dropped weight (fastest at the floor)
                    Some(p) => if u <= *p { (std::f64::consts::FRAC_PI_2 * u / p).sin() } else { let v = (u - p) / (1.0 - p); 1.0 - v * v },
                };
                self.p0.lerp(self.p1, e) + DVec3::Z * *lift * h
            }
            _ => self.p0,
        }
    }
}
#[derive(Clone)]
enum EffKind { TwoBone { upper: usize, lower: usize, end: usize, foot: bool }, Chain { bones: Vec<usize>, ground: bool } }
struct Effector { name: String, kind: EffKind, intervals: Vec<Interval> }

/// FABRIK on a chain of joints. `pts` are the FK joint positions, root first, with the point to
/// place (tip, or the last bone's base) as the final entry. Starts from the FK pose every frame,
/// so the answer moves smoothly with the target and returns to the authored shape when the target
/// is where FK already put it. Returns the world rotation to apply on top of each bone's FK
/// orientation, and the distance left to the target.
fn fabrik(orig: &[DVec3], target: DVec3) -> (Vec<DQuat>, f64) {
    let n = orig.len() - 1;
    let lens: Vec<f64> = (0..n).map(|i| (orig[i + 1] - orig[i]).length()).collect();
    let total: f64 = lens.iter().sum();
    let mut p = orig.to_vec();
    let root = orig[0];
    let dist = (target - root).length();
    if dist >= total * 0.9999 {
        let d = (target - root).normalize_or_zero();
        for i in 0..n { p[i + 1] = p[i] + d * lens[i]; }
    } else {
        for round in 0..3 {
            for _ in 0..40 {
                p[n] = target;
                for i in (0..n).rev() { p[i] = p[i + 1] + (p[i] - p[i + 1]).normalize_or_zero() * lens[i]; }
                p[0] = root;
                for i in 0..n { p[i + 1] = p[i] + (p[i + 1] - p[i]).normalize_or_zero() * lens[i]; }
                if (p[n] - target).length() < 1e-6 { break; }
            }
            if (p[n] - target).length() < 1e-4 { break; }
            // a perfectly straight chain cannot fold: nudge the inner joints forward and retry
            for i in 1..n { p[i] += DVec3::new(0.0, -0.02 * total * (round + 1) as f64, 0.0); }
        }
    }
    let m = (0..n).map(|i| {
        let (a, b) = ((orig[i + 1] - orig[i]).normalize_or_zero(), (p[i + 1] - p[i]).normalize_or_zero());
        if a.length() < 0.5 || b.length() < 0.5 { DQuat::IDENTITY } else { DQuat::from_rotation_arc(a, b) }
    }).collect();
    (m, (p[n] - target).length())
}

/// Chain IK that keeps the chain's own shape: every joint bends further (or straightens) in its
/// own plane by the same fraction of the bend it already has in the FK pose, then the whole chain
/// swings to aim at the target. The answer is a continuous function of the target, so a knee or a
/// hock can never jump to the opposite fold between frames (FABRIK can, because it restarts from
/// the FK pose each frame and the fold it lands on depends on how far it has to compress), and no
/// joint ever bends past straight into the other direction. `orig` are the FK joint positions,
/// root first, with the point to place as the last entry. Returns `None` for a chain that is
/// nearly straight in FK (a tail): it has no shape to keep, and FABRIK handles it.
fn shape_ik(orig: &[DVec3], target: DVec3) -> Option<(Vec<DQuat>, f64)> {
    let n = orig.len() - 1;
    if n < 2 { return None; }
    let segs: Vec<DVec3> = (0..n).map(|i| orig[i + 1] - orig[i]).collect();
    if segs.iter().any(|v| v.length() < 1e-9) { return None; }
    // bend at each interior joint j (between segment j-1 and j): axis and angle in the FK pose
    let mut bends = vec![(DVec3::X, 0.0f64); n];
    let mut most = 0.0f64;
    for j in 1..n {
        let ax = segs[j - 1].cross(segs[j]);
        let ang = segs[j - 1].angle_between(segs[j]);
        if ax.length() > 1e-12 && ang > 1e-6 { bends[j] = (ax.normalize(), ang); most = most.max(ang); }
    }
    if bends.iter().map(|b| b.1).sum::<f64>() < 2f64.to_radians() { return None; }
    let root = orig[0];
    let d = (target - root).length();
    // s = -1 is straight, 0 is the FK pose; folding stops before any joint passes 165 degrees
    let s_max = (165f64.to_radians() / most - 1.0).max(0.0);
    let shape = |s: f64| -> (Vec<DQuat>, DVec3) {
        let mut c = DQuat::IDENTITY;
        let mut p = root;
        let mut rots = Vec::with_capacity(n);
        for i in 0..n {
            if i > 0 && bends[i].1 > 0.0 { c = (c * DQuat::from_axis_angle(bends[i].0, bends[i].1 * s)).normalize(); }
            rots.push(c);
            p += c * segs[i];
        }
        (rots, p)
    };
    let err = |s: f64| (shape(s).1 - root).length() - d;
    // the root of err(s) closest to s = 0, so the chain moves as little as it can from the FK shape
    let steps = 96;
    let grid: Vec<f64> = (0..=steps).map(|k| -1.0 + (s_max + 1.0) * k as f64 / steps as f64).collect();
    let vals: Vec<f64> = grid.iter().map(|&s| err(s)).collect();
    let mut best: Option<(f64, f64, f64)> = None; // (distance from 0, lo, hi)
    for k in 0..steps {
        if vals[k] == 0.0 || vals[k].signum() != vals[k + 1].signum() {
            let dist = if grid[k] <= 0.0 && grid[k + 1] >= 0.0 { 0.0 } else { grid[k].abs().min(grid[k + 1].abs()) };
            if best.map_or(true, |b| dist < b.0) { best = Some((dist, grid[k], grid[k + 1])); }
        }
    }
    let s = match best {
        Some((_, mut lo, mut hi)) => {
            let flo = err(lo);
            for _ in 0..60 { let mid = 0.5 * (lo + hi); if (err(mid) > 0.0) == (flo > 0.0) { lo = mid } else { hi = mid } }
            0.5 * (lo + hi)
        }
        // out of reach (or closer than the chain can fold): take the nearest it gets
        None => grid.iter().zip(&vals).min_by(|a, b| a.1.abs().partial_cmp(&b.1.abs()).unwrap()).map(|x| *x.0).unwrap_or(0.0),
    };
    let (rots, end) = shape(s);
    let (u, v) = ((end - root).normalize_or_zero(), (target - root).normalize_or_zero());
    let swing = if u.length() < 0.5 || v.length() < 0.5 { DQuat::IDENTITY } else { DQuat::from_rotation_arc(u, v) };
    let m: Vec<DQuat> = rots.iter().map(|r| (swing * *r).normalize()).collect();
    Some((m, (root + swing * (end - root) - target).length()))
}

pub struct Frame {
    pub w: Vec<DQuat>,      // world delta per rig bone
    pub heads: Vec<DVec3>,  // posed head per rig bone
    pub root_off: DVec3,
    pub ik: Vec<(String, f64, f64)>, // effector, weight, unreachable residual (m)
    pub legs: Vec<(String, f64)>,    // planted leg: hip-to-ankle distance as a share of its rest length
}

pub struct ContactOut { pub effector: String, pub bone: String, pub start: usize, pub end: usize }

pub struct Compiled {
    pub name: String,
    pub fps: f64,
    pub frames: Vec<Frame>,
    pub chans: BTreeMap<ChanId, Vec<f64>>,
    pub contacts: Vec<ContactOut>,
    pub markers: Vec<(usize, String)>,
    pub warnings: Vec<String>,
    /// One-line physics summary when the script asked for `physics`.
    pub physics: Option<String>,
    /// Named phases (name, first frame, last frame, gravity for flight).
    pub phases: Vec<(String, usize, usize, f64)>,
    /// Limb states in the script: (limb index, state, first frame, last frame).
    pub limb_states: Vec<(usize, String, usize, usize)>,
}

/// A limb state, resolved for one limb.
struct LState { limb: usize, t0: f64, t1: f64, tin: f64, tout: f64, vals: BTreeMap<ChanId, f64>, alt: Option<(BTreeMap<ChanId, f64>, f64)>, drive: crate::limbs::Drive, ease: String }
impl LState {
    fn target(&self, c: &ChanId, t: f64) -> Option<f64> {
        let v = *self.vals.get(c)?;
        Some(match &self.alt { Some((a, f)) => { let x = 0.5 - 0.5 * (std::f64::consts::TAU * f * (t - self.t0)).cos(); v + (a.get(c).copied().unwrap_or(v) - v) * x } None => v })
    }
    /// 0..1: how much of the state is in force at t (ramps in from t0, out after t1)
    fn env(&self, t: f64) -> f64 {
        if t < self.t0 - 1e-9 { return 0.0; }
        if t <= self.t1 + 1e-9 { return ease(&self.ease, (t - self.t0) / self.tin); }
        1.0 - ease("inout", (t - self.t1) / self.tout)
    }
}

fn two_bone(s: DVec3, e: DVec3, h: DVec3, target: DVec3, hint: DVec3) -> (DQuat, DQuat, f64) {
    let (l1, l2) = ((e - s).length(), (h - e).length());
    let raw = (target - s).length();
    let maxr = (l1 + l2) * 0.9995;
    let d = raw.clamp((l1 - l2).abs() + 1e-6, maxr);
    let resid = (raw - (l1 + l2)).max(0.0);
    let dir = (target - s).normalize_or_zero();
    if dir.length() < 0.5 || l1 < 1e-9 || l2 < 1e-9 { return (DQuat::IDENTITY, DQuat::IDENTITY, resid); }
    let cos_a = ((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)).clamp(-1.0, 1.0);
    let sin_a = (1.0 - cos_a * cos_a).sqrt();
    // Bend plane: keep the one authored in FK if the limb is visibly bent there, else use the hint
    // (knees forward, elbows back). Measured against the limb's own root-to-end line, so a nearly
    // straight limb never picks an arbitrary direction.
    let line = (h - s).normalize_or_zero();
    let fk_pole = (e - s) - line * (e - s).dot(line);
    let mut pole = if fk_pole.length() > 0.08 * l1 { fk_pole } else { hint };
    pole = pole - dir * pole.dot(dir);
    if pole.length() < 1e-6 { pole = hint - dir * hint.dot(dir); }
    let pole = pole.normalize_or_zero();
    let e_new = s + dir * (l1 * cos_a) + pole * (l1 * sin_a);
    let h_new = s + dir * d;
    let a = DQuat::from_rotation_arc((e - s).normalize(), (e_new - s).normalize());
    let b = DQuat::from_rotation_arc((a * (h - e)).normalize(), (h_new - e_new).normalize());
    (a, b, resid)
}

fn yaw_only(q: DQuat) -> DQuat { let t = DQuat::from_xyzw(0.0, 0.0, q.z, q.w); if t.length() < 1e-9 { DQuat::IDENTITY } else { t.normalize() } }

impl Solver {
    /// What kind of effector a name is: Ok(None) when the rig does not have it.
    fn eff_kind(&self, eff: &str) -> Result<Option<EffKind>, String> {
        if let Some(cn) = eff.strip_prefix("chain:") {
            let Some(bones) = self.chains.get(cn) else { return Ok(None) };
            let last = self.driven[*bones.last().unwrap()].bone;
            let ground = self.rig.bones[last].tail.z.min(self.rig.bones[last].head.z) - self.rig.ground_z < 0.06 * self.rig.height;
            return Ok(Some(EffKind::Chain { bones: bones.clone(), ground }));
        }
        let (base, sfx) = eff.split_at(eff.len().saturating_sub(2));
        let chain = match base { "foot" => Some(("upper_leg", "lower_leg", true)), "hand" => Some(("upper_arm", "lower_arm", false)), _ => None };
        let Some((u, l, foot)) = chain.filter(|_| sfx == ".L" || sfx == ".R") else { return Err(format!("effector '{eff}' must be foot.L foot.R hand.L hand.R or chain:NAME")) };
        let get = |n: &str| self.canon.get(&format!("{n}{sfx}")).copied();
        let (Some(upper), Some(lower), Some(end)) = (get(u), get(l), get(base)) else { return Ok(None) };
        Ok(Some(EffKind::TwoBone { upper, lower, end, foot }))
    }
    fn eff_end_bone(&self, k: &EffKind) -> usize { match k { EffKind::TwoBone { end, .. } => self.driven[*end].bone, EffKind::Chain { bones, .. } => self.driven[*bones.last().unwrap()].bone } }

    pub fn fk(&self, wd: &[DQuat], root_off: DVec3) -> (Vec<DQuat>, Vec<DVec3>) {
        let n = self.rig.bones.len();
        let hips = self.root_bone;
        let mut w = vec![DQuat::IDENTITY; n];
        let mut heads = vec![DVec3::ZERO; n];
        for i in 0..n {
            let b = &self.rig.bones[i];
            let (pw, ph, prh) = match b.parent { Some(p) => (w[p], heads[p], self.rig.bones[p].head), None => (DQuat::IDENTITY, DVec3::ZERO, DVec3::ZERO) };
            w[i] = match self.of_bone[i] { Some(d) => wd[d], None => pw };
            heads[i] = ph + pw * (b.head - prh);
            if Some(i) == hips { heads[i] += root_off; }
        }
        (w, heads)
    }
    pub fn tail(&self, f: &Frame, b: usize) -> DVec3 { f.heads[b] + f.w[b] * (self.rig.bones[b].tail - self.rig.bones[b].head) }

    pub fn compile(&self, stmts: &[Stmt]) -> Result<Compiled, String> { self.compile_with(stmts, None) }

    /// `shift`: extra body offset per frame, from a `balance` pass.
    fn compile_with(&self, stmts: &[Stmt], shift: Option<&[DVec3]>) -> Result<Compiled, String> {
        let mut warnings = self.warnings.clone();
        let Some(Stmt::Clip { name, fps, len, base }) = stmts.first() else { return Err("the first statement must be 'clip NAME fps N len T'".into()); };
        let fps = *fps;
        let total = len.secs(fps);
        if !(total > 0.0 && total <= 600.0) { return Err("clip len must be between 0 and 600 seconds".into()); }
        let nframes = (total * fps).round() as usize + 1;
        let secs = |t: &Time| t.secs(fps);
        // poses
        let mut poses: BTreeMap<String, (BTreeMap<ChanId, f64>, bool)> = BTreeMap::new();
        for b in ["stand", "tpose"] {
            let a: Vec<Assign> = canon::builtin_pose(b).unwrap().into_iter().map(|(s, d, v)| Assign { sel: s.into(), vals: vec![(d.into(), Len { v, meters: false })] }).collect();
            let mut sink = vec![];
            poses.insert(b.into(), (self.assigns(&a, &mut sink)?, true));
        }
        let base_vals = poses.get(base.as_str()).ok_or(format!("unknown base pose '{base}' (stand, tpose)"))?.0.clone();
        let basev = |c: &ChanId| base_vals.get(c).copied().unwrap_or(0.0);
        let mut chans: BTreeMap<ChanId, Chan> = BTreeMap::new();
        struct PendingAt { t: f64, vals: BTreeMap<ChanId, f64>, full: bool, ease: String, overshoot: f64, settle: f64, only: Option<BTreeSet<usize>> }
        let mut ats: Vec<PendingAt> = vec![];
        let mut effs: Vec<Effector> = vec![];
        let mut refs: BTreeMap<String, std::rc::Rc<RefData>> = BTreeMap::new();
        let mut layers: Vec<LayerC> = vec![];
        let mut pending_contacts: Vec<(String, f64, f64)> = vec![];
        let mut contacts = vec![];
        let mut markers = vec![];
        let frame_of = |t: f64| ((t * fps).round().max(0.0) as usize).min(nframes - 1);
        // recipes become ordinary statements; errors in them point at the recipe's number
        let mut all: Vec<(usize, Stmt)> = vec![];
        for (i, st) in stmts.iter().enumerate() {
            if matches!(st, Stmt::Recipe { .. }) {
                let text = crate::recipes::expand(self, st, total, fps).map_err(|e| format!("#{}: {e}", i + 1))?;
                for l in &text { if let Some(n) = l.strip_prefix("# note: ") { warnings.push(format!("#{}: {n}", i + 1)); } }
                let parsed = crate::lang::parse(&text.join("\n")).map_err(|e| format!("#{}: recipe expanded to text that does not parse ({e}); please report", i + 1))?;
                all.extend(parsed.into_iter().map(|p| (i, p.0)));
            } else { all.push((i, st.clone())); }
        }
        let mut lstates: Vec<LState> = vec![];
        let mut limb_states_out: Vec<(usize, String, usize, usize)> = vec![];
        let mut moves: Vec<(f64, f64, DVec3, String)> = vec![];
        let mut phases: Vec<(String, f64, f64, f64)> = vec![];
        let mut balances: Vec<(f64, f64, f64)> = vec![];
        let mut stagger = DEFAULT_STAGGER;
        for (si, st) in all.iter().skip(1) {
            let si = *si;
            let ctx = |e: String| format!("#{}: {e}", si + 1);
            match st {
                Stmt::Clip { .. } => return Err(ctx("only one 'clip' statement is allowed, and it must be first".into())),
                Stmt::Pose { name, parent, assigns } => {
                    let (mut vals, full) = match parent { Some(p) => poses.get(p).cloned().ok_or(ctx(format!("pose '{name}' extends unknown pose '{p}'")))?, None => (BTreeMap::new(), false) };
                    vals.extend(self.assigns(assigns, &mut warnings).map_err(ctx)?);
                    poses.insert(name.clone(), (vals, full));
                }
                Stmt::At { t, pose, ease, overshoot, settle, only } => {
                    let (vals, full) = match pose {
                        PoseRef::Name(n) => poses.get(n).cloned().ok_or(ctx(format!("unknown pose '{n}' (defined: {})", poses.keys().cloned().collect::<Vec<_>>().join(" "))))?,
                        PoseRef::Inline(a) => (self.assigns(a, &mut warnings).map_err(ctx)?, false),
                    };
                    let only = match only { None => None, Some(sels) => { let mut set = BTreeSet::new(); for s in sels { set.extend(self.resolve(s, &mut warnings).map_err(ctx)?.0.into_iter().map(|x| x.0)); } Some(set) } };
                    let t = secs(t);
                    if t < 0.0 || t > total + 1e-9 { warnings.push(format!("#{}: key at {t:.2}s is outside the clip (0..{total:.2}s)", si + 1)); }
                    ats.push(PendingAt { t, vals, full, ease: ease.clone(), overshoot: *overshoot, settle: settle.map_or(0.3, |s| s.secs(fps)).max(0.02), only });
                }
                Stmt::Contact { eff, t0, t1, .. } | Stmt::Step { eff, t0, t1, .. } | Stmt::Reach { eff, t0, t1, .. } => {
                    let Some(kind) = self.eff_kind(eff).map_err(ctx)? else { warnings.push(format!("#{}: {eff} is not on this rig; ignored", si + 1)); continue };
                    let end_bone = self.eff_end_bone(&kind);
                    let (t0, t1) = (secs(t0).max(0.0), secs(t1).min(total));
                    if t1 <= t0 { return Err(ctx("time range is empty".into())); }
                    let iv = match st {
                        Stmt::Reach { anchor, off, blend, .. } => {
                            let a = match anchor { None => None, Some(a) => match self.canon.get(a).map(|&d| self.driven[d].bone).or(a.strip_prefix("bone:").and_then(|n| self.rig.find(n))) { Some(b) => Some(b), None => return Err(ctx(format!("reach anchor '{a}' is not a mapped canonical bone or bone:NAME"))) } };
                            let m = |l: &Len| if l.meters { l.v } else { l.v * self.rig.height };
                            // offsets are given as (left, forward, up)
                            Interval::new(t0, t1, Goal::Reach { anchor: a, off: DVec3::new(m(&off[0]), -m(&off[1]), m(&off[2])) }, blend.map_or(0.15, |b| b.secs(fps)))
                        }
                        Stmt::Step { by, lift, peak, .. } => {
                            let m = |l: &Len| if l.meters { l.v } else { l.v * self.rig.height };
                            Interval::new(t0, t1, Goal::Step { off: DVec3::new(m(&by[0]), -m(&by[1]), 0.0), lift: m(lift), peak: *peak }, 0.1)
                        }
                        Stmt::Contact { rest, .. } => { contacts.push(ContactOut { effector: eff.clone(), bone: self.rig.bones[end_bone].name.clone(), start: frame_of(t0), end: frame_of(t1) }); Interval::new(t0, t1, Goal::Pin { rest: *rest }, 0.1) }
                        _ => unreachable!(),
                    };
                    match effs.iter_mut().find(|e| e.name == *eff) { Some(e) => e.intervals.push(iv), None => effs.push(Effector { name: eff.clone(), kind, intervals: vec![iv] }) }
                }
                Stmt::Lag { sels, t, step } => {
                    let mut set: Vec<usize> = vec![];
                    for s in sels { set.extend(self.resolve(s, &mut warnings).map_err(ctx)?.0.into_iter().map(|x| x.0).filter(|&d| d != ROOT)); }
                    for &d in &set {
                        let mut depth = 1.0;
                        if *step { let mut p = self.driven[d].parent; while let Some(pp) = p { if set.contains(&pp) { depth += 1.0; } p = self.driven[pp].parent; } }
                        for k in 0..self.driven[d].axes.len() { let ch = chans.entry((d, k)).or_default(); ch.lag = secs(t) * depth; ch.lag_set = true; }
                    }
                }
                Stmt::Spring { sels, f, z } => {
                    for s in sels { for (d, _) in self.resolve(s, &mut warnings).map_err(ctx)?.0 {
                        let nd = if d == ROOT { 3 } else { self.driven[d].axes.len() };
                        for k in 0..nd { chans.entry((d, k)).or_default().spring = Some((*f, *z)); }
                    } }
                }
                Stmt::Shake { sels, dof, amp, freq, t0, t1, seed } => {
                    let mut hit = false;
                    for s in sels { for (d, _) in self.resolve(s, &mut warnings).map_err(ctx)?.0 { if let Some(k) = self.dof_index(d, dof) {
                        hit = true;
                        let amp = if d == ROOT { amp * self.rig.height } else { *amp };
                        chans.entry((d, k)).or_default().shake.push((amp, *freq, secs(t0), secs(t1).min(total), seed.wrapping_add(d as u64 * 31 + k as u64)));
                    } } }
                    if !hit { warnings.push(format!("#{}: shake matched no '{dof}' channel", si + 1)); }
                }
                Stmt::Osc { sels, dof, amp, freq, phase, t0, t1 } => {
                    let mut hit = false;
                    for s in sels { for (d, _) in self.resolve(s, &mut warnings).map_err(ctx)?.0 { if let Some(k) = self.dof_index(d, dof) {
                        hit = true;
                        let amp = if d == ROOT { amp * self.rig.height } else { *amp };
                        chans.entry((d, k)).or_default().osc.push((amp, *freq, *phase, secs(t0), secs(t1).min(total)));
                    } } }
                    if !hit { warnings.push(format!("#{}: osc matched no '{dof}' channel", si + 1)); }
                }
                Stmt::Curve { sels, dof, amp, t0, t1, rise, rise_ease, fall, fall_ease, hold } => {
                    let (a, b) = (secs(t0), secs(t1));
                    if !(b > a) { return Err(ctx("curve needs a time range that moves forward, e.g. 0.4s..1.2s".into())); }
                    let span = b - a;
                    let mut r = rise.map(|x| secs(&x));
                    let mut fl = if *hold { Some(0.0) } else { fall.map(|x| secs(&x)) };
                    if r.map_or(false, |x| x <= 0.0) || (!*hold && fl.map_or(false, |x| x <= 0.0)) { return Err(ctx("curve rise and fall must be longer than 0".into())); }
                    match (r, fl) { (None, None) => { r = Some(span / 2.0); fl = Some(span / 2.0); } (None, Some(f)) => r = Some((span - f).max(span * 0.1)), (Some(x), None) => fl = Some((span - x).max(span * 0.1)), _ => {} }
                    let (mut r, mut fl) = (r.unwrap(), fl.unwrap());
                    if *hold { r = r.min(span); } else if r + fl > span + 1e-9 {
                        warnings.push(format!("#{}: curve rise + fall ({:.2}s) is longer than its range ({span:.2}s); both shortened to fit", si + 1, r + fl));
                        let k = span / (r + fl); r *= k; fl *= k;
                    }
                    let mut hit = false;
                    for s in sels { let (targets, group) = self.resolve(s, &mut warnings).map_err(ctx)?; for (d, wt) in targets { if let Some(k) = self.dof_index(d, dof) {
                        hit = true;
                        // a group selector (torso, fingers) shares the amount like a pose assignment does
                        let v = if d == ROOT { let v = if amp.meters { amp.v } else { amp.v * self.rig.height }; if dof == "drop" { -v } else { v } }
                            else if amp.meters { return Err(ctx(format!("'{s} {dof}' is an angle in degrees; 'm' is only for root"))); }
                            else { amp.v * wt * if group { finger_weight(self.driven[d].kind, dof) } else { 1.0 } };
                        chans.entry((d, k)).or_default().curves.push(CurveC { amp: v, t0: a, t1: b, rise: r, rise_ease: rise_ease.clone(), fall: fl.max(1e-6), fall_ease: fall_ease.clone(), hold: *hold });
                    } } }
                    if !hit { return Err(ctx(format!("curve matched no '{dof}' value on {}", sels.join(",")))); }
                }
                Stmt::Stagger { t } => { stagger = secs(t); if !(0.0..=0.2).contains(&stagger) { return Err(ctx("stagger is per level of the skeleton, between 0s and 0.2s".into())); } }
                Stmt::Wave { sel, dof, amp, freq, phase, t0, t1 } => {
                    let (targets, _) = self.resolve(sel, &mut warnings).map_err(ctx)?;
                    for (i, (d, _)) in targets.iter().enumerate() { if let Some(k) = self.dof_index(*d, dof) {
                        chans.entry((*d, k)).or_default().osc.push((*amp, *freq, -phase * i as f64, secs(t0), secs(t1).min(total)));
                    } else { return Err(ctx(format!("'{sel}' has no value '{dof}'"))); } }
                }
                Stmt::Mark { t, name } => markers.push((frame_of(secs(t)), name.clone())),
                Stmt::Recipe { .. } => {}
                Stmt::Balance { t0, t1, margin } => {
                    let (a, b) = (secs(t0).max(0.0), secs(t1).min(total));
                    if b <= a { return Err(ctx("time range is empty".into())); }
                    balances.push((a, b, if margin.meters { margin.v } else { margin.v * self.rig.height }));
                }
                Stmt::Move { t0, t1, by, ease: e } => {
                    let (a, b) = (secs(t0), secs(t1));
                    if b <= a { return Err(ctx("time range is empty".into())); }
                    let m = |l: &Len| if l.meters { l.v } else { l.v * self.rig.height };
                    moves.push((a, b, DVec3::new(m(&by[0]), -m(&by[1]), m(&by[2])), e.clone()));
                }
                Stmt::Phase { name, t0, t1, g } => {
                    let (a, b) = (secs(t0).max(0.0), secs(t1).min(total));
                    if b <= a { return Err(ctx("time range is empty".into())); }
                    markers.push((frame_of(a), name.clone()));
                    phases.push((name.clone(), a, b, *g));
                }
                Stmt::Limb { sels, state, t0, t1, opts } => {
                    use crate::limbs::{Alt, Contact, Drive};
                    let pre = crate::limbs::preset(state).ok_or(ctx(format!("unknown limb state '{state}'")))?;
                    let (a, b) = (secs(t0).max(0.0), secs(t1).min(total));
                    if b <= a { return Err(ctx("time range is empty".into())); }
                    let mut ids: Vec<usize> = vec![];
                    for sel in sels {
                        let v = crate::limbs::select(&self.limbs, sel).map_err(ctx)?;
                        if v.is_empty() { warnings.push(format!("#{}: '{sel}' matches no limb on this rig; ignored", si + 1)); }
                        for x in v { if !ids.contains(&x) { ids.push(x); } }
                    }
                    let fold = opts.fold.or(pre.fold);
                    let aim = opts.aim.map(DVec3::from_array).or(pre.aim);
                    let curl = opts.curl.unwrap_or(pre.curl);
                    let drive = match opts.drive.as_deref() { Some("braced") => Drive::Braced, Some("limp") => Drive::Limp, Some(_) => Drive::Active, None => pre.drive };
                    let alt = if let Some(x) = opts.alt_aim { Some(Alt::Aim(DVec3::from_array(x))) } else if let Some(n) = &opts.alt { Some(if n == "mirror" { Alt::Mirror } else { Alt::State(n.clone()) }) } else { pre.alt.clone() };
                    let freq = opts.freq.unwrap_or(if pre.freq > 0.0 { pre.freq } else { 2.0 });
                    let tin = opts.tin.map_or(0.12f64.min((b - a) * 0.5), |x| secs(&x)).max(0.5 / fps);
                    let tout = opts.tout.map_or(0.15, |x| secs(&x)).max(0.5 / fps);
                    let ease_name = opts.ease.clone().unwrap_or(pre.ease.to_string());
                    if state == "free" && fold.is_none() && aim.is_none() { warnings.push(format!("#{}: limb free with no fold or aim changes nothing", si + 1)); }
                    for li in ids {
                        let l = &self.limbs[li];
                        let mut solve = |f: Option<f64>, am: Option<DVec3>, cu: bool| -> BTreeMap<ChanId, f64> {
                            if f.is_none() && am.is_none() { return BTreeMap::new(); }
                            let (v, notes) = crate::limbs::solve(self, l, f.unwrap_or(0.9), am, cu);
                            for n in notes { warnings.push(format!("#{}: {n}", si + 1)); }
                            v
                        };
                        let vals = solve(fold, aim, curl);
                        let altv = match &alt {
                            None => None,
                            Some(Alt::Aim(x)) => Some(solve(fold, Some(*x), curl)),
                            Some(Alt::Mirror) => aim.map(|x| solve(fold, Some(DVec3::new(-x.x, x.y, x.z)), curl)),
                            Some(Alt::State(n)) => crate::limbs::preset(n).map(|p| solve(p.fold, p.aim, p.curl)),
                        };
                        if pre.contact != Contact::None {
                            let Some(kind) = self.eff_kind(&l.name).map_err(ctx)? else { continue };
                            let end_bone = self.eff_end_bone(&kind);
                            let goal = match pre.contact { Contact::Sliding => Goal::Slide, Contact::Gripping => Goal::Pin { rest: false }, _ => Goal::Pin { rest: opts.rest } };
                            if pre.contact != Contact::Sliding { contacts.push(ContactOut { effector: l.name.clone(), bone: self.rig.bones[end_bone].name.clone(), start: frame_of(a), end: frame_of(b) }); }
                            let iv = Interval::new(a, b, goal, 0.1);
                            match effs.iter_mut().find(|e| e.name == l.name) { Some(e) => e.intervals.push(iv), None => effs.push(Effector { name: l.name.clone(), kind, intervals: vec![iv] }) }
                        }
                        limb_states_out.push((li, state.clone(), frame_of(a), frame_of(b)));
                        lstates.push(LState { limb: li, t0: a, t1: b, tin, tout, vals, alt: altv.map(|v| (v, freq)), drive, ease: ease_name.clone() });
                    }
                }
                Stmt::Physics { .. } => {}
                Stmt::Ref { name, path } => {
                    let d = load_ref(&self.ref_dir.join(path)).map_err(ctx)?;
                    for n in &d.notes { warnings.push(format!("ref {name}: {n}")); }
                    refs.insert(name.clone(), std::rc::Rc::new(d));
                }
                Stmt::Layer { name, t0, t1, from, speed, gain, contacts: use_contacts } => {
                    let d = refs.get(name).cloned().ok_or(ctx(format!("unknown reference '{name}' (declare it with: ref {name} from \"file.json\")")))?;
                    let (t0, t1) = (secs(t0).max(0.0), secs(t1).min(total));
                    if t1 <= t0 { return Err(ctx("time range is empty".into())); }
                    let rig_leg = match (self.canon.get("upper_leg.L"), self.canon.get("lower_leg.L"), self.canon.get("foot.L")) {
                        (Some(&a), Some(&b), Some(&c)) => { let h = |d: usize| self.rig.bones[self.driven[d].bone].head; (h(b) - h(a)).length() + (h(c) - h(b)).length() }
                        _ => 0.0,
                    };
                    let scale = if d.leg_len > 1e-6 && rig_leg > 1e-6 { rig_leg / d.leg_len } else { warnings.push(format!("#{}: cannot scale the reference root motion to this rig (no leg lengths); root motion ignored", si + 1)); 0.0 };
                    let from = from.secs(d.fps);
                    if *use_contacts {
                        for (eff, a, b) in &d.contacts {
                            let (ca, cb) = (t0 + (*a as f64 / d.fps - from) / speed, t0 + (*b as f64 / d.fps - from) / speed);
                            let (ca, cb) = (ca.max(t0), cb.min(t1));
                            if cb - ca < 1.5 / fps { continue; }
                            pending_contacts.push((eff.clone(), ca, cb));
                        }
                        if d.contacts.is_empty() { warnings.push(format!("#{}: reference '{name}' carries no contacts", si + 1)); }
                    }
                    layers.push(LayerC { data: d, t0, t1, from, speed: *speed, gain: *gain, scale });
                }
            }
        }
        for (eff, ca, cb) in pending_contacts {
            let (base, sfx) = eff.split_at(eff.len().saturating_sub(2));
            let chain = match base { "foot" => Some(("upper_leg", "lower_leg", true)), "hand" => Some(("upper_arm", "lower_arm", false)), _ => None };
            let Some((u, l, foot)) = chain else { continue };
            let get = |n: &str| self.canon.get(&format!("{n}{sfx}")).copied();
            let (Some(upper), Some(lower), Some(end)) = (get(u), get(l), get(base)) else { continue };
            contacts.push(ContactOut { effector: eff.clone(), bone: self.rig.bones[self.driven[end].bone].name.clone(), start: frame_of(ca), end: frame_of(cb) });
            let iv = Interval::new(ca, cb, Goal::Pin { rest: false }, 0.07);
            match effs.iter_mut().find(|e| e.name == eff) { Some(e) => e.intervals.push(iv), None => effs.push(Effector { name: eff.clone(), kind: EffKind::TwoBone { upper, lower, end, foot }, intervals: vec![iv] }) }
        }
        // keys: full poses key every touched channel
        let mut touched: BTreeSet<ChanId> = chans.keys().copied().collect();
        for a in &ats { touched.extend(a.vals.keys().copied()); }
        touched.extend(base_vals.keys().copied());
        ats.sort_by(|a, b| a.t.partial_cmp(&b.t).unwrap());
        for a in &ats {
            let mut vals = a.vals.clone();
            if a.full { for c in &touched { vals.entry(*c).or_insert(basev(c)); } }
            for (c, v) in vals {
                if let Some(only) = &a.only { if !only.contains(&c.0) { continue; } }
                chans.entry(c).or_default().keys.push(Key { t: a.t, v, ease: a.ease.clone(), overshoot: a.overshoot, settle: a.settle });
            }
        }
        for c in &touched { chans.entry(*c).or_default(); }
        // stagger: keys reach joints further from the root a little later, so the body does not
        // start and stop every joint on the same frame. An explicit `lag` on a joint wins.
        if stagger > 0.0 {
            for ((d, _), ch) in chans.iter_mut() {
                if *d == ROOT || ch.lag_set || ch.keys.len() < 2 { continue; }
                let mut depth = 0.0; let mut p = self.driven[*d].parent; while let Some(pp) = p { depth += 1.0; p = self.driven[pp].parent; }
                ch.lag = stagger * depth;
            }
        }
        let limb_chans = |li: usize| -> Vec<ChanId> { self.limbs[li].bones.iter().flat_map(|&d| (0..self.driven[d].axes.len()).map(move |k| (d, k))).collect() };
        for st in &lstates { for c in limb_chans(st.limb) { chans.entry(c).or_default(); } }
        // sample channels: `series` with lag, osc and shake, `dry` the bare keys (for braced limbs)
        let mut series: BTreeMap<ChanId, Vec<f64>> = BTreeMap::new();
        let mut dry: BTreeMap<ChanId, Vec<f64>> = BTreeMap::new();
        for (c, ch) in &chans {
            let b = basev(c);
            series.insert(*c, (0..nframes).map(|f| ch.sample(f as f64 / fps, b)).collect());
            if !lstates.is_empty() { dry.insert(*c, (0..nframes).map(|f| ch.keys_at(f as f64 / fps, b)).collect()); }
        }
        // limb states override their limb's joint values. A state follows the one before it on the same
        // limb when they meet (cross-fade over the new state's `in` time); otherwise it blends from the poses.
        if !lstates.is_empty() {
            let mut by_limb: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
            for (i, st) in lstates.iter().enumerate() { by_limb.entry(st.limb).or_default().push(i); }
            for (_, mut ix) in by_limb {
                ix.sort_by(|a, b| lstates[*a].t0.partial_cmp(&lstates[*b].t0).unwrap());
                let ix: Vec<&LState> = ix.into_iter().map(|i| &lstates[i]).collect();
                let joined = |a: &LState, b: &LState| b.t0 <= a.t1 + 2.5 / fps;
                for f in 0..nframes {
                    let t = f as f64 / fps;
                    let Some(i) = ix.iter().rposition(|st| st.t0 <= t + 1e-9) else { continue };
                    let cur = ix[i];
                    let prev = if i > 0 && joined(ix[i - 1], cur) { Some(ix[i - 1]) } else { None };
                    let next_joined = ix.get(i + 1).map_or(false, |n| joined(cur, n));
                    let mut keys: BTreeSet<ChanId> = cur.vals.keys().copied().collect();
                    if let Some(p) = prev { keys.extend(p.vals.keys().copied()); }
                    for c in keys {
                        let (target, w) = if t <= cur.t1 + 1e-9 || next_joined {
                            let e = ease(&cur.ease, (t - cur.t0) / cur.tin);
                            match (prev.and_then(|p| p.target(&c, t)), cur.target(&c, t)) {
                                (Some(pv), Some(cv)) => (pv + (cv - pv) * e, 1.0),
                                (None, Some(cv)) => (cv, e),
                                (Some(pv), None) => (pv, 1.0 - e),
                                (None, None) => continue,
                            }
                        } else {
                            match cur.target(&c, t) { Some(cv) => (cv, cur.env(t)), None => continue }
                        };
                        if w <= 0.0 { continue; }
                        for m in [&mut series, &mut dry] { if let Some(v) = m.get_mut(&c) { v[f] += (target - v[f]) * w; } }
                    }
                }
            }
        }
        for (c, ch) in &chans { if let Some((f, z)) = ch.spring { let v = spring_filter(&series[c], fps, f, z); series.insert(*c, v); } }
        // drives: a braced limb drops lag, spring and noise; a limp one is put through a loose spring
        for st in &lstates {
            if st.drive == crate::limbs::Drive::Active { continue; }
            for c in limb_chans(st.limb) {
                let loose = if st.drive == crate::limbs::Drive::Limp { Some(spring_filter(&series[&c], fps, 1.6, 0.25)) } else { None };
                let v = series.get_mut(&c).unwrap();
                for f in 0..nframes {
                    let w = st.env(f as f64 / fps);
                    if w <= 0.0 { continue; }
                    let to = match &loose { Some(l) => l[f], None => dry[&c][f] };
                    v[f] += (to - v[f]) * w;
                }
            }
        }
        // joint guard: a creature leg's middle joints never go straight or backward (a straight joint has no
        // fold for the shape-keeping IK to scale, and FABRIK could then fold it either way), nor fold past range
        let mut clamped: Vec<(String, usize, f64, usize, usize)> = vec![];
        for l in self.limbs.iter().filter(|l| !l.tip_is_head && matches!(l.kind, crate::limbs::LimbKind::Leg | crate::limbs::LimbKind::Arm)) {
            for j in &l.joints {
                let Some(v) = series.get_mut(&(j.d, j.dof)) else { continue };
                let (lo, hi) = if j.end { (-j.max_ext, j.max_fold + 10.0) } else { (4.0f64.min(j.rest_fold), j.max_fold + 10.0) };
                let (mut nf, mut worst, mut fa, mut fb) = (0, 0.0f64, usize::MAX, 0);
                for (fi, x) in v.iter_mut().enumerate() {
                    let fold = j.rest_fold + j.sign * *x;
                    let c = fold.clamp(lo, hi);
                    if (c - fold).abs() > 1e-6 { nf += 1; worst = worst.max((c - fold).abs()); *x = j.sign * (c - j.rest_fold); fa = fa.min(fi); fb = fb.max(fi); }
                }
                if nf > 0 && worst > 5.0 { match clamped.iter_mut().find(|c| c.0 == l.name) { Some(c) => { c.1 = c.1.max(nf); c.2 = c.2.max(worst); c.3 = c.3.min(fa); c.4 = c.4.max(fb); } None => clamped.push((l.name.clone(), nf, worst, fa, fb)) } }
            }
        }
        for (lab, nf, w, fa, fb) in &clamped { warnings.push(format!("joint guard: kept {lab} from bending backward or past its range on {nf} frames in f{fa}-{fb} (by up to {w:.0} deg)")); }
        // FK pass
        let nd = self.driven.len();
        let val = |d: usize, k: usize, f: usize| series.get(&(d, k)).map_or(0.0, |s| s[f]);
        let mut wfk_all: Vec<Vec<DQuat>> = Vec::with_capacity(nframes);
        let mut fk_all: Vec<(Vec<DQuat>, Vec<DVec3>)> = Vec::with_capacity(nframes);
        let mut roots = Vec::with_capacity(nframes);
        // base-pose local rotations, so authored values act as offsets on top of a reference layer
        let dloc = |d: usize, get: &dyn Fn(usize) -> f64| -> DQuat {
            let mut q = DQuat::IDENTITY;
            for (k, (_, axis)) in self.driven[d].axes.iter().enumerate() { let v = get(k); if v != 0.0 { q = q * DQuat::from_axis_angle(*axis, v.to_radians()); } }
            q
        };
        let dbase: Vec<DQuat> = (0..nd).map(|d| dloc(d, &|k| basev(&(d, k)))).collect();
        let mut gbase = vec![DQuat::IDENTITY; nd];
        for d in 0..nd { gbase[d] = (self.driven[d].parent.map_or(DQuat::IDENTITY, |p| gbase[p]) * dbase[d]).normalize(); }
        let layer_bone: Vec<Option<String>> = self.driven.iter().map(|d| if d.kind == Kind::Chain { None } else { Some(d.label.clone()) }).collect();
        for f in 0..nframes {
            let t = (f as f64 / fps).min(total); // the last frame can land a hair past `len`
            let mut g = vec![DQuat::IDENTITY; nd];
            let mut w = vec![DQuat::IDENTITY; nd];
            let mut root = DVec3::new(val(ROOT, 0, f), -val(ROOT, 1, f), val(ROOT, 2, f));
            // active reference layer, its blend weight and its (fractional) frame
            let active = layers.iter().find(|l| t >= l.t0 - 1e-9 && t <= l.t1 + 1e-9).map(|l| {
                let mut wg: f64 = 1.0;
                if l.t0 > 1e-6 { wg = wg.min((t - l.t0) / 0.15); }
                if l.t1 < total - 1e-6 { wg = wg.min((l.t1 - t) / 0.15); }
                let x = wg.clamp(0.0, 1.0);
                let rf = (((t - l.t0) * l.speed + l.from) * l.data.fps).clamp(0.0, (l.data.n - 1) as f64);
                (l, x * x * (3.0 - 2.0 * x), rf.floor() as usize, rf.fract())
            });
            for d in 0..nd {
                let dr = &self.driven[d];
                let dl = dloc(d, &|k| val(d, k, f));
                let mut q = dr.parent.map_or(DQuat::IDENTITY, |p| g[p]) * dl;
                if let (Some((l, wg, i0, fr)), Some(label)) = (&active, &layer_bone[d]) {
                    let i1 = (*i0 + 1).min(l.data.n - 1);
                    let gr = match l.data.g.get(label) {
                        Some(s) => Some(s[*i0].slerp(s[i1], *fr)),
                        None => l.data.foot_dir.get(label).map(|s| {
                            let dir = s[*i0].lerp(s[i1], *fr).normalize_or_zero();
                            let rest = (dr.n * self.rig.dir(dr.bone)).normalize_or_zero();
                            if dir.length() < 0.5 || rest.length() < 0.5 { gbase[d] } else { DQuat::from_rotation_arc(rest, dir) }
                        }),
                    };
                    if let Some(gr) = gr {
                        let gr = if (l.gain - 1.0).abs() > 1e-9 { gbase[d].slerp(gr, l.gain) } else { gr };
                        q = q.slerp(gr * (dbase[d].inverse() * dl), *wg);
                    }
                }
                g[d] = q.normalize();
                w[d] = (g[d] * dr.n).normalize();
            }
            if let Some((l, wg, i0, fr)) = &active {
                if l.scale > 0.0 {
                    let i1 = (*i0 + 1).min(l.data.n - 1);
                    let start = ((l.from * l.data.fps).round() as usize).min(l.data.n - 1);
                    let h = l.data.hips[*i0].lerp(l.data.hips[i1], *fr);
                    // height is matched at the hip joints, scaled by leg length, so a rig whose hips
                    // bone sits elsewhere in the pelvis still plants its feet
                    let rest_h = match (self.canon.get("upper_leg.L"), self.canon.get("upper_leg.R")) {
                        (Some(&a), Some(&b)) => (self.rig.bones[self.driven[a].bone].head.z + self.rig.bones[self.driven[b].bone].head.z) * 0.5 - self.rig.ground_z,
                        _ => self.root_bone.map_or(0.0, |b| self.rig.bones[b].head.z - self.rig.ground_z),
                    };
                    let hz = l.data.hip_joint_z[*i0] + (l.data.hip_joint_z[i1] - l.data.hip_joint_z[*i0]) * *fr;
                    let off = DVec3::new((h.x - l.data.hips[start].x) * l.scale, (h.y - l.data.hips[start].y) * l.scale, hz * l.scale - rest_h);
                    root += off * *wg;
                }
            }
            for (a, b, by, e) in &moves { root += *by * ease(e, (t - a) / (b - a)); }
            wfk_all.push(w);
            roots.push(root);
        }
        // a flight phase: the centre of mass follows a ballistic arc between where it is at take-off and at
        // landing; the root is moved so that limbs swinging in the air do not drag the body's arc with them
        if phases.iter().any(|p| p.0 == "flight") {
            let wgt = crate::checks::com_weights(self);
            let com = |f: usize, root: DVec3| { let (w, h) = self.fk(&wfk_all[f], root); crate::checks::com_at(self, &h, &w, &wgt) };
            for (name, a, b, g) in &phases {
                if name != "flight" { continue; }
                let (fa, fb) = (frame_of(*a), frame_of(*b));
                if fb <= fa { continue; }
                let (ta, tb) = (fa as f64 / fps, fb as f64 / fps);
                let (c0, c1) = (com(fa, roots[fa]), com(fb, roots[fb]));
                for f in fa + 1..fb {
                    let t = f as f64 / fps;
                    let u = (t - ta) / (tb - ta);
                    let want = c0.lerp(c1, u) + DVec3::Z * (0.5 * g * (t - ta) * (tb - t));
                    let now = com(f, roots[f]);
                    roots[f] += want - now;
                }
            }
        }
        if let Some(sh) = shift { for f in 0..nframes { roots[f] += sh[f]; } }
        for f in 0..nframes { fk_all.push(self.fk(&wfk_all[f], roots[f])); }
        // IK pass
        let hips_rest = self.root_bone.map_or(DVec3::ZERO, |b| self.rig.bones[b].head);
        let origin = DVec3::new(hips_rest.x, hips_rest.y, self.rig.ground_z);
        // Resolve where each pin and step lands, in time order, so a contact that follows a step (or
        // another contact) continues from where that one ended instead of from the FK pose.
        for e in effs.iter_mut() {
            e.intervals.sort_by(|a, b| a.t0.partial_cmp(&b.t0).unwrap());
            let (eb, snap, tip) = match &e.kind {
                EffKind::TwoBone { end, foot, .. } => (self.driven[*end].bone, *foot, false),
                EffKind::Chain { bones, ground } => (self.driven[*bones.last().unwrap()].bone, *ground, true),
            };
            let rb = &self.rig.bones[eb];
            let rest_pt = if tip { rb.tail } else { rb.head };
            let fk_pt = |fi: usize| { let mut p = if tip { fk_all[fi].1[eb] + fk_all[fi].0[eb] * (rb.tail - rb.head) } else { fk_all[fi].1[eb] }; if snap { p.z = rest_pt.z; } p };
            let mut prev: Option<(f64, DVec3)> = None;
            for i in 0..e.intervals.len() {
                let joined = prev.filter(|(t1, _)| e.intervals[i].t0 - *t1 <= 2.5 / fps);
                let start = joined.map_or_else(|| fk_pt(frame_of(e.intervals[i].t0)), |x| x.1);
                let iv = &mut e.intervals[i];
                iv.joined_prev = joined.is_some();
                match &iv.goal {
                    Goal::Pin { rest } => { iv.p0 = if *rest { rest_pt } else { start }; iv.p1 = iv.p0; prev = Some((iv.t1, iv.p1)); }
                    Goal::Step { off, .. } => { iv.p0 = start; iv.p1 = start + *off; prev = Some((iv.t1, iv.p1)); }
                    Goal::Reach { .. } => prev = None,
                    Goal::Slide => { let end = fk_pt(frame_of(iv.t1)); iv.p0 = start; iv.p1 = end; prev = Some((iv.t1, end)); }
                }
                if joined.is_some() && i > 0 { e.intervals[i - 1].joined_next = true; }
            }
            // an interval inside another one on the same effector hands back to it without letting go
            let spans: Vec<(f64, f64)> = e.intervals.iter().map(|iv| (iv.t0, iv.t1)).collect();
            for (i, iv) in e.intervals.iter_mut().enumerate() {
                if spans.iter().enumerate().any(|(j, s)| j != i && s.0 < iv.t0 - 1e-6 && s.1 > iv.t0 + 1e-6) { iv.joined_prev = true; }
                if spans.iter().enumerate().any(|(j, s)| j != i && s.0 < iv.t1 - 1e-6 && s.1 > iv.t1 + 1e-6) { iv.joined_next = true; }
            }
        }
        let mut frames = Vec::with_capacity(nframes);
        let mut guard = vec![(0usize, 0.0f64, usize::MAX, 0usize); self.limbs.len()];
        for f in 0..nframes {
            let t = (f as f64 / fps).min(total); // the last frame can land a hair past `len`
            let wfk = &wfk_all[f];
            let heads = &fk_all[f].1;
            let mut over: Vec<Option<DQuat>> = vec![None; nd];
            let mut ik = vec![];
            let mut legs = vec![];
            for e in &effs {
                let Some(iv) = e.intervals.iter().rev().find(|iv| t >= iv.t0 - 1e-9 && t <= iv.t1 + 1e-9) else { continue };
                let mut wgt: f64 = 1.0;
                if iv.blend > 1e-6 {
                    if iv.t0 > 1e-6 && !iv.joined_prev { wgt = wgt.min((t - iv.t0) / iv.blend); }
                    if iv.t1 < total - 1e-6 && !iv.joined_next { wgt = wgt.min((iv.t1 - t) / iv.blend); }
                }
                let wgt = { let x = wgt.clamp(0.0, 1.0); x * x * (3.0 - 2.0 * x) };
                let f0 = frame_of(iv.t0);
                match &e.kind {
                    EffKind::TwoBone { upper, lower, end, foot } => {
                        let (ub, lb, eb) = (self.driven[*upper].bone, self.driven[*lower].bone, self.driven[*end].bone);
                        let (target, orient) = match &iv.goal {
                            Goal::Pin { .. } | Goal::Step { .. } => {
                                let o = wfk_all[f0][*end];
                                (iv.at(t), if *foot { yaw_only(o) } else { o })
                            }
                            Goal::Slide => { let mut p = heads[eb]; if *foot { p.z = self.rig.bones[eb].head.z; } (p, if *foot { yaw_only(wfk[*end]) } else { wfk[*end] }) }
                            Goal::Reach { anchor, off } => (anchor.map_or(origin, |a| heads[a]) + *off, wfk[*end]),
                        };
                        let mut target = heads[eb].lerp(target, wgt);
                        // blending into or out of a plant never takes the foot through the floor
                        if *foot && !matches!(iv.goal, Goal::Reach { .. }) { target.z = target.z.max(self.rig.bones[eb].head.z); }
                        let hint = if *foot { self.canon.get("hips").map_or(DQuat::IDENTITY, |&h| wfk[h]) * DVec3::new(0.0, -1.0, 0.0) }
                            else { DVec3::new(0.0, 1.0, -0.4).normalize() };
                        let (a, b, resid) = two_bone(heads[ub], heads[lb], heads[eb], target, hint);
                        if *foot && matches!(iv.goal, Goal::Pin { .. }) {
                            let rest = (self.rig.bones[eb].head - self.rig.bones[ub].head).length();
                            if rest > 1e-6 { legs.push((e.name.clone(), ((target - heads[ub]).length() / rest).min(1.0))); }
                        }
                        over[*upper] = Some((a * wfk[*upper]).normalize());
                        over[*lower] = Some((b * a * wfk[*lower]).normalize());
                        over[*end] = Some(wfk[*end].slerp(orient, wgt));
                        ik.push((e.name.clone(), wgt, resid * wgt));
                    }
                    EffKind::Chain { bones, ground } => {
                        // The last bone (paw, wing tip, tail tip) keeps its orientation; the bones above it
                        // solve for where its base has to be. Short chains solve for the tip directly.
                        let lb = self.driven[*bones.last().unwrap()].bone;
                        let span = self.rig.bones[lb].tail - self.rig.bones[lb].head;
                        let keep_end = bones.len() >= 3;
                        let tip_of = |fi: usize| fk_all[fi].1[lb] + fk_all[fi].0[lb] * span;
                        // a planted paw is kept flat (only its heading follows the pose), as feet are; keeping its
                        // mid-air pitch drove the wrist under the floor on landing
                        let end_orient = match &iv.goal {
                            Goal::Pin { .. } | Goal::Step { .. } | Goal::Slide => { let o = if matches!(iv.goal, Goal::Slide) { wfk[*bones.last().unwrap()] } else { wfk_all[f0][*bones.last().unwrap()] }; if *ground { yaw_only(o) } else { o } }
                            _ => wfk[*bones.last().unwrap()],
                        };
                        let target = match &iv.goal {
                            Goal::Pin { .. } | Goal::Step { .. } => { let _ = ground; iv.at(t) }
                            Goal::Slide => { let mut p = tip_of(f); if *ground { p.z = self.rig.bones[lb].tail.z; } p }
                            Goal::Reach { anchor, off } => anchor.map_or(origin, |a| heads[a]) + *off,
                        };
                        let (resid, m) = if keep_end {
                            let goal_head = target - end_orient * span;
                            let mut goal_head = heads[lb].lerp(goal_head, wgt);
                            if *ground && !matches!(iv.goal, Goal::Reach { .. }) { goal_head.z = goal_head.z.max(self.rig.bones[lb].head.z); }
                            let hs: Vec<DVec3> = bones.iter().map(|&d| heads[self.driven[d].bone]).collect();
                            let (m, r) = shape_ik(&hs, goal_head).unwrap_or_else(|| fabrik(&hs, goal_head));
                            if *ground && matches!(iv.goal, Goal::Pin { .. }) {
                                let rest = (self.rig.bones[lb].head - self.rig.bones[self.driven[bones[0]].bone].head).length();
                                if rest > 1e-6 { legs.push((e.name.clone(), ((goal_head - hs[0]).length() / rest).min(1.0))); }
                            }
                            over[*bones.last().unwrap()] = Some(wfk[*bones.last().unwrap()].slerp(end_orient, wgt));
                            (r, m)
                        } else {
                            let tip = tip_of(f);
                            let mut hs: Vec<DVec3> = bones.iter().map(|&d| heads[self.driven[d].bone]).collect();
                            hs.push(tip);
                            let goal = tip.lerp(target, wgt);
                            let (m, r) = shape_ik(&hs, goal).unwrap_or_else(|| fabrik(&hs, goal));
                            (r, m)
                        };
                        for (i, q) in m.iter().enumerate() { over[bones[i]] = Some((*q * wfk[bones[i]]).normalize()); }
                        ik.push((e.name.clone(), wgt, if resid > 1e-4 { resid * wgt } else { 0.0 }));
                    }
                }
            }
            // floor guard: a leg that is not pinned or reaching but whose tip went under the floor is lifted
            // back to it with the same shape-keeping IK, and counted in the warnings
            for (li, l) in self.limbs.iter().enumerate() {
                if l.kind != crate::limbs::LimbKind::Leg || l.bones.iter().any(|&d| over[d].is_some()) { continue; }
                let lb = self.driven[*l.bones.last().unwrap()].bone;
                let rb = &self.rig.bones[lb];
                // the tip's own rest height is its floor level (a paw tip, or a humanoid ankle)
                let (tip, tip_floor) = if l.tip_is_head { (heads[lb], rb.head.z) } else { (heads[lb] + fk_all[f].0[lb] * (rb.tail - rb.head), rb.tail.z) };
                let low = tip_floor - tip.z;
                if low <= 1e-4 { continue; }
                let lift = DVec3::Z * low;
                if l.tip_is_head {
                    let (u, lo, e) = (l.bones[0], l.bones[1], l.bones[2]);
                    let (ub, lob) = (self.driven[u].bone, self.driven[lo].bone);
                    let hint = DVec3::new(0.0, -1.0, 0.0);
                    let (a, b, _) = two_bone(heads[ub], heads[lob], heads[lb], heads[lb] + lift, hint);
                    over[u] = Some((a * wfk[u]).normalize());
                    over[lo] = Some((b * a * wfk[lo]).normalize());
                    over[e] = Some(wfk[e]);
                } else {
                    let mut hs: Vec<DVec3> = l.bones.iter().map(|&d| heads[self.driven[d].bone]).collect();
                    hs.push(tip);
                    let (m, _) = shape_ik(&hs, tip + lift).unwrap_or_else(|| fabrik(&hs, tip + lift));
                    for (i, q) in m.iter().enumerate() { over[l.bones[i]] = Some((*q * wfk[l.bones[i]]).normalize()); }
                }
                guard[li].0 += 1; guard[li].1 = guard[li].1.max(low); guard[li].2 = guard[li].2.min(f); guard[li].3 = guard[li].3.max(f);
            }
            let mut w = vec![DQuat::IDENTITY; nd];
            let mut corr = vec![DQuat::IDENTITY; nd];
            for d in 0..nd {
                let pc = self.driven[d].parent.map_or(DQuat::IDENTITY, |p| corr[p]);
                match over[d] {
                    Some(o) => { w[d] = o; corr[d] = (o * wfk[d].inverse()).normalize(); }
                    None => { w[d] = (pc * wfk[d]).normalize(); corr[d] = pc; }
                }
            }
            let (wr, hr) = self.fk(&w, roots[f]);
            frames.push(Frame { w: wr, heads: hr, root_off: roots[f], ik, legs });
        }
        // lifts under 1% of height (a base pose resting a hair under the floor) are done without a warning
        for (li, (n, d, fa, fb)) in guard.iter().enumerate() { if *n > 0 && *d > 0.01 * self.rig.height { warnings.push(format!("floor guard: lifted {} out of the floor on {n} frames in f{fa}-{fb} (up to {d:.3}m); it was not pinned there", self.limbs[li].name)); } }
        let mut seen = BTreeSet::new();
        warnings.retain(|w| seen.insert(w.clone()));
        let phases_out = phases.iter().map(|(n, a, b, g)| (n.clone(), frame_of(*a), frame_of(*b), *g)).collect();
        let mut out = Compiled { name: name.clone(), fps, frames, chans: series, contacts, markers, warnings, physics: None, phases: phases_out, limb_states: limb_states_out };
        if !balances.is_empty() && shift.is_none() {
            // balance: move the body sideways and fore-aft, never up, so its weight stays over what it stands
            // on, then compile again with that shift (planted feet stay put through their IK)
            let wgt = crate::checks::com_weights(self);
            let mut total_shift = vec![DVec3::ZERO; nframes];
            let mut cur = out;
            for _pass in 0..3 {
                let mut raw = vec![DVec3::ZERO; nframes];
                for f in 0..nframes {
                    let t = f as f64 / fps;
                    let Some(&(a, b, m)) = balances.iter().find(|x| t >= x.0 - 1e-9 && t <= x.1 + 1e-9) else { continue };
                    let (com, pts) = crate::checks::weight_and_support(self, &cur.frames[f], &wgt);
                    if pts.len() < 2 { continue; }
                    let d = crate::checks::into_support(&pts, com, m);
                    let fade = if a < 1e-6 && b > total - 1e-6 { 1.0 } else { envelope(t, a, b) };
                    raw[f] = DVec3::new(d.x, d.y, 0.0) * fade;
                }
                let r = (0.1 * fps).round() as isize;
                for f in 0..nframes as isize { let (mut acc, mut k) = (DVec3::ZERO, 0.0); for i in f - r..=f + r { if i >= 0 && (i as usize) < nframes { acc += raw[i as usize]; k += 1.0; } } total_shift[f as usize] += acc / k; }
                cur = self.compile_with(stmts, Some(&total_shift))?;
            }
            let sm = total_shift;
            let peak = sm.iter().map(|v| v.length()).fold(0.0, f64::max);
            let mut again = cur;
            if peak > 0.001 { again.warnings.push(format!("balance: moved the body up to {peak:.3}m to keep its weight over what it stands on")); }
            return Ok(again);
        }
        if let Some(Stmt::Physics { mass, stiff, loose, helper }) = stmts.iter().rev().find(|s| matches!(s, Stmt::Physics { .. })) {
            let r = crate::physics::track(self, &out, crate::physics::Opts { mass: *mass, stiff: *stiff, loose: *loose, helper: *helper })?;
            out.frames = r.frames;
            out.physics = Some(r.summary);
        }
        Ok(out)
    }

    /// Write the compiled motion's joint positions as a jm.ref/1 file. Used to move a motion from
    /// one rig to another and to test the reference import.
    pub fn export_ref(&self, c: &Compiled) -> serde_json::Value {
        let mut pts = serde_json::Map::new();
        let arr = |f: &dyn Fn(&Frame) -> DVec3| -> serde_json::Value { c.frames.iter().map(|fr| { let p = f(fr); serde_json::json!([p.x, p.y, p.z - self.rig.ground_z]) }).collect() };
        for (name, &d) in &self.canon {
            let b = self.driven[d].bone;
            if matches!(self.driven[d].kind, Kind::Thumb(_) | Kind::Finger(..) | Kind::Eye | Kind::Jaw) { continue; }
            pts.insert(name.clone(), arr(&|fr| fr.heads[b]));
            if name == "head" { pts.insert("head_top".into(), arr(&|fr| self.tail(fr, b))); }
            if let Some(sfx) = name.strip_prefix("foot") { let tb = self.canon.get(&format!("toes{sfx}")).map(|&t| self.driven[t].bone); pts.insert(format!("toe_tip{sfx}"), arr(&|fr| match tb { Some(t) => fr.heads[t], None => self.tail(fr, b) })); }
        }
        serde_json::json!({"format": "jm.ref/1", "name": c.name, "fps": c.fps, "frame_count": c.frames.len(), "space": "jm", "points": pts,
            "contacts": c.contacts.iter().map(|k| serde_json::json!({"effector": k.effector, "start": k.start, "end": k.end})).collect::<Vec<_>>(),
            "source": {"kind": "jm", "notes": format!("exported from clip {} on rig {}", c.name, self.rig.name)}})
    }

    pub fn export(&self, c: &Compiled) -> serde_json::Value {
        let r6 = |x: f64| (x * 1e6).round() / 1e6;
        let hips = self.root_bone;
        let mut tracks = vec![];
        for d in &self.driven {
            let b = &self.rig.bones[d.bone];
            let mut rots: Vec<DQuat> = Vec::with_capacity(c.frames.len());
            let mut locs = vec![];
            let mut any = false;
            for fr in &c.frames {
                let pw = match b.parent { Some(p) if b.inherit_rotation => fr.w[p], _ => DQuat::IDENTITY };
                let mut q = (b.rest.inverse() * pw.inverse() * fr.w[d.bone] * b.rest).normalize();
                if let Some(prev) = rots.last() { if prev.dot(q) < 0.0 { q = -q; } } else if q.w < 0.0 { q = -q; }
                if q.w.abs() < 1.0 - 1e-9 { any = true; }
                rots.push(q);
                if Some(d.bone) == hips {
                    let pwl = b.parent.map_or(DQuat::IDENTITY, |p| fr.w[p]);
                    // back to the host's own units (the core works in metres)
                    let l = b.rest.inverse() * (pwl.inverse() * fr.root_off) / self.rig.unit;
                    if l.length() > 1e-9 { any = true; }
                    locs.push(serde_json::json!([r6(l.x), r6(l.y), r6(l.z)]));
                }
            }
            if !any { continue; }
            let mut t = serde_json::json!({ "bone": b.name, "canonical": d.label,
                "rot": rots.iter().map(|q| serde_json::json!([r6(q.w), r6(q.x), r6(q.y), r6(q.z)])).collect::<Vec<_>>() });
            if !locs.is_empty() { t["loc"] = serde_json::Value::Array(locs); }
            tracks.push(t);
        }
        let n = c.frames.len();
        let vf: Vec<usize> = { let mut v = vec![0, n / 3, n * 2 / 3, n - 1]; v.dedup(); v };
        let mut heads = serde_json::Map::new();
        let mut vb: Vec<usize> = ["hips", "head", "hand.L", "hand.R", "foot.L", "foot.R"].iter().filter_map(|cn| self.canon.get(*cn).map(|&d| self.driven[d].bone)).collect();
        vb.extend(self.root_bone);
        vb.extend(c.contacts.iter().filter_map(|k| self.rig.find(&k.bone)));
        for ch in self.chains.values().take(12) { vb.push(self.driven[*ch.last().unwrap()].bone); }
        vb.sort(); vb.dedup();
        for b in vb {
            {
                heads.insert(self.rig.bones[b].name.clone(), vf.iter().map(|&f| { let p = self.to_file(c.frames[f].heads[b]) / self.rig.unit; serde_json::json!([r6(p.x), r6(p.y), r6(p.z)]) }).collect());
            }
        }
        serde_json::json!({
            "format": "jm.clip/1", "name": c.name, "fps": c.fps, "frame_count": n,
            "rig_name": self.rig.name, "rig_fingerprint": self.rig.fingerprint,
            "unit_m": self.rig.unit,
            "tracks": tracks,
            "contacts": c.contacts.iter().map(|k| serde_json::json!({"effector": k.effector, "bone": k.bone, "start": k.start, "end": k.end})).collect::<Vec<_>>(),
            "markers": c.markers.iter().map(|(f, n)| serde_json::json!({"frame": f, "name": n})).collect::<Vec<_>>(),
            "verify": { "frames": vf, "heads": heads },
        })
    }
}

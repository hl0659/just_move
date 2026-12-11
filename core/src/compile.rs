//! Compiles a script against a rig + profile into dense per-frame poses (FK, then IK for contacts
//! and reaches), and exports jm.clip/1.
use crate::canon::{self, Kind, Side};
use crate::lang::{Assign, Len, PoseRef, Stmt, Time};
use crate::rig::{Profile, Rig};
use glam::{DQuat, DVec3};
use std::collections::{BTreeMap, BTreeSet};

pub const ROOT: usize = usize::MAX;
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
    pub chain_pos: Option<(usize, usize)>, // (index in chain, chain length)
}

pub struct Solver {
    pub rig: Rig,
    pub driven: Vec<Driven>,
    pub of_bone: Vec<Option<usize>>,
    pub canon: BTreeMap<String, usize>,
    pub chains: BTreeMap<String, Vec<usize>>,
    pub warnings: Vec<String>,
}

impl Solver {
    pub fn new(rig: Rig, profile: &Profile) -> Result<Solver, String> {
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
                if role[b].is_none() { role[b] = Some((format!("chain:{name}[{i}]"), Kind::Chain, Side::C, Some((i, bones.len())))); }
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
            if kind == Kind::Chain { let ax = (n * rig.dir(b)).normalize_or_zero(); driven[d].axes[2].1 = if ax.length() > 0.5 { ax } else { DVec3::Y }; }
        }
        Ok(Solver { rig, driven, of_bone, canon: canon_ix, chains, warnings })
    }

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
        if let Some(name) = sel.strip_prefix("chain:") {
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

#[derive(Default, Clone)]
struct Chan { keys: Vec<Key>, lag: f64, osc: Vec<(f64, f64, f64, f64, f64)>, shake: Vec<(f64, f64, f64, f64, u64)>, spring: Option<(f64, f64)> }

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
        let mut v = self.keys_at(t - self.lag, base);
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

#[derive(Clone)]
enum Goal { Pin, Reach { anchor: Option<usize>, off: DVec3 } }
#[derive(Clone)]
struct Interval { t0: f64, t1: f64, goal: Goal, blend: f64 }
struct Effector { name: String, upper: usize, lower: usize, end: usize, foot: bool, intervals: Vec<Interval> }

pub struct Frame {
    pub w: Vec<DQuat>,      // world delta per rig bone
    pub heads: Vec<DVec3>,  // posed head per rig bone
    pub root_off: DVec3,
    pub ik: Vec<(String, f64, f64)>, // effector, weight, unreachable residual (m)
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
    pub fn fk(&self, wd: &[DQuat], root_off: DVec3) -> (Vec<DQuat>, Vec<DVec3>) {
        let n = self.rig.bones.len();
        let hips = self.canon.get("hips").map(|&d| self.driven[d].bone);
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

    pub fn compile(&self, stmts: &[Stmt]) -> Result<Compiled, String> {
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
        let mut contacts = vec![];
        let mut markers = vec![];
        let frame_of = |t: f64| ((t * fps).round().max(0.0) as usize).min(nframes - 1);
        for (si, st) in stmts.iter().enumerate().skip(1) {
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
                Stmt::Contact { eff, t0, t1 } | Stmt::Reach { eff, t0, t1, .. } => {
                    let (base, sfx) = eff.split_at(eff.len().saturating_sub(2));
                    let chain = match base { "foot" => Some(("upper_leg", "lower_leg", true)), "hand" => Some(("upper_arm", "lower_arm", false)), _ => None };
                    let Some((u, l, foot)) = chain.filter(|_| sfx == ".L" || sfx == ".R") else { return Err(ctx(format!("effector '{eff}' must be one of foot.L foot.R hand.L hand.R"))) };
                    let get = |n: &str| self.canon.get(&format!("{n}{sfx}")).copied();
                    let (Some(upper), Some(lower), Some(end)) = (get(u), get(l), get(base)) else { warnings.push(format!("#{}: {eff} chain is not fully mapped on this rig; ignored", si + 1)); continue };
                    let (t0, t1) = (secs(t0).max(0.0), secs(t1).min(total));
                    if t1 <= t0 { return Err(ctx("time range is empty".into())); }
                    let iv = match st {
                        Stmt::Reach { anchor, off, blend, .. } => {
                            let a = match anchor { None => None, Some(a) => match self.canon.get(a) { Some(&d) => Some(self.driven[d].bone), None => return Err(ctx(format!("reach anchor '{a}' is not a mapped canonical bone"))) } };
                            let m = |l: &Len| if l.meters { l.v } else { l.v * self.rig.height };
                            // offsets are given as (left, forward, up)
                            Interval { t0, t1, goal: Goal::Reach { anchor: a, off: DVec3::new(m(&off[0]), -m(&off[1]), m(&off[2])) }, blend: blend.map_or(0.15, |b| b.secs(fps)) }
                        }
                        _ => { contacts.push(ContactOut { effector: eff.clone(), bone: self.rig.bones[self.driven[end].bone].name.clone(), start: frame_of(t0), end: frame_of(t1) }); Interval { t0, t1, goal: Goal::Pin, blend: 0.1 } }
                    };
                    match effs.iter_mut().find(|e| e.name == *eff) { Some(e) => e.intervals.push(iv), None => effs.push(Effector { name: eff.clone(), upper, lower, end, foot, intervals: vec![iv] }) }
                }
                Stmt::Lag { sels, t, step } => {
                    let mut set: Vec<usize> = vec![];
                    for s in sels { set.extend(self.resolve(s, &mut warnings).map_err(ctx)?.0.into_iter().map(|x| x.0).filter(|&d| d != ROOT)); }
                    for &d in &set {
                        let mut depth = 1.0;
                        if *step { let mut p = self.driven[d].parent; while let Some(pp) = p { if set.contains(&pp) { depth += 1.0; } p = self.driven[pp].parent; } }
                        for k in 0..self.driven[d].axes.len() { chans.entry((d, k)).or_default().lag = secs(t) * depth; }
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
                Stmt::Wave { sel, dof, amp, freq, phase, t0, t1 } => {
                    let (targets, _) = self.resolve(sel, &mut warnings).map_err(ctx)?;
                    for (i, (d, _)) in targets.iter().enumerate() { if let Some(k) = self.dof_index(*d, dof) {
                        chans.entry((*d, k)).or_default().osc.push((*amp, *freq, -phase * i as f64, secs(t0), secs(t1).min(total)));
                    } else { return Err(ctx(format!("'{sel}' has no value '{dof}'"))); } }
                }
                Stmt::Mark { t, name } => markers.push((frame_of(secs(t)), name.clone())),
            }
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
        // sample channels
        let mut series: BTreeMap<ChanId, Vec<f64>> = BTreeMap::new();
        for (c, ch) in &chans {
            let b = basev(c);
            let mut v: Vec<f64> = (0..nframes).map(|f| ch.sample(f as f64 / fps, b)).collect();
            if let Some((f, z)) = ch.spring { v = spring_filter(&v, fps, f, z); }
            series.insert(*c, v);
        }
        // FK pass
        let nd = self.driven.len();
        let val = |d: usize, k: usize, f: usize| series.get(&(d, k)).map_or(0.0, |s| s[f]);
        let mut wfk_all: Vec<Vec<DQuat>> = Vec::with_capacity(nframes);
        let mut fk_all: Vec<(Vec<DQuat>, Vec<DVec3>)> = Vec::with_capacity(nframes);
        let mut roots = Vec::with_capacity(nframes);
        for f in 0..nframes {
            let mut g = vec![DQuat::IDENTITY; nd];
            let mut w = vec![DQuat::IDENTITY; nd];
            for d in 0..nd {
                let dr = &self.driven[d];
                let mut q = dr.parent.map_or(DQuat::IDENTITY, |p| g[p]);
                for (k, (_, axis)) in dr.axes.iter().enumerate() {
                    let v = val(d, k, f);
                    if v != 0.0 { q = q * DQuat::from_axis_angle(*axis, v.to_radians()); }
                }
                g[d] = q.normalize();
                w[d] = (g[d] * dr.n).normalize();
            }
            let root = DVec3::new(val(ROOT, 0, f), -val(ROOT, 1, f), val(ROOT, 2, f));
            fk_all.push(self.fk(&w, root));
            wfk_all.push(w);
            roots.push(root);
        }
        // IK pass
        let hips_rest = self.canon.get("hips").map_or(DVec3::ZERO, |&d| self.rig.bones[self.driven[d].bone].head);
        let origin = DVec3::new(hips_rest.x, hips_rest.y, self.rig.ground_z);
        let mut frames = Vec::with_capacity(nframes);
        for f in 0..nframes {
            let t = f as f64 / fps;
            let wfk = &wfk_all[f];
            let heads = &fk_all[f].1;
            let mut over: Vec<Option<DQuat>> = vec![None; nd];
            let mut ik = vec![];
            for e in &effs {
                let Some(iv) = e.intervals.iter().find(|iv| t >= iv.t0 - 1e-9 && t <= iv.t1 + 1e-9) else { continue };
                let (ub, lb, eb) = (self.driven[e.upper].bone, self.driven[e.lower].bone, self.driven[e.end].bone);
                let mut wgt: f64 = 1.0;
                if iv.blend > 1e-6 {
                    if iv.t0 > 1e-6 { wgt = wgt.min((t - iv.t0) / iv.blend); }
                    if iv.t1 < total - 1e-6 { wgt = wgt.min((iv.t1 - t) / iv.blend); }
                }
                let wgt = { let x = wgt.clamp(0.0, 1.0); x * x * (3.0 - 2.0 * x) };
                let f0 = frame_of(iv.t0);
                let (target, orient) = match &iv.goal {
                    Goal::Pin => {
                        let mut p = fk_all[f0].1[eb];
                        let mut o = wfk_all[f0][e.end];
                        if e.foot { p.z = self.rig.bones[eb].head.z; o = yaw_only(o); }
                        (p, o)
                    }
                    Goal::Reach { anchor, off } => (anchor.map_or(origin, |a| heads[a]) + *off, wfk[e.end]),
                };
                let target = heads[eb].lerp(target, wgt);
                let hint = if e.foot { self.canon.get("hips").map_or(DQuat::IDENTITY, |&h| wfk[h]) * DVec3::new(0.0, -1.0, 0.0) }
                    else { DVec3::new(0.0, 1.0, -0.4).normalize() };
                let (a, b, resid) = two_bone(heads[ub], heads[lb], heads[eb], target, hint);
                over[e.upper] = Some((a * wfk[e.upper]).normalize());
                over[e.lower] = Some((b * a * wfk[e.lower]).normalize());
                over[e.end] = Some(wfk[e.end].slerp(orient, wgt));
                ik.push((e.name.clone(), wgt, resid * wgt));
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
            frames.push(Frame { w: wr, heads: hr, root_off: roots[f], ik });
        }
        let mut seen = BTreeSet::new();
        warnings.retain(|w| seen.insert(w.clone()));
        Ok(Compiled { name: name.clone(), fps, frames, chans: series, contacts, markers, warnings })
    }

    pub fn export(&self, c: &Compiled) -> serde_json::Value {
        let r6 = |x: f64| (x * 1e6).round() / 1e6;
        let hips = self.canon.get("hips").map(|&d| self.driven[d].bone);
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
                    let l = b.rest.inverse() * (pwl.inverse() * fr.root_off);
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
        for cn in ["hips", "head", "hand.L", "hand.R", "foot.L", "foot.R"] {
            if let Some(&d) = self.canon.get(cn) {
                let b = self.driven[d].bone;
                heads.insert(self.rig.bones[b].name.clone(), vf.iter().map(|&f| { let p = c.frames[f].heads[b]; serde_json::json!([r6(p.x), r6(p.y), r6(p.z)]) }).collect());
            }
        }
        serde_json::json!({
            "format": "jm.clip/1", "name": c.name, "fps": c.fps, "frame_count": n,
            "rig_name": self.rig.name, "rig_fingerprint": self.rig.fingerprint,
            "tracks": tracks,
            "contacts": c.contacts.iter().map(|k| serde_json::json!({"effector": k.effector, "bone": k.bone, "start": k.start, "end": k.end})).collect::<Vec<_>>(),
            "markers": c.markers.iter().map(|(f, n)| serde_json::json!({"frame": f, "name": n})).collect::<Vec<_>>(),
            "verify": { "frames": vf, "heads": heads },
        })
    }
}

//! Rig description (jm.rig/1), rig profile (jm.profile/1) and the auto-mapper.
use crate::canon::{self, Kind, Side};
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Serialize, Deserialize, Clone)]
pub struct RigBoneJson {
    pub name: String,
    pub parent: Option<String>,
    pub head: [f64; 3],
    pub tail: [f64; 3],
    pub rest: [[f64; 3]; 3],
    #[serde(default = "yes")]
    pub deform: bool,
    #[serde(default)]
    pub connected: bool,
    #[serde(default = "yes")]
    pub inherit_rotation: bool,
}
fn yes() -> bool { true }

#[derive(Serialize, Deserialize, Clone)]
pub struct RigJson {
    pub format: String,
    pub name: String,
    #[serde(default)]
    pub ground_z: Option<f64>,
    /// (v1.3) Metres per rig unit. 1 for a metre rig, 0.01 for a centimetre rig. When absent the
    /// core guesses from the rig's height (see `Rig::unit`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit_m: Option<f64>,
    pub bones: Vec<RigBoneJson>,
}

#[derive(Clone)]
pub struct Bone {
    pub name: String,
    pub parent: Option<usize>,
    pub head: DVec3,
    pub tail: DVec3,
    pub rest: DQuat,
    pub deform: bool,
    pub inherit_rotation: bool,
    pub children: Vec<usize>,
}

#[derive(Clone)]
pub struct Rig {
    pub name: String,
    pub bones: Vec<Bone>, // parents always before children
    pub ground_z: f64,
    pub height: f64,
    pub fingerprint: String,
    pub tails_fixed: usize,
    /// Metres per unit of the incoming rig description. Inside the core every length is in metres:
    /// heads, tails and ground are multiplied by this on load, and clip locations and verify
    /// points are divided by it on export, so the host gets its own units back.
    pub unit: f64,
    /// Set when the unit was guessed rather than given; shown to the model.
    pub unit_note: Option<String>,
}

/// Above this many units tall, a rig with no stated unit is taken to be in centimetres. A 20 m
/// creature in metres would be misread; it can say `unit_m: 1`.
pub const CM_GUESS_HEIGHT: f64 = 20.0;

impl Rig {
    pub fn from_json(j: &RigJson) -> Result<Rig, String> {
        if j.format != "jm.rig/1" { return Err(format!("rig format is '{}', expected jm.rig/1", j.format)); }
        if j.bones.is_empty() { return Err("rig has no bones".into()); }
        if let Some(u) = j.unit_m { if !(u.is_finite() && u > 0.0) { return Err(format!("rig unit_m must be a positive number of metres per unit, got {u}")); } }
        let idx: BTreeMap<&str, usize> = j.bones.iter().enumerate().map(|(i, b)| (b.name.as_str(), i)).collect();
        if idx.len() != j.bones.len() { return Err("rig has duplicate bone names".into()); }
        // topological order
        let mut order: Vec<usize> = vec![];
        let mut placed = vec![false; j.bones.len()];
        loop {
            let before = order.len();
            for (i, b) in j.bones.iter().enumerate() {
                if placed[i] { continue; }
                let ok = match &b.parent {
                    None => true,
                    Some(p) => match idx.get(p.as_str()) {
                        Some(&pi) => placed[pi],
                        None => return Err(format!("bone '{}' has unknown parent '{}'", b.name, p)),
                    },
                };
                if ok { order.push(i); }
            }
            for &i in &order[before..] { placed[i] = true; }
            if order.len() == j.bones.len() { break; }
            if order.len() == before { return Err("rig hierarchy has a cycle".into()); }
        }
        let newpos: BTreeMap<usize, usize> = order.iter().enumerate().map(|(n, &o)| (o, n)).collect();
        let mut bones: Vec<Bone> = order.iter().map(|&o| {
            let b = &j.bones[o];
            let r = b.rest;
            let m = DMat3::from_cols(
                DVec3::new(r[0][0], r[1][0], r[2][0]),
                DVec3::new(r[0][1], r[1][1], r[2][1]),
                DVec3::new(r[0][2], r[1][2], r[2][2]),
            );
            Bone {
                name: b.name.clone(),
                parent: b.parent.as_ref().map(|p| newpos[&idx[p.as_str()]]),
                head: DVec3::from(b.head), tail: DVec3::from(b.tail),
                rest: DQuat::from_mat3(&m).normalize(),
                deform: b.deform, inherit_rotation: b.inherit_rotation, children: vec![],
            }
        }).collect();
        for i in 0..bones.len() { if let Some(p) = bones[i].parent { bones[p].children.push(i); } }
        // Tails are not trusted: glTF/FBX imports often carry meaningless tails. A tail that is
        // absurdly long or degenerate is replaced by the main child's head, or for leaves by a
        // short continuation of the parent's direction.
        let hz0 = bones.iter().map(|b| b.head.z).fold(f64::MAX, f64::min);
        let hz1 = bones.iter().map(|b| b.head.z).fold(f64::MIN, f64::max);
        let extent = (hz1 - hz0).max(1e-6);
        let desc_count = |bones: &Vec<Bone>, a: usize| -> usize { let mut n = 0; let mut st = vec![a]; while let Some(x) = st.pop() { n += 1; st.extend(bones[x].children.iter().copied()); } n };
        // Does this rig's tail data mean anything? In a hand-built rig most parent tails sit on a child head.
        let (mut with_kids, mut on_child) = (0, 0);
        for i in 0..bones.len() {
            if bones[i].children.is_empty() { continue; }
            with_kids += 1;
            let l = (bones[i].tail - bones[i].head).length();
            if bones[i].children.iter().any(|&c| (bones[c].head - bones[i].tail).length() < 0.2 * l.max(1e-9)) { on_child += 1; }
        }
        let trust = with_kids == 0 || on_child * 10 >= with_kids * 6;
        let mut fixed = 0;
        for i in 0..bones.len() {
            let l = (bones[i].tail - bones[i].head).length();
            let kids: Vec<usize> = bones[i].children.iter().copied().filter(|&c| (bones[c].head - bones[i].head).length() > 1e-5 * extent).collect();
            let insane = !trust || l > 0.6 * extent || l < 1e-6 * extent;
            if !insane { continue; }
            fixed += 1;
            if let Some(&c) = kids.iter().max_by_key(|&&c| desc_count(&bones, c)) { bones[i].tail = bones[c].head; }
            else if let Some(p) = bones[i].parent {
                let d = bones[i].head - bones[p].head;
                bones[i].tail = bones[i].head + if d.length() > 1e-6 * extent { d * 0.5 } else { DVec3::Z * 0.03 * extent };
            } else { bones[i].tail = bones[i].head + DVec3::Z * 0.05 * extent; }
        }
        let tails_fixed = fixed;
        // Units: everything below works in metres.
        // Heads only, the same measure as the bridge's guess (blender/justmove_bridge/rig.py):
        // imported tails can be junk.
        let raw_h = hz1 - hz0;
        let (unit, unit_note) = match j.unit_m {
            Some(u) => (u, None),
            None if raw_h > CM_GUESS_HEIGHT => (0.01, Some(format!("rig's joints span {raw_h:.0} units in height and states no unit; taken as centimetres ({:.2} m). If wrong, set unit_m in the rig file", raw_h * 0.01))),
            None => (1.0, None),
        };
        if unit != 1.0 { for b in bones.iter_mut() { b.head *= unit; b.tail *= unit; } }
        let zmin = bones.iter().map(|b| b.head.z.min(b.tail.z)).fold(f64::MAX, f64::min);
        let zmax = bones.iter().map(|b| b.head.z.max(b.tail.z)).fold(f64::MIN, f64::max);
        let ground_z = j.ground_z.map_or(zmin, |g| g * unit);
        let height = (zmax - ground_z).max(1e-6);
        // FNV-1a over names and parents
        let mut h: u64 = 0xcbf29ce484222325;
        let mut names: Vec<String> = j.bones.iter().map(|b| format!("{}<{}", b.name, b.parent.clone().unwrap_or_default())).collect();
        names.sort();
        for s in names { for byte in s.bytes().chain([0u8]) { h ^= byte as u64; h = h.wrapping_mul(0x100000001b3); } }
        Ok(Rig { name: j.name.clone(), bones, ground_z, height, fingerprint: format!("{h:016x}"), tails_fixed, unit, unit_note })
    }
    /// Turn the whole rig 180 degrees about Z (for a character that faces +Y).
    pub fn turn_around(&mut self) {
        let q = DQuat::from_rotation_z(std::f64::consts::PI);
        for b in self.bones.iter_mut() {
            b.head = q * b.head;
            b.tail = q * b.tail;
            b.rest = (q * b.rest).normalize();
        }
    }
    pub fn find(&self, name: &str) -> Option<usize> { self.bones.iter().position(|b| b.name == name) }
    pub fn is_ancestor(&self, a: usize, mut b: usize) -> bool {
        while let Some(p) = self.bones[b].parent { if p == a { return true; } b = p; }
        false
    }
    pub fn depth_below(&self, a: usize, mut b: usize) -> Option<usize> {
        let mut d = 0;
        while let Some(p) = self.bones[b].parent { d += 1; if p == a { return Some(d); } b = p; }
        None
    }
    pub fn descendants(&self, a: usize) -> Vec<usize> {
        (0..self.bones.len()).filter(|&b| self.is_ancestor(a, b)).collect()
    }
    pub fn dir(&self, b: usize) -> DVec3 { (self.bones[b].tail - self.bones[b].head).normalize_or_zero() }
    pub fn len(&self, b: usize) -> f64 { (self.bones[b].tail - self.bones[b].head).length() }
}

#[derive(Serialize, Deserialize, Clone)]
pub struct MapEntry { pub bone: String, pub score: f64, pub why: String }

#[derive(Serialize, Deserialize, Clone)]
pub struct Profile {
    pub format: String,
    pub rig_name: String,
    pub rig_fingerprint: String,
    pub height: f64,
    pub map: BTreeMap<String, MapEntry>,
    pub chains: BTreeMap<String, Vec<String>>,
    /// True when the rig maps as an upright humanoid. False = creature/generic rig: chains only.
    #[serde(default = "yes")]
    pub humanoid: bool,
    /// The bone that `root` moves: hips on a humanoid, the main body bone on anything else.
    #[serde(default)]
    pub root_bone: Option<String>,
    pub unmapped_required: Vec<String>,
    pub warnings: Vec<String>,
    /// Which way the character looks in the rig file: "-Y" (the core's convention) or "+Y".
    /// A "+Y" rig is turned 180 degrees about Z inside the solver, so fwd, side and the preview
    /// views mean the character's own front. Clips are unaffected: they are bone-local.
    #[serde(default = "minus_y")]
    pub facing: String,
}
fn minus_y() -> String { "-Y".into() }

// ---------- name analysis ----------

const JUNK: [&str; 19] = [
    "twist", "roll", "ik", "pole", "ctrl", "end", "nub", "target", "helper", "mch", "tweak", "top",
    "corrective", "bulge", "half", "slide", "dip", "pip", "mcp",
];
const PREFIX: [&str; 9] = ["mixamorig", "def", "org", "bip01", "bip001", "valvebiped", "bip", "rig", "bone"];

pub struct NameInfo { pub joined: String, pub side: Side, pub junk: bool, pub tokens: Vec<String> }

pub fn analyse_name(raw: &str) -> NameInfo {
    let raw = raw.rsplit(|c| c == ':' || c == '|').next().unwrap_or(raw);
    // split camelCase and separators
    let mut tokens: Vec<String> = vec![];
    let mut cur = String::new();
    let chars: Vec<char> = raw.chars().collect();
    for (i, &c) in chars.iter().enumerate() {
        if !c.is_alphanumeric() { if !cur.is_empty() { tokens.push(cur.clone()); cur.clear(); } continue; }
        let prev = if i > 0 { chars[i - 1] } else { ' ' };
        let next = chars.get(i + 1).copied().unwrap_or(' ');
        let boundary = (c.is_uppercase() && (prev.is_lowercase() || prev.is_ascii_digit()))
            || (c.is_uppercase() && prev.is_uppercase() && next.is_lowercase())
            || (c.is_ascii_digit() && prev.is_alphabetic())
            || (c.is_alphabetic() && prev.is_ascii_digit());
        if boundary && !cur.is_empty() { tokens.push(cur.clone()); cur.clear(); }
        cur.push(c.to_ascii_lowercase());
    }
    if !cur.is_empty() { tokens.push(cur); }
    let mut side = Side::C;
    let mut kept = vec![];
    let mut junk = false;
    for t in &tokens {
        match t.as_str() {
            "l" | "left" | "lft" => side = Side::L,
            "r" | "right" | "rgt" => side = Side::R,
            _ => {
                if PREFIX.contains(&t.as_str()) && kept.is_empty() { continue; }
                if JUNK.contains(&t.as_str()) { junk = true; }
                kept.push(t.clone());
            }
        }
    }
    // "leftarm" style lower-case with no separators
    let mut joined: String = kept.concat();
    if side == Side::C {
        if let Some(rest) = joined.strip_prefix("left") { side = Side::L; joined = rest.to_string(); }
        else if let Some(rest) = joined.strip_prefix("right") { side = Side::R; joined = rest.to_string(); }
    }
    let alpha: String = joined.chars().filter(|c| c.is_alphabetic()).collect();
    let _ = alpha;
    NameInfo { joined, side, junk, tokens: kept }
}

fn strip_digits(s: &str) -> String { s.chars().filter(|c| !c.is_ascii_digit()).collect() }

/// Name score 0..1 for a canonical kind.
fn name_score(kind: Kind, n: &NameInfo) -> f64 {
    if n.junk { return 0.0; }
    let j = n.joined.as_str();
    let a = strip_digits(j);
    let a = a.as_str();
    let has = |s: &str| j.contains(s);
    match kind {
        Kind::Hips => if a == "hips" || a == "hip" || a == "pelvis" { 1.0 } else if has("pelvis") || has("hips") { 0.8 } else if a == "root" { 0.2 } else { 0.0 },
        Kind::Neck => if a.starts_with("neck") { 1.0 } else { 0.0 },
        Kind::Head => if a == "head" { 1.0 } else if has("head") { 0.5 } else { 0.0 },
        Kind::Jaw => if has("jaw") { 1.0 } else if has("chin") { 0.5 } else { 0.0 },
        Kind::Eye => if has("eye") && !has("brow") && !has("lid") && !has("lash") { 1.0 } else { 0.0 },
        Kind::Shoulder => if has("shoulder") || has("clavicle") { 1.0 } else if has("collar") { 0.9 } else { 0.0 },
        Kind::UpperArm => if has("upperarm") || has("uparm") || has("armupper") || a == "arm" { 1.0 } else if has("shldr") { 0.8 } else if has("bicep") { 0.7 } else if has("arm") && !has("fore") && !has("lower") && !has("armature") { 0.5 } else { 0.0 },
        Kind::LowerArm => if has("forearm") || has("lowerarm") || has("armlower") { 1.0 } else if has("elbow") { 0.7 } else { 0.0 },
        Kind::Hand => if a == "hand" { 1.0 } else if has("wrist") { 0.8 } else if has("hand") { 0.4 } else { 0.0 },
        Kind::UpperLeg => if has("upleg") || has("upperleg") || has("thigh") || has("legupper") { 1.0 } else if a == "leg" { 0.4 } else if has("leg") { 0.35 } else { 0.0 },
        Kind::LowerLeg => if has("shin") || has("calf") || has("lowerleg") || has("leglower") || has("shank") { 1.0 } else if has("knee") { 0.7 } else if a == "leg" { 0.6 } else if has("leg") { 0.3 } else { 0.0 },
        Kind::Foot => if a == "foot" { 1.0 } else if has("ankle") { 0.8 } else if has("foot") { 0.4 } else { 0.0 },
        Kind::Toes => if has("toe") { 1.0 } else if has("ball") { 0.8 } else { 0.0 },
        _ => 0.0,
    }
}

fn band(v: f64, lo: f64, hi: f64) -> f64 {
    if v >= lo && v <= hi { 1.0 } else { let d = if v < lo { lo - v } else { v - hi }; (1.0 - d / 0.2).max(0.0) }
}

/// Geometry score 0..1: direction, height band and length ratio. None = side mismatch, reject.
fn geom_score(rig: &Rig, kind: Kind, side: Side, b: usize) -> Option<f64> {
    let bone = &rig.bones[b];
    let s = match side { Side::L => 1.0, Side::R => -1.0, Side::C => 0.0 };
    let mid = (bone.head + bone.tail) * 0.5;
    let tol = 0.01 * rig.height;
    if s != 0.0 && mid.x * s < -tol { return None; }
    let d = rig.dir(b);
    let zr = (bone.head.z - rig.ground_z) / rig.height;
    let lr = rig.len(b) / rig.height;
    let lenfit = |e: f64| (1.0 - ((lr - e).abs() / e).min(1.0)).max(0.0);
    let (dirs, bandv, lenv) = match kind {
        Kind::Hips => (d.z.max(0.0), band(zr, 0.45, 0.65), 0.5),
        Kind::Neck => (d.z.max(0.0), band(zr, 0.78, 0.92), 0.5),
        Kind::Head => (d.z.max(0.0), band(zr, 0.82, 0.96), 0.5),
        Kind::Shoulder => ((d.x * s).max(0.0), band(zr, 0.72, 0.9), lenfit(0.08)),
        Kind::UpperArm => ((d.x * s).max(-d.z * 0.8).max(0.0), band(zr, 0.7, 0.9), lenfit(0.16)),
        Kind::LowerArm => (0.5, 0.5, lenfit(0.15)),
        Kind::Hand => (0.5, 0.5, lenfit(0.05)),
        Kind::UpperLeg => ((-d.z).max(0.0), band(zr, 0.42, 0.6), lenfit(0.25)),
        Kind::LowerLeg => ((-d.z).max(0.0), band(zr, 0.2, 0.36), lenfit(0.24)),
        Kind::Foot => ((-d.y).max(0.0), band(zr, 0.0, 0.12), lenfit(0.08)),
        Kind::Toes => ((-d.y).max(0.0), band(zr, 0.0, 0.06), 0.5),
        _ => (0.5, 0.5, 0.5),
    };
    Some((dirs + bandv + lenv) / 3.0)
}

struct Mapper<'a> { rig: &'a Rig, info: Vec<NameInfo>, used: Vec<bool>, map: BTreeMap<String, MapEntry>, warnings: Vec<String> }

impl<'a> Mapper<'a> {
    /// Best candidate for (kind, side) among `cands`; hier(b) is the hierarchy score 0..1.
    fn best(&self, kind: Kind, side: Side, cands: &[usize], hier: &dyn Fn(usize) -> f64) -> Option<(usize, f64, String)> {
        let mut best: Option<(usize, f64, String)> = None;
        for &b in cands {
            if self.used[b] { continue; }
            let ni = &self.info[b];
            if ni.side != Side::C && side != Side::C && ni.side != side { continue; }
            if ni.side != Side::C && side == Side::C { continue; }
            let Some(g) = geom_score(self.rig, kind, side, b) else { continue };
            let n = name_score(kind, ni);
            if ni.junk { continue; }
            let h = hier(b);
            let score = 0.6 * n + 0.25 * g + 0.15 * h;
            let why = format!("name {:.2} geom {:.2} hier {:.2}", n, g, h);
            if best.as_ref().map_or(true, |x| score > x.1 + if self.rig.is_ancestor(x.0, b) { 0.15 } else { 0.0 }) { best = Some((b, score, why)); }
        }
        best
    }
    fn assign(&mut self, canon: &str, b: usize, score: f64, why: String) {
        self.used[b] = true;
        self.map.insert(canon.to_string(), MapEntry { bone: self.rig.bones[b].name.clone(), score: (score * 100.0).round() / 100.0, why });
    }
    /// The single unused, non-junk child of `b`, looking through junk (twist) bones.
    fn next_in_chain(&self, b: usize) -> Option<usize> {
        let kids: Vec<usize> = self.rig.bones[b].children.iter().copied().filter(|&c| !self.used[c]).collect();
        let good: Vec<usize> = kids.iter().copied().filter(|&c| !self.info[c].junk).collect();
        if good.len() == 1 { return Some(good[0]); }
        if good.is_empty() && kids.len() == 1 { return self.next_in_chain(kids[0]); }
        None
    }
    fn get(&self, canon: &str) -> Option<usize> { self.map.get(canon).and_then(|e| self.rig.find(&e.bone)) }
}

pub fn auto_map(rig: &Rig) -> Profile {
    let mut info: Vec<NameInfo> = rig.bones.iter().map(|b| analyse_name(&b.name)).collect();
    // Propagate corrective/half subtrees (e.g. UE5/MetaHuman *_correctiveRoot_*, *_half_*) and
    // leaf muscle helpers under twist bones (e.g. upperarm_bicep_l) so they never pollute chains
    // or break finger traversal.
    let mut sub_junk = vec![false; rig.bones.len()];
    for i in 0..rig.bones.len() {
        let is_sub_root = info[i].tokens.iter().any(|t| t == "corrective" || t == "half");
        let parent_sub = rig.bones[i].parent.map_or(false, |p| sub_junk[p]);
        if is_sub_root || parent_sub {
            sub_junk[i] = true;
            info[i].junk = true;
        } else if rig.bones[i].children.is_empty() {
            if let Some(p) = rig.bones[i].parent {
                if info[p].tokens.iter().any(|t| t == "twist") {
                    info[i].junk = true;
                }
            }
        }
    }
    let mut m = Mapper { rig, info, used: vec![false; rig.bones.len()], map: BTreeMap::new(), warnings: vec![] };
    let all: Vec<usize> = (0..rig.bones.len()).collect();
    const MIN: f64 = 0.3;

    // forward axis sanity: toes/feet should point to -Y
    // hips: name + geometry + "has many descendants"
    let n = rig.bones.len() as f64;
    let hips = m.best(Kind::Hips, Side::C, &all, &|b| (rig.descendants(b).len() as f64 / n).min(1.0));
    let Some((hips, hs, hw)) = hips else {
        return finish(rig, m, vec!["no hips candidate found".into()]);
    };
    m.assign("hips", hips, hs, hw);
    let below_hips = rig.descendants(hips);
    let hier_under = |a: usize| move |b: usize| rig.depth_below(a, b).map_or(0.0, |d| 1.0 / d as f64);

    for (side, sfx) in [(Side::L, ".L"), (Side::R, ".R")] {
        // legs, top down
        let mut anc = hips;
        for (kind, base, maxd) in [(Kind::UpperLeg, "upper_leg", 3), (Kind::LowerLeg, "lower_leg", 3), (Kind::Foot, "foot", 3), (Kind::Toes, "toes", 2)] {
            let cands: Vec<usize> = rig.descendants(anc).into_iter().filter(|&b| rig.depth_below(anc, b).unwrap() <= maxd).collect();
            if let Some((b, s, w)) = m.best(kind, side, &cands, &hier_under(anc)) {
                if s >= MIN { m.assign(&format!("{base}{sfx}"), b, s, w); anc = b; continue; }
            }
            if anc != hips { if let Some(b) = m.next_in_chain(anc) { m.assign(&format!("{base}{sfx}"), b, 0.3, "next bone down the limb (no name match)".into()); anc = b; continue; } }
            break;
        }
        // arms: upper arm anywhere below hips, then down
        if let Some((b, s, w)) = m.best(Kind::UpperArm, side, &below_hips, &|_| 0.5) {
            if s >= MIN {
                m.assign(&format!("upper_arm{sfx}"), b, s, w);
                let mut anc = b;
                for (kind, base) in [(Kind::LowerArm, "lower_arm"), (Kind::Hand, "hand")] {
                    let cands: Vec<usize> = rig.descendants(anc).into_iter().filter(|&c| rig.depth_below(anc, c).unwrap() <= 3).collect();
                    if let Some((c, s, w)) = m.best(kind, side, &cands, &hier_under(anc)) {
                        if s >= MIN { m.assign(&format!("{base}{sfx}"), c, s, w); anc = c; continue; }
                    }
                    if let Some(c) = m.next_in_chain(anc) { m.assign(&format!("{base}{sfx}"), c, 0.3, "next bone down the limb (no name match)".into()); anc = c; continue; }
                    break;
                }
            }
        }
    }
    // torso: path from hips to the bone where the arms branch
    let (ual, uar) = (m.get("upper_arm.L"), m.get("upper_arm.R"));
    let mut branch = None;
    if let (Some(l), Some(r)) = (ual, uar) {
        let mut p = rig.bones[l].parent;
        while let Some(pp) = p { if rig.is_ancestor(pp, r) { branch = Some(pp); break; } p = rig.bones[pp].parent; }
        // shoulders: the bones between branch and upper arm (take the one directly above the arm)
        for (ua, canon, side) in [(l, "shoulder.L", Side::L), (r, "shoulder.R", Side::R)] {
            if let Some(p) = rig.bones[ua].parent {
                if Some(p) != branch && !m.used[p] && !m.info[p].junk {
                    let nsc = name_score(Kind::Shoulder, &m.info[p]);
                    let g = geom_score(rig, Kind::Shoulder, side, p).unwrap_or(0.0);
                    m.assign(canon, p, 0.6 * nsc + 0.25 * g + 0.15, format!("parent of upper arm, name {:.2} geom {:.2}", nsc, g));
                }
            }
        }
    }
    if let Some(br) = branch {
        if br != hips && rig.is_ancestor(hips, br) {
            let mut path = vec![br];
            let mut p = rig.bones[br].parent;
            while let Some(pp) = p { if pp == hips { break; } path.push(pp); p = rig.bones[pp].parent; }
            path.reverse();
            let path: Vec<usize> = path.into_iter().filter(|&b| !m.info[b].junk).collect();
            let k = path.len();
            let picks: Vec<(&str, usize)> = match k {
                0 => vec![],
                1 => vec![("spine", path[0])],
                2 => vec![("spine", path[0]), ("chest", path[1])],
                _ => vec![("spine", path[0]), ("chest", path[k / 2]), ("upper_chest", path[k - 1])],
            };
            for (c, b) in picks { m.assign(c, b, 0.9, format!("torso path position ({} bones between hips and arms)", k)); }
            if k > 3 { m.warnings.push(format!("{} torso bones; {} are unmapped and follow their parents rigidly", k, k - 3)); }
        } else if br == hips {
            m.warnings.push("arms attach directly to hips; no spine mapped".into());
        }
        // head: best below branch, not in the arms
        let cands: Vec<usize> = rig.descendants(br).into_iter()
            .filter(|&b| ual.map_or(true, |a| !rig.is_ancestor(a, b)) && uar.map_or(true, |a| !rig.is_ancestor(a, b))
                && m.get("shoulder.L").map_or(true, |a| !rig.is_ancestor(a, b) && a != b)
                && m.get("shoulder.R").map_or(true, |a| !rig.is_ancestor(a, b) && a != b))
            .collect();
        let mut head_pick = m.best(Kind::Head, Side::C, &cands, &|b| if rig.bones[b].children.iter().all(|&c| rig.descendants(c).len() < 4) { 0.6 } else { 0.3 }).filter(|x| x.1 >= MIN);
        if head_pick.is_none() {
            // no name: climb the centre chain above the arm branch; the head is where it ends or fans out
            let mut cur = br;
            let mut steps = 0;
            loop {
                let kids: Vec<usize> = rig.bones[cur].children.iter().copied().filter(|c| cands.contains(c) && !m.used[*c] && !m.info[*c].junk && m.info[*c].side == Side::C).collect();
                if steps > 0 && kids.len() > 3 { break; }
                let up: Vec<usize> = kids.into_iter().filter(|&c| { let d = rig.bones[c].head - rig.bones[cur].head; d.length() > 1e-6 && d.normalize().z > 0.7 }).collect();
                let Some(&next) = up.iter().max_by_key(|&&c| rig.descendants(c).len()) else { break };
                cur = next; steps += 1;
            }
            if steps > 0 { head_pick = Some((cur, 0.4, "top of the centre chain above the arms (no name match)".into())); }
        }
        if let Some((h, s, w)) = head_pick {
            if s >= MIN {
                m.assign("head", h, s, w);
                // neck: first unused bone on the path branch -> head
                let mut path = vec![];
                let mut p = rig.bones[h].parent;
                while let Some(pp) = p { if pp == br { break; } path.push(pp); p = rig.bones[pp].parent; }
                if let Some(&nb) = path.last() { if !m.used[nb] { m.assign("neck", nb, 0.85, "first bone between chest and head".into()); } }
                if path.len() > 1 { m.warnings.push(format!("{} neck bones; only the first is mapped", path.len())); }
                let hc = rig.descendants(h);
                if let Some((j, s, w)) = m.best(Kind::Jaw, Side::C, &hc, &hier_under(h)) { if s >= 0.5 { m.assign("jaw", j, s, w); } }
                for (side, canon) in [(Side::L, "eye.L"), (Side::R, "eye.R")] {
                    if let Some((e, s, w)) = m.best(Kind::Eye, side, &hc, &hier_under(h)) { if s >= 0.5 { m.assign(canon, e, s, w); } }
                }
            }
        }
    }
    // fingers
    for (side, sfx) in [(Side::L, ".L"), (Side::R, ".R")] {
        let Some(hand) = m.get(&format!("hand{sfx}")) else { continue };
        map_fingers(&mut m, hand, side, sfx);
    }
    finish(rig, m, vec![])
}

fn is_finger_helper(ni: &NameInfo) -> bool {
    ni.junk || ni.tokens.iter().any(|t| matches!(t.as_str(), "side" | "inn" | "in" | "out" | "inner" | "outer" | "palm"))
}

fn finger_chain_from(rig: &Rig, info: &[NameInfo], start: usize) -> Vec<usize> {
    let mut v = vec![start];
    let mut cur = start;
    loop {
        let kids: Vec<usize> = rig.bones[cur].children.iter().copied().filter(|&c| !info[c].junk).collect();
        let next = match kids.len() {
            0 => None,
            1 => Some(kids[0]),
            _ => {
                let main: Vec<usize> = kids.iter().copied().filter(|&c| !is_finger_helper(&info[c])).collect();
                if main.len() == 1 {
                    Some(main[0])
                } else {
                    let with_kids: Vec<usize> = kids.into_iter().filter(|&c| !rig.bones[c].children.is_empty()).collect();
                    if with_kids.len() == 1 { Some(with_kids[0]) } else { None }
                }
            }
        };
        let Some(n) = next else { break };
        cur = n;
        v.push(cur);
    }
    v
}

fn map_fingers(m: &mut Mapper, hand: usize, side: Side, sfx: &str) {
    let rig = m.rig;
    let _ = side;
    // finger roots: descendants of hand within 2 levels that start a chain of >= 2 bones
    let mut roots: Vec<Vec<usize>> = vec![];
    for &c in &rig.bones[hand].children {
        if m.info[c].junk && !m.info[c].joined.contains("thumb") { continue; }
        let ch = finger_chain_from(rig, &m.info, c);
        if ch.len() >= 2 { roots.push(ch); }
        else if rig.bones[c].children.len() > 1 { // palm bone fanning out
            for &cc in &rig.bones[c].children {
                if m.info[cc].junk { continue; }
                let ch = finger_chain_from(rig, &m.info, cc);
                if ch.len() >= 2 { roots.push(ch); }
            }
        }
    }
    if roots.is_empty() { return; }
    let label = |m: &Mapper, ch: &Vec<usize>| -> Option<usize> { // 0 thumb, 1..4 fingers
        let j = &ch.iter().map(|&b| m.info[b].joined.clone()).collect::<Vec<_>>().join(" ");
        if j.contains("thumb") { Some(0) } else if j.contains("index") { Some(1) } else if j.contains("middle") || j.contains("mid") { Some(2) }
        else if j.contains("ring") { Some(3) } else if j.contains("pinky") || j.contains("little") { Some(4) } else { None }
    };
    let mut slots: [Option<(Vec<usize>, &'static str)>; 5] = [None, None, None, None, None];
    let mut unnamed = vec![];
    for ch in roots { match label(m, &ch) { Some(i) if slots[i].is_none() => slots[i] = Some((ch, "name")), _ => unnamed.push(ch) } }
    if slots.iter().all(|s| s.is_none()) && unnamed.len() >= 4 {
        // structural fallback: thumb deviates most from the hand direction; others ordered front (-Y) to back
        let hd = rig.dir(hand);
        if unnamed.len() >= 5 {
            let (ti, _) = unnamed.iter().enumerate().map(|(i, ch)| (i, rig.dir(ch[0]).dot(hd))).fold((0, f64::MAX), |a, b| if b.1 < a.1 { b } else { a });
            slots[0] = Some((unnamed.remove(ti), "structure"));
        }
        unnamed.sort_by(|a, b| rig.bones[a[0]].head.y.partial_cmp(&rig.bones[b[0]].head.y).unwrap());
        for (i, ch) in unnamed.into_iter().take(4).enumerate() { slots[i + 1] = Some((ch, "structure")); }
        m.warnings.push(format!("fingers{sfx} mapped from structure, not names; check the order"));
    }
    for (i, slot) in slots.into_iter().enumerate() {
        let Some((ch, how)) = slot else { continue };
        let score = if how == "name" { 0.9 } else { 0.5 };
        if i == 0 {
            let ch: Vec<usize> = ch.into_iter().filter(|&b| !m.info[b].joined.contains("palm")).take(3).collect();
            let names: &[&str] = if ch.len() >= 3 { &canon::THUMB } else { &canon::THUMB[1..] };
            for (b, n) in ch.iter().zip(names) { m.assign(&format!("thumb_{n}{sfx}"), *b, score, format!("finger chain by {how}")); }
        } else {
            // a 4-bone chain either starts with a metacarpal (skip it) or ends with a tip nub (drop it)
            let meta = { let j = &m.info[ch[0]].joined; j.contains("meta") || j.contains("palm") };
            let ch: Vec<usize> = if ch.len() >= 4 && meta { ch[1..4].to_vec() } else { ch.into_iter().take(3).collect() };
            for (b, n) in ch.iter().zip(canon::PHAL) { m.assign(&format!("{}_{n}{sfx}", canon::FINGERS[i - 1]), *b, score, format!("finger chain by {how}")); }
        }
    }
    // Mark leaf helper bones hanging off mapped finger joints (e.g. *_side_out_l, *_palmMid_l)
    // as junk so they don't appear as stray 1-bone chains.
    for b in rig.descendants(hand) {
        if !m.used[b] && rig.bones[b].children.is_empty() && is_finger_helper(&m.info[b]) {
            if let Some(p) = rig.bones[b].parent {
                if m.used[p] { m.info[b].junk = true; }
            }
        }
    }
}

fn finish(rig: &Rig, mut m: Mapper, mut extra: Vec<String>) -> Profile {
    // Is this really an upright humanoid? Required bones present, and the torso rises from hips to arms.
    let mut missing = vec![];
    for (n, _, _, req) in canon::all_canon_names() { if req && !m.map.contains_key(&n) { missing.push(n); } }
    let upright = match (m.get("hips"), m.get("head")) {
        (Some(h), Some(t)) => (rig.bones[t].head - rig.bones[h].head).normalize_or_zero().z > 0.6,
        _ => false,
    };
    let humanoid = missing.is_empty() && upright;
    if !humanoid {
        let had = m.map.len();
        m.map.clear();
        for u in m.used.iter_mut() { *u = false; }
        m.warnings.clear();
        extra.clear();
        m.warnings.push(if had > 8 && !upright { "bone names look humanoid but the body is not upright; treated as a creature rig (chains only)".to_string() }
            else { format!("not a humanoid (missing: {}); treated as a creature rig: every bone is in a named chain", missing.join(" ")) });
    }
    // Every remaining animatable bone goes into a named chain (a run of single-child bones).
    let mut chains: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mixed = rig.bones.iter().any(|b| b.deform) && rig.bones.iter().any(|b| !b.deform);
    let eligible: Vec<bool> = (0..rig.bones.len()).map(|b| !m.used[b] && !m.info[b].junk && (rig.bones[b].deform || !mixed)).collect();
    let elig_kids = |b: usize| -> Vec<usize> { rig.bones[b].children.iter().copied().filter(|&c| eligible[c]).collect() };
    // A lone child that starts well away from its parent's tail branches off (a jaw under a head):
    // it starts its own chain instead of continuing the parent's, so `chain:neck` never opens the mouth.
    let continues = |p: usize, c: usize| (rig.bones[c].head - rig.bones[p].tail).length() <= 0.5 * rig.len(p).max(1e-9);
    for b in 0..rig.bones.len() {
        if !eligible[b] { continue; }
        if let Some(p) = rig.bones[b].parent { if eligible[p] && elig_kids(p).len() == 1 && continues(p, b) { continue; } }
        let mut ch = vec![b];
        let mut cur = b;
        loop { let k = elig_kids(cur); if k.len() != 1 || !continues(cur, k[0]) { break; } cur = k[0]; ch.push(cur); }
        let ni = &m.info[b];
        let alpha = |t: &String| !t.chars().all(|c| c.is_ascii_digit());
        let mut common: Vec<String> = vec![];
        for (i, t) in ni.tokens.iter().enumerate() {
            if ch.iter().all(|&c| m.info[c].tokens.get(i) == Some(t)) { if alpha(t) { common.push(t.clone()); } } else { break; }
        }
        let stem = if !common.is_empty() { common.join("_") } else { let s = strip_digits(&ni.joined); if s.is_empty() { "chain".to_string() } else { s } };
        let sfx = match ni.side { Side::L => ".L", Side::R => ".R", Side::C => "" };
        let mut name = format!("{stem}{sfx}");
        let mut k = 2;
        while chains.contains_key(&name) { name = format!("{stem}{k}{sfx}"); k += 1; }
        chains.insert(name, ch.iter().map(|&c| rig.bones[c].name.clone()).collect());
    }
    // body root: hips, or the deepest bone that still carries at least 80% of the skeleton
    let root_bone = match m.get("hips") {
        Some(h) => Some(h),
        None => {
            let total = rig.bones.len();
            let mut best: Option<usize> = None;
            for b in 0..total { if !eligible[b] { continue; } if (rig.descendants(b).len() + 1) * 10 >= total * 8 || best.is_none() && rig.bones[b].parent.is_none() { if best.map_or(true, |x| rig.is_ancestor(x, b)) { best = Some(b); } } }
            best.or((0..total).find(|&b| eligible[b]))
        }
    }.map(|b| rig.bones[b].name.clone());
    let unmapped_required: Vec<String> = if humanoid { vec![] } else { missing };
    let facing = facing_of(rig, &m, humanoid);
    if facing == "+Y" { extra.push("the character faces +Y; the core turns it around internally so fwd, side and the preview views mean its own front".into()); }
    if let Some(n) = &rig.unit_note { extra.push(n.clone()); }
    if rig.tails_fixed > 0 { extra.push(format!("{} bone tails looked wrong and were rebuilt from child positions", rig.tails_fixed)); }
    m.warnings.extend(extra);
    Profile {
        format: "jm.profile/1".into(), rig_name: rig.name.clone(), rig_fingerprint: rig.fingerprint.clone(),
        height: (rig.height * 1000.0).round() / 1000.0, map: m.map, chains, humanoid, root_bone, unmapped_required, warnings: m.warnings,
        facing,
    }
}

/// "-Y" or "+Y": which way the character looks. Humanoids: where the feet point. Creatures: which
/// end the head is at (named head/skull/neck/jaw/snout bones against tail bones, or the body root),
/// else where the paws and feet point.
fn facing_of(rig: &Rig, m: &Mapper, humanoid: bool) -> String {
    let plus = |b: bool| if b { "+Y".to_string() } else { "-Y".to_string() };
    if humanoid {
        let ys: Vec<f64> = ["foot.L", "foot.R"].iter().filter_map(|f| m.get(f)).map(|b| rig.dir(b).y).collect();
        return plus(!ys.is_empty() && ys.iter().sum::<f64>() / ys.len() as f64 > 0.3);
    }
    let has = |b: usize, words: &[&str]| m.info[b].tokens.iter().any(|t| words.iter().any(|w| t == w));
    let mean_y = |words: &[&str]| -> Option<f64> {
        let v: Vec<f64> = (0..rig.bones.len()).filter(|&b| has(b, words)).map(|b| rig.bones[b].head.y).collect();
        if v.is_empty() { None } else { Some(v.iter().sum::<f64>() / v.len() as f64) }
    };
    let front = mean_y(&["head", "skull", "neck", "jaw", "mandible", "snout", "muzzle", "nose"]);
    let back = mean_y(&["tail"]);
    let span = rig.bones.iter().map(|b| b.head.y).fold(f64::MIN, f64::max) - rig.bones.iter().map(|b| b.head.y).fold(f64::MAX, f64::min);
    if let (Some(f), Some(b)) = (front, back) { if (f - b).abs() > 0.1 * span { return plus(f > b); } }
    let paws: Vec<f64> = (0..rig.bones.len()).filter(|&b| has(b, &["paw", "foot", "hoof", "toe", "toes"])).map(|b| rig.dir(b).y).collect();
    if !paws.is_empty() { let y = paws.iter().sum::<f64>() / paws.len() as f64; if y.abs() > 0.3 { return plus(y > 0.0); } }
    "-Y".into()
}

pub fn profile_summary(p: &Profile) -> String {
    let mut s = format!("rig {} height {:.2}m | {} | {} canonical bones, {} chains | root bone: {}\n", p.rig_name, p.height,
        if p.humanoid { "humanoid" } else { "creature (generic)" }, p.map.len(), p.chains.len(), p.root_bone.clone().unwrap_or("none".into()));
    if p.humanoid {
        let core: Vec<String> = ["hips", "spine", "chest", "upper_chest", "neck", "head", "jaw", "shoulder.L", "upper_arm.L", "lower_arm.L", "hand.L", "upper_leg.L", "lower_leg.L", "foot.L", "toes.L"]
            .iter().filter_map(|k| p.map.get(*k).map(|e| format!("{k}={}", e.bone))).collect();
        s += &format!("map: {}\n", core.join(" "));
        let cnt = |sfx: &str| p.map.keys().filter(|k| k.ends_with(sfx) && (k.contains("proximal") || k.contains("distal") || k.contains("intermediate") || k.contains("metacarpal"))).count();
        s += &format!("fingers: L {}/15 R {}/15\n", cnt(".L"), cnt(".R"));
    }
    if !p.chains.is_empty() {
        let shown: Vec<String> = p.chains.iter().take(40).map(|(k, v)| if v.len() == 1 { k.clone() } else { format!("{k}[{}]", v.len()) }).collect();
        s += &format!("chains: {}{}\n", shown.join(" "), if p.chains.len() > 40 { format!(" (+{} more; see the profile)", p.chains.len() - 40) } else { String::new() });
    }
    let low: Vec<String> = p.map.iter().filter(|(_, e)| e.score < 0.45).map(|(k, e)| format!("{k}={}({:.2})", e.bone, e.score)).collect();
    if !low.is_empty() { s += &format!("low confidence: {}\n", low.join(" ")); }
    for w in &p.warnings { s += &format!("warn: {w}\n"); }
    s
}

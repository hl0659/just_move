//! Motion language: tokenizer, parser and AST. Grammar is documented in docs/LANGUAGE.md.

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Time { Sec(f64), Frame(f64) }
impl Time { pub fn secs(self, fps: f64) -> f64 { match self { Time::Sec(s) => s, Time::Frame(f) => f / fps } } }

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Len { pub v: f64, pub meters: bool }

#[derive(Clone, Debug, PartialEq)]
pub struct Assign { pub sel: String, pub vals: Vec<(String, Len)> }

#[derive(Clone, Debug, PartialEq)]
pub enum PoseRef { Name(String), Inline(Vec<Assign>) }

#[derive(Clone, Debug, PartialEq)]
pub enum Stmt {
    Clip { name: String, fps: f64, len: Time, base: String },
    Pose { name: String, parent: Option<String>, assigns: Vec<Assign> },
    At { t: Time, pose: PoseRef, ease: String, overshoot: f64, settle: Option<Time>, only: Option<Vec<String>> },
    Contact { eff: String, t0: Time, t1: Time, rest: bool },
    Step { eff: String, t0: Time, t1: Time, by: [Len; 2], lift: Len, peak: Option<f64> },
    Reach { eff: String, t0: Time, t1: Time, anchor: Option<String>, off: [Len; 3], blend: Option<Time> },
    Lag { sels: Vec<String>, t: Time, step: bool },
    Spring { sels: Vec<String>, f: f64, z: f64 },
    Shake { sels: Vec<String>, dof: String, amp: f64, freq: f64, t0: Time, t1: Time, seed: u64 },
    Osc { sels: Vec<String>, dof: String, amp: f64, freq: f64, phase: f64, t0: Time, t1: Time },
    /// A timing curve on one joint value, added on top of the keys: rises from 0 to `amp` from `t0`
    /// over `rise`, and falls back to 0 so it is 0 again at `t1` (falling over `fall`), unless `hold`.
    Curve { sels: Vec<String>, dof: String, amp: Len, t0: Time, t1: Time, rise: Option<Time>, rise_ease: String, fall: Option<Time>, fall_ease: String, hold: bool },
    /// Each joint's keys arrive later the further the joint is from the root: `t` per level.
    Stagger { t: Time },
    Wave { sel: String, dof: String, amp: f64, freq: f64, phase: f64, t0: Time, t1: Time },
    Mark { t: Time, name: String },
    Physics { mass: f64, stiff: f64, loose: f64, helper: f64 },
    Ref { name: String, path: String },
    Layer { name: String, t0: Time, t1: Time, from: Time, speed: f64, gain: f64, contacts: bool },
    Limb { sels: Vec<String>, state: String, t0: Time, t1: Time, opts: LimbOpts },
    Move { t0: Time, t1: Time, by: [Len; 3], ease: String },
    Phase { name: String, t0: Time, t1: Time, g: f64 },
    Balance { t0: Time, t1: Time, margin: Len },
    /// leap, pounce, shakeoff: expanded into ordinary statements before compiling (see recipes.rs)
    Recipe { kind: String, t0: Time, t1: Option<Time>, opts: Vec<(String, String)> },
}

/// Options of a `limb` statement; None means "the preset's value".
#[derive(Clone, Debug, PartialEq, Default)]
pub struct LimbOpts {
    pub fold: Option<f64>,
    pub aim: Option<[f64; 3]>,
    pub curl: Option<bool>,
    pub tin: Option<Time>,
    pub tout: Option<Time>,
    pub drive: Option<String>,
    pub alt: Option<String>,
    pub alt_aim: Option<[f64; 3]>,
    pub freq: Option<f64>,
    pub ease: Option<String>,
    pub rest: bool,
}


#[derive(Clone, Debug, PartialEq)]
enum Tok { W(String), LB, RB, LP, RP, Sep }

fn tokenize(src: &str) -> Vec<Tok> {
    let mut out = vec![];
    for line in src.lines() {
        // lines copied from `show` start with "#N "; accept them
        let line = { let t = line.trim_start(); match t.strip_prefix('#') { Some(r) => { let d = r.chars().take_while(|c| c.is_ascii_digit()).count(); if d > 0 && r[d..].starts_with(' ') { &r[d..] } else { line } } None => line } };
        let line = { let mut q = false; let mut end = line.len(); for (i, c) in line.char_indices() { if c == '"' { q = !q; } else if c == '#' && !q { end = i; break; } } &line[..end] };
        let mut cur = String::new();
        let flush = |cur: &mut String, out: &mut Vec<Tok>| { if !cur.is_empty() { out.push(Tok::W(std::mem::take(cur))); } };
        let mut quoted = false;
        for c in line.chars() {
            if c == '"' { quoted = !quoted; continue; }
            if quoted { cur.push(c); continue; }
            match c {
                '{' => { flush(&mut cur, &mut out); out.push(Tok::LB) }
                '}' => { flush(&mut cur, &mut out); out.push(Tok::RB) }
                '(' => { flush(&mut cur, &mut out); out.push(Tok::LP) }
                ')' => { flush(&mut cur, &mut out); out.push(Tok::RP) }
                ';' => { flush(&mut cur, &mut out); out.push(Tok::Sep) }
                c if c.is_whitespace() => flush(&mut cur, &mut out),
                c => cur.push(c),
            }
        }
        flush(&mut cur, &mut out);
        out.push(Tok::Sep);
    }
    out
}

struct P { t: Vec<Tok>, i: usize }

impl P {
    fn peek(&self) -> Option<&Tok> { self.t.get(self.i) }
    fn word(&mut self, what: &str) -> Result<String, String> {
        match self.t.get(self.i) { Some(Tok::W(w)) => { self.i += 1; Ok(w.clone()) } other => Err(format!("expected {what}, found {}", show(other))) }
    }
    fn peek_word(&self) -> Option<&str> { match self.peek() { Some(Tok::W(w)) => Some(w.as_str()), _ => None } }
    fn eat_word(&mut self, w: &str) -> bool { if self.peek_word() == Some(w) { self.i += 1; true } else { false } }
    fn expect_word(&mut self, w: &str) -> Result<(), String> { if self.eat_word(w) { Ok(()) } else { Err(format!("expected '{w}', found {}", show(self.peek()))) } }
    fn num(&mut self, what: &str) -> Result<f64, String> {
        let w = self.word(what)?;
        w.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or(format!("expected a number for {what}, found '{w}'"))
    }
    fn len(&mut self, what: &str) -> Result<Len, String> { let w = self.word(what)?; parse_len(&w).ok_or(format!("expected a number for {what}, found '{w}'")) }
    fn time(&mut self) -> Result<Time, String> { let w = self.word("a time like 0.5s or 12f")?; parse_time(&w) }
    fn range(&mut self) -> Result<(Time, Time), String> {
        let w = self.word("a time range like 0.5s..1.2s")?;
        let (a, b) = w.split_once("..").ok_or(format!("expected a time range like 0.5s..1.2s, found '{w}'"))?;
        Ok((parse_time(a)?, parse_time(b)?))
    }
    fn triple(&mut self, what: &str) -> Result<[f64; 3], String> {
        if self.peek() != Some(&Tok::LP) { return Err(format!("{what} needs (OUT FWD UP)")); }
        self.i += 1;
        let v = [self.num(what)?, self.num(what)?, self.num(what)?];
        if self.peek() != Some(&Tok::RP) { return Err(format!("expected ')' after 3 numbers for {what}")); }
        self.i += 1;
        Ok(v)
    }
    fn skip_seps(&mut self) { while self.peek() == Some(&Tok::Sep) { self.i += 1; } }
    fn sels(&mut self) -> Result<Vec<String>, String> { Ok(self.word("a selector")?.split(',').filter(|s| !s.is_empty()).map(|s| s.to_string()).collect()) }
    fn end(&mut self) -> Result<(), String> {
        match self.peek() { None | Some(Tok::Sep) => Ok(()), other => Err(format!("unexpected {} at end of statement", show(other))) }
    }
    fn assigns(&mut self) -> Result<Vec<Assign>, String> {
        // after '{'
        let mut out = vec![];
        loop {
            self.skip_seps();
            match self.peek() {
                Some(Tok::RB) => { self.i += 1; return Ok(out); }
                None => return Err("missing '}'".into()),
                _ => {}
            }
            let sel = self.word("a selector")?;
            let mut vals = vec![];
            while let Some(Tok::W(_)) = self.peek() {
                let dof = self.word("a joint value name")?;
                if dof.parse::<f64>().is_ok() { return Err(format!("expected a value name after '{sel}', found number '{dof}'")); }
                let v = self.len(&format!("{sel} {dof}"))?;
                vals.push((dof, v));
            }
            if vals.is_empty() { return Err(format!("'{sel}' has no values (write e.g. '{sel} bend 20')")); }
            out.push(Assign { sel, vals });
        }
    }
    fn stmt(&mut self) -> Result<Stmt, String> {
        let kw = self.word("a statement")?;
        let s = match kw.as_str() {
            "clip" => {
                let name = self.word("clip name")?;
                let (mut fps, mut len, mut base) = (30.0, Time::Sec(2.0), "stand".to_string());
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    match k.as_str() {
                        "fps" => fps = self.num("fps")?,
                        "len" => len = self.time()?,
                        "base" => base = self.word("base pose")?,
                        _ => return Err(format!("unknown clip option '{k}' (fps, len, base)")),
                    }
                }
                if !(1.0..=240.0).contains(&fps) { return Err("fps must be 1..240".into()); }
                Stmt::Clip { name, fps, len, base }
            }
            "pose" => {
                let name = self.word("pose name")?;
                let parent = if self.eat_word(":") { Some(self.word("parent pose")?) } else { None };
                if self.peek() != Some(&Tok::LB) { return Err(format!("expected '{{' after pose {name}")); }
                self.i += 1;
                Stmt::Pose { name, parent, assigns: self.assigns()? }
            }
            "at" => {
                let t = self.time()?;
                let pose = if self.peek() == Some(&Tok::LB) { self.i += 1; PoseRef::Inline(self.assigns()?) } else { PoseRef::Name(self.word("pose name or '{'")?) };
                let (mut ease, mut overshoot, mut settle, mut only) = ("inout".to_string(), 0.0, None, None);
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    match k.as_str() {
                        "ease" => { ease = self.word("easing")?; if !EASES.contains(&ease.as_str()) { return Err(format!("unknown easing '{ease}' ({})", EASES.join(" "))); } }
                        "overshoot" => overshoot = self.num("overshoot")?,
                        "settle" => settle = Some(self.time()?),
                        "only" => only = Some(self.sels()?),
                        _ => return Err(format!("unknown 'at' option '{k}' (ease, overshoot, settle, only)")),
                    }
                }
                Stmt::At { t, pose, ease, overshoot, settle, only }
            }
            "contact" => { let eff = self.word("effector")?; let (t0, t1) = self.range()?; let rest = self.eat_word("rest"); Stmt::Contact { eff, t0, t1, rest } }
            "step" => {
                let eff = self.word("effector")?;
                let (t0, t1) = self.range()?;
                self.expect_word("by")?;
                if self.peek() != Some(&Tok::LP) { return Err("step needs 'by (LEFT FWD)'".into()); }
                self.i += 1;
                let by = [self.len("step left")?, self.len("step forward")?];
                if self.peek() != Some(&Tok::RP) { return Err("expected ')' after 2 step distances (left fwd)".into()); }
                self.i += 1;
                let mut lift = Len { v: 0.04, meters: false };
                let mut peak = None;
                loop {
                    if self.eat_word("lift") { lift = self.len("lift")?; }
                    else if self.eat_word("peak") {
                        let p = self.num("peak")?;
                        if !(p > 0.0 && p < 1.0) { return Err(format!("step peak is a share of the step's time, between 0 and 1 (got {p})")); }
                        peak = Some(p);
                    } else { break; }
                }
                Stmt::Step { eff, t0, t1, by, lift, peak }
            }
            "reach" => {
                let eff = self.word("effector")?;
                let (t0, t1) = self.range()?;
                self.expect_word("to")?;
                let mut anchor = None;
                if let Some(w) = self.peek_word() { let w = w.to_string(); self.i += 1; anchor = Some(w.trim_end_matches('+').to_string()); }
                let mut off = [Len { v: 0.0, meters: false }; 3];
                if self.peek() == Some(&Tok::LP) {
                    self.i += 1;
                    for o in off.iter_mut() { *o = self.len("point coordinate")?; }
                    if self.peek() != Some(&Tok::RP) { return Err("expected ')' after 3 coordinates".into()); }
                    self.i += 1;
                } else if anchor.is_none() { return Err("reach needs a target: 'to (x y z)' or 'to head+(x y z)'".into()); }
                let blend = if self.eat_word("blend") { Some(self.time()?) } else { None };
                Stmt::Reach { eff, t0, t1, anchor, off, blend }
            }
            "curve" => {
                let sels = self.sels()?;
                let dof = self.word("joint value name")?;
                let amp = self.len("curve amount")?;
                let (t0, t1) = self.range()?;
                let (mut rise, mut rise_ease, mut fall, mut fall_ease, mut hold) = (None, "inout".to_string(), None, "inout".to_string(), false);
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    let ease_after = |p: &mut P| -> Option<String> { let w = p.peek_word()?.to_string(); if EASES.contains(&w.as_str()) { p.i += 1; Some(w) } else { None } };
                    match k.as_str() {
                        "rise" => { rise = Some(self.time()?); if let Some(e) = ease_after(self) { rise_ease = e; } }
                        "fall" => { fall = Some(self.time()?); if let Some(e) = ease_after(self) { fall_ease = e; } }
                        "hold" => hold = true,
                        _ => return Err(format!("unknown curve option '{k}' (rise T [EASE], fall T [EASE], hold)")),
                    }
                }
                Stmt::Curve { sels, dof, amp, t0, t1, rise, rise_ease, fall, fall_ease, hold }
            }
            "stagger" => Stmt::Stagger { t: self.time()? },
            "lag" => { let sels = self.sels()?; let t = self.time()?; let step = self.eat_word("step"); Stmt::Lag { sels, t, step } }
            "spring" => {
                let sels = self.sels()?;
                let (mut f, mut z) = (3.0, 0.4);
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    match k.as_str() { "f" => f = self.num("f")?, "z" => z = self.num("z")?, _ => return Err(format!("unknown spring option '{k}' (f, z)")) }
                }
                if f <= 0.0 || z < 0.0 { return Err("spring needs f > 0 and z >= 0".into()); }
                Stmt::Spring { sels, f, z }
            }
            "shake" | "osc" | "wave" => {
                let sels = self.sels()?;
                let dof = self.word("joint value name")?;
                let (mut amp, mut freq, mut phase, mut seed, mut range) = (5.0, 8.0, 0.0, 1u64, None);
                loop {
                    let Some(k) = self.peek_word().map(|s| s.to_string()) else { break };
                    self.i += 1;
                    match k.as_str() {
                        "amp" => amp = self.num("amp")?, "freq" => freq = self.num("freq")?,
                        "phase" => phase = self.num("phase")?, "seed" => seed = self.num("seed")? as u64,
                        _ if k.contains("..") => { self.i -= 1; range = Some(self.range()?); }
                        _ => return Err(format!("unknown {kw} option '{k}' (amp, freq, phase, seed, T0..T1)")),
                    }
                }
                let (t0, t1) = range.unwrap_or((Time::Sec(0.0), Time::Sec(1e9)));
                match kw.as_str() {
                    "shake" => Stmt::Shake { sels, dof, amp, freq, t0, t1, seed },
                    "osc" => Stmt::Osc { sels, dof, amp, freq, phase, t0, t1 },
                    _ => { if sels.len() != 1 { return Err("wave takes one chain selector".into()); } Stmt::Wave { sel: sels[0].clone(), dof, amp, freq, phase, t0, t1 } }
                }
            }
            "ref" => { let name = self.word("reference name")?; self.expect_word("from")?; Stmt::Ref { name, path: self.word("a file path")? } }
            "layer" => {
                let name = self.word("reference name")?;
                let (t0, t1) = self.range()?;
                let (mut from, mut speed, mut gain, mut contacts) = (Time::Sec(0.0), 1.0, 1.0, false);
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    match k.as_str() { "from" => from = self.time()?, "speed" => speed = self.num("speed")?, "gain" => gain = self.num("gain")?, "contacts" => contacts = true,
                        _ => return Err(format!("unknown layer option '{k}' (from, speed, gain, contacts)")) }
                }
                if speed <= 0.0 { return Err("layer speed must be > 0".into()); }
                Stmt::Layer { name, t0, t1, from, speed, gain, contacts }
            }
            "physics" => {
                let d = crate::physics::Opts::default();
                let (mut mass, mut stiff, mut loose, mut helper) = (d.mass, d.stiff, d.loose, d.helper);
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    match k.as_str() {
                        "mass" => mass = self.num("mass")?, "stiff" => stiff = self.num("stiff")?,
                        "loose" => loose = self.num("loose")?, "helper" => helper = self.num("helper")?,
                        _ => return Err(format!("unknown physics option '{k}' (mass, stiff, loose, helper)")),
                    }
                }
                if !(mass > 0.0 && stiff > 0.0 && loose > 0.0 && (0.0..=1.0).contains(&helper)) { return Err("physics needs mass, stiff, loose > 0 and helper 0..1".into()); }
                Stmt::Physics { mass, stiff, loose, helper }
            }
            "mark" => { let t = self.time()?; Stmt::Mark { t, name: self.word("marker name")? } }
            "limb" => {
                let sels = self.sels()?;
                let state = self.word("a limb state")?;
                if crate::limbs::preset(&state).is_none() { return Err(format!("unknown limb state '{state}' ({})", crate::limbs::PRESETS.join(" "))); }
                let (t0, t1) = self.range()?;
                let mut o = LimbOpts::default();
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    match k.as_str() {
                        "fold" => { let f = self.num("fold")?; if !(0.05..=1.0).contains(&f) { return Err(format!("fold is a share of the limb's length, 0.05 to 1 (got {f})")); } o.fold = Some(f); }
                        "aim" => o.aim = Some(self.triple("aim")?),
                        "curl" => o.curl = Some(true),
                        "keep" => o.curl = Some(false),
                        "in" => o.tin = Some(self.time()?),
                        "out" => o.tout = Some(self.time()?),
                        "drive" => { let d = self.word("drive")?; if !["active", "braced", "limp"].contains(&d.as_str()) { return Err(format!("drive is active, braced or limp (got '{d}')")); } o.drive = Some(d); }
                        "alt" => { if self.peek() == Some(&Tok::LP) { o.alt_aim = Some(self.triple("alt")?); } else { let a = self.word("alt state")?; if a != "mirror" && crate::limbs::preset(&a).is_none() { return Err(format!("alt takes a limb state, 'mirror' or an aim (OUT FWD UP), not '{a}'")); } o.alt = Some(a); } }
                        "freq" => { let f = self.num("freq")?; if f <= 0.0 { return Err("freq must be > 0".into()); } o.freq = Some(f); }
                        "ease" => { let e = self.word("easing")?; if !EASES.contains(&e.as_str()) { return Err(format!("unknown easing '{e}' ({})", EASES.join(" "))); } o.ease = Some(e); }
                        "rest" => o.rest = true,
                        _ => return Err(format!("unknown limb option '{k}' (fold, aim, curl, keep, in, out, drive, alt, freq, ease, rest)")),
                    }
                }
                Stmt::Limb { sels, state, t0, t1, opts: o }
            }
            "move" => {
                let (t0, t1) = self.range()?;
                self.expect_word("by")?;
                if self.peek() != Some(&Tok::LP) { return Err("move needs 'by (LEFT FWD UP)'".into()); }
                self.i += 1;
                let by = [self.len("move left")?, self.len("move forward")?, self.len("move up")?];
                if self.peek() != Some(&Tok::RP) { return Err("expected ')' after 3 distances (left fwd up)".into()); }
                self.i += 1;
                let ease = if self.eat_word("ease") { let e = self.word("easing")?; if !EASES.contains(&e.as_str()) { return Err(format!("unknown easing '{e}' ({})", EASES.join(" "))); } e } else { "inout".into() };
                Stmt::Move { t0, t1, by, ease }
            }
            "balance" => {
                let (t0, t1) = self.range()?;
                let margin = if self.eat_word("margin") { self.len("margin")? } else { Len { v: 0.02, meters: false } };
                Stmt::Balance { t0, t1, margin }
            }
            "phase" => {
                let name = self.word("phase name")?;
                let (t0, t1) = self.range()?;
                let g = if self.eat_word("g") { self.num("g")? } else { 9.81 };
                if g < 0.0 { return Err("g must be >= 0".into()); }
                Stmt::Phase { name, t0, t1, g }
            }
            "leap" | "pounce" | "shakeoff" => {
                let w = self.word("a time or range")?;
                let (t0, t1) = if let Some((a, b)) = w.split_once("..") { (parse_time(a)?, Some(parse_time(b)?)) } else { (parse_time(&w)?, None) };
                if kw == "shakeoff" && t1.is_none() { return Err("shakeoff takes a range, e.g. shakeoff 1s..2s".into()); }
                let mut opts = vec![];
                while let Some(k) = self.peek_word().map(|s| s.to_string()) {
                    self.i += 1;
                    let allowed: &[&str] = match kw.as_str() { "shakeoff" => &["freq", "amp"], _ => &["dist", "rise", "from", "miss"] };
                    if !allowed.contains(&k.as_str()) { return Err(format!("unknown {kw} option '{k}' ({})", allowed.join(", "))); }
                    let v = if k == "miss" { "1".to_string() } else { self.word(&k)? };
                    opts.push((k, v));
                }
                Stmt::Recipe { kind: kw.clone(), t0, t1, opts }
            }
            other => return Err(format!("unknown statement '{other}' (clip pose at contact step reach curve stagger lag spring shake osc wave mark ref layer limb move phase balance leap pounce shakeoff physics)")),
        };
        self.end()?;
        Ok(s)
    }
}

pub const EASES: [&str; 9] = ["linear", "in", "out", "inout", "in3", "out3", "inout3", "step", "snap"];

fn show(t: Option<&Tok>) -> String {
    match t { None | Some(Tok::Sep) => "end of line".into(), Some(Tok::W(w)) => format!("'{w}'"), Some(Tok::LB) => "'{'".into(), Some(Tok::RB) => "'}'".into(), Some(Tok::LP) => "'('".into(), Some(Tok::RP) => "')'".into() }
}

pub fn parse_time(w: &str) -> Result<Time, String> {
    let e = || format!("expected a time like 0.5s or 12f, found '{w}'");
    // "nan", "inf" and friends parse as f64 but would poison every later compile (NaN keys
    // cannot be sorted), so only finite numbers are times.
    let num = |n: &str| n.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(e);
    if let Some(n) = w.strip_suffix('s') { num(n).map(Time::Sec) }
    else if let Some(n) = w.strip_suffix('f') { num(n).map(Time::Frame) }
    else { Err(e()) }
}

fn parse_len(w: &str) -> Option<Len> {
    let num = |n: &str| n.parse::<f64>().ok().filter(|v| v.is_finite());
    if let Some(n) = w.strip_suffix('m') { num(n).map(|v| Len { v, meters: true }) } else { num(w).map(|v| Len { v, meters: false }) }
}

/// Parse a whole script (or a fragment of one or more statements) into statements with their
/// normalized single-line source text.
pub fn parse(src: &str) -> Result<Vec<(Stmt, String)>, String> {
    let toks = tokenize(src);
    let mut p = P { t: toks, i: 0 };
    let mut out = vec![];
    loop {
        p.skip_seps();
        if p.peek().is_none() { break; }
        let start = p.i;
        let s = p.stmt().map_err(|e| format!("statement {}: {e}", out.len() + 1))?;
        let text = render(&p.t[start..p.i]);
        out.push((s, text));
    }
    Ok(out)
}

fn render(toks: &[Tok]) -> String {
    let mut s = String::new();
    let mut depth = 0;
    for (i, t) in toks.iter().enumerate() {
        let piece = match t {
            Tok::W(w) => if w.contains(' ') || w.contains('#') { let (a, b) = w.split_once(':').unwrap_or(("", w)); if a.is_empty() { format!("\"{b}\"") } else { format!("{a}:\"{b}\"") } } else { w.clone() }, Tok::LB => { depth += 1; "{".into() } Tok::RB => { depth -= 1; "}".into() }
            Tok::LP => "(".into(), Tok::RP => ")".into(),
            Tok::Sep => { if depth > 0 && !matches!(toks.get(i + 1), Some(Tok::RB) | Some(Tok::Sep)) && !matches!(toks.get(i.wrapping_sub(1)), Some(Tok::LB)) { ";".into() } else { continue } }
        };
        let glue = matches!(t, Tok::RP | Tok::Sep) || s.ends_with('(') || (matches!(t, Tok::LP) && s.ends_with('+'));
        if !s.is_empty() && !glue { s.push(' '); }
        s += &piece;
    }
    s
}

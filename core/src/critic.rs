//! Critic pass: before a motion is shown to a person, a *separate* model looks at it against the
//! stated intent and a checklist, and sends concrete fix requests back to the authoring model.
//!
//! The core never calls a model itself. `package` writes everything a critic needs (key-moment
//! sheet, a dense filmstrip, motion graphs, measured facts, the prompt and a JSON answer schema)
//! into a folder. Whoever drives the tool runs the critic: a sub-agent of the host, another
//! provider through `tools/critic/jm_critic.py`, or any command set in `JM_CRITIC_CMD`.
//! `verdict` reads the critic's JSON back, checks it, stores it with the script version it
//! judged, and turns it into a fix list for the author.
use crate::checks;
use crate::compile::{Compiled, Solver};
use crate::lang::{self, PoseRef, Stmt};
use crate::render;
use glam::DVec3;
use serde_json::{json, Value};
use std::fs;
use std::path::Path;

/// A body part whose end point is tracked in the graphs.
struct Part { name: String, bone: usize, leg: bool }

/// Body type in words, and the parts worth graphing (legs first).
fn body_parts(s: &Solver) -> (String, Vec<Part>) {
    let h = s.rig.height.max(1e-9);
    let mut parts = vec![];
    let humanoid = ["hips", "foot.L", "foot.R"].iter().all(|k| s.canon.contains_key(*k));
    if humanoid {
        for (k, leg) in [("foot.L", true), ("foot.R", true), ("hand.L", false), ("hand.R", false), ("head", false)] {
            if let Some(&d) = s.canon.get(k) { parts.push(Part { name: k.to_string(), bone: s.driven[d].bone, leg }); }
        }
        return ("biped (humanoid)".into(), parts);
    }
    let mut legs = vec![];
    let mut other = vec![];
    for (name, ds) in &s.chains {
        let Some(&last) = ds.last() else { continue };
        let b = s.driven[last].bone;
        let bone = &s.rig.bones[b];
        let low = bone.head.z.min(bone.tail.z) - s.rig.ground_z;
        let n = name.to_ascii_lowercase();
        // a leg is a chain of at least two bones whose end rests on the floor (a lone root bone is not)
        if low < 0.08 * h && ds.len() >= 2 { legs.push(Part { name: format!("chain:{name}"), bone: b, leg: true }); }
        else if n.contains("neck") || n.contains("head") || n.contains("tail") { other.push(Part { name: format!("chain:{name}"), bone: b, leg: false }); }
    }
    let body = match legs.len() {
        0 => "no limb reaches the floor at rest (flying, swimming, serpent or prop?)".to_string(),
        2 => "biped (creature)".to_string(),
        4 => "quadruped".to_string(),
        n => format!("{n}-legged creature"),
    };
    legs.extend(other);
    (body, legs)
}

fn end_point(s: &Solver, c: &Compiled, f: usize, b: usize) -> DVec3 {
    let fr = &c.frames[f];
    let bone = &s.rig.bones[b];
    fr.heads[b] + fr.w[b] * (bone.tail - bone.head)
}

/// Per-frame measurements, all lengths in body heights so any rig unit works.
struct Series {
    root_h: Vec<f64>,       // root height above its frame-0 height
    root_speed: Vec<f64>,   // horizontal root speed, heights/s
    part_speed: Vec<Vec<f64>>,
    part_h: Vec<Vec<f64>>,  // end point height above the floor
    joint: Vec<(f64, String)>, // largest local rotation change this frame (deg) and which bone
}

fn measure(s: &Solver, c: &Compiled, parts: &[Part]) -> Series {
    let n = c.frames.len();
    let h = s.rig.height.max(1e-9);
    let rb = s.root_bone.unwrap_or(0);
    let root: Vec<DVec3> = c.frames.iter().map(|fr| fr.heads[rb]).collect();
    let root_h = root.iter().map(|p| (p.z - root[0].z) / h).collect();
    let speed = |pts: &[DVec3], horiz: bool| -> Vec<f64> {
        (0..n).map(|f| {
            let (a, b) = (f.saturating_sub(1), (f + 1).min(n - 1));
            if a == b { return 0.0; }
            let mut d = pts[b] - pts[a];
            if horiz { d.z = 0.0; }
            d.length() / h * c.fps / (b - a) as f64
        }).collect()
    };
    let root_speed = speed(&root, true);
    let mut part_speed = vec![];
    let mut part_h = vec![];
    for p in parts {
        let pts: Vec<DVec3> = (0..n).map(|f| end_point(s, c, f, p.bone)).collect();
        part_speed.push(speed(&pts, false));
        part_h.push(pts.iter().map(|q| (q.z - s.rig.ground_z) / h).collect());
    }
    let mut joint = vec![(0.0, String::new()); n];
    for f in 1..n {
        let (a, b) = (&c.frames[f - 1], &c.frames[f]);
        for d in &s.driven {
            let bi = d.bone;
            let local = |fr: &crate::compile::Frame| match s.rig.bones[bi].parent { Some(p) => fr.w[p].inverse() * fr.w[bi], None => fr.w[bi] };
            let ang = local(a).angle_between(local(b)).to_degrees();
            if ang > joint[f].0 { joint[f] = (ang, d.label.clone()); }
        }
    }
    Series { root_h, root_speed, part_speed, part_h, joint }
}

/// `at` keys of the script: (frame, pose name, authored seconds).
fn keys(c: &Compiled, lines: &[String]) -> Vec<(usize, String, f64)> {
    let n = c.frames.len();
    let Ok(parsed) = lang::parse(&lines.join("\n")) else { return vec![] };
    let mut out = vec![];
    for (st, _) in parsed {
        if let Stmt::At { t, pose, .. } = st {
            let f = ((t.secs(c.fps) * c.fps).round().max(0.0) as usize).min(n - 1);
            let name = match pose { PoseRef::Name(x) => x, PoseRef::Inline(_) => "pose".into() };
            out.push((f, name, t.secs(c.fps)));
        }
    }
    out.sort_by(|a, b| a.2.total_cmp(&b.2));
    out
}

/// Frames for the key-moment sheet: start, end, authored keys, contact changes, apex and the
/// worst rotation jump. At most `max`; nothing within 2 frames of a frame already picked.
fn pick_frames(c: &Compiled, ser: &Series, keys: &[(usize, String, f64)], max: usize) -> Vec<usize> {
    let n = c.frames.len();
    let mut cand: Vec<(u8, usize)> = vec![(0, 0), (0, n - 1)];
    let (pop_f, pop) = ser.joint.iter().enumerate().fold((0, 0.0), |m, (f, j)| if j.0 > m.1 { (f, j.0) } else { m });
    if pop > 10.0 { cand.push((1, pop_f)); }
    for k in keys { cand.push((2, k.0)); }
    let apex = (0..n).max_by(|&a, &b| ser.root_h[a].total_cmp(&ser.root_h[b])).unwrap_or(0);
    let low = (0..n).min_by(|&a, &b| ser.root_h[a].total_cmp(&ser.root_h[b])).unwrap_or(0);
    cand.push((3, apex));
    cand.push((3, low));
    for k in &c.contacts { cand.push((4, k.start)); cand.push((4, k.end)); }
    for i in 1..8 { cand.push((5, i * (n - 1) / 8)); }
    cand.sort();
    let mut picked: Vec<usize> = vec![];
    for (_, f) in cand {
        if picked.len() >= max { break; }
        if picked.iter().any(|&p| p.abs_diff(f) <= 2) { continue; }
        picked.push(f);
    }
    picked.sort();
    picked
}

// ---------------------------------------------------------------- tiny raster for the graphs

const GLYPHS: &[(char, [u8; 5])] = &[
    ('A', [2, 5, 7, 5, 5]), ('B', [6, 5, 6, 5, 6]), ('C', [3, 4, 4, 4, 3]), ('D', [6, 5, 5, 5, 6]), ('E', [7, 4, 6, 4, 7]),
    ('F', [7, 4, 6, 4, 4]), ('G', [3, 4, 5, 5, 3]), ('H', [5, 5, 7, 5, 5]), ('I', [7, 2, 2, 2, 7]), ('J', [1, 1, 1, 5, 2]),
    ('K', [5, 5, 6, 5, 5]), ('L', [4, 4, 4, 4, 7]), ('M', [5, 7, 7, 5, 5]), ('N', [6, 5, 5, 5, 5]), ('O', [2, 5, 5, 5, 2]),
    ('P', [6, 5, 6, 4, 4]), ('Q', [2, 5, 5, 6, 3]), ('R', [6, 5, 6, 5, 5]), ('S', [3, 4, 2, 1, 6]), ('T', [7, 2, 2, 2, 2]),
    ('U', [5, 5, 5, 5, 7]), ('V', [5, 5, 5, 5, 2]), ('W', [5, 5, 7, 7, 5]), ('X', [5, 5, 2, 5, 5]), ('Y', [5, 5, 2, 2, 2]),
    ('Z', [7, 1, 2, 4, 7]), ('0', [7, 5, 5, 5, 7]), ('1', [2, 6, 2, 2, 7]), ('2', [7, 1, 7, 4, 7]), ('3', [7, 1, 7, 1, 7]),
    ('4', [5, 5, 7, 1, 1]), ('5', [7, 4, 7, 1, 7]), ('6', [7, 4, 7, 5, 7]), ('7', [7, 1, 2, 2, 2]), ('8', [7, 5, 7, 5, 7]),
    ('9', [7, 5, 7, 1, 7]), ('.', [0, 0, 0, 0, 2]), (',', [0, 0, 0, 2, 4]), (':', [0, 2, 0, 2, 0]), ('-', [0, 0, 7, 0, 0]),
    ('+', [0, 2, 7, 2, 0]), ('/', [1, 1, 2, 4, 4]), ('%', [5, 1, 2, 4, 5]), ('(', [1, 2, 2, 2, 1]), (')', [4, 2, 2, 2, 4]),
    ('=', [0, 7, 0, 7, 0]), ('_', [0, 0, 0, 0, 7]), ('[', [3, 2, 2, 2, 3]), (']', [6, 2, 2, 2, 6]), ('>', [4, 2, 1, 2, 4]),
    ('<', [1, 2, 4, 2, 1]), ('*', [5, 2, 7, 2, 5]), ('#', [5, 7, 5, 7, 5]), ('?', [6, 1, 2, 0, 2]), (' ', [0, 0, 0, 0, 0]),
];

struct Canvas { w: usize, h: usize, px: Vec<[u8; 3]> }
impl Canvas {
    fn new(w: usize, h: usize) -> Canvas { Canvas { w, h, px: vec![[250, 250, 252]; w * h] } }
    fn dot(&mut self, x: i64, y: i64, c: [u8; 3]) { if x >= 0 && y >= 0 && (x as usize) < self.w && (y as usize) < self.h { self.px[y as usize * self.w + x as usize] = c; } }
    fn rect(&mut self, x: i64, y: i64, w: i64, h: i64, c: [u8; 3]) { for yy in y..y + h { for xx in x..x + w { self.dot(xx, yy, c); } } }
    fn line(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, c: [u8; 3], t: i64) {
        let steps = ((x1 - x0).abs().max((y1 - y0).abs()).ceil() as usize).max(1);
        for i in 0..=steps {
            let k = i as f64 / steps as f64;
            let (x, y) = ((x0 + (x1 - x0) * k).round() as i64, (y0 + (y1 - y0) * k).round() as i64);
            for dy in 0..t { for dx in 0..t { self.dot(x + dx - t / 2, y + dy - t / 2, c); } }
        }
    }
    fn text(&mut self, x: i64, y: i64, s: &str, k: i64, c: [u8; 3]) {
        for (ci, ch) in s.to_ascii_uppercase().chars().enumerate() {
            let Some(g) = GLYPHS.iter().find(|g| g.0 == ch) else { continue };
            for (ry, row) in g.1.iter().enumerate() { for rx in 0..3 { if row & (4 >> rx) != 0 { self.rect(x + (ci as i64 * 4 + rx) * k, y + ry as i64 * k, k, k, c); } } }
        }
    }
    fn png(&self) -> Result<Vec<u8>, String> {
        let mut out = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut out, self.w as u32, self.h as u32);
            enc.set_color(png::ColorType::Rgb);
            enc.set_depth(png::BitDepth::Eight);
            let mut wr = enc.write_header().map_err(|e| e.to_string())?;
            wr.write_image_data(&self.px.iter().flatten().copied().collect::<Vec<u8>>()).map_err(|e| e.to_string())?;
        }
        Ok(out)
    }
}

const COLORS: [[u8; 3]; 8] = [[214, 96, 77], [67, 120, 196], [230, 159, 0], [0, 150, 120], [150, 90, 180], [120, 120, 120], [200, 60, 160], [90, 160, 60]];

/// Motion graphs on one time axis: body height and travel, limb end speeds, limb end heights
/// with authored contacts, and the largest per-frame joint rotation (pops).
fn graphs(c: &Compiled, ser: &Series, parts: &[Part], keys: &[(usize, String, f64)]) -> Result<Vec<u8>, String> {
    let n = c.frames.len();
    let (w, left, right) = (1400usize, 70i64, 20i64);
    let panel_h = 170i64;
    let gap = 46i64;
    let top = 40i64;
    let legend_h = 22i64;
    let h = (top + 4 * (panel_h + gap) + legend_h + 10) as usize;
    let mut cv = Canvas::new(w, h);
    let pw = w as i64 - left - right;
    let fx = |f: f64| left as f64 + f / (n - 1).max(1) as f64 * pw as f64;
    let ink = [40, 40, 50];
    let grid = [222, 222, 228];
    cv.text(left, 8, &format!("{}  {:.2}S  {} FRAMES AT {} FPS.  LENGTHS IN BODY HEIGHTS.", c.name, (n - 1) as f64 / c.fps, n, c.fps), 2, ink);
    // key ticks across all panels
    let panels_bottom = top + 4 * (panel_h + gap) - gap;
    for (i, (f, name, _)) in keys.iter().enumerate() {
        let x = fx(*f as f64);
        for y in (top..panels_bottom).step_by(6) { cv.rect(x as i64, y, 1, 3, [170, 170, 190]); }
        cv.text(x as i64 + 2, top - 12 + (i as i64 % 2) * 0, &name.chars().take(10).collect::<String>(), 1, [110, 110, 140]);
    }
    let panel = |cv: &mut Canvas, idx: i64, title: &str, series: &[(&str, &[f64], [u8; 3])], lo: f64, hi: f64, unit: &str, threshold: Option<f64>| {
        let y0 = top + idx * (panel_h + gap) + 14;
        let ph = panel_h - 14;
        cv.text(left, y0 - 13, title, 2, ink);
        cv.rect(left, y0, pw, 1, grid);
        cv.rect(left, y0 + ph, pw, 1, [160, 160, 170]);
        let span = (hi - lo).max(1e-9);
        let fy = |v: f64| (y0 + ph) as f64 - (v - lo) / span * ph as f64;
        if lo < 0.0 && hi > 0.0 { cv.line(left as f64, fy(0.0), (left + pw) as f64, fy(0.0), [190, 190, 200], 1); }
        cv.text(4, y0, &format!("{hi:.2}{unit}"), 1, ink);
        cv.text(4, y0 + ph - 6, &format!("{lo:.2}{unit}"), 1, ink);
        if let Some(t) = threshold { let y = fy(t); for x in (left..left + pw).step_by(8) { cv.rect(x, y as i64, 4, 1, [200, 60, 60]); } cv.text(left + pw - 120, y as i64 - 9, &format!("{t:.0}{unit} LINE"), 1, [200, 60, 60]); }
        // half-second grid
        let mut t = 0.0;
        while t <= (n - 1) as f64 / c.fps + 1e-9 {
            let x = fx(t * c.fps) as i64;
            cv.rect(x, y0 + ph, 1, 5, [120, 120, 130]);
            cv.text(x - 8, y0 + ph + 7, &format!("{t:.1}S"), 1, [90, 90, 100]);
            t += 0.5;
        }
        for (_, v, col) in series {
            for f in 1..n { cv.line(fx((f - 1) as f64), fy(v[f - 1].clamp(lo, hi)), fx(f as f64), fy(v[f].clamp(lo, hi)), *col, 2); }
        }
        (y0, ph)
    };
    let max_of = |vs: &[&[f64]]| vs.iter().flat_map(|v| v.iter()).fold(0.0f64, |m, &x| m.max(x));
    let min_of = |vs: &[&[f64]]| vs.iter().flat_map(|v| v.iter()).fold(0.0f64, |m, &x| m.min(x));
    // 1: body
    let hi1 = max_of(&[&ser.root_h, &ser.root_speed]).max(0.05);
    let lo1 = min_of(&[&ser.root_h]).min(0.0);
    panel(&mut cv, 0, "BODY: ROOT HEIGHT VS START (BLACK) AND TRAVEL SPEED /S (ORANGE)", &[("height", &ser.root_h, [30, 30, 40]), ("speed", &ser.root_speed, [230, 120, 0])], lo1, hi1, "", None);
    // 2: limb end speeds
    let sp: Vec<&[f64]> = ser.part_speed.iter().map(|v| v.as_slice()).collect();
    let series2: Vec<(&str, &[f64], [u8; 3])> = parts.iter().enumerate().map(|(i, p)| (p.name.as_str(), sp[i], COLORS[i % COLORS.len()])).collect();
    panel(&mut cv, 1, "LIMB END SPEED (BODY HEIGHTS PER SECOND)", &series2, 0.0, max_of(&sp).max(0.1), "", None);
    // 3: limb end heights + contact bars
    let hs: Vec<&[f64]> = ser.part_h.iter().map(|v| v.as_slice()).collect();
    let series3: Vec<(&str, &[f64], [u8; 3])> = parts.iter().enumerate().map(|(i, p)| (p.name.as_str(), hs[i], COLORS[i % COLORS.len()])).collect();
    let (y3, ph3) = panel(&mut cv, 2, "LIMB END HEIGHT ABOVE FLOOR. BARS BELOW = AUTHORED CONTACTS", &series3, min_of(&hs).min(0.0), max_of(&hs).max(0.1), "", None);
    for (i, p) in parts.iter().enumerate() {
        for k in &c.contacts {
            if k.effector == p.name || k.effector.trim_start_matches("chain:") == p.name.trim_start_matches("chain:") {
                cv.rect(fx(k.start as f64) as i64, y3 + ph3 + 18 + i as i64 * 3, (fx(k.end as f64) - fx(k.start as f64)).max(1.0) as i64, 2, COLORS[i % COLORS.len()]);
            }
        }
    }
    // 4: largest joint rotation per frame
    let jv: Vec<f64> = ser.joint.iter().map(|j| j.0).collect();
    let jmax = jv.iter().cloned().fold(0.0, f64::max);
    let (y4, _) = panel(&mut cv, 3, "LARGEST JOINT ROTATION IN ONE FRAME (DEG). SPIKES = POPS", &[("joint", &jv, [120, 40, 160])], 0.0, jmax.max(20.0), "", Some(15.0));
    if jmax > 15.0 {
        let f = jv.iter().position(|&x| x == jmax).unwrap_or(0);
        cv.text((fx(f as f64) as i64 + 6).min(w as i64 - 300), y4 + 4, &format!("{:.0} DEG {} F{}", jmax, ser.joint[f].1, f), 1, [120, 40, 160]);
    }
    // legend
    let ly = h as i64 - legend_h;
    let mut x = left;
    for (i, p) in parts.iter().enumerate() {
        cv.rect(x, ly + 2, 14, 4, COLORS[i % COLORS.len()]);
        cv.text(x + 18, ly, &p.name, 2, ink);
        x += 18 + (p.name.len() as i64 + 2) * 8;
    }
    cv.png()
}

// ---------------------------------------------------------------- the package

pub fn script_hash(lines: &[String]) -> String {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in lines.join("\n").bytes() { h ^= b as u64; h = h.wrapping_mul(0x100000001b3); }
    format!("{h:016x}")
}

fn body_notes(body: &str) -> &'static str {
    if body.starts_with("quadruped") {
        "- Forelegs: the elbow points backward and the wrist folds so the paw tucks back and up. In a jump the forelegs \
leave the ground first, fold up under the chest in flight and only reach forward just before landing. They never \
swing forward stiff and straight like arms, and they are not held out at full extension in the air.\n\
- Hind legs: knee points forward, hock points backward. They drive take-off and extend fully behind the body as it \
leaves the ground; they swing back under the body before landing.\n\
- The spine does real work: it coils (rounds) before a leap or lunge and stretches out in flight. A rigid plank \
of a back reads as a toy.\n\
- Landing: forelegs touch first and fold to absorb, the chest dips, then the hind legs land under the body.\n\
- The head leads an attack and is the last thing to settle; the tail counterbalances and lags behind the body.\n\
- A heavy animal compresses on landing and takes several frames to recover; a light one rebounds quickly."
    } else if body.starts_with("biped (humanoid)") {
        "- Knees bend forward only, elbows backward only; neither bends past straight.\n\
- To lift a foot the hips must first move over the other foot. Big moves start with a counter-move (anticipation).\n\
- Arms counterbalance and swing opposite to the legs; arms held stiffly out in front read as a zombie unless asked for.\n\
- Heavy characters move slower into anticipation, hit harder, and take longer to settle. The body compresses after \
a foot lands, not before.\n\
- The head stays level-ish and leads turns; the chest and hips do not twist as one block."
    } else {
        "- Work out from the rest pose how each limb is built, and check every joint folds the way that build allows. \
Nothing bends past straight or flips its bend direction mid-motion.\n\
- Limbs in contact with the floor carry weight; limbs in the air are relaxed or tucked unless they are striking.\n\
- The body is driven by the limbs on the ground; the head and any tail lag behind and overshoot."
    }
}

pub struct Opts<'a> { pub intent: &'a str, pub body: Option<&'a str>, pub references: Vec<String>, pub mesh: Option<&'a render::Mesh> }

/// Write the critic package into `dir`. Returns a JSON summary.
pub fn package(s: &Solver, c: &Compiled, lines: &[String], o: &Opts, dir: &Path) -> Result<Value, String> {
    if o.intent.trim().is_empty() { return Err("critique needs the intent: one or two sentences on what the motion should be (e.g. 'a wolf leaps at the player, lands and shakes its head after the miss')".into()); }
    fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    for old in ["keys.png", "strip.png", "motion.png"] { let _ = fs::remove_file(dir.join(old)); }
    let n = c.frames.len();
    let (auto_body, parts) = body_parts(s);
    let body = o.body.map(|b| b.to_string()).unwrap_or(auto_body);
    let ser = measure(s, c, &parts);
    let keys = keys(c, lines);
    // images
    let key_frames = pick_frames(c, &ser, &keys, 12);
    let views = vec!["side".to_string(), "three_quarter".to_string()];
    let keys_png = render::sheet_grid(s, c, &render::Options { frames: &key_frames, views: &views, size: 230, mesh: o.mesh }, 6, false)?;
    fs::write(dir.join("keys.png"), &keys_png).map_err(|e| e.to_string())?;
    let every = n.div_ceil(30).max(1);
    let strip_frames: Vec<usize> = (0..n).step_by(every).collect();
    let strip_png = render::sheet_grid(s, c, &render::Options { frames: &strip_frames, views: &views[..1], size: 140, mesh: o.mesh }, 10, true)?;
    fs::write(dir.join("strip.png"), &strip_png).map_err(|e| e.to_string())?;
    fs::write(dir.join("motion.png"), graphs(c, &ser, &parts, &keys)?).map_err(|e| e.to_string())?;
    let mut refs = vec![];
    for (i, r) in o.references.iter().enumerate() {
        let p = Path::new(r);
        let ext = p.extension().and_then(|e| e.to_str()).unwrap_or("png").to_ascii_lowercase();
        if !matches!(ext.as_str(), "png" | "jpg" | "jpeg" | "webp") { return Err(format!("reference {r}: give still images (png/jpg/webp); for a video, export a few frames first")); }
        let name = format!("reference_{}.{ext}", i + 1);
        fs::copy(p, dir.join(&name)).map_err(|e| format!("cannot copy reference {r}: {e}"))?;
        refs.push(name);
    }
    // measured facts
    let t = |f: usize| f as f64 / c.fps;
    let legs: Vec<usize> = parts.iter().enumerate().filter(|p| p.1.leg).map(|p| p.0).collect();
    let mut airborne = vec![];
    if !legs.is_empty() {
        let mut start = None;
        for f in 0..n {
            let up = legs.iter().all(|&i| ser.part_h[i][f] > 0.03);
            match (up, start) { (true, None) => start = Some(f), (false, Some(a)) => { airborne.push((a, f - 1)); start = None; } _ => {} }
        }
        if let Some(a) = start { airborne.push((a, n - 1)); }
    }
    let apex = (0..n).max_by(|&a, &b| ser.root_h[a].total_cmp(&ser.root_h[b])).unwrap_or(0);
    let low = (0..n).min_by(|&a, &b| ser.root_h[a].total_cmp(&ser.root_h[b])).unwrap_or(0);
    let vmax = (0..n).max_by(|&a, &b| ser.root_speed[a].total_cmp(&ser.root_speed[b])).unwrap_or(0);
    let root0 = c.frames[0].heads[s.root_bone.unwrap_or(0)];
    let rootn = c.frames[n - 1].heads[s.root_bone.unwrap_or(0)];
    let travel = DVec3::new(rootn.x - root0.x, rootn.y - root0.y, 0.0).length() / s.rig.height.max(1e-9);
    let mut facts = String::new();
    facts += &format!("- Clip: {:.2} s, {} frames at {} fps. Body: {body}. All lengths are in body heights (1.0 = the character's standing height).\n", t(n - 1), n, c.fps);
    if !keys.is_empty() { facts += &format!("- Authored key poses: {}.\n", keys.iter().map(|(_, nm, secs)| format!("{secs:.2}s {nm}")).collect::<Vec<_>>().join(", ")); }
    if !c.contacts.is_empty() { facts += &format!("- Authored ground contacts: {}.\n", c.contacts.iter().map(|k| format!("{} {:.2}-{:.2}s", k.effector, t(k.start), t(k.end))).collect::<Vec<_>>().join(", ")); }
    facts += &format!("- Root: lowest {:+.2} at {:.2}s, highest {:+.2} at {:.2}s (relative to frame 0); fastest travel {:.2}/s at {:.2}s; net travel {:.2}.\n", ser.root_h[low], t(low), ser.root_h[apex], t(apex), ser.root_speed[vmax], t(vmax), travel);
    if !legs.is_empty() {
        facts += &match airborne.len() { 0 => "- At least one leg end is within 0.03 of the floor on every frame (never fully airborne).\n".to_string(),
            _ => format!("- Fully airborne (every leg end above 0.03): {}.\n", airborne.iter().map(|(a, b)| format!("{:.2}-{:.2}s", t(*a), t(*b))).collect::<Vec<_>>().join(", ")) };
    }
    let mut pops: Vec<(usize, f64, String)> = ser.joint.iter().enumerate().filter(|(_, j)| j.0 > 15.0).map(|(f, j)| (f, j.0, j.1.clone())).collect();
    pops.sort_by(|a, b| b.1.total_cmp(&a.1));
    if !pops.is_empty() { facts += &format!("- Joint rotation over 15 deg in one frame on {} frames; worst: {}.\n", pops.len(), pops.iter().take(4).map(|p| format!("{:.0} deg {} at {:.2}s", p.1, p.2, t(p.0))).collect::<Vec<_>>().join(", ")); }
    let report = checks::text(&checks::analyse(s, c, None, "critique"));
    facts += &format!("\nThe tool's automatic checks (the author already sees these; mention one only if you can also see the problem in the images):\n```\n{}\n```\n", report.trim());
    let hash = script_hash(lines);
    let mut images = vec![
        json!({"file": "keys.png", "what": format!("key moments: {} frames, 6 per band, each band has a side row and a three-quarter row. Every cell uses the same camera and scale, so height and travel compare directly. Labels: frame, time, view.", key_frames.len())}),
        json!({"file": "strip.png", "what": format!("every {} frame(s) from the side, left to right then top to bottom, {} cells. Use it for timing, spacing and anything that happens between the keys.", every, strip_frames.len())}),
        json!({"file": "motion.png", "what": "graphs on one time axis: body height and travel speed; speed of each limb end; height of each limb end above the floor with the authored contacts as bars; the largest joint rotation in a single frame (spikes are pops). Dotted verticals are the authored key poses."}),
    ];
    for r in &refs { images.push(json!({"file": r, "what": "reference supplied by the user: what this kind of motion should look like"})); }
    let prompt = prompt_text(o.intent, &body, &facts, &images, o.mesh.is_some());
    fs::write(dir.join("facts.md"), &facts).map_err(|e| e.to_string())?;
    fs::write(dir.join("prompt.md"), &prompt).map_err(|e| e.to_string())?;
    let req = json!({"format": "jm.critic_request/1", "script_hash": hash, "intent": o.intent, "body": body, "prompt": prompt,
        "images": images, "response_schema": schema()});
    fs::write(dir.join("request.json"), serde_json::to_string_pretty(&req).unwrap()).map_err(|e| e.to_string())?;
    Ok(json!({"dir": dir.display().to_string(), "script_hash": hash, "body": body, "key_frames": key_frames, "strip_every": every, "images": images.iter().map(|i| i["file"].clone()).collect::<Vec<_>>()}))
}

fn prompt_text(intent: &str, body: &str, facts: &str, images: &[Value], mesh: bool) -> String {
    let imgs: String = images.iter().enumerate().map(|(i, im)| format!("{}. `{}`: {}\n", i + 1, im["file"].as_str().unwrap_or(""), im["what"].as_str().unwrap_or(""))).collect();
    let look = if mesh { "a grey clay render of the character's real mesh (no textures, flat studio light)" } else { "a bone mannequin (capsules per bone; left limbs red, right limbs blue), not the real mesh" };
    format!(r#"# Motion critic

You are reviewing a short character animation before a person sees it. You did not make it, and the author will
not argue with you: your answer goes straight back to the model that wrote the motion, as a list of fixes. Judge
only what you can see in the images and numbers below against the intent. A person should only ever have to judge
taste; anything that would make them say "that's not how a body moves" is yours to catch.

## Intent (from the user)
{intent}

## What you are looking at
Body type: {body}. Each image shows {look}.
{imgs}
## Measured facts
{facts}
## How bodies like this move
{notes}

## Checklist
Go through every item. Only report a problem you can point at: a time (or range) and a body part.
1. **Reads as the intent.** Would a viewer name the action correctly without being told? Is it as big, fast or
   heavy as the intent asks (too understated is a real failure)? Are all the beats of the intent present, in order?
   Does the posture carry the attitude the action implies? A lowered hind end or a crouch reads as fear or
   submission, a lifted chest and head as confidence; compare the body line in each key to the first frame.
2. **Anatomy.** Every joint folds the way this body folds (see above). No limb flung out to full extension and held
   there, no bend that flips direction, nothing bent past straight, no part passing through the body.
3. **Weight and momentum.** Big moves have anticipation (a counter-move first). The push comes from the limbs on the
   ground. In the air the body follows one smooth arc with no stall or hang at the top beyond what gravity gives.
   Landings absorb after contact, not before. Nothing starts or stops dead unless it hits something.
4. **Timing and spacing.** Fast where force is applied, slower in holds and recoveries. Parts arrive at different
   moments (overlap); everything arriving at the same instant reads as poses, not motion. No pops: no sudden jump
   between neighbouring frames in the strip, no spike in the bottom graph that you can also see.
5. **Contacts.** Planted feet or paws do not slide, float or sink; feet that should carry weight are on the floor.
6. **Balance and ending.** Weight sits over whatever is holding it up; the last pose is settled, not frozen
   mid-move (unless the intent loops or continues).
7. **Secondary motion** (head, tail, jaw, ears, arms): only when it is missing in a way that makes the motion read
   stiff, or is distracting.

## Do not report
- Mesh or skin-weight problems (stretched teeth, pinched shoulders, faceted shading), missing textures, lighting,
  camera framing, the clay look. Those are the asset or the preview, not the motion.
- Style choices the intent allows. Do not invent extra beats the user did not ask for.
- Anything you cannot actually see. If an angle hides it, say so with low confidence instead of guessing.
- Numbers from the automatic checks on their own (the author already has them).
- Key pose names are the author's own labels, not the user's intent: a key named "slam" that only holds a pose
  is a hold, not a missing beat. Judge against the intent above.

## Severity
- `must_fix`: a viewer would notice at once and it reads wrong: wrong anatomy, a pop, sliding, weightless or
  floating, reads as a different action, far too small or too big for the intent, a missing beat.
- `should_fix`: an animator would notice; it is weaker than it should be but still reads.
- `nitpick`: polish. At most 3.
`verdict` is "pass" when there is no `must_fix`, otherwise "revise". Passing work with only should-fix items is fine.

Write each `fix` as an instruction the author can act on: which part, when, which direction, roughly how much or
how long (e.g. "0.75-1.0s: fold both forelegs up under the chest in flight instead of extending them forward; keep
them folded until about 0.15s before the paws land"). No code. Be concrete and brief.

## Answer
Reply with one JSON object and nothing else:
```json
{{"verdict": "pass" | "revise",
  "summary": "one or two sentences: does it read as the intent, and the biggest problem if any",
  "issues": [{{"severity": "must_fix" | "should_fix" | "nitpick", "time": "0.80-1.00s", "part": "forelegs",
              "seen": "what is wrong, as seen in which image", "fix": "what to change", "confidence": "high" | "medium" | "low"}}]}}
```
"#, notes = body_notes(body))
}

pub fn schema() -> Value {
    json!({"type": "object", "required": ["verdict", "summary", "issues"], "properties": {
        "verdict": {"type": "string", "enum": ["pass", "revise"]},
        "summary": {"type": "string"},
        "issues": {"type": "array", "items": {"type": "object", "required": ["severity", "time", "part", "seen", "fix", "confidence"], "properties": {
            "severity": {"type": "string", "enum": ["must_fix", "should_fix", "nitpick"]},
            "time": {"type": "string"}, "part": {"type": "string"}, "seen": {"type": "string"}, "fix": {"type": "string"},
            "confidence": {"type": "string", "enum": ["high", "medium", "low"]}}}}}})
}

/// Pull the first JSON object out of a model's reply (it may wrap it in prose or a code fence).
pub fn extract_json(text: &str) -> Result<Value, String> {
    if let Ok(v) = serde_json::from_str::<Value>(text.trim()) { return Ok(v); }
    let bytes = text.as_bytes();
    for (i, &b) in bytes.iter().enumerate() {
        if b != b'{' { continue; }
        let mut depth = 0i32;
        let mut in_str = false;
        let mut esc = false;
        for (j, &c) in bytes[i..].iter().enumerate() {
            if in_str { if esc { esc = false } else if c == b'\\' { esc = true } else if c == b'"' { in_str = false } continue; }
            match c { b'"' => in_str = true, b'{' => depth += 1, b'}' => { depth -= 1; if depth == 0 { if let Ok(v) = serde_json::from_str::<Value>(&text[i..i + j + 1]) { if v.get("verdict").is_some() { return Ok(v); } } break; } } _ => {} }
        }
    }
    Err("no JSON verdict found in the critic's reply".into())
}

/// Check a verdict against the schema rules, normalise it, and return (verdict, notes about fixes made).
pub fn normalise(mut v: Value) -> Result<(Value, Vec<String>), String> {
    let mut notes = vec![];
    let issues = v["issues"].as_array().cloned().unwrap_or_default();
    if !v["issues"].is_array() { notes.push("verdict had no issues list; treated as empty".into()); }
    let mut clean = vec![];
    for (i, it) in issues.iter().enumerate() {
        let sev = it["severity"].as_str().unwrap_or("").trim().to_ascii_lowercase().replace([' ', '-'], "_");
        let sev = match sev.as_str() { "must_fix" | "must" | "critical" | "high" => "must_fix", "should_fix" | "should" | "medium" => "should_fix", "nitpick" | "nit" | "low" | "polish" => "nitpick",
            other => { notes.push(format!("issue {}: unknown severity '{other}', counted as should_fix", i + 1)); "should_fix" } };
        let fix = it["fix"].as_str().unwrap_or("").trim();
        if fix.is_empty() { notes.push(format!("issue {}: no fix given", i + 1)); }
        clean.push(json!({"severity": sev, "time": it["time"].as_str().unwrap_or("?"), "part": it["part"].as_str().unwrap_or("?"),
            "seen": it["seen"].as_str().unwrap_or(""), "fix": fix, "confidence": it["confidence"].as_str().unwrap_or("medium")}));
    }
    let must = clean.iter().filter(|i| i["severity"] == "must_fix").count();
    let said = v["verdict"].as_str().unwrap_or("").to_ascii_lowercase();
    if said != "pass" && said != "revise" { if said.is_empty() { return Err("verdict JSON has no 'verdict' field".into()); } notes.push(format!("verdict '{said}' read as {}", if must > 0 { "revise" } else { "pass" })); }
    // the rule in the prompt: revise exactly when there is a must-fix issue
    let verdict = if must > 0 { "revise" } else { "pass" };
    if verdict != said && (said == "pass" || said == "revise") { notes.push(format!("critic said '{said}' but listed {must} must-fix issue(s); recorded as '{verdict}'")); }
    v["verdict"] = json!(verdict);
    v["issues"] = json!(clean);
    if !v["summary"].is_string() { v["summary"] = json!(""); }
    Ok((v, notes))
}

/// The verdict as a fix list for the author.
pub fn as_text(v: &Value, hash: &str, current: &str) -> String {
    let issues = v["issues"].as_array().cloned().unwrap_or_default();
    let count = |s: &str| issues.iter().filter(|i| i["severity"] == s).count();
    let mut out = format!("critic: {} ({} must-fix, {} should-fix, {} nitpick){}\n{}\n",
        v["verdict"].as_str().unwrap_or("?").to_uppercase(), count("must_fix"), count("should_fix"), count("nitpick"),
        if hash != current { " - NOTE: the script changed since this was judged; run critique again" } else { "" },
        v["summary"].as_str().unwrap_or(""));
    for sev in ["must_fix", "should_fix", "nitpick"] {
        for i in issues.iter().filter(|i| i["severity"] == sev) {
            out += &format!("- {} {} {} [{}]: {}\n    fix: {}\n", sev.replace('_', "-"), i["time"].as_str().unwrap_or("?"), i["part"].as_str().unwrap_or("?"), i["confidence"].as_str().unwrap_or("?"), i["seen"].as_str().unwrap_or(""), i["fix"].as_str().unwrap_or(""));
        }
    }
    if v["verdict"] == "pass" { out += "Passed: show it to the person (should-fix items are optional polish).\n"; }
    else { out += "Fix the must-fix items with op/set, then run critique again before showing anyone.\n"; }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rig;
    use std::path::PathBuf;

    fn session(rig_file: &str, script: &str) -> (Solver, Compiled, Vec<String>) {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let j: rig::RigJson = serde_json::from_str(&fs::read_to_string(root.join("tests/rigs").join(rig_file)).unwrap()).unwrap();
        let r = rig::Rig::from_json(&j).unwrap();
        let p = rig::auto_map(&r);
        let s = Solver::new(r, &p).unwrap();
        let src = fs::read_to_string(root.join("../examples").join(script)).unwrap();
        let lines: Vec<String> = src.lines().filter(|l| !l.trim().is_empty()).map(|l| l.to_string()).collect();
        let st: Vec<Stmt> = lang::parse(&lines.join("\n")).unwrap().into_iter().map(|x| x.0).collect();
        let c = s.compile(&st).unwrap();
        (s, c, lines)
    }

    /// The package holds every file the prompt names, the images are real PNGs, and the body
    /// type is detected for a humanoid and for the four-legged synthetic wolf.
    #[test]
    fn package_is_complete_for_humanoid_and_quadruped() {
        for (rigf, script, body) in [("rig_xbot.json", "feral_roar.jm", "biped (humanoid)"), ("rig_demo_wolf.json", "creature_roar.jm", "quadruped")] {
            let (s, c, lines) = session(rigf, script);
            let dir = std::env::temp_dir().join(format!("jm_critic_test_{}", rigf));
            let _ = fs::remove_dir_all(&dir);
            let sum = package(&s, &c, &lines, &Opts { intent: "a feral roar", body: None, references: vec![], mesh: None }, &dir).unwrap();
            assert_eq!(sum["body"], body, "{rigf}");
            let req: Value = serde_json::from_str(&fs::read_to_string(dir.join("request.json")).unwrap()).unwrap();
            let prompt = req["prompt"].as_str().unwrap();
            assert!(prompt.contains("a feral roar"));
            for im in req["images"].as_array().unwrap() {
                let f = im["file"].as_str().unwrap();
                assert!(prompt.contains(f), "{f} not named in the prompt");
                let b = fs::read(dir.join(f)).unwrap();
                assert_eq!(&b[1..4], b"PNG", "{f} is not a PNG");
            }
            assert!(package(&s, &c, &lines, &Opts { intent: " ", body: None, references: vec![], mesh: None }, &dir).is_err(), "empty intent must be refused");
        }
    }

    #[test]
    fn verdicts_are_extracted_and_normalised() {
        let reply = "Here you go:\n```json\n{\"verdict\": \"pass\", \"summary\": \"ok {not json}\", \"issues\": [{\"severity\": \"Must fix\", \"time\": \"1s\", \"part\": \"legs\", \"seen\": \"pop\", \"fix\": \"ease it\", \"confidence\": \"high\"}]}\n```";
        let (v, notes) = normalise(extract_json(reply).unwrap()).unwrap();
        assert_eq!(v["verdict"], "revise", "a must-fix issue overrides 'pass'");
        assert_eq!(v["issues"][0]["severity"], "must_fix");
        assert!(!notes.is_empty());
        let (v, _) = normalise(json!({"verdict": "revise", "summary": "", "issues": [{"severity": "should_fix", "fix": "x"}]})).unwrap();
        assert_eq!(v["verdict"], "pass", "revise needs a must-fix issue");
        assert!(extract_json("no json here").is_err());
        assert!(normalise(json!({"issues": []})).is_err());
        let t = as_text(&json!({"verdict": "pass", "summary": "s", "issues": []}), "a", "b");
        assert!(t.contains("script changed"));
    }
}

//! Per-op numeric checks and the jm.report/1 report.
use crate::canon::{self, Kind};
use crate::compile::{Compiled, Solver, ROOT};
use glam::{DVec2, DVec3};
use serde_json::{json, Value};

fn seg_dist(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> f64 {
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (a, e, f) = (d1.length_squared(), d2.length_squared(), d2.dot(r));
    let (s, t);
    if a <= 1e-12 && e <= 1e-12 { return r.length(); }
    if a <= 1e-12 { s = 0.0; t = (f / e).clamp(0.0, 1.0); }
    else {
        let c = d1.dot(r);
        if e <= 1e-12 { t = 0.0; s = (-c / a).clamp(0.0, 1.0); }
        else {
            let b = d1.dot(d2);
            let den = a * e - b * b;
            let mut s0 = if den > 1e-12 { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 { t0 = 0.0; s0 = (-c / a).clamp(0.0, 1.0); } else if t0 > 1.0 { t0 = 1.0; s0 = ((b - c) / a).clamp(0.0, 1.0); }
            s = s0; t = t0;
        }
    }
    ((p1 + d1 * s) - (p2 + d2 * t)).length()
}

fn hull(mut pts: Vec<DVec2>) -> Vec<DVec2> {
    pts.sort_by(|a, b| a.x.partial_cmp(&b.x).unwrap().then(a.y.partial_cmp(&b.y).unwrap()));
    pts.dedup_by(|a, b| (*a - *b).length() < 1e-9);
    if pts.len() < 3 { return pts; }
    let cross = |o: DVec2, a: DVec2, b: DVec2| (a - o).perp_dot(b - o);
    let mut h: Vec<DVec2> = vec![];
    for &p in &pts { while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], p) <= 0.0 { h.pop(); } h.push(p); }
    let lower = h.len() + 1;
    for &p in pts.iter().rev().skip(1) { while h.len() >= lower && cross(h[h.len() - 2], h[h.len() - 1], p) <= 0.0 { h.pop(); } h.push(p); }
    h.pop();
    h
}

/// Signed distance from p to convex polygon (positive inside).
fn margin(poly: &[DVec2], p: DVec2) -> f64 {
    let seg = |a: DVec2, b: DVec2| { let ab = b - a; let t = if ab.length_squared() > 1e-12 { ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 }; (p - (a + ab * t)).length() };
    match poly.len() { 0 => return f64::NEG_INFINITY, 1 => return -(p - poly[0]).length(), 2 => return -seg(poly[0], poly[1]), _ => {} }
    let mut inside = true;
    let mut dmin = f64::MAX;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (b - a).perp_dot(p - a) < 0.0 { inside = false; }
        dmin = dmin.min(seg(a, b));
    }
    if inside { dmin } else { -dmin }
}

pub fn analyse(s: &Solver, c: &Compiled, prev: Option<&Compiled>, op: &str) -> Value {
    let h = s.rig.height;
    let n = c.frames.len();
    let bone = |cn: &str| s.canon.get(cn).map(|&d| s.driven[d].bone);
    let r3 = |x: f64| (x * 1000.0).round() / 1000.0;
    let r1 = |x: f64| (x * 10.0).round() / 10.0;
    let grounded = |f: usize, b: usize| c.frames[f].heads[b].z <= s.rig.bones[b].head.z + 0.015 * h;

    // foot slide: drift while continuously grounded
    let mut slide = vec![];
    let mut ground_effs: Vec<(String, usize)> = ["foot.L", "foot.R"].iter().filter_map(|cn| bone(cn).map(|b| (cn.to_string(), b))).collect();
    for k in &c.contacts { if k.effector.starts_with("chain:") { if let Some(b) = s.rig.find(&k.bone) { if !ground_effs.iter().any(|g| g.1 == b) { ground_effs.push((k.effector.clone(), b)); } } } }
    for (cn, b) in &ground_effs {
        let (cn, b) = (cn.as_str(), *b);
        let (mut anchor, mut best, mut bf): (Option<DVec3>, f64, usize) = (None, 0.0, 0);
        let declared: Vec<(usize, usize)> = c.contacts.iter().filter(|k| k.effector == cn).map(|k| (k.start, k.end)).collect();
        if !declared.is_empty() {
            // declared contacts: drift inside each interval, skipping the blend frames at its edges
            let edge = (0.12 * c.fps).ceil() as usize;
            for (a, z) in declared {
                let (a, z) = (if a == 0 { 0 } else { a + edge }, if z + 1 >= n { n - 1 } else { z.saturating_sub(edge) });
                if z <= a { continue; }
                let p0 = c.frames[a].heads[b];
                for f in a..=z { let d = (c.frames[f].heads[b] - p0).truncate().length(); if d > best { best = d; bf = f; } }
            }
        } else {
            // no declared contact: drift while the foot stays on the floor
            for f in 0..n {
                if grounded(f, b) {
                    let p = c.frames[f].heads[b];
                    match anchor { None => anchor = Some(p), Some(a) => { let d = (p - a).truncate().length(); if d > best { best = d; bf = f; } } }
                } else { anchor = None; }
            }
        }
        slide.push(json!({"effector": cn, "max": r3(best), "frame": bf}));
    }
    // ground penetration, relative to the rest pose
    let (mut pen, mut pen_pt, mut pen_f) = (0.0, String::new(), 0);
    for (f, fr) in c.frames.iter().enumerate() {
        for d in &s.driven {
            let rb = &s.rig.bones[d.bone];
            for (p, rest, tag) in [(fr.heads[d.bone], rb.head, ""), (s.tail(fr, d.bone), rb.tail, " tip")] {
                let depth = (s.rig.ground_z - p.z) - (s.rig.ground_z - rest.z).max(0.0);
                if depth > pen { pen = depth; pen_pt = format!("{}{}", d.label, tag); pen_f = f; }
            }
        }
    }
    // contact gaps
    let mut gaps: Vec<Value> = vec![];
    let mut gap_names: Vec<String> = vec![];
    for (f, fr) in c.frames.iter().enumerate() { for (name, _, resid) in &fr.ik {
        if *resid <= 0.001 { continue; }
        match gap_names.iter().position(|x| x == name) {
            Some(i) => { if *resid > gaps[i]["max_m"].as_f64().unwrap() { gaps[i] = json!({"effector": name, "max_m": r3(*resid), "frame": f}); } }
            None => { gap_names.push(name.clone()); gaps.push(json!({"effector": name, "max_m": r3(*resid), "frame": f})); }
        }
    } }
    // planted legs folded short of standing (a crouch), worst frame per leg, below 90% of rest length
    let mut crouch: Vec<Value> = vec![];
    for (f, fr) in c.frames.iter().enumerate() { for (name, share) in &fr.legs {
        if *share >= 0.9 { continue; }
        let pct = (share * 1000.0).round() / 10.0;
        match crouch.iter().position(|x| x["effector"] == name.as_str()) {
            Some(i) => { if pct < crouch[i]["min_pct"].as_f64().unwrap() { crouch[i] = json!({"effector": name, "min_pct": pct, "frame": f}); } }
            None => crouch.push(json!({"effector": name, "min_pct": pct, "frame": f})),
        }
    } }
    // joint limits on authored channels
    let mut lim: Vec<(f64, Value)> = vec![];
    for (ch, vals) in &c.chans {
        if ch.0 == ROOT { continue; }
        let d = &s.driven[ch.0];
        let dof = d.axes[ch.1].0;
        let Some((lo, hi)) = canon::limit(d.kind, dof) else { continue };
        let (mut worst, mut wf, mut wv, mut wl) = (0.0, 0, 0.0, 0.0);
        for (f, &v) in vals.iter().enumerate() {
            let ex = if v < lo { lo - v } else if v > hi { v - hi } else { 0.0 };
            if ex > worst { worst = ex; wf = f; wv = v; wl = if v < lo { lo } else { hi }; }
        }
        if worst > 0.5 { lim.push((worst, json!({"bone": d.label, "dof": dof, "value": r1(wv), "limit": wl, "frame": wf}))); }
    }
    // elbows and knees after IK
    for (u, l, e) in [("upper_arm", "lower_arm", "hand"), ("upper_leg", "lower_leg", "foot")] { for sfx in [".L", ".R"] {
        let (Some(ub), Some(lb), Some(eb)) = (bone(&format!("{u}{sfx}")), bone(&format!("{l}{sfx}")), bone(&format!("{e}{sfx}"))) else { continue };
        let (mut worst, mut wf) = (0.0, 0);
        for (f, fr) in c.frames.iter().enumerate() {
            let a = (fr.heads[lb] - fr.heads[ub]).normalize_or_zero().dot((fr.heads[eb] - fr.heads[lb]).normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees();
            if a - 150.0 > worst { worst = a - 150.0; wf = f; }
        }
        if worst > 0.5 { lim.push((worst, json!({"bone": format!("{l}{sfx}"), "dof": "bend(solved)", "value": r1(150.0 + worst), "limit": 150.0, "frame": wf}))); }
    } }
    lim.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    let lim_count = lim.len();
    // angular velocity
    let (mut vmax, mut vb, mut vf) = (0.0, String::new(), 0);
    for f in 1..n { for d in &s.driven {
        let p = s.rig.bones[d.bone].parent;
        let loc = |fi: usize| p.map_or(glam::DQuat::IDENTITY, |p| c.frames[fi].w[p]).inverse() * c.frames[fi].w[d.bone];
        let v = loc(f - 1).angle_between(loc(f)).to_degrees() * c.fps;
        if v > vmax { vmax = v; vb = d.label.clone(); vf = f; }
    } }
    // centre of mass vs support polygon
    let mut com_min: Option<(f64, usize)> = None;
    let mut airborne = 0;
    for (f, fr) in c.frames.iter().enumerate() {
        let (mut sum, mut m) = (DVec3::ZERO, 0.0);
        for (a, b, w) in canon::MASS {
            let Some(ab) = bone(a) else { continue };
            let pb = if b == "@tail" { s.tail(fr, ab) } else { match bone(b) { Some(bb) => fr.heads[bb], None => continue } };
            sum += (fr.heads[ab] + pb) * 0.5 * w; m += w;
        }
        if m <= 0.0 { break; }
        let com = sum / m;
        let mut pts = vec![];
        for sfx in [".L", ".R"] {
            let Some(fb) = bone(&format!("foot{sfx}")) else { continue };
            if !grounded(f, fb) { continue; }
            pts.push(fr.heads[fb].truncate()); pts.push(s.tail(fr, fb).truncate());
            if let Some(tb) = bone(&format!("toes{sfx}")) { pts.push(s.tail(fr, tb).truncate()); }
            // heel estimate: behind the ankle by a quarter of the foot length
            let back = (fr.heads[fb] - s.tail(fr, fb)).truncate() * 0.25;
            pts.push(fr.heads[fb].truncate() + back);
        }
        if pts.is_empty() { airborne += 1; continue; }
        let mg = margin(&hull(pts), com.truncate());
        if com_min.map_or(true, |(v, _)| mg < v) { com_min = Some((mg, f)); }
    }
    // self intersection, capsule estimate
    let mut hits: Vec<(f64, Value)> = vec![];
    {
        let caps = |fi: usize| -> Vec<(String, DVec3, DVec3, f64)> {
            let fr = &c.frames[fi];
            let mut v = vec![];
            if let (Some(a), Some(b)) = (bone("hips"), bone("head")) { v.push(("torso".to_string(), fr.heads[a], fr.heads[b], 0.06 * h)); v.push(("head".to_string(), fr.heads[b], s.tail(fr, b), 0.055 * h)); }
            for sfx in [".L", ".R"] {
                for (a, b, r) in [("lower_arm", "hand", 0.022), ("upper_leg", "lower_leg", 0.04), ("lower_leg", "foot", 0.03)] {
                    if let (Some(x), Some(y)) = (bone(&format!("{a}{sfx}")), bone(&format!("{b}{sfx}"))) { v.push((format!("{a}{sfx}"), fr.heads[x], fr.heads[y], r * h)); }
                }
                if let Some(x) = bone(&format!("hand{sfx}")) { v.push((format!("hand{sfx}"), fr.heads[x], s.tail(fr, x), 0.02 * h)); }
            }
            v
        };
        let pair_ok = |a: &str, b: &str| {
            let arm = |x: &str| x.starts_with("lower_arm") || x.starts_with("hand");
            let side = |x: &str| x.rsplit('.').next().unwrap_or("").to_string();
            if arm(a) && arm(b) { return side(a) != side(b); }
            if arm(a) != arm(b) { return true; }
            a.starts_with("lower_leg") && b.starts_with("lower_leg") && a != b
        };
        let mut best: std::collections::BTreeMap<(String, String), (f64, usize)> = Default::default();
        for f in 0..n {
            let cs = caps(f);
            for i in 0..cs.len() { for j in i + 1..cs.len() {
                if !pair_ok(&cs[i].0, &cs[j].0) { continue; }
                let depth = cs[i].3 + cs[j].3 - seg_dist(cs[i].1, cs[i].2, cs[j].1, cs[j].2);
                if depth > 0.005 { let e = best.entry((cs[i].0.clone(), cs[j].0.clone())).or_insert((0.0, f)); if depth > e.0 { *e = (depth, f); } }
            } }
        }
        for ((a, b), (d, f)) in best { hits.push((d, json!({"a": a, "b": b, "depth_m": r3(d), "frame": f}))); }
        hits.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    }
    // delta against the previous compile
    let delta = match prev {
        None => json!({"bones": s.driven.len(), "frame_range": [0, n - 1], "new": true}),
        Some(p) => {
            let m = n.min(p.frames.len());
            let (mut bones, mut f0, mut f1) = (0, usize::MAX, 0);
            let (mut mr, mut mrb, mut mrf, mut mp, mut mpb, mut mpf) = (0.0, String::new(), 0, 0.0, String::new(), 0);
            for d in &s.driven {
                let mut changed = false;
                for f in 0..m {
                    let a = c.frames[f].w[d.bone].angle_between(p.frames[f].w[d.bone]).to_degrees();
                    let dp = (c.frames[f].heads[d.bone] - p.frames[f].heads[d.bone]).length();
                    if a > 0.1 || dp > 0.001 { changed = true; f0 = f0.min(f); f1 = f1.max(f); }
                    if a > mr { mr = a; mrb = d.label.clone(); mrf = f; }
                    if dp > mp { mp = dp; mpb = d.label.clone(); mpf = f; }
                }
                if changed { bones += 1; }
            }
            json!({"bones": bones, "frame_range": if bones > 0 { json!([f0, f1]) } else { json!(null) }, "frames_before": p.frames.len(),
                "max_rot_deg": {"value": r1(mr), "bone": mrb, "frame": mrf}, "max_pos_m": {"value": r3(mp), "bone": mpb, "frame": mpf}})
        }
    };
    json!({
        "format": "jm.report/1", "ok": true, "op": op, "humanoid": !s.canon.is_empty(),
        "clip": {"name": c.name, "frames": n, "fps": c.fps, "seconds": r3((n - 1) as f64 / c.fps)},
        "delta": delta,
        "checks": {
            "foot_slide_m": slide,
            "penetration_m": {"max": r3(pen), "point": pen_pt, "frame": pen_f},
            "contact_gaps": gaps,
            "crouch": crouch,
            "joint_limits": lim.iter().take(4).map(|x| x.1.clone()).collect::<Vec<_>>(),
            "joint_limit_count": lim_count,
            "max_ang_vel": {"deg_s": vmax.round(), "bone": vb, "frame": vf},
            "com_margin_m": com_min.map(|(v, f)| json!({"min": r3(v), "frame": f})),
            "airborne_frames": airborne,
            "self_hits": hits.iter().take(3).map(|x| x.1.clone()).collect::<Vec<_>>(),
        },
        "warnings": c.warnings,
        "physics": c.physics,
    })
}

pub fn text(r: &Value) -> String {
    if r["ok"] != true { return format!("ERR {}", r["error"].as_str().unwrap_or("")); }
    let c = &r["checks"];
    let mut s = format!("ok {} | {} {}f@{} {}s\n", r["op"].as_str().unwrap_or(""), r["clip"]["name"].as_str().unwrap_or(""), r["clip"]["frames"], r["clip"]["fps"], r["clip"]["seconds"]);
    let d = &r["delta"];
    if d["new"] == true { s += &format!("delta: new clip, {} driven bones\n", d["bones"]); }
    else if d["bones"] == 0 { s += "delta: no change to the motion\n"; }
    else {
        s += &format!("delta: {} bones f{}-{}, max rot {}deg {} @f{}, max pos {}m {} @f{}\n", d["bones"], d["frame_range"][0], d["frame_range"][1],
            d["max_rot_deg"]["value"], d["max_rot_deg"]["bone"].as_str().unwrap_or(""), d["max_rot_deg"]["frame"],
            d["max_pos_m"]["value"], d["max_pos_m"]["bone"].as_str().unwrap_or(""), d["max_pos_m"]["frame"]);
    }
    let slide = c["foot_slide_m"].as_array().map(|a| a.iter().map(|x| format!("{} {}m", x["effector"].as_str().unwrap_or(""), x["max"])).collect::<Vec<_>>().join(" ")).unwrap_or_default();
    let pen = if c["penetration_m"]["max"].as_f64().unwrap_or(0.0) > 0.002 { format!("{}m {} @f{}", c["penetration_m"]["max"], c["penetration_m"]["point"].as_str().unwrap_or(""), c["penetration_m"]["frame"]) } else { "0".into() };
    let gaps = c["contact_gaps"].as_array().map(|a| if a.is_empty() { "0".to_string() } else { a.iter().map(|x| format!("{} {}m @f{}", x["effector"].as_str().unwrap_or(""), x["max_m"], x["frame"])).collect::<Vec<_>>().join(", ") }).unwrap_or_default();
    s += &format!("slide: {slide} | pen: {pen} | gaps: {gaps}\n");
    let crouch = c["crouch"].as_array().map(|a| if a.is_empty() { "none".to_string() } else { a.iter().map(|x| format!("{} {}% @f{}", x["effector"].as_str().unwrap_or(""), x["min_pct"], x["frame"])).collect::<Vec<_>>().join(", ") }).unwrap_or_default();
    s += &format!("crouch: {crouch} (planted legs shorter than 90% of standing)\n");
    let lims = c["joint_limits"].as_array().cloned().unwrap_or_default();
    let ls = if lims.is_empty() { "0".to_string() } else { format!("{} ({})", c["joint_limit_count"], lims.iter().map(|x| format!("{}.{} {} vs {} @f{}", x["bone"].as_str().unwrap_or(""), x["dof"].as_str().unwrap_or(""), x["value"], x["limit"], x["frame"])).collect::<Vec<_>>().join("; ")) };
    s += &format!("limits: {ls}\n");
    let com = match c["com_margin_m"].as_object() { Some(o) => format!("margin {}m @f{}{}", o["min"], o["frame"], if o["min"].as_f64().unwrap_or(0.0) < 0.0 { " (outside support)" } else { "" }), None => if r["humanoid"] == false { "n/a (creature rig)".into() } else { "no ground support".into() } };
    let air = if c["airborne_frames"].as_u64().unwrap_or(0) > 0 { format!(", airborne {}f", c["airborne_frames"]) } else { String::new() };
    s += &format!("vel: {}deg/s {} @f{} | com: {com}{air}\n", c["max_ang_vel"]["deg_s"], c["max_ang_vel"]["bone"].as_str().unwrap_or(""), c["max_ang_vel"]["frame"]);
    let hits = c["self_hits"].as_array().cloned().unwrap_or_default();
    if !hits.is_empty() { s += &format!("hits: {}\n", hits.iter().map(|x| format!("{}x{} {}m @f{}", x["a"].as_str().unwrap_or(""), x["b"].as_str().unwrap_or(""), x["depth_m"], x["frame"])).collect::<Vec<_>>().join(", ")); }
    if let Some(p) = r["physics"].as_str() { s += &format!("physics: {p}\n"); }
    let w = r["warnings"].as_array().cloned().unwrap_or_default();
    s += &format!("warn: {}", if w.is_empty() { "none".to_string() } else { w.iter().filter_map(|x| x.as_str()).collect::<Vec<_>>().join(" | ") });
    s
}

/// Numeric "look" at one frame: where the key joints are, in metres, so a model can read a pose
/// without a render. x = character left, fwd = forward, up = above ground.
pub fn look(s: &Solver, c: &Compiled, f: usize) -> String {
    let f = f.min(c.frames.len() - 1);
    let fr = &c.frames[f];
    let mut out = format!("frame {f} ({:.2}s) positions as (left fwd up) metres, rig height {:.2}\n", f as f64 / c.fps, s.rig.height);
    for cn in ["hips", "head", "upper_arm.L", "lower_arm.L", "hand.L", "upper_arm.R", "lower_arm.R", "hand.R", "lower_leg.L", "foot.L", "lower_leg.R", "foot.R"] {
        if let Some(&d) = s.canon.get(cn) { let p = fr.heads[s.driven[d].bone]; out += &format!("{cn} ({:.2} {:.2} {:.2})\n", p.x, -p.y, p.z - s.rig.ground_z); }
    }
    if s.canon.is_empty() {
        if let Some(b) = s.root_bone { let p = fr.heads[b]; out += &format!("root {} ({:.2} {:.2} {:.2})\n", s.rig.bones[b].name, p.x, -p.y, p.z - s.rig.ground_z); }
        for (name, ch) in s.chains.iter().take(24) {
            let pts: Vec<String> = ch.iter().map(|&d| fr.heads[s.driven[d].bone]).chain([s.tail(fr, s.driven[*ch.last().unwrap()].bone)]).map(|p| format!("({:.2} {:.2} {:.2})", p.x, -p.y, p.z - s.rig.ground_z)).collect();
            out += &format!("chain:{name} joints root to tip: {}\n", pts.join(" "));
        }
    }
    if let Some(&d) = s.canon.get("head") { let b = s.driven[d].bone; let fwd = fr.w[b] * DVec3::new(0.0, -1.0, 0.0); out += &format!("head faces (left {:.2} fwd {:.2} up {:.2})\n", fwd.x, -fwd.y, fwd.z); }
    // solved limb flex (after IK), which the authored values below do not show
    let mut flex = vec![];
    for (u, l, e, label) in [("upper_arm", "lower_arm", "hand", "elbow"), ("upper_leg", "lower_leg", "foot", "knee")] { for sfx in [".L", ".R"] {
        if let (Some(&a), Some(&b), Some(&cc)) = (s.canon.get(&format!("{u}{sfx}")), s.canon.get(&format!("{l}{sfx}")), s.canon.get(&format!("{e}{sfx}"))) {
            let (pa, pb, pc) = (fr.heads[s.driven[a].bone], fr.heads[s.driven[b].bone], fr.heads[s.driven[cc].bone]);
            flex.push(format!("{label}{sfx} {:.0}", (pb - pa).normalize_or_zero().dot((pc - pb).normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees()));
        }
    } }
    if !flex.is_empty() { out += &format!("solved flex (deg): {}\n", flex.join(" ")); }
    if let (Some(&h), Some(&t)) = (s.canon.get("hips"), s.canon.get("head")) {
        let v = (fr.heads[s.driven[t].bone] - fr.heads[s.driven[h].bone]).normalize_or_zero();
        out += &format!("body lean from vertical: {:.0} deg (toward left {:.2} fwd {:.2})\n", v.z.clamp(-1.0, 1.0).acos().to_degrees(), v.x, -v.y);
    }
    let pinned: Vec<String> = fr.ik.iter().map(|(n, w, _)| format!("{n} {:.0}%", w * 100.0)).collect();
    if !pinned.is_empty() { out += &format!("IK active: {}\n", pinned.join(" ")); }
    let mut vals: Vec<String> = vec![];
    for (ch, v) in &c.chans { if v[f].abs() > 0.5 || (ch.0 == ROOT && v[f].abs() > 0.001) { vals.push(format!("{}={:.*}", s.chan_name(*ch), if ch.0 == ROOT { 3 } else { 0 }, v[f])); } }
    let fingers: Vec<&String> = vals.iter().filter(|v| matches!(v.split('_').next(), Some("index" | "middle" | "ring" | "little" | "thumb"))).collect();
    let nf = fingers.len();
    let rest: Vec<String> = vals.iter().filter(|v| !matches!(v.split('_').next(), Some("index" | "middle" | "ring" | "little" | "thumb"))).cloned().collect();
    out += &format!("values: {}{}", rest.join(" "), if nf > 0 { format!(" (+{nf} finger values)") } else { String::new() });
    let _ = Kind::Hips;
    out
}

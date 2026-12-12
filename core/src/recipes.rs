//! Recipes: verbs such as `leap`, `pounce` and `shakeoff` written as ordinary statements (phases,
//! body moves, contacts and limb states). A recipe is only a shortcut: `jm expand N` prints what it
//! stands for, and that text can replace it in the script and be edited like any other statement.
//! Numbers here are physics (flight time from the rise, take-off and landing speeds that match
//! the flight) plus timings picked by eye; see SHORTCUTS.md, section "Limbs".
use crate::compile::Solver;
use crate::lang::{Stmt, Time};
use crate::limbs::LimbKind;

const G: f64 = 9.81;

fn ts(t: f64) -> String { format!("{:.3}s", t.max(0.0)) }
fn m(x: f64) -> String { format!("{:.3}m", x) }

fn opt_len(s: &Solver, opts: &[(String, String)], k: &str, default_share: f64) -> Result<f64, String> {
    match opts.iter().find(|o| o.0 == k) {
        None => Ok(default_share * s.rig.height),
        Some((_, v)) => {
            if let Some(x) = v.strip_suffix('m') { x.parse::<f64>().map_err(|_| format!("{k}: expected a number, got '{v}'")) }
            else { v.parse::<f64>().map(|x| x * s.rig.height).map_err(|_| format!("{k}: expected a number, got '{v}'")) }
        }
    }
}

/// The statements a recipe stands for, as script text.
pub fn expand(s: &Solver, st: &Stmt, total: f64, fps: f64) -> Result<Vec<String>, String> {
    let Stmt::Recipe { kind, t0, t1, opts } = st else { return Err("not a recipe".into()) };
    let h = s.rig.height;
    let has = |k: LimbKind, fore: Option<bool>| s.limbs.iter().any(|l| l.kind == k && fore.map_or(true, |f| l.fore == f));
    let mut out: Vec<String> = vec![];
    match kind.as_str() {
        "leap" | "pounce" => {
            let pounce = kind == "pounce";
            let miss = opts.iter().any(|o| o.0 == "miss");
            if !has(LimbKind::Leg, None) { return Err(format!("{kind} needs legs; this rig has no limb that reaches the floor")); }
            let t_off = t0.secs(fps);
            let from = match opts.iter().find(|o| o.0 == "from") { Some((_, v)) => crate::lang::parse_time(v)?.secs(fps), None => 0.0 };
            let dist = opt_len(s, opts, "dist", if pounce { 1.4 } else { 1.6 })?;
            let rise = opt_len(s, opts, "rise", if pounce { 0.16 } else { 0.3 })?;
            if !(dist > 0.0 && rise > 0.0) { return Err(format!("{kind} needs dist and rise > 0")); }
            // flight: a ballistic arc whose time follows from the rise
            let z_off = 0.03 * h; // legs straight at take-off
            let z_land = -0.02 * h; // already giving a little at touchdown
            let tf = (8.0 * rise / G).sqrt();
            let t_land = t_off + tf;
            let vx = dist / tf;
            let vz0 = (z_land - z_off) / tf + G * tf / 2.0;
            let vz1 = vz0 - G * tf;
            // launch: the body accelerates from rest into the take-off speed (ease in ends at twice the
            // average speed), so the crouch sits half a launch-time of travel behind and below take-off
            let tl = 0.15f64.min(2.0 * 0.2 * h / vz0.max(1e-6)).max(0.06);
            let ta = if pounce { 0.6 } else { 0.35 };
            let crouch_f = if pounce { -0.07 * h } else { -0.04 * h };
            let crouch_u = z_off - vz0 * tl / 2.0;
            // landing: the body keeps its touchdown speed and decelerates (ease out starts at twice the average)
            let tc = 0.14f64.min(2.0 * 0.2 * h / vz1.abs().max(1e-6)).max(0.06);
            let tr = if miss { 0.7 } else { 0.45 };
            let (a0, l0) = (t_off - tl - ta, t_off - tl);
            if a0 < from - 1e-9 { return Err(format!("{kind} at {t_off:.2}s needs {:.2}s before take-off for the crouch; start it at {:.2}s or later", ta + tl, from + ta + tl)); }
            let c1 = t_land + tc;
            let r1 = c1 + tr;
            if r1 > total + 1e-9 { out.push(format!("# note: the recovery runs to {r1:.2}s, past the clip's end ({total:.2}s)")); }
            out.push(format!("# {kind}: flight {tf:.2}s, {:.2}m forward, rise {:.2}m; take-off {:.1} m/s forward {:.1} m/s up, touchdown {:.1} m/s down", dist, rise, vx, vz0, -vz1));
            out.push(format!("phase anticipate {}..{}", ts(a0), ts(l0)));
            out.push(format!("phase launch {}..{}", ts(l0), ts(t_off)));
            out.push(format!("phase flight {}..{}", ts(t_off), ts(t_land)));
            out.push(format!("phase contact {}..{}", ts(t_land), ts(c1)));
            out.push(format!("phase recover {}..{}", ts(c1), ts(r1)));
            out.push(format!("move {}..{} by (0 {} {}) ease inout", ts(a0), ts(l0), m(crouch_f), m(crouch_u)));
            out.push(format!("move {}..{} by (0 {} {}) ease in", ts(l0), ts(t_off), m(vx * tl / 2.0), m(vz0 * tl / 2.0)));
            out.push(format!("move {}..{} by (0 {} {}) ease linear", ts(t_off), ts(t_land), m(dist), m(z_land - z_off)));
            let over = if miss { 0.12 * h } else { 0.0 };
            out.push(format!("move {}..{} by (0 {} {}) ease out", ts(t_land), ts(c1), m(vx * tc / 2.0 + over), m(vz1 * tc / 2.0)));
            let sunk = crouch_u + vz0 * tl / 2.0 + (z_land - z_off) + vz1 * tc / 2.0;
            out.push(format!("move {}..{} by (0 {} {}) ease inout", ts(c1), ts(r1), m(0.02 * h), m(-sunk)));
            let end = ts(total);
            let fore = has(LimbKind::Leg, Some(true));
            let hind_land = if fore { t_land + 0.06 } else { t_land };
            if fore {
                let leave = t_off - tl * 0.5;
                out.push(format!("limb fore plant {}..{} rest", ts(from), ts(leave)));
                out.push(format!("limb fore tuck {}..{} in 0.1s", ts(leave), ts(t_land - 0.14)));
                out.push(format!("limb fore {} {}..{} in 0.1s", if pounce { "strike" } else { "reach" }, ts(t_land - 0.14), ts(t_land)));
                if miss {
                    // missed: the front paws skid on through the landing instead of catching
                    out.push(format!("limb fore drag {}..{}", ts(t_land), ts(c1 + 0.2)));
                    out.push(format!("limb fore plant {}..{}", ts(c1 + 0.2), end));
                } else { out.push(format!("limb fore plant {}..{}", ts(t_land), end)); }
            }
            let hind = if fore { "hind" } else { "legs" };
            out.push(format!("limb {hind} plant {}..{} rest", ts(from), ts(l0)));
            out.push(format!("limb {hind} push {}..{}", ts(l0), ts(t_off)));
            let t_trail = t_off + 0.3 * tf;
            out.push(format!("limb {hind} trail {}..{} in 0.08s", ts(t_off), ts(t_trail)));
            let t_brace = (hind_land - 0.15).max(t_trail + 0.04);
            out.push(format!("limb {hind} tuck {}..{} in 0.1s", ts(t_trail), ts(t_brace)));
            out.push(format!("limb {hind} brace {}..{} in 0.1s", ts(t_brace), ts(hind_land)));
            out.push(format!("limb {hind} plant {}..{}", ts(hind_land), end));
            if has(LimbKind::Tail, None) { out.push(format!("limb tail relax {}..{} in 0.2s out 0.3s", ts(t_off), ts(c1))); }
        }
        "shakeoff" => {
            let (a, b) = (t0.secs(fps), t1.unwrap_or(Time::Sec(0.0)).secs(fps));
            if b <= a { return Err("shakeoff range is empty".into()); }
            let get = |k: &str, d: f64| opts.iter().find(|o| o.0 == k).map_or(Ok(d), |o| o.1.parse::<f64>().map_err(|_| format!("{k}: expected a number")));
            let (freq, amp) = (get("freq", 4.5)?, get("amp", 30.0)?);
            let r = format!("{}..{}", ts(a), ts(b));
            out.push(format!("# shakeoff: a twist wave from the head back along the body at {freq} Hz; legs planted and braced"));
            out.push(format!("phase shake {r}"));
            if !s.canon.is_empty() {
                out.push(format!("osc head twist amp {:.1} freq {freq} phase 0 {r}", amp * 0.6));
                out.push(format!("osc neck twist amp {:.1} freq {freq} phase -40 {r}", amp * 0.5));
                out.push(format!("osc torso twist amp {:.1} freq {freq} phase -80 {r}", amp * 0.5));
            } else {
                // centre chains from the head back: the further from the head, the later the twist arrives
                let head_y = s.chains.values().filter(|v| s.driven[v[0]].side == crate::canon::Side::C)
                    .map(|v| s.rig.bones[s.driven[*v.last().unwrap()].bone].tail.y).fold(f64::INFINITY, f64::min);
                let mut cs: Vec<(f64, String, usize)> = s.chains.iter().filter(|(n, v)| {
                    let l = n.to_ascii_lowercase();
                    s.driven[v[0]].side == crate::canon::Side::C && !l.contains("jaw") && !l.contains("root") && !l.contains("ear")
                }).map(|(n, v)| (s.rig.bones[s.driven[v[0]].bone].head.y, n.clone(), v.len())).collect();
                cs.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
                for (y, n, len) in cs {
                    let lag = ((y - head_y) / h * 120.0).clamp(0.0, 300.0);
                    let tailish = n.to_ascii_lowercase().contains("tail");
                    // osc puts the full amplitude on every bone of a chain, so split it along the chain
                    let a = if tailish { amp * 1.2 } else { amp * 0.6 } / len as f64;
                    out.push(format!("osc chain:{n} twist amp {:.1} freq {freq} phase {:.0} {r}", a, -lag));
                }
            }
            out.push(format!("osc root x amp 0.012 freq {freq} phase -60 {r}"));
            if has(LimbKind::Leg, None) { out.push(format!("limb legs support {r}")); }
        }
        _ => return Err(format!("unknown recipe '{kind}'")),
    }
    Ok(out)
}

//! One command surface shared by the CLI and the MCP server. Sessions live in directories.
use crate::checks;
use crate::compile::{Compiled, Solver};
use crate::lang::{self, Stmt};
use crate::rig::{self, Profile, Rig, RigJson};
use serde_json::{json, Value};
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};

pub const HELP: &str = include_str!("../../docs/LANGUAGE.md");

fn home() -> PathBuf { std::env::var("JM_HOME").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(".jm")) }
fn sdir(a: &Value) -> PathBuf { home().join(a["session"].as_str().unwrap_or("default")) }
fn s<'a>(a: &'a Value, k: &str) -> Result<&'a str, String> { a[k].as_str().ok_or(format!("missing argument '{k}'")) }
fn rd(p: &Path) -> Result<String, String> { fs::read_to_string(p).map_err(|e| format!("cannot read {}: {e}", p.display())) }
fn wr(p: &Path, t: &str) -> Result<(), String> {
    if let Some(d) = p.parent() { fs::create_dir_all(d).map_err(|e| e.to_string())?; }
    fs::write(p, t).map_err(|e| format!("cannot write {}: {e}", p.display()))
}

pub fn load_rig(p: &Path) -> Result<Rig, String> {
    let j: RigJson = serde_json::from_str(&rd(p)?).map_err(|e| format!("{}: not a valid jm.rig/1 file: {e}", p.display()))?;
    Rig::from_json(&j)
}
fn load_profile(p: &Path) -> Result<Profile, String> { serde_json::from_str(&rd(p)?).map_err(|e| format!("{}: not a valid jm.profile/1 file: {e}", p.display())) }

fn solver(dir: &Path) -> Result<Solver, String> {
    if !dir.join("rig.json").exists() { return Err(format!("no session at {} (create one with 'new')", dir.display())); }
    let mut sv = Solver::new(load_rig(&dir.join("rig.json"))?, &load_profile(&dir.join("profile.json"))?)?;
    sv.ref_dir = std::env::current_dir().unwrap_or_default();
    Ok(sv)
}
fn lines(dir: &Path) -> Vec<String> { fs::read_to_string(dir.join("script.jm")).unwrap_or_default().lines().filter(|l| !l.trim().is_empty()).map(|l| l.to_string()).collect() }

fn build(sv: &Solver, lines: &[String]) -> Result<Compiled, String> {
    let parsed = lang::parse(&lines.join("\n"))?;
    let stmts: Vec<Stmt> = parsed.into_iter().map(|p| p.0).collect();
    sv.compile(&stmts)
}

/// Replace the script with `new`, if it compiles. Returns the report.
fn commit(dir: &Path, new: Vec<String>, op: &str, as_json: bool) -> Result<String, String> {
    let sv = solver(dir)?;
    let old = lines(dir);
    let compiled = match build(&sv, &new) { Ok(c) => c, Err(e) => return Err(format!("{e} (nothing changed)")) };
    let prev = if old.is_empty() { None } else { build(&sv, &old).ok() };
    let hist = dir.join("history");
    fs::create_dir_all(&hist).map_err(|e| e.to_string())?;
    let n = fs::read_dir(&hist).map(|d| d.count()).unwrap_or(0);
    wr(&hist.join(format!("{n:05}.jm")), &old.join("\n"))?;
    wr(&dir.join("script.jm"), &(new.join("\n") + "\n"))?;
    let r = checks::analyse(&sv, &compiled, prev.as_ref(), op);
    Ok(if as_json { r.to_string() } else { checks::text(&r) })
}

fn bridge(method: &str, params: Value) -> Result<Value, String> { bridge_t(method, params, 300) }
fn bridge_t(method: &str, params: Value, timeout_s: u64) -> Result<Value, String> {
    let port = std::env::var("JM_BRIDGE_PORT").ok().and_then(|p| p.parse().ok()).unwrap_or(9877u16);
    let mut st = std::net::TcpStream::connect(("127.0.0.1", port)).map_err(|e| format!("cannot reach the Blender bridge on 127.0.0.1:{port}: {e}. Is the Just Move add-on enabled and its server started?"))?;
    st.set_read_timeout(Some(std::time::Duration::from_secs(timeout_s))).ok();
    let req = json!({"id": 1, "method": method, "params": params});
    st.write_all((req.to_string() + "\n").as_bytes()).map_err(|e| e.to_string())?;
    let mut line = String::new();
    BufReader::new(st).read_line(&mut line).map_err(|e| format!("bridge did not answer: {e}"))?;
    let v: Value = serde_json::from_str(&line).map_err(|e| format!("bridge sent invalid JSON: {e}"))?;
    if v["ok"] == true { Ok(v["result"].clone()) } else { Err(format!("bridge error: {}", v["error"].as_str().unwrap_or("unknown"))) }
}

fn new_session(dir: &Path, rigj: &RigJson, profile: Option<Profile>) -> Result<String, String> {
    let rig = Rig::from_json(rigj)?;
    let profile = profile.unwrap_or_else(|| rig::auto_map(&rig));
    let sv = Solver::new(rig, &profile)?;
    wr(&dir.join("rig.json"), &serde_json::to_string(rigj).unwrap())?;
    wr(&dir.join("profile.json"), &serde_json::to_string_pretty(&profile).unwrap())?;
    wr(&dir.join("script.jm"), "")?;
    Ok(format!("session {} ready\n{}{}", dir.display(), rig::profile_summary(&profile), crate::limbs::summary(&sv, &sv.limbs)))
}

fn parse_times(a: &Value, c: &Compiled) -> Result<Vec<usize>, String> {
    let n = c.frames.len();
    match a["times"].as_str() {
        None => Ok((0..6).map(|i| i * (n - 1) / 5).collect()),
        Some(t) => t.split(',').map(|x| lang::parse_time(x.trim()).map(|t| ((t.secs(c.fps) * c.fps).round() as usize).min(n - 1))).collect(),
    }
}

fn render_png(sv: &Solver, c: &Compiled, a: &Value, mesh_path: Option<PathBuf>) -> Result<(Vec<u8>, String), String> {
    let frames = parse_times(a, c)?;
    let views: Vec<String> = a["views"].as_str().unwrap_or("front,side,three_quarter").split(',').map(|v| v.trim().to_string()).collect();
    let size = a["size"].as_u64().or(a["size"].as_str().and_then(|x| x.parse().ok())).unwrap_or(256) as usize;
    let mesh = match mesh_path.filter(|p| p.exists() && a["mannequin"] != true && a["mannequin"] != "true") {
        Some(p) => Some(crate::render::Mesh::from_json(&serde_json::from_str(&rd(&p)?).map_err(|e| format!("{}: {e}", p.display()))?, sv)?),
        None => None,
    };
    let png = crate::render::sheet(sv, c, &crate::render::Options { frames: &frames, views: &views, size, mesh: mesh.as_ref() })?;
    let what = match &mesh { Some(m) => format!("skinned mesh, {} triangles{}", m.tris.len(), if m.note.trim().is_empty() { String::new() } else { format!(" ({})", m.note.trim()) }), None => "bone mannequin (no mesh in this session; host_mesh fetches the real one)".to_string() };
    Ok((png, format!("{} columns = frames {:?}, rows = {}; {what}", frames.len(), frames, views.join(", "))))
}

/// Render for the MCP server, which returns the image itself.
pub fn render_bytes(a: &Value) -> Result<(Vec<u8>, String), String> {
    let dir = sdir(a);
    let sv = solver(&dir)?;
    let c = build(&sv, &lines(&dir))?;
    let out = render_png(&sv, &c, a, Some(dir.join("mesh.json")))?;
    if let Some(p) = a["out"].as_str() { fs::write(p, &out.0).map_err(|e| e.to_string())?; }
    Ok(out)
}

fn num(a: &Value, k: &str) -> Option<f64> { a[k].as_f64().or(a[k].as_str().and_then(|x| x.trim().parse().ok())) }
fn flag(a: &Value, k: &str) -> bool { a[k] == true || a[k] == "true" }

/// Frame indices for a video: from..=to (times, default the whole clip), every Nth frame.
fn video_frames(a: &Value, c: &Compiled) -> Result<(Vec<usize>, usize), String> {
    let last = c.frames.len() - 1;
    let at = |k: &str, d: usize| -> Result<usize, String> { match a[k].as_str() { Some(t) => Ok(((lang::parse_time(t.trim())?.secs(c.fps) * c.fps).round() as usize).min(last)), None => Ok(d) } };
    let (from, to) = (at("from", 0)?, at("to", last)?);
    if from > to { return Err(format!("'from' (frame {from}) is after 'to' (frame {to})")); }
    let every = num(a, "every").unwrap_or(1.0).max(1.0) as usize;
    Ok(((from..=to).step_by(every).collect(), every))
}

fn video_out(a: &Value, dir: &Path, default: &str) -> Result<PathBuf, String> {
    let p = a["out"].as_str().map(PathBuf::from).unwrap_or_else(|| dir.join(default));
    if !p.extension().is_some_and(|e| e.eq_ignore_ascii_case("mp4")) { return Err(format!("{}: output must end in .mp4", p.display())); }
    if let Some(d) = p.parent() { if !d.as_os_str().is_empty() { fs::create_dir_all(d).map_err(|e| e.to_string())?; } }
    Ok(std::path::absolute(&p).unwrap_or(p))
}

fn finish_video(a: &Value, out: &Path, mp4: &[u8], summary: String) -> Result<String, String> {
    fs::write(out, mp4).map_err(|e| format!("cannot write {}: {e}", out.display()))?;
    let size = if mp4.len() >= 1_000_000 { format!("{:.1} MB", mp4.len() as f64 / 1e6) } else { format!("{} KB", mp4.len().div_ceil(1000)) };
    let mut msg = format!("wrote {} ({size}): {summary}", out.display());
    if flag(a, "open") { match crate::video::open_with_system(out) { Ok(()) => msg += "\nopened in the system video player", Err(e) => msg += &format!("\nwarn: {e}") } }
    Ok(msg + "\nnote: this is for a person to watch; a model cannot see MP4 output, so use render for your own check")
}

fn video_core(dir: &Path, a: &Value) -> Result<String, String> {
    let sv = solver(dir)?;
    let c = build(&sv, &lines(dir))?;
    let (frames, every) = video_frames(a, &c)?;
    let views: Vec<String> = a["views"].as_str().unwrap_or("front,side,three_quarter").split(',').map(|v| v.trim().to_string()).collect();
    let size = num(a, "size").unwrap_or(320.0) as usize;
    let mesh_path = a["mesh"].as_str().map(PathBuf::from).unwrap_or(dir.join("mesh.json"));
    let mesh = match Some(mesh_path).filter(|p| p.exists() && !flag(a, "mannequin")) {
        Some(p) => Some(crate::render::Mesh::from_json(&serde_json::from_str(&rd(&p)?).map_err(|e| format!("{}: {e}", p.display()))?, &sv)?),
        None => None,
    };
    let fps = c.fps / every as f64;
    let out = video_out(a, dir, "preview.mp4")?;
    let (mp4, info) = crate::render::video(&sv, &c, &crate::render::VideoOptions { frames: &frames, views: &views, size, mesh: mesh.as_ref(), follow: flag(a, "follow"), fps })?;
    let what = match &mesh { Some(m) => format!("skinned mesh, {} triangles", m.tris.len()), None => "bone mannequin (no mesh in this session; host_mesh fetches the real one)".into() };
    finish_video(a, &out, &mp4, format!("{} frames ({}..{}{}), {:.2} s at {:.2} fps, {}x{}, views {} left to right, {}camera, {what}; rendered and encoded in {:.1} s",
        info.frames, frames[0], frames[frames.len() - 1], if every > 1 { format!(" every {every}") } else { String::new() }, info.frames as f64 / fps, fps, info.width, info.height, views.join(","), if flag(a, "follow") { "follow " } else { "fixed " }, info.seconds_render))
}

fn video_host(dir: &Path, a: &Value) -> Result<String, String> {
    // Blender renders and encodes the MP4 itself (bridge `render.video`, the same code as the add-on's
    // "Render MP4 preview" button); the core picks the frame range and checks the script is current.
    let sv = solver(dir)?;
    let c = build(&sv, &lines(dir))?;
    let (frames, every) = video_frames(a, &c)?;
    let start = num(a, "start_frame").unwrap_or(1.0) as i64;
    // the core calls the right-side view side_r, the bridge calls it right; accept both
    let views: Vec<String> = a["views"].as_str().unwrap_or("three_quarter,side").split(',').map(|v| v.trim()).map(|v| if v == "side_r" { "right".to_string() } else { v.to_string() }).collect();
    let size = num(a, "size").unwrap_or(384.0) as i64;
    let out = video_out(a, dir, "preview_blender.mp4")?;
    let stale = match fs::read_to_string(dir.join("applied.jm")) {
        Ok(t) if t == lines(dir).join("\n") => None,
        Ok(_) => Some("WARNING: the script changed since the last host_apply, so Blender is showing an older version of the motion; run host_apply and render again"),
        Err(_) => Some("WARNING: host_apply has not been run for this session, so the video shows whatever animation the Blender scene already had"),
    };
    let mut p = json!({"frame_start": frames[0] as i64 + start, "frame_end": frames[frames.len() - 1] as i64 + start, "views": views,
        "size": size, "step": every, "facing": if sv.turned { "+Y" } else { "-Y" }, "out_path": out.to_string_lossy()});
    if let Some(e) = a["engine"].as_str() { p["engine"] = json!(e); }
    if let Some(arm) = a["armature"].as_str() { p["armature"] = json!(arm); }
    let timeout = num(a, "timeout").unwrap_or(3600.0).max(10.0) as u64;
    let r = bridge_t("render.video", p, timeout)?;
    let mut msg = format!("wrote {}: {} frames (scene {}..{}{}) at {} fps, views {} left to right, Blender engine {}, {} s",
        r["path"].as_str().unwrap_or("?"), r["frames"], frames[0] as i64 + start, frames[frames.len() - 1] as i64 + start,
        if every > 1 { format!(" every {every}") } else { String::new() }, r["fps"], views.join(","), r["engine"].as_str().unwrap_or("?"), r["seconds"]);
    msg += &r["notes"].as_array().map(|n| n.iter().filter_map(|x| x.as_str()).map(|x| format!("\nnote: {x}")).collect::<String>()).unwrap_or_default();
    if flag(a, "open") { match crate::video::open_with_system(&out) { Ok(()) => msg += "\nopened in the system video player", Err(e) => msg += &format!("\nwarn: {e}") } }
    msg += "\nnote: this is for a person to watch; a model cannot see MP4 output, so use render for your own check";
    Ok(match stale { Some(w) => format!("{msg}\n{w}"), None => msg })
}

pub fn call(tool: &str, a: &Value) -> Result<String, String> {
    let dir = sdir(a);
    let as_json = a["json"] == true || a["json"] == "true";
    match tool {
        "help" => Ok(HELP.to_string()),
        "demo_rig" => { let j = crate::demo::demo_rig(a["style"].as_str().unwrap_or("mixamo"))?; let out = s(a, "out")?; wr(Path::new(out), &serde_json::to_string(&j).unwrap())?; Ok(format!("wrote {out} ({} bones)", j.bones.len())) }
        "rig_map" => {
            let rig = load_rig(Path::new(s(a, "rig")?))?;
            let p = rig::auto_map(&rig);
            if let Some(out) = a["out"].as_str() { wr(Path::new(out), &serde_json::to_string_pretty(&p).unwrap())?; }
            Ok(if as_json { serde_json::to_string_pretty(&p).unwrap() } else { rig::profile_summary(&p) })
        }
        "new" => {
            let rigj: RigJson = serde_json::from_str(&rd(Path::new(s(a, "rig")?))?).map_err(|e| format!("not a valid jm.rig/1 file: {e}"))?;
            let profile = match a["profile"].as_str() { Some(p) => Some(load_profile(Path::new(p))?), None => None };
            new_session(&dir, &rigj, profile)
        }
        "op" => {
            let text = s(a, "text")?;
            let frag = lang::parse(text)?;
            if frag.is_empty() { return Err("no statement given".into()); }
            let mut new = lines(&dir);
            let first = new.len() + 1;
            for (st, src) in &frag {
                if matches!(st, Stmt::Clip { .. }) && !new.is_empty() { new[0] = src.clone(); } else { new.push(src.clone()); }
            }
            let label = if frag.len() == 1 { format!("#{first} {}", frag[0].1) } else { format!("#{first}-{} ({} statements)", new.len(), frag.len()) };
            commit(&dir, new, &label, as_json)
        }
        "set" | "del" => {
            let n = a["n"].as_u64().or(a["n"].as_str().and_then(|x| x.trim_start_matches('#').parse().ok())).ok_or("missing statement number 'n'")? as usize;
            let mut new = lines(&dir);
            if n < 1 || n > new.len() { return Err(format!("no statement #{n} (script has {})", new.len())); }
            if tool == "del" { if n == 1 { return Err("cannot delete the clip statement".into()); } let old = new.remove(n - 1); commit(&dir, new, &format!("del #{n} {old}"), as_json) }
            else {
                let frag = lang::parse(s(a, "text")?)?;
                if frag.len() != 1 { return Err("set takes exactly one statement".into()); }
                new[n - 1] = frag[0].1.clone();
                commit(&dir, new, &format!("set #{n} {}", frag[0].1), as_json)
            }
        }
        "limbs" => { let sv = solver(&dir)?; Ok(format!("{}{}", crate::limbs::summary(&sv, &sv.limbs), crate::limbs::states_table())) }
        "expand" => {
            let n = a["n"].as_u64().or(a["n"].as_str().and_then(|x| x.trim_start_matches('#').parse().ok())).ok_or("missing statement number 'n'")? as usize;
            let sv = solver(&dir)?;
            let ls = lines(&dir);
            if n < 1 || n > ls.len() { return Err(format!("no statement #{n} (script has {})", ls.len())); }
            let st = lang::parse(&ls.join("\n"))?;
            let Some(Stmt::Clip { fps, len, .. }) = st.first().map(|x| &x.0) else { return Err("the script has no clip statement".into()) };
            let (fps, total) = (*fps, len.secs(*fps));
            match &st[n - 1].0 {
                Stmt::Recipe { .. } => Ok(crate::recipes::expand(&sv, &st[n - 1].0, total, fps)?.join("\n")),
                _ => Err(format!("#{n} is not a recipe (leap, pounce, shakeoff)")),
            }
        }
        "show" => Ok(lines(&dir).iter().enumerate().map(|(i, l)| format!("#{} {l}", i + 1)).collect::<Vec<_>>().join("\n")),
        "render" => {
            let out = s(a, "out")?;
            let sv = solver(&dir)?;
            let c = build(&sv, &lines(&dir))?;
            let (png, what) = render_png(&sv, &c, a, Some(a["mesh"].as_str().map(PathBuf::from).unwrap_or(dir.join("mesh.json"))))?;
            fs::write(out, &png).map_err(|e| format!("cannot write {out}: {e}"))?;
            Ok(format!("wrote {out}: {what}"))
        }
        "host_mesh" => {
            let max_tris = a["max_triangles"].as_u64().or(a["max_triangles"].as_str().and_then(|x| x.parse().ok())).unwrap_or(30000);
            let mut p = json!({"max_triangles": max_tris});
            if let Some(arm) = a["armature"].as_str() { p["armature"] = json!(arm); }
            let mut r = bridge("mesh.export", p)?;
            if let Some(path) = r["path"].as_str() { r = serde_json::from_str(&rd(Path::new(path))?).map_err(|e| format!("mesh file is not valid JSON: {e}"))?; }
            let m = crate::render::Mesh::from_json(&r, &solver(&dir)?)?;
            wr(&dir.join("mesh.json"), &r.to_string())?;
            Ok(format!("mesh stored for this session: {} vertices, {} triangles. {}", m.verts.len(), m.tris.len(), m.note.trim()))
        }
        "report" | "look" | "export" | "svg" | "host_apply" | "host_render" => {
            let sv = solver(&dir)?;
            let c = build(&sv, &lines(&dir))?;
            match tool {
                "report" => { let r = checks::analyse(&sv, &c, Some(&c), "report"); Ok(if as_json { r.to_string() } else { checks::text(&r) }) }
                "look" => {
                    let mut out = vec![];
                    for t in a["time"].as_str().unwrap_or("0s").split(',') { let t = lang::parse_time(t.trim())?; out.push(checks::look(&sv, &c, (t.secs(c.fps) * c.fps).round() as usize)); }
                    Ok(out.join("\n\n"))
                }
                "export" => { let out = s(a, "out")?; wr(Path::new(out), &sv.export(&c).to_string())?; Ok(format!("wrote {out}: {} frames", c.frames.len())) }
                "svg" => { let out = s(a, "out")?; let fr = parse_times(a, &c)?; wr(Path::new(out), &crate::svg::sheet(&sv, &c, &fr))?; Ok(format!("wrote {out}: frames {:?}, front and side views", fr)) }
                "host_apply" => {
                    let mut p = json!({"clip": sv.export(&c), "action": a["action"].as_str().unwrap_or(&c.name), "start_frame": a["start_frame"].as_i64().or(a["start_frame"].as_str().and_then(|x| x.parse().ok())).unwrap_or(1), "replace": true});
                    if let Some(arm) = a["armature"].as_str() { p["armature"] = json!(arm); }
                    let r = bridge("clip.apply", p)?;
                    // remembered so host_video can tell when Blender holds an older version of the script
                    wr(&dir.join("applied.jm"), &lines(&dir).join("\n")).ok();
                    let err = r["verify_max_error_m"].as_f64();
                    Ok(format!("applied: {r}{}", match err { Some(e) if e > 0.001 => format!("\nWARNING: Blender disagrees with the core by {e:.4} m; the rig description or mapping is off"), None => "\nwarn: bridge did not report verify_max_error_m".into(), _ => String::new() }))
                }
                _ => {
                    let start = a["start_frame"].as_i64().or(a["start_frame"].as_str().and_then(|x| x.parse().ok())).unwrap_or(1);
                    let frames: Vec<i64> = parse_times(a, &c)?.into_iter().map(|f| f as i64 + start).collect();
                    // the core calls the right-side view side_r, the bridge calls it right
                    let views: Vec<&str> = a["views"].as_str().unwrap_or("front,side,three_quarter").split(',').map(|v| match v.trim() { "side_r" => "right", v => v }).collect();
                    let mut p = json!({"frames": frames, "views": views, "size": a["size"].as_i64().or(a["size"].as_str().and_then(|x| x.parse().ok())).unwrap_or(512),
                        "facing": if sv.turned { "+Y" } else { "-Y" }});
                    if let Some(arm) = a["armature"].as_str() { p["armature"] = json!(arm); }
                    Ok(bridge("render.views", p)?.to_string())
                }
            }
        }
        "undo" => {
            let hist = dir.join("history");
            let mut files: Vec<PathBuf> = fs::read_dir(&hist).map_err(|_| "nothing to undo".to_string())?.filter_map(|e| e.ok().map(|e| e.path())).collect();
            files.sort();
            let last = files.pop().ok_or("nothing to undo")?;
            wr(&dir.join("script.jm"), &(rd(&last)? + "\n"))?;
            fs::remove_file(&last).ok();
            Ok(format!("undone; script has {} statements", lines(&dir).len()))
        }
        "checkpoint" => { let n = s(a, "name")?; wr(&dir.join("checkpoints").join(format!("{n}.jm")), &lines(&dir).join("\n"))?; Ok(format!("checkpoint '{n}' saved ({} statements)", lines(&dir).len())) }
        "rollback" => {
            let n = s(a, "name")?;
            let text = rd(&dir.join("checkpoints").join(format!("{n}.jm"))).map_err(|_| format!("no checkpoint '{n}'"))?;
            commit(&dir, text.lines().map(|l| l.to_string()).collect(), &format!("rollback {n}"), as_json)
        }
        "compile" => {
            let rig = load_rig(Path::new(s(a, "rig")?))?;
            let profile = match a["profile"].as_str() { Some(p) => load_profile(Path::new(p))?, None => rig::auto_map(&rig) };
            let mut sv = Solver::new(rig, &profile)?;
            sv.ref_dir = Path::new(s(a, "script")?).parent().map(|p| p.to_path_buf()).unwrap_or_default();
            let stmts: Vec<Stmt> = lang::parse(&rd(Path::new(s(a, "script")?))?)?.into_iter().map(|p| p.0).collect();
            let c = sv.compile(&stmts)?;
            if let Some(out) = a["out"].as_str() { wr(Path::new(out), &sv.export(&c).to_string())?; }
            if let Some(out) = a["ref_out"].as_str() { wr(Path::new(out), &sv.export_ref(&c).to_string())?; }
            if let Some(out) = a["png"].as_str() { let (png, _) = render_png(&sv, &c, a, a["mesh"].as_str().map(PathBuf::from))?; fs::write(out, &png).map_err(|e| e.to_string())?; }
            if let Some(out) = a["svg"].as_str() { wr(Path::new(out), &crate::svg::sheet(&sv, &c, &parse_times(a, &c)?))?; }
            let r = checks::analyse(&sv, &c, None, "compile");
            Ok(if as_json { r.to_string() } else { checks::text(&r) })
        }
        "video" => video_core(&dir, a),
        "host_video" => video_host(&dir, a),
        "critique" => critique(&dir, a).map(|(t, _)| t),
        "host_ping" => Ok(bridge("ping", json!({}))?.to_string()),
        "host_scene" => Ok(bridge("scene.info", json!({}))?.to_string()),
        "host_rig" => {
            let p = match a["armature"].as_str() { Some(arm) => json!({"armature": arm}), None => json!({}) };
            let r = bridge("rig.describe", p)?;
            let rigj: RigJson = serde_json::from_value(r).map_err(|e| format!("bridge returned an invalid jm.rig/1: {e}"))?;
            new_session(&dir, &rigj, None)
        }
        _ => Err(format!("unknown command '{tool}'")),
    }
}

fn truthy(v: &Value) -> bool { v == &json!(true) || v.as_str().is_some_and(|x| matches!(x, "true" | "1" | "yes")) }

/// The critic pass (see critic.rs). Returns the text for the author and, when the package was
/// built, the image files in it (the MCP server can return them inline).
pub fn critique(dir: &Path, a: &Value) -> Result<(String, Vec<PathBuf>), String> {
    let sv = solver(dir)?;
    let lines = lines(dir);
    let c = build(&sv, &lines)?;
    let hash = crate::critic::script_hash(&lines);
    let cdir = a["out"].as_str().map(PathBuf::from).unwrap_or(dir.join("critic"));
    let store = |v: Value, notes: Vec<String>, how: &str| -> Result<String, String> {
        let judged = v["script_hash"].as_str().map(|x| x.to_string()).unwrap_or(hash.clone());
        let rec = json!({"script_hash": judged, "how": how, "verdict": v});
        wr(&dir.join("critic").join("verdict.json"), &serde_json::to_string_pretty(&rec).unwrap())?;
        let mut hist = fs::OpenOptions::new().create(true).append(true).open(dir.join("critic").join("history.jsonl")).map_err(|e| e.to_string())?;
        writeln!(hist, "{}", rec).map_err(|e| e.to_string())?;
        let mut t = crate::critic::as_text(&rec["verdict"], &judged, &hash);
        for n in notes { t += &format!("note: {n}\n"); }
        Ok(t)
    };
    if let Some(v) = a["verdict"].as_str() {
        let text = if Path::new(v.trim()).is_file() { rd(Path::new(v.trim()))? } else { v.to_string() };
        let (mut verdict, notes) = crate::critic::normalise(crate::critic::extract_json(&text)?)?;
        // the verdict judges the package that was built; if the script changed since, say so
        let pkg_hash = fs::read_to_string(cdir.join("request.json")).ok().and_then(|t| serde_json::from_str::<Value>(&t).ok()).and_then(|r| r["script_hash"].as_str().map(|x| x.to_string()));
        verdict["script_hash"] = json!(pkg_hash.unwrap_or(hash.clone()));
        return Ok((store(verdict, notes, "verdict")?, vec![]));
    }
    if truthy(&a["status"]) {
        let rec: Value = serde_json::from_str(&rd(&dir.join("critic").join("verdict.json")).map_err(|_| "no critic verdict yet for this session".to_string())?).map_err(|e| e.to_string())?;
        return Ok((crate::critic::as_text(&rec["verdict"], rec["script_hash"].as_str().unwrap_or(""), &hash), vec![]));
    }
    let intent = match a["intent"].as_str() { Some(i) if !i.trim().is_empty() => { wr(&dir.join("critic").join("intent.txt"), i.trim())?; i.trim().to_string() } _ => fs::read_to_string(dir.join("critic").join("intent.txt")).unwrap_or_default() };
    let mesh = match dir.join("mesh.json") { p if p.exists() && !truthy(&a["mannequin"]) => Some(crate::render::Mesh::from_json(&serde_json::from_str(&rd(&p)?).map_err(|e| format!("{}: {e}", p.display()))?, &sv)?), _ => None };
    let refs: Vec<String> = a["reference"].as_str().map(|r| r.split(',').map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect()).unwrap_or_default();
    let opts = crate::critic::Opts { intent: &intent, body: a["body"].as_str(), references: refs, mesh: mesh.as_ref() };
    let sum = crate::critic::package(&sv, &c, &lines, &opts, &cdir)?;
    let abs = fs::canonicalize(&cdir).unwrap_or(cdir.clone());
    let images: Vec<PathBuf> = sum["images"].as_array().unwrap().iter().map(|f| abs.join(f.as_str().unwrap())).collect();
    let cmd = a["run"].as_str().filter(|x| !matches!(*x, "true" | "false" | "1" | "0")).map(|x| x.to_string()).or_else(|| std::env::var("JM_CRITIC_CMD").ok().filter(|x| !x.trim().is_empty()));
    let run = !matches!(a["run"].as_str(), Some("false" | "0")) && a["run"] != json!(false);
    if let (Some(cmd), true) = (cmd, run) {
        let full = format!("{cmd} \"{}\"", abs.display());
        let out = if cfg!(windows) { std::process::Command::new("cmd").args(["/C", &full]).output() } else { std::process::Command::new("sh").args(["-c", &full]).output() }
            .map_err(|e| format!("cannot run critic command '{cmd}': {e}"))?;
        let stdout = String::from_utf8_lossy(&out.stdout);
        if !out.status.success() { return Err(format!("critic command failed ({}): {}{}", out.status, String::from_utf8_lossy(&out.stderr).trim(), stdout.trim())); }
        let (mut verdict, notes) = crate::critic::normalise(crate::critic::extract_json(&stdout)?)?;
        verdict["script_hash"] = json!(hash);
        return Ok((store(verdict, notes, &format!("run: {cmd}"))?, images));
    }
    let files: Vec<String> = images.iter().map(|p| p.display().to_string()).collect();
    Ok((format!("critic package for script {hash} written to {} (body: {}).\n\
Do not judge it yourself: you wrote the motion and will see what you meant. Give it to a separate model:\n\
- a sub-agent with no other context: give it the text of {} and these images, and ask for the JSON answer:\n  {}\n\
- another provider: python tools/critic/jm_critic.py \"{}\" --provider gemini|anthropic|openai (API key in the environment),\n  \
or set JM_CRITIC_CMD to that command and critique runs it itself.\n\
- no second model available: call critique with inline=true (MCP) and judge it strictly by prompt.md yourself (weaker).\n\
Then record the answer: critique --verdict '<the JSON>' (or a path to a file holding it). Show the person only work that passed.",
        abs.display(), sum["body"].as_str().unwrap_or("?"), abs.join("prompt.md").display(), files.join("\n  "), abs.display()), images))
}

pub const TOOLS: &[(&str, &str, &[(&str, &str, bool)])] = &[
    ("help", "Motion language reference: statements, selectors, joint values, workflow. Read this first.", &[]),
    ("critique", "Critic pass before a person sees the motion. Builds a package (key-moment sheet, filmstrip, motion graphs, facts, prompt, answer schema) for a SEPARATE model to judge against the intent; with verdict=<its JSON> records the answer and returns the fix list. Runs the critic itself when JM_CRITIC_CMD is set.", &[("session", "session name", false), ("intent", "what the motion should be, in the user's words (stored; needed the first time)", false), ("verdict", "the critic's JSON answer, or a path to it: record it and get the fix list", false), ("reference", "comma list of reference images (png/jpg) showing how it should look", false), ("body", "override the detected body type, e.g. 'quadruped (wolf)'", false), ("run", "a command to run the critic with (package dir appended), or false to skip JM_CRITIC_CMD", false), ("status", "true: show the last verdict and whether the script changed since", false), ("inline", "MCP only: true returns the images and prompt inline, for hosts that must judge it themselves", false), ("out", "package folder (default <session>/critic)", false), ("mannequin", "true to draw the bone mannequin even if a mesh was fetched", false)]),
    ("host_ping", "Check that the Blender bridge add-on is reachable.", &[]),
    ("host_scene", "List armatures in the open Blender scene.", &[]),
    ("host_rig", "Read an armature from Blender, auto-map it to the canonical skeleton and start a session on it. Returns the mapping summary.", &[("session", "session name", false), ("armature", "armature object name (default: active)", false)]),
    ("new", "Start a session from a jm.rig/1 file on disk (no Blender needed).", &[("session", "session name", false), ("rig", "path to rig JSON", true), ("profile", "path to a saved jm.profile/1 to use instead of auto-mapping", false)]),
    ("rig_map", "Auto-map a jm.rig/1 file and print the mapping with confidence scores.", &[("rig", "path to rig JSON", true), ("out", "where to save the profile", false), ("json", "true for the full profile", false)]),
    ("op", "Append one or more statements to the script. Returns the numeric report: what moved, foot slide, penetration, contact gaps, joint limits, velocity, balance. A failed op changes nothing.", &[("session", "session name", false), ("text", "statement(s) in the motion language", true), ("json", "true for JSON report", false)]),
    ("set", "Replace statement #n.", &[("session", "session name", false), ("n", "statement number", true), ("text", "new statement", true)]),
    ("del", "Delete statement #n.", &[("session", "session name", false), ("n", "statement number", true)]),
    ("limbs", "List the rig's limbs (legs, arms, tails, free limbs), their group (fore/hind) and which way each joint folds, as the tool found them.", &[("session", "session name", false)]),
    ("expand", "Print the ordinary statements a recipe (leap, pounce, shakeoff) stands for. Paste them over the recipe with set/del/op to edit them.", &[("session", "session name", false), ("n", "statement number of the recipe", true)]),
    ("show", "Show the numbered script (#N before each statement; remove the numbers to get a script file).", &[("session", "session name", false)]),
    ("report", "Recompute the checks for the whole clip.", &[("session", "session name", false), ("json", "true for JSON", false)]),
    ("look", "Numeric view of one or more frames: joint positions, solved knee and elbow flex, lean, which IK pins are active, and authored joint values.", &[("session", "session name", false), ("time", "e.g. 0.8s or 24f, or a comma list 0.5s,0.9s", true)]),
    ("undo", "Undo the last change.", &[("session", "session name", false)]),
    ("checkpoint", "Save the script under a name.", &[("session", "session name", false), ("name", "checkpoint name", true)]),
    ("rollback", "Restore a checkpoint.", &[("session", "session name", false), ("name", "checkpoint name", true)]),
    ("render", "Shaded contact sheet with no Blender: one column per time, one row per view. Uses the rig's real skinned mesh if host_mesh has fetched it, else a bone mannequin. Over MCP the image is returned directly.", &[("session", "session name", false), ("out", "output .png path", false), ("times", "comma list like 0s,0.5s,1s (default: 6 evenly spaced)", false), ("views", "comma list: front,back,side,side_r,three_quarter,top (default front,side,three_quarter)", false), ("size", "pixels per cell (default 256)", false), ("mannequin", "true to force the bone mannequin", false)]),
    ("host_mesh", "Fetch the rig's skinned mesh from Blender once, so render can draw the real character without Blender afterwards.", &[("session", "session name", false), ("armature", "armature name", false), ("max_triangles", "default 30000", false)]),
    ("video", "MP4 preview of the clip with no Blender, for a person to watch: the same renderer as render, every frame, views side by side. Writes the file and returns its path (a model cannot watch it; use render to check poses yourself).", &[("session", "session name", false), ("out", "output .mp4 path (default <session dir>/preview.mp4)", false), ("from", "start time, e.g. 0.5s (default clip start)", false), ("to", "end time (default clip end)", false), ("views", "comma list, left to right: front,back,side,side_r,three_quarter,top (default front,side,three_quarter)", false), ("size", "pixels per view, height of the video (default 320)", false), ("every", "render every Nth frame; playback stays real time (default 1)", false), ("follow", "true: camera follows the hips across the floor instead of a fixed framing", false), ("mannequin", "true to force the bone mannequin", false), ("open", "true: open the file in the system video player", false)]),
    ("host_video", "MP4 preview rendered by Blender on the real character (run host_apply first so the scene holds the clip): clay shading, one fixed framing, views side by side. Blender renders and encodes it (same as the add-on's Render MP4 preview button); slower than video. For a person to watch; returns the file path.", &[("session", "session name", false), ("out", "output .mp4 path (default <session dir>/preview_blender.mp4)", false), ("from", "start time (default clip start)", false), ("to", "end time (default clip end)", false), ("views", "comma list: front,back,side,side_r (or right),top,three_quarter (default three_quarter,side)", false), ("size", "pixels per view (default 384)", false), ("every", "render every Nth frame; playback stays real time (default 1)", false), ("start_frame", "scene frame the clip starts on, as given to host_apply (default 1)", false), ("armature", "armature name", false), ("engine", "auto, workbench, eevee or cycles (default auto)", false), ("timeout", "seconds to wait for Blender (default 3600)", false), ("open", "true: open the file in the system video player", false)]),
    ("svg", "Write a stick-figure contact sheet (front and side views) without Blender.", &[("session", "session name", false), ("out", "output .svg path", true), ("times", "comma list like 0s,0.5s,1s", false)]),
    ("export", "Write the clip as jm.clip/1 JSON.", &[("session", "session name", false), ("out", "output path", true)]),
    ("host_apply", "Bake the clip onto the armature in Blender as an action and verify joint positions against the core.", &[("session", "session name", false), ("armature", "armature name", false), ("action", "action name", false), ("start_frame", "scene start frame (default 1)", false)]),
    ("host_render", "Render views of the animated rig in Blender. Returns image paths.", &[("session", "session name", false), ("times", "comma list like 0s,0.5s", false), ("views", "comma list: front,back,side,side_r (or right),top,three_quarter", false), ("size", "pixels", false), ("armature", "armature name", false)]),
];

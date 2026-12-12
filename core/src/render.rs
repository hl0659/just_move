//! Shaded review renders with no host application: a small software rasterizer that draws a
//! multi-view contact sheet as PNG. Geometry is either the rig's real skinned mesh (jm.mesh/1) or,
//! when there is none, a mannequin of capsules built around the bones.
use crate::canon::{Kind, Side};
use crate::compile::{Compiled, Frame, Solver};
use glam::DVec3;

pub struct Mesh { pub verts: Vec<DVec3>, pub tris: Vec<[u32; 3]>, pub skin: Vec<Vec<(usize, f64)>>, pub note: String }

impl Mesh {
    pub fn from_json(v: &serde_json::Value, s: &Solver) -> Result<Mesh, String> {
        if v["format"] != "jm.mesh/1" { return Err("mesh format is not jm.mesh/1".into()); }
        // mesh positions arrive in the host's units, like the rig; the core works in metres
        let u = s.rig.unit;
        let p3 = |x: &serde_json::Value| -> Option<DVec3> { let a = x.as_array()?; Some(DVec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?) * u) };
        let verts: Vec<DVec3> = v["vertices"].as_array().ok_or("mesh has no vertices")?.iter().map(|x| p3(x).map(|p| s.from_file(p)).ok_or("bad vertex")).collect::<Result<_, _>>()?;
        let tris: Vec<[u32; 3]> = v["triangles"].as_array().ok_or("mesh has no triangles")?.iter().map(|x| { let a = x.as_array()?; Some([a.first()?.as_u64()? as u32, a.get(1)?.as_u64()? as u32, a.get(2)?.as_u64()? as u32]) }).collect::<Option<_>>().ok_or("bad triangle")?;
        if tris.iter().flatten().any(|&i| i as usize >= verts.len()) { return Err("mesh triangle index out of range".into()); }
        let names: Vec<Option<usize>> = v["skin"]["bones"].as_array().map(|a| a.iter().map(|n| n.as_str().and_then(|n| s.rig.find(n))).collect()).unwrap_or_default();
        let (idx, wts) = (v["skin"]["indices"].as_array(), v["skin"]["weights"].as_array());
        let mut skin = vec![vec![]; verts.len()];
        let mut unskinned = 0;
        if let (Some(idx), Some(wts)) = (idx, wts) {
            if idx.len() != verts.len() || wts.len() != verts.len() { return Err("mesh skin arrays do not match the vertex count".into()); }
            for i in 0..verts.len() {
                let (ia, wa) = (idx[i].as_array().ok_or("bad skin indices")?, wts[i].as_array().ok_or("bad skin weights")?);
                let mut inf: Vec<(usize, f64)> = ia.iter().zip(wa).filter_map(|(a, b)| { let w = b.as_f64()?; if w <= 0.0 { return None; } names.get(a.as_u64()? as usize).copied().flatten().map(|bone| (bone, w)) }).collect();
                let sum: f64 = inf.iter().map(|x| x.1).sum();
                if sum > 1e-9 { for x in inf.iter_mut() { x.1 /= sum; } } else { unskinned += 1; }
                skin[i] = inf;
            }
        } else { unskinned = verts.len(); }
        let mut note = v["note"].as_str().unwrap_or("").to_string();
        if unskinned > 0 { note += &format!(" {unskinned} of {} vertices have no usable bone weights and stay at rest", verts.len()); }
        Ok(Mesh { verts, tris, skin, note })
    }
    #[cfg(test)]
    pub fn posed_at(&self, s: &Solver, fr: &Frame) -> Vec<DVec3> { self.posed(s, fr) }
    fn posed(&self, s: &Solver, fr: &Frame) -> Vec<DVec3> {
        self.verts.iter().zip(&self.skin).map(|(v, inf)| {
            if inf.is_empty() { return *v; }
            let mut p = DVec3::ZERO;
            for &(b, w) in inf { p += (fr.heads[b] + fr.w[b] * (*v - s.rig.bones[b].head)) * w; }
            p
        }).collect()
    }
}

type Tri = ([DVec3; 3], [f64; 3]);

fn capsule(out: &mut Vec<Tri>, a: DVec3, b: DVec3, r: f64, col: [f64; 3]) {
    let ax = (b - a).normalize_or_zero();
    if ax.length() < 0.5 { return; }
    let u = if ax.z.abs() < 0.9 { ax.cross(DVec3::Z).normalize() } else { ax.cross(DVec3::X).normalize() };
    let v = ax.cross(u);
    const N: usize = 10;
    let ring = |c: DVec3, rad: f64| -> Vec<DVec3> { (0..N).map(|i| { let t = i as f64 / N as f64 * std::f64::consts::TAU; c + (u * t.cos() + v * t.sin()) * rad }).collect() };
    // rounded ends: two extra rings per end
    let len = (b - a).length();
    let e = r.min(len * 0.5);
    let rings = [ring(a - ax * e * 0.6, r * 0.55), ring(a, r), ring(b, r), ring(b + ax * e * 0.6, r * 0.55)];
    for k in 0..3 { for i in 0..N { let j = (i + 1) % N;
        out.push(([rings[k][i], rings[k][j], rings[k + 1][j]], col));
        out.push(([rings[k][i], rings[k + 1][j], rings[k + 1][i]], col));
    } }
    let (ca, cb) = (a - ax * e, b + ax * e);
    for i in 0..N { let j = (i + 1) % N; out.push(([ca, rings[0][j], rings[0][i]], col)); out.push(([cb, rings[3][i], rings[3][j]], col)); }
}

fn mannequin(s: &Solver, fr: &Frame) -> Vec<Tri> {
    let h = s.rig.height;
    let mut out = vec![];
    for d in &s.driven {
        let (a, b) = (fr.heads[d.bone], s.tail(fr, d.bone));
        let len = (b - a).length();
        let r = h * match d.kind {
            Kind::Hips => 0.075, Kind::Spine | Kind::Chest | Kind::UpperChest => 0.07, Kind::Neck => 0.03, Kind::Head => 0.055,
            Kind::Shoulder => 0.03, Kind::UpperArm => 0.028, Kind::LowerArm => 0.023, Kind::Hand => 0.018,
            Kind::UpperLeg => 0.042, Kind::LowerLeg => 0.032, Kind::Foot => 0.022, Kind::Toes => 0.018,
            Kind::Thumb(_) | Kind::Finger(..) => 0.006, Kind::Jaw => 0.018, Kind::Eye => continue,
            Kind::Chain => (0.2 * len / h).clamp(0.007, 0.05),
        };
        let col = match d.side { Side::L => [0.80, 0.42, 0.36], Side::R => [0.36, 0.50, 0.80], Side::C => [0.70, 0.70, 0.72] };
        capsule(&mut out, a, b, r, col);
    }
    out
}

const FONT: [(char, [u8; 5]); 28] = [
    ('0', [7, 5, 5, 5, 7]), ('1', [2, 6, 2, 2, 7]), ('2', [7, 1, 7, 4, 7]), ('3', [7, 1, 7, 1, 7]), ('4', [5, 5, 7, 1, 1]),
    ('5', [7, 4, 7, 1, 7]), ('6', [7, 4, 7, 5, 7]), ('7', [7, 1, 2, 2, 2]), ('8', [7, 5, 7, 5, 7]), ('9', [7, 5, 7, 1, 7]),
    ('.', [0, 0, 0, 0, 2]), ('f', [3, 4, 6, 4, 4]), ('s', [3, 4, 2, 1, 6]), ('r', [0, 3, 4, 4, 4]), ('o', [0, 7, 5, 5, 7]),
    ('n', [0, 6, 5, 5, 5]), ('t', [2, 7, 2, 2, 3]), ('i', [2, 0, 2, 2, 2]), ('d', [1, 1, 7, 5, 7]), ('e', [7, 5, 7, 4, 7]),
    ('q', [7, 5, 7, 1, 1]), ('p', [7, 5, 7, 4, 4]), ('/', [1, 1, 2, 4, 4]), (' ', [0, 0, 0, 0, 0]),
    ('b', [4, 4, 7, 5, 7]), ('a', [0, 7, 1, 7, 7]), ('c', [0, 7, 4, 4, 7]), ('k', [4, 5, 6, 6, 5]),
];

struct Img { w: usize, h: usize, px: Vec<[f64; 3]>, z: Vec<f64> }
impl Img {
    fn text(&mut self, x: usize, y: usize, s: &str, k: usize, col: [f64; 3]) {
        for (ci, ch) in s.chars().enumerate() {
            let Some(g) = FONT.iter().find(|g| g.0 == ch) else { continue };
            for (ry, row) in g.1.iter().enumerate() { for rx in 0..3 { if row & (4 >> rx) != 0 {
                for dy in 0..k { for dx in 0..k { let (px, py) = (x + (ci * 4 + rx) * k + dx, y + ry * k + dy); if px < self.w && py < self.h { self.px[py * self.w + px] = col; } } }
            } } }
        }
    }
    fn tri(&mut self, p: [(f64, f64, f64); 3], col: [f64; 3], clip: (usize, usize, usize, usize), depth: bool) {
        let (x0, y0, x1, y1) = clip;
        let minx = p.iter().map(|q| q.0).fold(f64::MAX, f64::min).floor().max(x0 as f64) as usize;
        let maxx = (p.iter().map(|q| q.0).fold(f64::MIN, f64::max).ceil().min(x1 as f64 - 1.0)).max(0.0) as usize;
        let miny = p.iter().map(|q| q.1).fold(f64::MAX, f64::min).floor().max(y0 as f64) as usize;
        let maxy = (p.iter().map(|q| q.1).fold(f64::MIN, f64::max).ceil().min(y1 as f64 - 1.0)).max(0.0) as usize;
        let area = (p[1].0 - p[0].0) * (p[2].1 - p[0].1) - (p[2].0 - p[0].0) * (p[1].1 - p[0].1);
        if area.abs() < 1e-9 { return; }
        for y in miny..=maxy { for x in minx..=maxx {
            let (fx, fy) = (x as f64 + 0.5, y as f64 + 0.5);
            let w0 = ((p[1].0 - fx) * (p[2].1 - fy) - (p[2].0 - fx) * (p[1].1 - fy)) / area;
            let w1 = ((p[2].0 - fx) * (p[0].1 - fy) - (p[0].0 - fx) * (p[2].1 - fy)) / area;
            let w2 = 1.0 - w0 - w1;
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 { continue; }
            let i = y * self.w + x;
            if depth { let z = w0 * p[0].2 + w1 * p[1].2 + w2 * p[2].2; if z >= self.z[i] { continue; } self.z[i] = z; }
            self.px[i] = col;
        } }
    }
}

pub struct Options<'a> { pub frames: &'a [usize], pub views: &'a [String], pub size: usize, pub mesh: Option<&'a Mesh> }

const SS: usize = 2; // supersampling

fn geometry(s: &Solver, fr: &Frame, mesh: Option<&Mesh>) -> Vec<Tri> {
    match mesh { Some(m) => { let p = m.posed(s, fr); m.tris.iter().map(|t| ([p[t[0] as usize], p[t[1] as usize], p[t[2] as usize]], [0.72, 0.72, 0.75])).collect() } None => mannequin(s, fr) }
}

/// Bounds of what is drawn at one frame (posed vertices for a mesh, capsules for the mannequin).
fn bounds(s: &Solver, fr: &Frame, mesh: Option<&Mesh>) -> (DVec3, DVec3) {
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    match mesh {
        Some(m) => for p in m.posed(s, fr) { lo = lo.min(p); hi = hi.max(p); },
        None => for t in mannequin(s, fr) { for p in t.0 { lo = lo.min(p); hi = hi.max(p); } },
    }
    (lo, hi)
}

struct Cam { dir: DVec3, right: DVec3, up: DVec3, light: DVec3, label: &'static str }

fn cam(view: &str) -> Result<Cam, String> {
    let (dir, label) = match view {
        "front" => (DVec3::new(0.0, 1.0, 0.0), "front"), "back" => (DVec3::new(0.0, -1.0, 0.0), "back"),
        "side" => (DVec3::new(1.0, 0.0, 0.0), "side"), "side_r" => (DVec3::new(-1.0, 0.0, 0.0), "side r"),
        "three_quarter" | "3q" => (DVec3::new(0.62, 0.68, -0.39).normalize(), "3/4"),
        "top" => (DVec3::new(0.0, 0.001, -1.0).normalize(), "top"),
        other => return Err(format!("unknown view '{other}' (front back side side_r three_quarter top)")),
    };
    let right = if view == "top" { DVec3::X } else { dir.cross(DVec3::Z).normalize() };
    let up = right.cross(dir).normalize();
    let light = (-dir * 0.7 + up * 0.6 - right * 0.35).normalize();
    Ok(Cam { dir, right, up, light, label })
}

/// Draw one cell: floor grid, flat shadow, then the body with a depth buffer.
#[allow(clippy::too_many_arguments)]
fn draw_cell(img: &mut Img, s: &Solver, g: &[Tri], k: &Cam, (ox, oy, cell): (usize, usize, usize), center: DVec3, radius: f64, label: &str) {
    let clip = (ox, oy, ox + cell, oy + cell);
    let gz = s.rig.ground_z;
    let scale = cell as f64 * 0.46 / radius;
    let proj = |p: DVec3| { let r = p - center; (ox as f64 + cell as f64 * 0.5 + r.dot(k.right) * scale, oy as f64 + cell as f64 * 0.5 - r.dot(k.up) * scale, r.dot(k.dir)) };
    let dir = k.dir;
    // the grid is anchored to world lines, so a follow camera shows the floor sliding past
    let step = s.rig.height * 0.25;
    let ext = radius * 1.6;
    let n = (ext / step).ceil() as i64;
    let lw = 0.004 * s.rig.height;
    let (gx, gy) = ((center.x / step).round() * step, (center.y / step).round() * step);
    for kk in -n..=n {
        let t = kk as f64 * step;
        for (a, b, wv) in [(DVec3::new(center.x - ext, gy + t, gz), DVec3::new(center.x + ext, gy + t, gz), DVec3::Y * lw), (DVec3::new(gx + t, center.y - ext, gz), DVec3::new(gx + t, center.y + ext, gz), DVec3::X * lw)] {
            let wv = if dir.z.abs() < 0.05 { DVec3::Z * lw } else { wv };
            img.tri([proj(a - wv), proj(b - wv), proj(b + wv)], [0.84, 0.84, 0.86], clip, false);
            img.tri([proj(a - wv), proj(b + wv), proj(a + wv)], [0.84, 0.84, 0.86], clip, false);
        }
    }
    if dir.z.abs() > 0.05 { for t in g { let q = t.0.map(|p| proj(DVec3::new(p.x, p.y, gz))); img.tri(q, [0.74, 0.74, 0.77], clip, false); } }
    for t in g {
        let mut nrm = (t.0[1] - t.0[0]).cross(t.0[2] - t.0[0]).normalize_or_zero();
        if nrm.dot(dir) > 0.0 { nrm = -nrm; }
        let sh = 0.38 + 0.62 * nrm.dot(k.light).max(0.0);
        img.tri(t.0.map(proj), [t.1[0] * sh, t.1[1] * sh, t.1[2] * sh], clip, true);
    }
    img.text(ox + 6 * SS, oy + 6 * SS, label, 2 * SS, [0.25, 0.25, 0.3]);
}

fn cell_label(c: &Compiled, f: usize, k: &Cam) -> String { format!("f{} {:.2}s {}", f, f as f64 / c.fps, k.label) }

/// Box-filter the supersampled image down to packed RGB8.
fn downsample(img: &Img) -> (usize, usize, Vec<u8>) {
    let (ow, oh) = (img.w / SS, img.h / SS);
    let mut bytes = Vec::with_capacity(ow * oh * 3);
    for y in 0..oh { for x in 0..ow {
        let mut acc = [0.0; 3];
        for dy in 0..SS { for dx in 0..SS { let p = img.px[(y * SS + dy) * img.w + x * SS + dx]; for k in 0..3 { acc[k] += p[k]; } } }
        for k in 0..3 { bytes.push((acc[k] / (SS * SS) as f64 * 255.0).clamp(0.0, 255.0) as u8); }
    } }
    (ow, oh, bytes)
}

/// Returns PNG bytes of the contact sheet: one column per frame, one row per view.
pub fn sheet(s: &Solver, c: &Compiled, o: &Options) -> Result<Vec<u8>, String> { sheet_grid(s, c, o, o.frames.len(), false) }

/// Like `sheet`, but frames wrap after `cols` columns: each band of frames has one row per view.
/// Camera and framing are the same in every cell, so travel and height stay comparable; with
/// `follow` the camera instead tracks the body sideways (same scale, same height in every cell),
/// so the character fills the cell and only the floor grid shows the travel.
pub fn sheet_grid(s: &Solver, c: &Compiled, o: &Options, cols: usize, follow: bool) -> Result<Vec<u8>, String> {
    let cell = o.size.clamp(64, 1024) * SS;
    let cols = cols.clamp(1, o.frames.len().max(1));
    let nviews = o.views.len().max(1);
    let rows = nviews * o.frames.len().max(1).div_ceil(cols);
    let (w, h) = (cell * cols, cell * rows);
    if w / SS * (h / SS) > 40_000_000 { return Err("contact sheet too large; use fewer frames or a smaller size".into()); }
    let cams: Vec<Cam> = o.views.iter().map(|v| cam(v)).collect::<Result<_, _>>()?;
    let mut img = Img { w, h, px: vec![[0.96, 0.96, 0.97]; w * h], z: vec![f64::MAX; w * h] };
    // geometry per frame, and a framing that is the same for every cell so travel stays visible
    let geo: Vec<Vec<Tri>> = o.frames.iter().map(|&f| geometry(s, &c.frames[f.min(c.frames.len() - 1)], o.mesh)).collect();
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    for g in &geo { for t in g { for p in t.0 { lo = lo.min(p); hi = hi.max(p); } } }
    if lo.x > hi.x { return Err("nothing to draw".into()); }
    lo.z = lo.z.min(s.rig.ground_z);
    let center = (lo + hi) * 0.5;
    let mut radius = ((hi - lo).length() * 0.5).max(1e-6);
    // per-cell centres when following: the middle of that frame's own bounds, at the shared height
    let centers: Vec<DVec3> = geo.iter().map(|g| {
        if !follow { return center; }
        let (mut a, mut b) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
        for t in g { for p in t.0 { a = a.min(p); b = b.max(p); } }
        if a.x > b.x { return center; }
        let m = (a + b) * 0.5;
        DVec3::new(m.x, m.y, center.z)
    }).collect();
    if follow {
        radius = geo.iter().zip(&centers).map(|(g, m)| g.iter().flat_map(|t| t.0).map(|p| { let d = p - *m; (d.x * d.x + d.y * d.y).sqrt().max((d.z).abs()) }).fold(0.0, f64::max)).fold(1e-6, f64::max) * 1.15;
    }
    for (ri, k) in cams.iter().enumerate() {
        for (ci, g) in geo.iter().enumerate() {
            let f = o.frames[ci].min(c.frames.len() - 1);
            let (ox, oy) = ((ci % cols) * cell, ((ci / cols) * nviews + ri) * cell);
            draw_cell(&mut img, s, g, k, (ox, oy, cell), centers[ci], radius, &cell_label(c, f, k));
        }
    }
    let (ow, oh, bytes) = downsample(&img);
    encode_png(ow, oh, &bytes)
}

pub fn encode_png(w: usize, h: usize, rgb: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut out, w as u32, h as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.set_depth(png::BitDepth::Eight);
        let mut wr = enc.write_header().map_err(|e| e.to_string())?;
        wr.write_image_data(rgb).map_err(|e| e.to_string())?;
    }
    Ok(out)
}

pub struct VideoOptions<'a> { pub frames: &'a [usize], pub views: &'a [String], pub size: usize, pub mesh: Option<&'a Mesh>, pub follow: bool, pub fps: f64 }

pub struct VideoInfo { pub width: usize, pub height: usize, pub frames: usize, pub seconds_render: f64 }

/// Root bone used by the follow camera: the mapped hips, else the rig's first bone.
fn root_bone(s: &Solver) -> usize { s.driven.iter().find(|d| d.kind == Kind::Hips).map(|d| d.bone).unwrap_or(0) }

/// One video frame per entry of `frames`, the views side by side. Framing is computed over the whole
/// range first (fixed camera), or relative to the root's ground track when `follow` is on.
pub fn video(s: &Solver, c: &Compiled, o: &VideoOptions) -> Result<(Vec<u8>, VideoInfo), String> {
    let t0 = std::time::Instant::now();
    if o.frames.is_empty() { return Err("no frames to render".into()); }
    let cell = (o.size.clamp(64, 1024) / 2) * 2;
    let cams: Vec<Cam> = o.views.iter().map(|v| cam(v)).collect::<Result<_, _>>()?;
    let (ow, oh) = (cell * cams.len(), cell);
    if ow > 4096 { return Err(format!("video would be {ow} px wide; use fewer views or a smaller size (max 4096)")); }
    let last = c.frames.len() - 1;
    let root = root_bone(s);
    // pass 1: framing
    let per: Vec<(DVec3, DVec3, DVec3)> = o.frames.iter().map(|&f| { let fr = &c.frames[f.min(last)]; let (lo, hi) = bounds(s, fr, o.mesh); (lo, hi, fr.heads[root]) }).collect();
    let mean_root = per.iter().map(|p| p.2).sum::<DVec3>() / per.len() as f64;
    let offset = |r: DVec3| if o.follow { DVec3::new(r.x - mean_root.x, r.y - mean_root.y, 0.0) } else { DVec3::ZERO };
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    for (a, b, r) in &per { lo = lo.min(*a - offset(*r)); hi = hi.max(*b - offset(*r)); }
    if lo.x > hi.x { return Err("nothing to draw".into()); }
    lo.z = lo.z.min(s.rig.ground_z);
    let center = (lo + hi) * 0.5;
    let radius = ((hi - lo).length() * 0.5).max(1e-6);
    // pass 2: draw and encode
    let mut mp4 = crate::video::Mp4::new(ow, oh, o.fps)?;
    let (w, h) = (ow * SS, oh * SS);
    let mut img = Img { w, h, px: vec![], z: vec![] };
    for (i, &f) in o.frames.iter().enumerate() {
        let fr = &c.frames[f.min(last)];
        img.px = vec![[0.96, 0.96, 0.97]; w * h];
        img.z = vec![f64::MAX; w * h];
        let g = geometry(s, fr, o.mesh);
        let ctr = center + offset(per[i].2);
        for (ci, k) in cams.iter().enumerate() { draw_cell(&mut img, s, &g, k, (ci * cell * SS, 0, cell * SS), ctr, radius, &cell_label(c, f.min(last), k)); }
        let (_, _, rgb) = downsample(&img);
        mp4.push(&rgb)?;
    }
    let n = mp4.frames();
    Ok((mp4.finish()?, VideoInfo { width: ow, height: oh, frames: n, seconds_render: t0.elapsed().as_secs_f64() }))
}

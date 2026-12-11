//! Stick-figure contact sheet, for looking at a clip without a host application.
use crate::compile::{Compiled, Solver};

pub fn sheet(s: &Solver, c: &Compiled, frames: &[usize]) -> String {
    let h = s.rig.height;
    let cell = 260.0;
    let ext = |f: &dyn Fn(glam::DVec3) -> f64| { let v: Vec<f64> = s.rig.bones.iter().flat_map(|b| [f(b.head), f(b.tail)]).collect(); v.iter().cloned().fold(f64::MIN, f64::max) - v.iter().cloned().fold(f64::MAX, f64::min) };
    let scale = cell * 0.72 / h.max(ext(&|p| p.x) * 1.1).max(ext(&|p| p.y) * 1.1);
    let (w, ht) = (cell * frames.len() as f64, cell * 2.0 + 20.0);
    let mut o = format!("<svg xmlns='http://www.w3.org/2000/svg' width='{w}' height='{ht}' viewBox='0 0 {w} {ht}' font-family='sans-serif' font-size='11'><rect width='100%' height='100%' fill='#fff'/>");
    for (i, &f) in frames.iter().enumerate() {
        let fr = &c.frames[f.min(c.frames.len() - 1)];
        for (row, view) in ["front", "side"].iter().enumerate() {
            let (cx, gy) = (cell * (i as f64 + 0.5), cell * (row as f64 + 1.0) - 14.0);
            o += &format!("<line x1='{}' y1='{gy}' x2='{}' y2='{gy}' stroke='#bbb'/>", cx - cell * 0.45, cx + cell * 0.45);
            o += &format!("<text x='{}' y='{}' fill='#555'>f{f} {:.2}s {view}</text>", cx - cell * 0.45, gy - cell + 28.0, f as f64 / c.fps);
            for d in &s.driven {
                let (a, b) = (fr.heads[d.bone], s.tail(fr, d.bone));
                // front view: looking at the character's face, so character left (+X) is screen right
                let px = |p: glam::DVec3| if row == 0 { (cx + p.x * scale, gy - (p.z - s.rig.ground_z) * scale) } else { (cx - p.y * scale, gy - (p.z - s.rig.ground_z) * scale) };
                let (p, q) = (px(a), px(b));
                let col = match d.side { crate::canon::Side::L => "#c33", crate::canon::Side::R => "#36c", _ => "#222" };
                o += &format!("<line x1='{:.1}' y1='{:.1}' x2='{:.1}' y2='{:.1}' stroke='{col}' stroke-width='2' stroke-linecap='round'/>", p.0, p.1, q.0, q.1);
            }
        }
    }
    o += "</svg>";
    o
}

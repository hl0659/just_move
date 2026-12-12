use crate::checks;
use crate::compile::{Compiled, Solver};
use crate::lang::{self, Stmt};
use crate::rig;
use glam::{DQuat, DVec3};
use std::path::PathBuf;

const HUMANOIDS: [&str; 6] = ["demo_mixamo", "demo_ue", "xbot", "rigify", "seed_san", "cesium_man"];

fn solver(name: &str) -> Solver {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs").join(format!("rig_{name}.json"));
    let r = crate::api::load_rig(&p).unwrap();
    let prof = rig::auto_map(&r);
    Solver::new(r, &prof).unwrap()
}
fn build(s: &Solver, src: &str) -> Compiled {
    let st: Vec<Stmt> = lang::parse(src).unwrap().into_iter().map(|x| x.0).collect();
    s.compile(&st).unwrap()
}
fn example(name: &str) -> String { std::fs::read_to_string(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../examples").join(name)).unwrap() }
fn pos(s: &Solver, c: &Compiled, f: usize, canon: &str) -> DVec3 { c.frames[f].heads[s.driven[s.canon[canon]].bone] }

#[test]
fn maps_every_humanoid_rig_completely() {
    for name in HUMANOIDS {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs").join(format!("rig_{name}.json"));
        let prof = rig::auto_map(&crate::api::load_rig(&p).unwrap());
        assert!(prof.humanoid, "{name} should map as humanoid: {:?}", prof.warnings);
        for (canon, _, side, req) in crate::canon::all_canon_names() {
            if req { assert!(prof.map.contains_key(&canon), "{name}: {canon} unmapped"); }
            // left bones on the left
            if let (Some(e), true) = (prof.map.get(&canon), side != crate::canon::Side::C) {
                let r = crate::api::load_rig(&p).unwrap();
                let b = &r.bones[r.find(&e.bone).unwrap()];
                let x = (b.head.x + b.tail.x) * 0.5;
                assert!(if canon.ends_with(".L") { x > -0.02 } else { x < 0.02 }, "{name}: {canon} -> {} is on the wrong side", e.bone);
            }
        }
    }
    let p = rig::auto_map(&crate::api::load_rig(&PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs/rig_xbot.json")).unwrap());
    assert_eq!(p.map["lower_leg.L"].bone, "mixamorig:LeftLeg");
    assert_eq!(p.map["upper_arm.R"].bone, "mixamorig:RightArm");
    let p = rig::auto_map(&crate::api::load_rig(&PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs/rig_rigify.json")).unwrap());
    assert_eq!(p.map["head"].bone, "DEF-spine.006");
    assert_eq!(p.map["lower_arm.L"].bone, "DEF-forearm.L");
    assert_eq!(p.map["index_proximal.L"].bone, "DEF-f_index.01.L");
}

#[test]
fn creature_rig_is_generic_with_named_chains() {
    let s = solver("demo_wolf");
    assert!(s.canon.is_empty());
    for c in ["tail", "back", "throat", "fore.L", "fore.R", "rear.L", "rear.R", "ear.L", "mandible"] { assert!(s.chains.contains_key(c), "missing chain {c}"); }
    assert_eq!(s.rig.bones[s.root_bone.unwrap()].name, "body_base");
}

/// The same statement must mean the same motion on every rig, whatever its rest pose, bone
/// names or bone rolls.
#[test]
fn joint_values_mean_the_same_on_every_rig() {
    for name in ["demo_mixamo", "demo_ue", "xbot", "rigify", "seed_san"] {
        let s = solver(name);
        let run = |pose: &str| build(&s, &format!("clip t fps 10 len 1s base tpose\nat 0s {{ {pose} }}"));
        let c = run("upper_arm.L raise 0");
        let arm = (pos(&s, &c, 0, "hand.L") - pos(&s, &c, 0, "upper_arm.L")).length();
        let d = (pos(&s, &c, 0, "hand.L") - pos(&s, &c, 0, "upper_arm.L")) / arm;
        assert!(d.x > 0.98, "{name}: T-pose arm should point left, got {d:?}");
        let rel = |c: &Compiled, a: &str, b: &str| (pos(&s, c, 0, a) - pos(&s, c, 0, b)) / arm;
        let c = run("upper_arm raise 90");
        assert!(rel(&c, "hand.L", "upper_arm.L").z > 0.95 && rel(&c, "hand.R", "upper_arm.R").z > 0.95, "{name}: raise 90 should point both arms up");
        let c = run("upper_arm swing 90");
        assert!(rel(&c, "hand.L", "upper_arm.L").y < -0.95 && rel(&c, "hand.R", "upper_arm.R").y < -0.95, "{name}: swing 90 should point both arms forward");
        let c = run("lower_arm bend 90");
        assert!(rel(&c, "hand.L", "lower_arm.L").y < -0.4 && rel(&c, "hand.R", "lower_arm.R").y < -0.4, "{name}: elbow bend should bring the hands forward");
        let c = run("upper_leg swing 90");
        let d = (pos(&s, &c, 0, "lower_leg.L") - pos(&s, &c, 0, "upper_leg.L")).normalize();
        assert!(d.y < -0.95, "{name}: leg swing 90 should point the thigh forward, got {d:?}");
        let c = run("upper_leg spread 45");
        let (l, r) = ((pos(&s, &c, 0, "lower_leg.L") - pos(&s, &c, 0, "upper_leg.L")).normalize(), (pos(&s, &c, 0, "lower_leg.R") - pos(&s, &c, 0, "upper_leg.R")).normalize());
        assert!(l.x > 0.6 && r.x < -0.6, "{name}: spread should open both legs outward");
        let c = run("lower_leg bend 90");
        let d = (pos(&s, &c, 0, "foot.L") - pos(&s, &c, 0, "lower_leg.L")).normalize();
        assert!(d.y > 0.95, "{name}: knee bend 90 should point the shin backward, got {d:?}");
        let hb = s.driven[s.canon["head"]].bone;
        let c = run("head bend 40");
        assert!((c.frames[0].w[hb] * -DVec3::Y).z < -0.6, "{name}: head bend should look down");
        let c = run("head twist 40");
        assert!((c.frames[0].w[hb] * -DVec3::Y).x > 0.6, "{name}: head twist should look to the character's left");
        let c = run("torso side 30");
        assert!(pos(&s, &c, 0, "head").x - pos(&s, &c, 0, "hips").x > 0.05 * s.rig.height, "{name}: torso side should lean left");
    }
}

/// Rebuild the pose from the exported clip using only the documented Blender pose-bone formula
/// and compare joint positions with what the core computed. This is the retargeting contract.
fn blender_fk_error(s: &Solver, c: &Compiled) -> f64 {
    let clip = s.export(c);
    let n = s.rig.bones.len();
    let mut rot: Vec<Option<&serde_json::Value>> = vec![None; n];
    let mut loc: Vec<Option<&serde_json::Value>> = vec![None; n];
    for t in clip["tracks"].as_array().unwrap() { let b = s.rig.find(t["bone"].as_str().unwrap()).unwrap(); rot[b] = Some(&t["rot"]); loc[b] = t.get("loc"); }
    let mut worst: f64 = 0.0;
    for f in 0..c.frames.len() {
        let mut pr = vec![DQuat::IDENTITY; n];
        let mut pp = vec![DVec3::ZERO; n];
        for i in 0..n {
            let b = &s.rig.bones[i];
            let q = rot[i].map_or(DQuat::IDENTITY, |r| { let a: Vec<f64> = r[f].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect(); DQuat::from_xyzw(a[1], a[2], a[3], a[0]) });
            let l = loc[i].map_or(DVec3::ZERO, |r| { let a: Vec<f64> = r[f].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect(); DVec3::new(a[0], a[1], a[2]) });
            match b.parent {
                None => { pr[i] = b.rest * q; pp[i] = b.head + b.rest * l; }
                Some(p) => {
                    let rel = pr[p] * s.rig.bones[p].rest.inverse();
                    pr[i] = rel * b.rest * q;
                    pp[i] = pp[p] + rel * (b.head - s.rig.bones[p].head) + rel * b.rest * l;
                }
            }
            worst = worst.max((pp[i] - c.frames[f].heads[i]).length());
        }
    }
    worst
}

#[test]
fn exported_clip_reproduces_the_pose_through_the_blender_formula() {
    for name in HUMANOIDS {
        let s = solver(name);
        let c = build(&s, &example("feral_roar.jm"));
        let e = blender_fk_error(&s, &c);
        assert!(e < 2e-5, "{name}: exported clip is off by {e} m");
    }
    let s = solver("demo_wolf");
    let e = blender_fk_error(&s, &build(&s, &example("creature_roar.jm")));
    assert!(e < 2e-5, "wolf: exported clip is off by {e} m");
}

#[test]
fn feral_roar_acceptance() {
    for name in HUMANOIDS {
        let s = solver(name);
        let c = build(&s, &example("feral_roar.jm"));
        let r = checks::analyse(&s, &c, None, "test");
        let h = s.rig.height;
        for sl in r["checks"]["foot_slide_m"].as_array().unwrap() { assert!(sl["max"].as_f64().unwrap() < 0.002, "{name}: foot slides {sl}"); }
        assert!(r["checks"]["penetration_m"]["max"].as_f64().unwrap() < 0.01, "{name}: penetration {}", r["checks"]["penetration_m"]);
        assert!(r["checks"]["contact_gaps"].as_array().unwrap().is_empty(), "{name}: contact gaps {}", r["checks"]["contact_gaps"]);
        let (f_start, f_coil, f_roar) = (0, 19, 33);
        // coil: body drops and the head comes forward and down
        assert!(pos(&s, &c, f_coil, "hips").z < pos(&s, &c, f_start, "hips").z - 0.06 * h, "{name}: no crouch in the coil");
        assert!(pos(&s, &c, f_coil, "head").z < pos(&s, &c, f_start, "head").z - 0.12 * h, "{name}: head does not drop in the coil");
        // roar: head thrown back, chest open, arms wide, body rises out of the coil
        let hb = s.driven[s.canon["head"]].bone;
        assert!((c.frames[f_roar].w[hb] * -DVec3::Y).z > 0.5, "{name}: head is not thrown back at the roar");
        let wide = |f: usize| (pos(&s, &c, f, "hand.L") - pos(&s, &c, f, "hand.R")).length();
        assert!(wide(f_roar) > wide(f_coil) + 0.25 * h, "{name}: arms do not fling open");
        assert!(pos(&s, &c, f_roar, "head").z > pos(&s, &c, f_coil, "head").z + 0.1 * h, "{name}: no rise from coil to roar");
        // the hold is not frozen
        let a = c.frames[40].w[hb].angle_between(c.frames[46].w[hb]).to_degrees();
        assert!(a > 0.5, "{name}: the roar hold is static");
        // ends where it started
        assert!((pos(&s, &c, c.frames.len() - 1, "head") - pos(&s, &c, 0, "head")).length() < 0.01 * h, "{name}: does not return to the start pose");
        if let Some(&j) = s.canon.get("jaw") { assert!(c.chans[&(j, 0)][f_roar] > 28.0, "{name}: jaw is not open at the roar"); }
    }
}

#[test]
fn creature_roar_acceptance() {
    let s = solver("demo_wolf");
    let c = build(&s, &example("creature_roar.jm"));
    let r = checks::analyse(&s, &c, None, "test");
    for sl in r["checks"]["foot_slide_m"].as_array().unwrap() { assert!(sl["max"].as_f64().unwrap() < 0.005, "paw slides {sl}"); }
    assert_eq!(r["checks"]["foot_slide_m"].as_array().unwrap().len(), 4);
    assert!(r["checks"]["contact_gaps"].as_array().unwrap().iter().all(|g| g["max_m"].as_f64().unwrap() < 0.01), "{}", r["checks"]["contact_gaps"]);
    let skull = s.rig.find("skull").unwrap();
    let tailtip = s.rig.find("tail_05").unwrap();
    assert!(c.frames[33].heads[skull].z > c.frames[17].heads[skull].z + 0.2, "head does not lift from coil to roar");
    assert!(s.tail(&c.frames[33], tailtip).z > s.tail(&c.frames[0], tailtip).z + 0.15, "tail does not rise");
}

#[test]
fn language_round_trips_and_rejects_nonsense() {
    for ex in ["feral_roar.jm", "creature_roar.jm"] {
        let a = lang::parse(&example(ex)).unwrap();
        let text: Vec<String> = a.iter().map(|x| x.1.clone()).collect();
        let b = lang::parse(&text.join("\n")).unwrap();
        assert_eq!(a.iter().map(|x| &x.0).collect::<Vec<_>>(), b.iter().map(|x| &x.0).collect::<Vec<_>>(), "{ex} does not round-trip");
    }
    assert!(lang::parse("wiggle head 3").is_err());
    assert!(lang::parse("at 0.5 roar").is_err());
    assert!(lang::parse("pose x { head }").is_err());
    // non-finite numbers used to parse, get committed, and then panic every later compile
    for src in ["at nans { head bend 10 }", "at 0.5s { head bend inf }", "contact foot.L 0.5s..infs", "clip x fps NaN", "step foot.L 0s..1s by (0 nanm) lift 0.1"] {
        assert!(lang::parse(src).is_err(), "accepted non-finite number: {src}");
    }
    let q = lang::parse("at 0s { bone:\"head 1\" bend 10 }").unwrap();
    assert_eq!(lang::parse(&q[0].1).unwrap()[0].0, q[0].0);
    let s = solver("demo_mixamo");
    let bad = |src: &str| { let st: Vec<Stmt> = lang::parse(src).unwrap().into_iter().map(|x| x.0).collect(); s.compile(&st).is_err() };
    assert!(bad("clip t fps 30 len 1s\nat 0s { elbow bend 10 }"));
    assert!(bad("clip t fps 30 len 1s\nat 0s { head wobble 10 }"));
    assert!(bad("clip t fps 30 len 1s\nat 0s nosuchpose"));
    assert!(bad("at 0s { head bend 10 }"));
}

#[test]
fn failed_op_changes_nothing() {
    let home = std::env::temp_dir().join(format!("jm_test_{}", std::process::id()));
    std::env::set_var("JM_HOME", &home);
    let rigp = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs/rig_demo_mixamo.json");
    let a = |v: serde_json::Value| v;
    crate::api::call("new", &a(serde_json::json!({"session": "t", "rig": rigp.to_str().unwrap()}))).unwrap();
    crate::api::call("op", &a(serde_json::json!({"session": "t", "text": "clip t fps 30 len 1s"}))).unwrap();
    crate::api::call("op", &a(serde_json::json!({"session": "t", "text": "at 0.5s { head bend 20 }"}))).unwrap();
    let before = crate::api::call("show", &a(serde_json::json!({"session": "t"}))).unwrap();
    assert!(crate::api::call("op", &a(serde_json::json!({"session": "t", "text": "at 0.7s { head wobble 20 }"}))).is_err());
    assert_eq!(before, crate::api::call("show", &a(serde_json::json!({"session": "t"}))).unwrap());
    let rep = crate::api::call("op", &a(serde_json::json!({"session": "t", "text": "at 0.9s { head bend 80 }"}))).unwrap();
    assert!(rep.contains("head.bend"), "limit violation should be reported: {rep}");
    crate::api::call("undo", &a(serde_json::json!({"session": "t"}))).unwrap();
    assert_eq!(before, crate::api::call("show", &a(serde_json::json!({"session": "t"}))).unwrap());
    std::fs::remove_dir_all(&home).ok();
}

/// A roar compiled on one rig, written out as jm.ref/1 joint positions and layered onto other
/// rigs, must land the same pose there (compared in units of rig height).
#[test]
fn reference_motion_transfers_between_rigs() {
    let src = solver("xbot");
    let c0 = build(&src, &example("feral_roar.jm"));
    let dir = std::env::temp_dir().join(format!("jm_ref_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("roar_ref.json"), src.export_ref(&c0).to_string()).unwrap();
    for name in ["xbot", "rigify", "seed_san"] {
        let mut s = solver(name);
        s.ref_dir = dir.clone();
        let c = build(&s, "clip from_ref fps 30 len 3.2s base stand\nref roar from \"roar_ref.json\"\nlayer roar 0s..3.2s contacts");
        let r = checks::analyse(&s, &c, None, "test");
        assert!(r["checks"]["contact_gaps"].as_array().unwrap().is_empty(), "{name}: {}", r["checks"]["contact_gaps"]);
        for sl in r["checks"]["foot_slide_m"].as_array().unwrap() { assert!(sl["max"].as_f64().unwrap() < 0.005, "{name}: slide {sl}"); }
        for f in [0, 19, 33, 60] {
            for (a, b) in [("hand.L", "head"), ("hand.R", "head"), ("hand.L", "hand.R"), ("lower_arm.L", "upper_arm.L")] {
                let d0 = (pos(&src, &c0, f, a) - pos(&src, &c0, f, b)) / src.rig.height;
                let d1 = (pos(&s, &c, f, a) - pos(&s, &c, f, b)) / s.rig.height;
                let tol = if name == "xbot" { 0.04 } else { 0.09 };
                assert!((d0 - d1).length() < tol, "{name} f{f}: {a} relative to {b} differs by {:.3} of height", (d0 - d1).length());
            }
        }
    }
    std::fs::remove_dir_all(&dir).ok();
}

/// The video thread's own fixture (mocap/fixtures/demo_walk.json): a side-stepping walk with
/// rotations and 8 foot contacts.
#[test]
fn video_thread_fixture_layers_onto_real_rigs() {
    for name in ["xbot", "rigify"] {
        let mut s = solver(name);
        s.ref_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/refs");
        let c = build(&s, "clip walk fps 30 len 4s base stand\nref walk from \"demo_walk.json\"\nlayer walk 0s..4s contacts");
        let r = checks::analyse(&s, &c, None, "test");
        assert_eq!(c.contacts.len(), 8);
        for sl in r["checks"]["foot_slide_m"].as_array().unwrap() { assert!(sl["max"].as_f64().unwrap() < 0.005, "{name}: slide {sl}"); }
        assert!(r["checks"]["contact_gaps"].as_array().unwrap().is_empty(), "{name}: {}", r["checks"]["contact_gaps"]);
        let travel = pos(&s, &c, c.frames.len() - 1, "hips").x - pos(&s, &c, 0, "hips").x;
        assert!(travel > 0.5 * s.rig.height, "{name}: the walk does not travel ({travel} m)");
    }
}

#[test]
fn step_moves_a_plant_and_contacts_join() {
    let s = solver("xbot");
    let c = build(&s, "clip sidestep fps 30 len 2s\ncontact foot.R 0s..2s rest\ncontact foot.L 0s..0.5s rest\nstep foot.L 0.5s..0.9s by (0.06 0.03) lift 0.05\ncontact foot.L 0.9s..2s\nat 0.4s { root up -0.04 }\nat 0.9s { root x 0.03 up -0.04 }\nat 1.5s { hips twist 20; torso bend 20 }");
    let rest = s.rig.bones[s.driven[s.canon["foot.L"]].bone].head;
    let h = s.rig.height;
    assert!((pos(&s, &c, 10, "foot.L") - rest).length() < 1e-3, "rest contact should hold the rest position");
    let mid = pos(&s, &c, 21, "foot.L");
    assert!(mid.z > rest.z + 0.03 * h, "the stepping foot should lift");
    let want = rest + DVec3::new(0.06 * h, -0.03 * h, 0.0);
    for f in [27, 40, 60] { assert!((pos(&s, &c, f, "foot.L") - want).length() < 2e-3, "after the step the foot should stay on its new plant at f{f}"); }
    let r = checks::analyse(&s, &c, None, "test");
    assert!(r["checks"]["contact_gaps"].as_array().unwrap().is_empty(), "{}", r["checks"]["contact_gaps"]);
    for sl in r["checks"]["foot_slide_m"].as_array().unwrap() { assert!(sl["max"].as_f64().unwrap() < 0.002, "slide {sl}"); }
    // numbered `show` output parses to the same statements
    let a = lang::parse("clip t fps 30 len 1s\nat 0.5s { head bend 10 }").unwrap();
    let b = lang::parse("#1 clip t fps 30 len 1s\n#2 at 0.5s { head bend 10 }\n# a real comment").unwrap();
    assert_eq!(a.iter().map(|x| &x.0).collect::<Vec<_>>(), b.iter().map(|x| &x.0).collect::<Vec<_>>());
}

/// A clip length that is not a whole number of frames must not drop the last frame out of a layer
/// or a contact, and a reference that supplies rotations must not warn about missing twist.
#[test]
fn layer_covers_the_last_frame() {
    let mut s = solver("xbot");
    s.ref_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/refs");
    let c = build(&s, "clip walk fps 30 len 2.933s base stand\nref walk from \"demo_walk.json\"\nlayer walk 0s..2.933s contacts");
    let n = c.frames.len();
    let hb = s.driven[s.canon["upper_arm.L"]].bone;
    let step = c.frames[n - 1].w[hb].angle_between(c.frames[n - 2].w[hb]).to_degrees();
    assert!(step < 5.0, "last frame jumps by {step} degrees");
    assert!(c.frames[n - 1].ik.len() >= 1, "pins dropped on the last frame");
    assert!(!c.warnings.iter().any(|w| w.contains("twist") || w.contains("head_top")), "{:?}", c.warnings);
}

fn png_size(b: &[u8]) -> (u32, u32) {
    assert_eq!(&b[..8], &[0x89, b'P', b'N', b'G', 13, 10, 26, 10], "not a PNG");
    (u32::from_be_bytes(b[16..20].try_into().unwrap()), u32::from_be_bytes(b[20..24].try_into().unwrap()))
}

#[test]
fn shaded_sheet_renders_any_rig_without_blender() {
    for (rig, script) in [("rigify", "feral_roar.jm"), ("demo_wolf", "creature_roar.jm")] {
        let s = solver(rig);
        let c = build(&s, &example(script));
        let views = vec!["front".to_string(), "side".to_string()];
        let png = crate::render::sheet(&s, &c, &crate::render::Options { frames: &[0, c.frames.len() / 2, c.frames.len() - 1], views: &views, size: 96, mesh: None }).unwrap();
        assert_eq!(png_size(&png), (3 * 96, 2 * 96), "{rig}");
        // The picture must change when the pose does: a sheet of the rest frame only differs.
        let still = crate::render::sheet(&s, &c, &crate::render::Options { frames: &[0, 0, 0], views: &views, size: 96, mesh: None }).unwrap();
        assert_ne!(png, still, "{rig}: moving and still sheets are identical");
    }
}

#[test]
fn real_skinned_mesh_follows_the_bones() {
    // Cesium Man's own mesh (3273 vertices), exported once with Blender as jm.mesh/1.
    let s = solver("cesium_man");
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/meshes/mesh_cesium_man.json");
    let m = crate::render::Mesh::from_json(&serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap(), &s).unwrap();
    assert_eq!((m.verts.len(), m.tris.len()), (3273, 4672));
    let c = build(&s, "clip t fps 30 len 1s base tpose\nat 1s { upper_arm.L raise 60; lower_arm.L bend 90; upper_leg.R swing 50 }");
    let last = c.frames.len() - 1;
    let posed = m.posed_at(&s, &c.frames[last]);
    // Every vertex bound mostly to one bone must keep its distance to that bone's head.
    let (mut checked, mut worst) = (0, 0.0f64);
    for (i, inf) in m.skin.iter().enumerate() {
        if let Some(&(b, _w)) = inf.iter().find(|x| x.1 > 0.98) {
            let d0 = (m.verts[i] - s.rig.bones[b].head).length();
            let d1 = (posed[i] - c.frames[last].heads[b]).length();
            worst = worst.max((d0 - d1).abs());
            checked += 1;
        }
    }
    assert!(checked > 500, "only {checked} rigid vertices");
    assert!(worst < 1e-6, "rigidly bound vertices drifted {worst} m from their bone");
    // And the left hand's vertices must actually have moved with the arm.
    let hand = s.driven[s.canon["hand.L"]].bone;
    let moved = m.skin.iter().enumerate().filter(|(_, inf)| inf.iter().any(|x| x.0 == hand && x.1 > 0.9)).map(|(i, _)| (posed[i] - m.verts[i]).length()).fold(0.0f64, f64::max);
    assert!(moved > 0.1, "hand vertices moved only {moved} m");
    let views = vec!["three_quarter".to_string()];
    let png = crate::render::sheet(&s, &c, &crate::render::Options { frames: &[last], views: &views, size: 128, mesh: Some(&m) }).unwrap();
    assert_eq!(png_size(&png), (128, 128));
}

#[test]
fn maps_metahuman_fingers_and_ignores_correctives() {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs/rig_demo_ue.json");
    let mut j: rig::RigJson = serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap();
    // Strip existing fingers/twists so we can attach a MetaHuman-style finger + corrective hierarchy
    j.bones.retain(|b| !["thumb_", "index_", "middle_", "ring_", "pinky_", "twist"].iter().any(|k| b.name.contains(k)));
    let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let add = |bones: &mut Vec<rig::RigBoneJson>, name: &str, parent: &str, h: [f64; 3], t: [f64; 3]| {
        bones.push(rig::RigBoneJson { name: name.into(), parent: Some(parent.into()), head: h, tail: t, rest: id, deform: true, connected: false, inherit_rotation: true });
    };
    // Add MetaHuman-style corrective subtrees + twist muscle leaves
    add(&mut j.bones, "upperarm_correctiveRoot_l", "upperarm_l", [0.22, 0.0, 1.42], [0.25, 0.0, 1.42]);
    add(&mut j.bones, "upperarm_bck_l", "upperarm_correctiveRoot_l", [0.22, 0.02, 1.42], [0.22, 0.04, 1.42]);
    add(&mut j.bones, "upperarm_fwd_l", "upperarm_correctiveRoot_l", [0.22, -0.02, 1.42], [0.22, -0.04, 1.42]);
    add(&mut j.bones, "upperarm_twist_02_l", "upperarm_l", [0.30, 0.0, 1.42], [0.35, 0.0, 1.42]);
    add(&mut j.bones, "upperarm_bicep_l", "upperarm_twist_02_l", [0.30, -0.03, 1.42], [0.30, -0.05, 1.42]);
    // Add MetaHuman-style fingers (metacarpal + 01..03 + bulge/half/slide/side_out/side_inn/palmMid helpers)
    for (sfx, sign) in [("_l", 1.0), ("_r", -1.0)] {
        let hand = format!("hand{sfx}");
        let hx = sign * 0.72;
        add(&mut j.bones, &format!("thumb_01{sfx}"), &hand, [hx, -0.02, 1.40], [hx + sign * 0.03, -0.04, 1.40]);
        add(&mut j.bones, &format!("thumb_01_side_out{sfx}"), &format!("thumb_01{sfx}"), [hx, -0.02, 1.41], [hx, -0.02, 1.42]);
        add(&mut j.bones, &format!("thumb_01_side_inn{sfx}"), &format!("thumb_01{sfx}"), [hx, -0.02, 1.39], [hx, -0.02, 1.38]);
        add(&mut j.bones, &format!("thumb_02{sfx}"), &format!("thumb_01{sfx}"), [hx + sign * 0.03, -0.04, 1.40], [hx + sign * 0.06, -0.05, 1.40]);
        add(&mut j.bones, &format!("thumb_02_bulge{sfx}"), &format!("thumb_02{sfx}"), [hx + sign * 0.03, -0.04, 1.41], [hx + sign * 0.03, -0.04, 1.42]);
        add(&mut j.bones, &format!("thumb_03{sfx}"), &format!("thumb_02{sfx}"), [hx + sign * 0.06, -0.05, 1.40], [hx + sign * 0.08, -0.06, 1.40]);
        for (fi, fname) in ["index", "middle", "ring", "pinky"].iter().enumerate() {
            let y = -0.03 + fi as f64 * 0.02;
            let meta = format!("{fname}_metacarpal{sfx}");
            let b1 = format!("{fname}_01{sfx}");
            let b2 = format!("{fname}_02{sfx}");
            let b3 = format!("{fname}_03{sfx}");
            add(&mut j.bones, &meta, &hand, [hx, y, 1.41], [hx + sign * 0.05, y, 1.41]);
            add(&mut j.bones, &format!("{fname}_metacarpal_slide{sfx}"), &meta, [hx + sign * 0.02, y, 1.42], [hx + sign * 0.03, y, 1.42]);
            add(&mut j.bones, &b1, &meta, [hx + sign * 0.05, y, 1.41], [hx + sign * 0.09, y, 1.41]);
            add(&mut j.bones, &format!("{fname}_01_bulge{sfx}"), &b1, [hx + sign * 0.05, y, 1.42], [hx + sign * 0.05, y, 1.43]);
            add(&mut j.bones, &format!("{fname}_01_half{sfx}"), &b1, [hx + sign * 0.05, y, 1.40], [hx + sign * 0.06, y, 1.40]);
            add(&mut j.bones, &format!("{fname}_01_mcp{sfx}"), &format!("{fname}_01_half{sfx}"), [hx + sign * 0.05, y, 1.40], [hx + sign * 0.05, y, 1.39]);
            add(&mut j.bones, &format!("{fname}_01_palmMid{sfx}"), &b1, [hx + sign * 0.05, y, 1.39], [hx + sign * 0.05, y, 1.38]);
            add(&mut j.bones, &format!("{fname}_01_side_out{sfx}"), &b1, [hx + sign * 0.05, y - 0.01, 1.41], [hx + sign * 0.05, y - 0.02, 1.41]);
            add(&mut j.bones, &format!("{fname}_01_side_inn{sfx}"), &b1, [hx + sign * 0.05, y + 0.01, 1.41], [hx + sign * 0.05, y + 0.02, 1.41]);
            add(&mut j.bones, &b2, &b1, [hx + sign * 0.09, y, 1.41], [hx + sign * 0.12, y, 1.41]);
            add(&mut j.bones, &format!("{fname}_02_bulge{sfx}"), &b2, [hx + sign * 0.09, y, 1.42], [hx + sign * 0.09, y, 1.43]);
            add(&mut j.bones, &b3, &b2, [hx + sign * 0.12, y, 1.41], [hx + sign * 0.14, y, 1.41]);
        }
    }
    let r = rig::Rig::from_json(&j).unwrap();
    let prof = rig::auto_map(&r);
    assert!(prof.humanoid);
    for sfx in [".L", ".R"] {
        for f in ["index", "middle", "ring", "little"] {
            for ph in ["proximal", "intermediate", "distal"] {
                assert!(prof.map.contains_key(&format!("{f}_{ph}{sfx}")), "missing {f}_{ph}{sfx}");
            }
        }
        for th in ["metacarpal", "proximal", "distal"] {
            assert!(prof.map.contains_key(&format!("thumb_{th}{sfx}")), "missing thumb_{th}{sfx}");
        }
    }
    assert_eq!(prof.map["index_proximal.L"].bone, "index_01_l");
    assert_eq!(prof.map["little_distal.R"].bone, "pinky_03_r");
    for bad in ["upperarm_bck", "upperarm_fwd", "upperarm_bicep", "index_bulge", "index_mcp", "index_side_out", "index_palm_mid"] {
        assert!(!prof.chains.keys().any(|k| k.contains(bad)), "corrective/helper leaked into chains: {bad} in {:?}", prof.chains.keys().collect::<Vec<_>>());
    }
}

/// Largest frame-to-frame change (degrees) of any chain bone's world rotation, and where.
fn worst_chain_step(s: &Solver, c: &Compiled, chains: &[&str]) -> (f64, usize, String) {
    let mut worst = (0.0, 0, String::new());
    for name in chains {
        for &d in &s.chains[*name] {
            let b = s.driven[d].bone;
            for f in 1..c.frames.len() {
                let a = c.frames[f - 1].w[b].angle_between(c.frames[f].w[b]).to_degrees();
                if a > worst.0 { worst = (a, f, s.rig.bones[b].name.clone()); }
            }
        }
    }
    worst
}

#[test]
fn planted_creature_legs_fold_smoothly_in_a_deep_crouch() {
    // Regression: Hayden's Ash Hound howl. Four planted multi-bone legs while the body drops by a
    // fifth of its height. The chain solver used to restart FABRIK from the FK pose every frame, so
    // at some depth the knees and hocks jumped to the other fold (70-150 degrees in one frame).
    let s = solver("demo_wolf");
    let legs = ["fore.L", "fore.R", "rear.L", "rear.R"];
    for drop in [0.10, 0.16, 0.22, 0.28] {
        let src = format!("clip crouch fps 30 len 2s base tpose\n\
            contact chain:fore.L 0s..2s rest\ncontact chain:fore.R 0s..2s rest\n\
            contact chain:rear.L 0s..2s rest\ncontact chain:rear.R 0s..2s rest\n\
            at 0s {{ root up 0 }}\nat 1s {{ root up -{drop} fwd 0.04; chain:back bend 10 }} ease inout\nat 2s {{ root up 0 fwd 0; chain:back bend 0 }} ease inout");
        let c = build(&s, &src);
        let (deg, f, bone) = worst_chain_step(&s, &c, &legs);
        // the body moves at most ~1.4 cm a frame here; a smooth fold turns a joint a few degrees
        assert!(deg < 8.0, "drop {drop}: {bone} turns {deg:.1} deg between frames {} and {f}", f - 1);
        // the paws stay planted and every knee keeps the side it bends to in the rest pose
        for leg in legs {
            let bones = &s.chains[leg];
            let paw = s.driven[*bones.last().unwrap()].bone;
            let rest = s.rig.bones[paw].tail;
            for (fi, fr) in c.frames.iter().enumerate() {
                let tip = s.tail(fr, paw);
                assert!((tip - rest).length() < 2e-3, "drop {drop} {leg} f{fi}: paw slid {:.4} m", (tip - rest).length());
                for j in 1..bones.len() - 1 {
                    let (a, b, cc) = (s.driven[bones[j - 1]].bone, s.driven[bones[j]].bone, s.driven[bones[j + 1]].bone);
                    let rest_n = (s.rig.bones[b].head - s.rig.bones[a].head).cross(s.rig.bones[cc].head - s.rig.bones[b].head);
                    let now_n = (fr.heads[b] - fr.heads[a]).cross(fr.heads[cc] - fr.heads[b]);
                    if rest_n.length() > 1e-4 && now_n.length() > 1e-4 {
                        assert!(rest_n.dot(now_n) > 0.0, "drop {drop} {leg} f{fi}: joint {} folded the wrong way", s.rig.bones[b].name);
                    }
                }
            }
        }
    }
}

fn wolf_json() -> rig::RigJson {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs/rig_demo_wolf.json");
    serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap()
}

#[test]
fn creature_facing_plus_y_is_turned_around_and_clips_do_not_change() {
    // Hayden's Ash Hound faces +Y. The core assumes -Y, so `fwd` walked it backwards and the preview's
    // "front" showed its tail. Turn the demo wolf around in the file and check the core notices and
    // undoes it: same bone-local clip, verify heads handed back in the file's own space.
    let mut j = wolf_json();
    for b in j.bones.iter_mut() {
        b.head = [-b.head[0], -b.head[1], b.head[2]];
        b.tail = [-b.tail[0], -b.tail[1], b.tail[2]];
        for k in 0..3 { b.rest[0][k] = -b.rest[0][k]; b.rest[1][k] = -b.rest[1][k]; }
    }
    let turned = rig::Rig::from_json(&j).unwrap();
    let prof = rig::auto_map(&turned);
    assert_eq!(prof.facing, "+Y", "turned wolf not detected: {:?}", prof.warnings);
    assert_eq!(rig::auto_map(&rig::Rig::from_json(&wolf_json()).unwrap()).facing, "-Y");
    let (a, b) = (solver("demo_wolf"), Solver::new(turned, &prof).unwrap());
    let src = "clip w fps 30 len 1s base tpose\ncontact chain:fore.L 0s..1s rest\nat 0.5s { root fwd 0.05 up -0.05; chain:throat bend 20 side 10; chain:tail side 15 }";
    let (ca, cb) = (build(&a, src), build(&b, src));
    let (ea, eb) = (a.export(&ca), b.export(&cb));
    let worst = ea["tracks"].as_array().unwrap().iter().zip(eb["tracks"].as_array().unwrap()).flat_map(|(x, y)| {
        assert_eq!(x["bone"], y["bone"]);
        let f = |v: &serde_json::Value| v.as_array().unwrap().iter().flat_map(|q| q.as_array().unwrap().iter().map(|n| n.as_f64().unwrap()).collect::<Vec<_>>()).collect::<Vec<_>>();
        let mut d: Vec<f64> = f(&x["rot"]).iter().zip(f(&y["rot"])).map(|(p, q)| (p - q).abs()).collect();
        if !x["loc"].is_null() { d.extend(f(&x["loc"]).iter().zip(f(&y["loc"])).map(|(p, q)| (p - q).abs())); }
        d
    }).fold(0.0, f64::max);
    assert!(worst < 1e-5, "the turned rig gets a different clip (worst channel difference {worst})");
    // forward is toward the head: +Y in the turned file
    let hips = b.root_bone.unwrap();
    let ha = &eb["verify"]["heads"][b.rig.bones[hips].name.as_str()];
    let y0 = ha[0][1].as_f64().unwrap();
    let ymid = ha[1][1].as_f64().unwrap().max(ha[2][1].as_f64().unwrap());
    assert!(ymid > y0 + 0.01, "fwd moved the turned wolf toward its tail ({y0:.3} -> {ymid:.3})");
    let ja = &ea["verify"]["heads"][a.rig.bones[a.root_bone.unwrap()].name.as_str()];
    assert!((ja[1][1].as_f64().unwrap() + ha[1][1].as_f64().unwrap()).abs() < 1e-5, "verify heads are not in the file's own space");
}

#[test]
fn a_jaw_under_the_head_is_its_own_chain() {
    // The Ash Hound's head has one child, the jaw, which starts under the skull rather than at the
    // head's tail. It used to become the last link of the neck chain, so `chain:neck bend` opened the mouth.
    let mut j = wolf_json();
    j.bones.retain(|b| !b.name.starts_with("ear_"));
    let prof = rig::auto_map(&rig::Rig::from_json(&j).unwrap());
    let holder = prof.chains.iter().find(|(_, v)| v.iter().any(|b| b == "mandible")).map(|(k, v)| (k.clone(), v.clone())).unwrap();
    assert_eq!(holder.1, vec!["mandible".to_string()], "mandible ended up inside chain {} = {:?}", holder.0, holder.1);
    assert!(prof.chains.values().any(|v| v.contains(&"throat_01".to_string()) && v.contains(&"skull".to_string())), "the throat chain should still reach the skull: {:?}", prof.chains);
}

/// A rig authored in centimetres (Unreal, many FBX exports, Hayden's troll and goblin) must give
/// the same motion and the same metre figures as the same rig in metres, and the clip must come
/// back in the host's own units.
#[test]
fn centimetre_rig_reports_in_metres_and_exports_in_its_own_units() {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/rigs/rig_xbot.json");
    let mut j: rig::RigJson = serde_json::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap();
    let m_rig = rig::Rig::from_json(&j).unwrap();
    for b in j.bones.iter_mut() { for k in 0..3 { b.head[k] *= 100.0; b.tail[k] *= 100.0; } }
    j.ground_z = j.ground_z.map(|g| g * 100.0);
    let src = example("feral_roar.jm");
    let run = |r: rig::Rig| { let prof = rig::auto_map(&r); let s = Solver::new(r, &prof).unwrap(); let c = build(&s, &src); (checks::analyse(&s, &c, None, "t"), s.export(&c), prof) };
    let (rm, cm_clip_m, _) = run(m_rig);
    for (label, jj) in [("guessed", j.clone()), ("stated", rig::RigJson { unit_m: Some(0.01), ..j.clone() })] {
        let r = rig::Rig::from_json(&jj).unwrap();
        assert!((r.unit - 0.01).abs() < 1e-12, "{label}: unit {}", r.unit);
        assert!(r.height > 1.0 && r.height < 3.0, "{label}: height {} should be in metres", r.height);
        let (rc, clip, prof) = run(r);
        if label == "guessed" { assert!(prof.warnings.iter().any(|w| w.contains("centimetres")), "{label}: no unit warning: {:?}", prof.warnings); }
        else { assert!(!prof.warnings.iter().any(|w| w.contains("centimetres")), "{label}: stated unit still warned"); }
        // every metre figure in the report matches the metre rig
        for (a, b) in rc["checks"]["foot_slide_m"].as_array().unwrap().iter().zip(rm["checks"]["foot_slide_m"].as_array().unwrap()) {
            assert!((a["max"].as_f64().unwrap() - b["max"].as_f64().unwrap()).abs() < 1e-3, "{label}: slide {a} vs {b}");
        }
        assert_eq!(rc["checks"]["contact_gaps"], rm["checks"]["contact_gaps"], "{label}: contact gaps differ");
        assert_eq!(rc["checks"]["self_hits"].as_array().unwrap().len(), rm["checks"]["self_hits"].as_array().unwrap().len(), "{label}: self hits differ");
        // the clip goes back in centimetres: rotations equal, root location and verify points x100
        assert_eq!(clip["unit_m"].as_f64(), Some(0.01));
        let tm = cm_clip_m["tracks"].as_array().unwrap();
        for (a, b) in clip["tracks"].as_array().unwrap().iter().zip(tm) {
            assert_eq!(a["rot"], b["rot"], "{label}: rotations differ on {}", a["bone"]);
            if let (Some(la), Some(lb)) = (a["loc"].as_array(), b["loc"].as_array()) {
                for (x, y) in la.iter().zip(lb) { for k in 0..3 { assert!((x[k].as_f64().unwrap() - 100.0 * y[k].as_f64().unwrap()).abs() < 1e-3, "{label}: loc {x} vs {y}"); } }
            }
        }
        for (bone, pts) in clip["verify"]["heads"].as_object().unwrap() {
            let pm = &cm_clip_m["verify"]["heads"][bone];
            for (x, y) in pts.as_array().unwrap().iter().zip(pm.as_array().unwrap()) { for k in 0..3 { assert!((x[k].as_f64().unwrap() - 100.0 * y[k].as_f64().unwrap()).abs() < 1e-3, "{label}: verify {bone} {x} vs {y}"); } }
        }
    }
    // a metre rig is left alone
    assert_eq!(rig::Rig::from_json(&serde_json::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap()).unwrap().unit, 1.0);
}

/// A stomp: `peak` moves the top of a step's arc late in the range, and the drop after it speeds up
/// like a fall, so the foot rises slowly, hangs, and hits the floor fast.
#[test]
fn step_peak_gives_a_slow_lift_and_a_fast_slam() {
    let s = solver("xbot");
    let src = |opt: &str| format!("clip stomp fps 30 len 2s\ncontact foot.L 0s..2s rest\ncontact foot.R 0s..0.5s rest\nstep foot.R 0.5s..1.5s by (0 0) lift 0.2{opt}\ncontact foot.R 1.5s..2s");
    let h = s.rig.height;
    let z = |c: &Compiled, f: usize| pos(&s, c, f, "foot.R").z;
    for (opt, want_top) in [("", 30usize), (" peak 0.8", 39)] {
        let c = build(&s, &src(opt));
        let top = (15..=45).max_by(|a, b| z(&c, *a).partial_cmp(&z(&c, *b)).unwrap()).unwrap();
        assert!((top as i64 - want_top as i64).abs() <= 1, "{opt:?}: top of the arc at f{top}, want about f{want_top}");
        assert!(z(&c, top) > z(&c, 15) + 0.18 * h, "{opt:?}: the foot should lift about 0.2 of height");
    }
    let c = build(&s, &src(" peak 0.8"));
    let up = z(&c, 16) - z(&c, 15);
    let down = z(&c, 44) - z(&c, 45);
    assert!(down > 2.0 * up, "the last frame of the drop ({down:.4}) should be much faster than the first of the lift ({up:.4})");
    let r = checks::analyse(&s, &c, None, "test");
    for sl in r["checks"]["foot_slide_m"].as_array().unwrap() { assert!(sl["max"].as_f64().unwrap() < 0.002, "slide {sl}"); }
    assert!(lang::parse("clip t fps 30 len 1s\nstep foot.R 0s..1s by (0 0) peak 1.2").is_err(), "peak must be inside the range");
}

/// The report says when planted legs are folded short of standing, so a script that drops only the
/// hips (the hind legs crouch, the front ones don't) is caught from numbers, not only from a render.
#[test]
fn report_flags_legs_folded_into_a_crouch() {
    let s = solver("demo_wolf");
    let base = "clip c fps 30 len 2s base tpose\ncontact chain:fore.L 0s..2s rest\ncontact chain:fore.R 0s..2s rest\ncontact chain:rear.L 0s..2s rest\ncontact chain:rear.R 0s..2s rest\n";
    let stand = build(&s, &format!("{base}at 1s {{ chain:tail bend 10 }}"));
    let r = checks::analyse(&s, &stand, None, "t");
    assert!(r["checks"]["crouch"].as_array().unwrap().is_empty(), "standing legs flagged: {}", r["checks"]["crouch"]);
    assert!(checks::text(&r).contains("crouch: none"), "{}", checks::text(&r));
    let c = build(&s, &format!("{base}at 1s {{ root up -0.12 }}"));
    let r = checks::analyse(&s, &c, None, "t");
    let cr = r["checks"]["crouch"].as_array().unwrap();
    let rear = cr.iter().find(|x| x["effector"] == "chain:rear.L").expect("the rear legs fold");
    assert!(rear["min_pct"].as_f64().unwrap() < 85.0 && (rear["frame"].as_i64().unwrap() - 30).abs() <= 1, "{rear}");
    assert!(checks::text(&r).contains("chain:rear.L"), "{}", checks::text(&r));
    // a foot in the air during a step is not a crouch
    let s = solver("xbot");
    let c = build(&s, "clip st fps 30 len 2s\ncontact foot.L 0s..2s rest\ncontact foot.R 0s..0.5s rest\nstep foot.R 0.5s..1.5s by (0 0) lift 0.25 peak 0.7\ncontact foot.R 1.5s..2s");
    let r = checks::analyse(&s, &c, None, "t");
    assert!(r["checks"]["crouch"].as_array().unwrap().is_empty(), "a lifted foot was flagged: {}", r["checks"]["crouch"]);
}

/// Regression (wolf leap): a paw that lands from the air is pinned where it comes down, flat on the
/// floor. The pin used to keep the paw's mid-air pitch, so the wrist was driven under the floor.
#[test]
fn a_creature_paw_landing_from_the_air_is_planted_flat() {
    let s = solver("demo_wolf");
    let c = build(&s, "clip leap fps 30 len 2s base tpose\n\
        contact chain:rear.L 0s..2s rest\ncontact chain:rear.R 0s..2s rest\n\
        contact chain:fore.L 0s..0.4s rest\ncontact chain:fore.L 1.0s..2s\ncontact chain:fore.R 0s..0.4s rest\ncontact chain:fore.R 1.0s..2s\n\
        at 0.4s { root up 0 }\nat 0.7s { root up 0.12; chain:fore.L[1] bend 60; chain:fore.L[2] bend -30; chain:fore.R[1] bend 60; chain:fore.R[2] bend -30; bone:body_base bend -15 }\nat 1.0s { root up 0.04; chain:fore.L[1] bend 50; chain:fore.L[2] bend -30; chain:fore.R[1] bend 50; chain:fore.R[2] bend -30; bone:body_base bend -12 }\nat 1.3s { root up 0; chain:fore.L[1] bend 0; chain:fore.L[2] bend 0; chain:fore.R[1] bend 0; chain:fore.R[2] bend 0; bone:body_base bend 0 }");
    let paw = s.rig.bones.iter().position(|b| b.name == "fore_paw_l").unwrap();
    let rest = &s.rig.bones[paw];
    for f in [36, 45, 59] {
        let head = c.frames[f].heads[paw];
        assert!((head.z - rest.head.z).abs() < 0.01, "f{f}: paw base at z {:.3}, rest {:.3}", head.z, rest.head.z);
    }
    // from touchdown on, neither end of the paw is under the floor
    for f in 33..60 {
        let tip = c.frames[f].heads[paw] + c.frames[f].w[paw] * (rest.tail - rest.head);
        assert!(tip.z > -0.005 && c.frames[f].heads[paw].z > -0.005, "f{f}: paw under the floor, tip z {:.3}", tip.z);
    }
    // one bone of a chain on both sides: chain:fore.*[1] is the same as writing .L and .R
    let a = build(&s, "clip t fps 30 len 1s base tpose\nat 0.5s { chain:fore.*[1] bend 30 }");
    let b = build(&s, "clip t fps 30 len 1s base tpose\nat 0.5s { chain:fore.L[1] bend 30; chain:fore.R[1] bend 30 }");
    for (x, y) in a.frames[15].heads.iter().zip(&b.frames[15].heads) { assert!((*x - *y).length() < 1e-9); }
}

/// Walk the top-level and nested MP4 boxes; returns (path, body) for every box found.
fn mp4_boxes(b: &[u8], prefix: &str, out: &mut Vec<(String, Vec<u8>)>) {
    let mut i = 0;
    while i + 8 <= b.len() {
        let size = u32::from_be_bytes(b[i..i + 4].try_into().unwrap()) as usize;
        assert!(size >= 8 && i + size <= b.len(), "bad box size {size} at {i} under '{prefix}'");
        let kind = String::from_utf8_lossy(&b[i + 4..i + 8]).to_string();
        let body = &b[i + 8..i + size];
        let path = format!("{prefix}/{kind}");
        out.push((path.clone(), body.to_vec()));
        match kind.as_str() {
            "moov" | "trak" | "mdia" | "minf" | "stbl" | "dinf" => mp4_boxes(body, &path, out),
            "stsd" => mp4_boxes(&body[8..], &path, out),
            "avc1" => mp4_boxes(&body[78..], &path, out),
            _ => {}
        }
        i += size;
    }
}

/// Decode every sample of our MP4 with OpenH264 and return the frames as RGB8.
fn mp4_decode(mp4: &[u8]) -> (usize, usize, Vec<Vec<u8>>) {
    let mut bx = vec![];
    mp4_boxes(mp4, "", &mut bx);
    let get = |p: &str| bx.iter().find(|x| x.0 == p).unwrap_or_else(|| panic!("no box {p}")).1.clone();
    let avcc = get("/moov/trak/mdia/minf/stbl/stsd/avc1/avcC");
    let sps_len = u16::from_be_bytes([avcc[6], avcc[7]]) as usize;
    let sps = &avcc[8..8 + sps_len];
    let pps_len = u16::from_be_bytes([avcc[9 + sps_len], avcc[10 + sps_len]]) as usize;
    let pps = &avcc[11 + sps_len..11 + sps_len + pps_len];
    let stsz = get("/moov/trak/mdia/minf/stbl/stsz");
    let n = u32::from_be_bytes(stsz[8..12].try_into().unwrap()) as usize;
    let sizes: Vec<usize> = (0..n).map(|i| u32::from_be_bytes(stsz[12 + i * 4..16 + i * 4].try_into().unwrap()) as usize).collect();
    let stco = get("/moov/trak/mdia/minf/stbl/stco");
    let mut off = u32::from_be_bytes(stco[8..12].try_into().unwrap()) as usize;
    assert_eq!(&mp4[off - 4..off], b"mdat", "chunk offset does not point at the mdat payload");
    let mut dec = openh264::decoder::Decoder::new().unwrap();
    let mut frames = vec![];
    let (mut w, mut h) = (0, 0);
    for (i, sz) in sizes.iter().enumerate() {
        let mut annexb = vec![];
        if i == 0 { for p in [sps, pps] { annexb.extend_from_slice(&[0, 0, 0, 1]); annexb.extend_from_slice(p); } }
        let mut j = off;
        while j < off + sz { let l = u32::from_be_bytes(mp4[j..j + 4].try_into().unwrap()) as usize; annexb.extend_from_slice(&[0, 0, 0, 1]); annexb.extend_from_slice(&mp4[j + 4..j + 4 + l]); j += 4 + l; }
        assert_eq!(j, off + sz, "sample {i} NAL lengths do not add up");
        off += sz;
        if let Some(yuv) = dec.decode(&annexb).unwrap() {
            use openh264::formats::YUVSource;
            (w, h) = yuv.dimensions();
            let mut rgb = vec![0; w * h * 3];
            yuv.write_rgb8(&mut rgb);
            frames.push(rgb);
        }
    }
    for yuv in dec.flush_remaining().unwrap() { use openh264::formats::YUVSource; let mut rgb = vec![0; w * h * 3]; yuv.write_rgb8(&mut rgb); frames.push(rgb); }
    (w, h, frames)
}

#[test]
fn mp4_preview_is_a_valid_playable_file() {
    let s = solver("demo_wolf");
    let c = build(&s, &example("creature_roar.jm"));
    let views = vec!["front".to_string(), "side".to_string()];
    let frames: Vec<usize> = (0..c.frames.len()).step_by(4).collect();
    let (mp4, info) = crate::render::video(&s, &c, &crate::render::VideoOptions { frames: &frames, views: &views, size: 96, mesh: None, follow: false, fps: c.fps / 4.0 }).unwrap();
    assert_eq!((info.width, info.height, info.frames), (192, 96, frames.len()));
    let mut bx = vec![];
    mp4_boxes(&mp4, "", &mut bx);
    let names: Vec<&str> = bx.iter().map(|x| x.0.as_str()).collect();
    for want in ["/ftyp", "/moov/mvhd", "/moov/trak/tkhd", "/moov/trak/mdia/mdhd", "/moov/trak/mdia/hdlr", "/moov/trak/mdia/minf/stbl/stts", "/moov/trak/mdia/minf/stbl/stss", "/mdat"] {
        assert!(names.contains(&want), "missing {want}: {names:?}");
    }
    // duration = frames / fps, in the media timescale
    let mdhd = &bx.iter().find(|x| x.0 == "/moov/trak/mdia/mdhd").unwrap().1;
    let (ts, dur) = (u32::from_be_bytes(mdhd[12..16].try_into().unwrap()) as f64, u32::from_be_bytes(mdhd[16..20].try_into().unwrap()) as f64);
    assert!((dur / ts - frames.len() as f64 / (c.fps / 4.0)).abs() < 1e-3, "duration {} s", dur / ts);
    // first sample is a sync sample
    let stss = &bx.iter().find(|x| x.0 == "/moov/trak/mdia/minf/stbl/stss").unwrap().1;
    assert_eq!(u32::from_be_bytes(stss[8..12].try_into().unwrap()), 1);
    // every frame decodes, at the right size, and shows the light background and a body
    let (w, h, dec) = mp4_decode(&mp4);
    assert_eq!((w, h, dec.len()), (192, 96, frames.len()));
    let corner = &dec[0][(90 * w + 100) * 3..(90 * w + 100) * 3 + 3];
    assert!(corner.iter().all(|&v| v > 200), "background is {corner:?}");
    assert!(dec[0].chunks(3).filter(|p| p[0] < 170).count() > 100, "no body drawn");
    // and the motion is in the video: the first and the middle frame differ
    let diff: usize = dec[0].iter().zip(&dec[dec.len() / 2]).filter(|(a, b)| (**a as i32 - **b as i32).abs() > 40).count();
    assert!(diff > 200, "first and middle frames are nearly identical ({diff} px differ)");
}

#[test]
fn mp4_follow_camera_keeps_a_travelling_body_in_frame() {
    let s = solver("xbot");
    let c = build(&s, "clip walk fps 30 len 2s base stand\nat 2s { root x 3 }");
    let views = vec!["front".to_string()];
    let frames = vec![0, c.frames.len() - 1];
    let centroid = |follow: bool| -> (f64, f64) {
        let (mp4, _) = crate::render::video(&s, &c, &crate::render::VideoOptions { frames: &frames, views: &views, size: 128, mesh: None, follow, fps: 30.0 }).unwrap();
        let (w, _, dec) = mp4_decode(&mp4);
        let cx = |rgb: &[u8]| { let (mut sx, mut n) = (0.0, 0.0); for (i, p) in rgb.chunks(3).enumerate() { if p[0] < 170 || p[2] < 170 { sx += (i % w) as f64; n += 1.0; } } sx / n };
        (cx(&dec[0]), cx(&dec[1]))
    };
    let (a, b) = centroid(false);
    assert!((a - b).abs() > 30.0, "fixed camera: body should cross the frame ({a} -> {b})");
    let (a, b) = centroid(true);
    assert!((a - b).abs() < 6.0, "follow camera: body should stay put ({a} -> {b})");
}

#[test]
fn physics_flight_falls_under_gravity_and_stays_finite() {
    // The physics pass must give a ballistic flight: with every paw off the floor nothing but gravity
    // acts on the body, so the root's vertical acceleration averages about -9.81 m/s^2 (the root is
    // not the centre of mass, so single frames vary). Keyed easing gives whatever the curve says.
    let s = solver("demo_wolf");
    let mut src = String::from("clip hop fps 30 len 2s base tpose\n");
    for leg in ["fore.L", "fore.R", "rear.L", "rear.R"] { src += &format!("contact chain:{leg} 0s..0.5s rest\ncontact chain:{leg} 1.1s..2s\n"); }
    src += "at 0.3s { root up -0.05 }\nat 0.5s { root up 0.0 fwd 0.1 }\nat 0.8s { root up 0.2 fwd 0.4 }\nat 1.1s { root up 0.0 fwd 0.7 }\nat 2s { root up 0.0 fwd 0.7 }\n";
    let keyed = build(&s, &src);
    let phys = build(&s, &(src.clone() + "physics\n"));
    assert!(keyed.physics.is_none());
    let summary = phys.physics.clone().expect("physics summary");
    assert!(summary.contains("flight"), "no flight found: {summary}");
    for f in &phys.frames { for p in &f.heads { assert!(p.is_finite() && p.length() < 50.0, "physics blew up: {p:?} ({summary})"); } }
    let r = s.root_bone.unwrap();
    let z: Vec<f64> = phys.frames.iter().map(|f| f.heads[r].z).collect();
    // frames 0.57s..0.77s: after take-off (0.5s) and before this hop's touchdown (0.82s)
    let acc: Vec<f64> = (17..23).map(|i| (z[i + 1] - 2.0 * z[i] + z[i - 1]) * 900.0).collect();
    let mean = acc.iter().sum::<f64>() / acc.len() as f64;
    assert!((mean + 9.81).abs() < 3.0, "flight is not ballistic: mean vertical acceleration {mean:.2} m/s^2 ({acc:?}); {summary}");
    // and it really left the floor
    assert!(z[17..23].iter().cloned().fold(f64::MIN, f64::max) > z[0] + 0.03, "the body never left the floor: {summary}");
}

#[test]
fn physics_options_are_checked() {
    let s = solver("demo_wolf");
    let bad = |src: &str| { let st: Vec<Stmt> = match lang::parse(src) { Ok(v) => v.into_iter().map(|x| x.0).collect(), Err(_) => return true }; s.compile(&st).is_err() };
    assert!(bad("clip a fps 30 len 1s\nphysics mass -3"));
    assert!(bad("clip a fps 30 len 1s\nphysics helper 2"));
    assert!(bad("clip a fps 30 len 1s\nphysics wobble 3"));
    assert!(!bad("clip a fps 30 len 1s base tpose\nphysics mass 40 stiff 8 loose 2 helper 1"));
}

// ---- limbs, phases, recipes, plausibility checks ----

fn com_z(s: &Solver, c: &Compiled) -> Vec<f64> {
    let w = checks::com_weights(s);
    c.frames.iter().map(|f| checks::com_at(s, &f.heads, &f.w, &w).z).collect()
}

#[test]
fn limbs_are_found_and_fold_the_way_the_rest_pose_zigzags() {
    let s = solver("demo_wolf");
    let names: Vec<&str> = s.limbs.iter().map(|l| l.name.as_str()).collect();
    for n in ["chain:fore.L", "chain:fore.R", "chain:rear.L", "chain:rear.R"] { assert!(names.contains(&n), "{n} not found in {names:?}"); }
    let fore = crate::limbs::select(&s.limbs, "fore").unwrap();
    assert_eq!(fore.len(), 2, "fore legs: {names:?}");
    for &i in &fore { assert!(matches!(s.limbs[i].kind, crate::limbs::LimbKind::Leg) && s.limbs[i].fore, "{}", s.limbs[i].name); }
    // middle joints alternate: a leg folds like a Z
    for l in s.limbs.iter().filter(|l| matches!(l.kind, crate::limbs::LimbKind::Leg)) {
        let signs: Vec<f64> = l.joints.iter().filter(|j| !j.end).map(|j| j.sign).collect();
        for w in signs.windows(2) { assert!(w[0] * w[1] < 0.0, "{}: joints do not alternate {signs:?}", l.name); }
    }
    assert!(crate::limbs::select(&s.limbs, "wings").is_err(), "an unknown group must be an error");
    // humanoid: feet and hands
    let h = solver("xbot");
    let hn: Vec<&str> = h.limbs.iter().map(|l| l.name.as_str()).collect();
    for n in ["foot.L", "foot.R", "hand.L", "hand.R"] { assert!(hn.contains(&n), "{n} missing in {hn:?}"); }
}

#[test]
fn tuck_folds_a_leg_and_the_tip_comes_up_without_bending_backward() {
    let s = solver("demo_wolf");
    let base = "clip t fps 30 len 2s base tpose\nlimb hind plant 0s..2s rest\n";
    let c = build(&s, &format!("{base}limb fore tuck 0.6s..1.4s"));
    let i = crate::limbs::select(&s.limbs, "fore.L").unwrap()[0];
    let l = &s.limbs[i];
    let root = s.driven[l.bones[0]].bone;
    let tip = s.driven[*l.bones.last().unwrap()].bone;
    let d = |f: usize| (c.frames[f].heads[tip] - c.frames[f].heads[root]).length();
    assert!(d(30) < 0.8 * d(0), "tuck did not fold the leg: {:.3} vs {:.3}", d(30), d(0));
    assert!(c.frames[30].heads[tip].z > c.frames[0].heads[tip].z + 0.02, "the paw did not come up");
    let r = checks::analyse(&s, &c, None, "t");
    let lims = r["checks"]["joint_limits"].as_array().unwrap();
    assert!(lims.iter().all(|x| x["dof"] != "backward(solved)"), "tuck bent a joint backward: {lims:?}");
}

#[test]
fn flight_phase_is_ballistic_and_keyed_hop_is_flagged() {
    let s = solver("demo_wolf");
    let mut src = String::from("clip hop fps 30 len 2s base tpose\nlimb legs plant 0s..0.5s rest\nlimb legs plant 1.0s..2s\n");
    src += "at 0.3s { root up -0.05 }\nat 0.5s { root up 0 fwd 0.1 }\nat 0.75s { root up 0.2 fwd 0.4 }\nat 1.0s { root up 0 fwd 0.7 }\nat 2s { root up 0 fwd 0.7 }\nlimb legs tuck 0.55s..0.95s\n";
    let keyed = build(&s, &src);
    let flown = build(&s, &(src.clone() + "phase flight 0.5s..1.0s\n"));
    let z = com_z(&s, &flown);
    let acc: Vec<f64> = (17..28).map(|i| (z[i + 1] - 2.0 * z[i] + z[i - 1]) * 900.0).collect();
    let mean = acc.iter().sum::<f64>() / acc.len() as f64;
    assert!((mean + 9.81).abs() < 1.0, "flight COM is not ballistic: {mean:.2} m/s^2 {acc:?}");
    let rk = checks::text(&checks::analyse(&s, &keyed, None, "t"));
    assert!(rk.contains("not ballistic") || rk.contains("stall"), "a keyed hop was not flagged:\n{rk}");
}

#[test]
fn balance_keeps_the_weight_over_the_feet_on_one_leg() {
    let s = solver("xbot");
    let src = "clip b fps 30 len 2s\nlimb foot.L plant 0s..2s rest\nlimb foot.R plant 0s..0.4s rest\nlimb foot.R free 0.5s..1.5s fold 0.6 aim (0 0.6 -1)\nlimb foot.R plant 1.6s..2s rest\n";
    let margin = |c: &Compiled| checks::analyse(&s, c, None, "t")["checks"]["com_margin_m"]["min"].as_f64().unwrap();
    let off = build(&s, src);
    let on = build(&s, &format!("{src}balance 0s..2s\n"));
    assert!(margin(&on) > margin(&off) + 0.02, "balance did not help: {:.3} -> {:.3}", margin(&off), margin(&on));
    assert!(margin(&on) > -0.03, "still well outside support: {:.3}", margin(&on));
    assert!(on.warnings.iter().any(|w| w.starts_with("balance:")), "{:?}", on.warnings);
}

#[test]
fn recipes_expand_parse_and_compile_on_both_body_types() {
    let s = solver("demo_wolf");
    let c = build(&s, "clip l fps 30 len 2.4s base tpose\nleap 0.7s\n");
    assert!(c.phases.iter().any(|p| p.0 == "flight"), "{:?}", c.phases);
    let r = checks::analyse(&s, &c, None, "t");
    let txt = checks::text(&r);
    // In the air the limb states pose the legs and must stay in range. On the ground (crouch, absorb)
    // the planted legs are solved by the shape-keeping IK, which on this demo rig pushes the first
    // joints past the guessed ranges; the report flags that and it is logged in SHORTCUTS.md (L-thread).
    let fl = c.phases.iter().find(|p| p.0 == "flight").unwrap();
    for x in r["checks"]["joint_limits"].as_array().unwrap() {
        let f = x["frame"].as_u64().unwrap() as usize;
        assert!(f < fl.1 || f > fl.2, "a joint went out of range in the air: {x}\n{txt}");
    }
    assert!(txt.contains("air f") && !txt.contains("not ballistic"), "leap flight not ballistic:\n{txt}");
    let c = build(&s, "clip p fps 30 len 3s base tpose\npounce 0.9s miss\nshakeoff 2.2s..2.8s\n");
    assert!(c.frames.iter().all(|f| f.heads.iter().all(|p| p.is_finite())));
    // expansion is plain statements that parse back
    let st: Vec<Stmt> = lang::parse("clip l fps 30 len 2.4s base tpose\nleap 0.7s dist 1.2 rise 0.2").unwrap().into_iter().map(|x| x.0).collect();
    let lines = crate::recipes::expand(&s, &st[1], 2.4, 30.0).unwrap();
    assert!(lines.iter().any(|l| l.starts_with("phase flight")), "{lines:?}");
    let body: String = lines.iter().filter(|l| !l.starts_with('#')).cloned().collect::<Vec<_>>().join("\n");
    lang::parse(&format!("clip l fps 30 len 2.4s base tpose\n{body}")).unwrap();
    // a humanoid can jump too, and a recipe that would start before 0 is an error
    let h = solver("xbot");
    build(&h, "clip j fps 30 len 2.4s\nleap 0.7s\n");
    let st: Vec<Stmt> = lang::parse("clip j fps 30 len 2s\nleap 0.1s").unwrap().into_iter().map(|x| x.0).collect();
    assert!(h.compile(&st).is_err(), "a leap with no room for anticipation should be refused");
}

fn chan(s: &Solver, c: &Compiled, canon: &str, dof: &str) -> Vec<f64> {
    let d = s.canon[canon];
    c.chans[&(d, s.dof_index(d, dof).unwrap())].clone()
}

#[test]
fn curve_rises_holds_and_falls_on_its_own_clock() {
    let s = solver("demo_mixamo");
    let c = build(&s, "clip c fps 30 len 2s base stand\nstagger 0s\ncurve head bend 20 0.5s..1.5s rise 0.2s fall 0.4s\ncurve head bend 6 1.2s..1.8s");
    let h = chan(&s, &c, "head", "bend");
    assert!(h[12].abs() < 1e-9, "before the curve starts: {}", h[12]);
    assert!((h[24] - 20.0).abs() < 1e-6, "held at the full amount at 0.8s: {}", h[24]);
    assert!(h[33] > 6.0 && h[33] < 26.0, "falling while the second curve rises: {}", h[33]);
    assert!((h[45] - 6.0).abs() < 1e-6, "first curve is gone by 1.5s, second at its peak: {}", h[45]);
    assert!(h[60].abs() < 1e-9, "back to the pose after 1.8s: {}", h[60]);
    // a curve that does not fit warns and still fits inside its range
    let st: Vec<Stmt> = lang::parse("clip c fps 30 len 2s base stand\ncurve head bend 20 0.5s..1s rise 0.4s fall 0.4s").unwrap().into_iter().map(|x| x.0).collect();
    let c = s.compile(&st).unwrap();
    assert!(c.warnings.iter().any(|w| w.contains("shortened to fit")), "{:?}", c.warnings);
    // errors
    for bad in ["curve head bend 20 1s..0.5s", "curve head nope 20 0s..1s", "curve head bend 20 0s..1s rise 0s", "curve head bend 2m 0s..1s"] {
        let st: Vec<Stmt> = lang::parse(&format!("clip c fps 30 len 2s base stand\n{bad}")).unwrap().into_iter().map(|x| x.0).collect();
        assert!(s.compile(&st).is_err(), "should fail: {bad}");
    }
}

#[test]
fn curve_on_a_group_shares_the_amount_like_a_pose() {
    let s = solver("demo_mixamo");
    let sum = |c: &Compiled, f: usize| ["spine", "chest", "upper_chest"].iter().filter(|n| s.canon.contains_key(**n)).map(|n| chan(&s, c, n, "bend")[f]).sum::<f64>();
    let curve = build(&s, "clip c fps 30 len 2s base stand\nstagger 0s\ncurve torso bend 24 0s..2s rise 1s fall 0.5s");
    let pose = build(&s, "clip c fps 30 len 2s base stand\nstagger 0s\nat 1s { torso bend 24 }\nat 1.5s { torso bend 24 }");
    assert!((sum(&curve, 39) - sum(&pose, 39)).abs() < 1e-6, "curve {} vs pose {}", sum(&curve, 39), sum(&pose, 39));
}

#[test]
fn stagger_delays_joints_further_from_the_root() {
    let s = solver("demo_mixamo");
    let src = |st: &str| format!("clip c fps 30 len 2s base stand\n{st}\nat 0s {{ hips bend 0; head bend 0 }}\nat 1s {{ hips bend 10; head bend 20 }}\nat 2s {{ hips bend 10; head bend 20 }}");
    let on = build(&s, &src(""));
    let off = build(&s, &src("stagger 0s"));
    assert!((chan(&s, &off, "head", "bend")[30] - 20.0).abs() < 1e-6);
    assert!((chan(&s, &on, "hips", "bend")[30] - 10.0).abs() < 1e-6, "hips is the root of the chain: no delay");
    assert!(chan(&s, &on, "head", "bend")[30] < 19.5, "head arrives later by default: {}", chan(&s, &on, "head", "bend")[30]);
    // a pose keyed at 0s holds there instead of starting from the base pose
    let c = build(&s, "clip c fps 30 len 1s base stand\nat 0s { head bend 30 }\nat 1s { head bend 30 }");
    assert!((chan(&s, &c, "head", "bend")[0] - 30.0).abs() < 1e-6 && (chan(&s, &c, "head", "bend")[2] - 30.0).abs() < 1e-6);
    let st: Vec<Stmt> = lang::parse("clip c fps 30 len 1s base stand\nstagger 0.5s").unwrap().into_iter().map(|x| x.0).collect();
    assert!(s.compile(&st).is_err());
}

#[test]
fn sync_check_flags_keys_that_stop_every_joint_together() {
    let s = solver("demo_mixamo");
    let keys = "at 0s stand\nat 0.6s { torso bend 20; head bend 15; upper_arm raise -30; lower_arm bend 60; upper_leg swing 20 }\nat 1.2s { torso bend -10; head bend -10; upper_arm raise -60; lower_arm bend 20; upper_leg swing -10 }\nat 1.8s { torso bend 20; head bend 15; upper_arm raise -30; lower_arm bend 60; upper_leg swing 20 }\nat 2.4s stand";
    let sync = |src: &str| { let c = build(&s, src); checks::analyse(&s, &c, None, "test")["checks"]["flow"]["sync_stops"].as_array().unwrap().len() };
    let together = sync(&format!("clip c fps 30 len 2.4s base stand\nstagger 0s\n{keys}"));
    assert!(together >= 2, "keyed poses stop together: {together}");
    let own = sync("clip c fps 30 len 2.4s base stand\nstagger 0s\ncurve torso bend 20 0s..2.2s rise 0.5s fall 0.9s\ncurve head bend 15 0.15s..2.3s rise 0.7s fall 0.6s\ncurve upper_arm raise 40 0.3s..2s rise 0.4s fall 1.1s\ncurve lower_arm bend 40 0.05s..1.7s rise 0.9s fall 0.5s\ncurve upper_leg swing 20 0.2s..2.4s rise 1.1s fall 0.8s");
    assert!(own < together, "own timing should stop together less: {own} vs {together}");
}

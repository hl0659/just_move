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

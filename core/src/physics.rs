//! Physics tracking (prototype). The compiled clip is treated as a *target*: a simulated articulated
//! body (one capsule per bone, joined by ball joints with PD "muscles") chases the target poses under
//! gravity and ground contact, and the simulated motion replaces the keyed one. Momentum, a ballistic
//! flight, landing weight and lagging tails or heads come out of the simulation instead of out of
//! easing curves.
//!
//! What is NOT physical (see SHORTCUTS.md, section "Physics tracking thread"):
//! - While the script says a paw is planted, a helper force and torque on the root bone track the
//!   keyed root path (a stand-in for balance control). It is off in flight and until a paw actually
//!   touches down again. The report prints how big it got as a share of body weight.
//! - Capsule sizes and masses are fractions of rig height, not measured from the mesh.
//! - Body parts never collide with each other, only with the floor.
use crate::compile::{Compiled, Frame, Solver};
use glam::{DQuat, DVec3};
use rapier3d_f64::math as rm;
use rapier3d_f64::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Opts { pub mass: f64, pub stiff: f64, pub loose: f64, pub helper: f64 }
impl Default for Opts { fn default() -> Self { Opts { mass: 35.0, stiff: 6.0, loose: 2.5, helper: 1.0 } } }

const G: f64 = 9.81;
const SUB: usize = 20; // physics steps per clip frame
/// The helper may push with at most this many times body weight.
const HELPER_MAX_FORCE: f64 = 4.0;
/// Share of the whole-body inertia the helper torque is scaled by. At 1.0 the explicit torque made
/// the simulation unstable (it blew up once the body landed rotated); 0.3 was stable on the wolf and holds the landing pose; 1.0 with clamps slid the paws 0.5 m.
const HELPER_TORQUE_SHARE: f64 = 0.3;

fn rv(a: DVec3) -> rm::Vector { rm::Vector::new(a.x, a.y, a.z) }
fn gv(a: rm::Vector) -> DVec3 { DVec3::new(a.x, a.y, a.z) }
fn gq(a: &rm::Rotation) -> DQuat { DQuat::from_xyzw(a.x, a.y, a.z, a.w).normalize() }
/// Rotation as a rotation vector (axis * angle), shortest way round.
fn log(q: DQuat) -> DVec3 { let q = if q.w < 0.0 { -q } else { q }; let (ax, an) = q.to_axis_angle(); if an.abs() < 1e-9 { DVec3::ZERO } else { ax * an } }

struct Link {
    bone: usize,
    parent: Option<usize>, // index into links
    handle: RigidBodyHandle,
    joint: Option<MultibodyJointHandle>,
    mass: f64,
    center: DVec3, // rest, world
    len: f64,
    radius: f64,
    loose: bool,
    kp: f64, kd: f64, tmax: f64,
}

pub struct Outcome { pub frames: Vec<Frame>, pub summary: String }

/// Ballistic plan for one airborne stretch of the script.
struct Flight { push_from: f64, t0: f64, t1: f64, p_push: DVec3, v_push: DVec3, p0: DVec3, v0: DVec3, keyed_apex: f64 }

pub fn track(s: &Solver, c: &Compiled, o: Opts) -> Result<Outcome, String> {
    let fps = c.fps;
    let n = c.frames.len();
    if n < 3 { return Err("physics needs a clip of at least 3 frames".into()); }
    let rig = &s.rig;
    let h = rig.height;
    let root = s.root_bone.ok_or("physics needs a root bone (hips or pelvis)")?;
    let gz = rig.ground_z;
    // Which bones are simulated: the root bone and everything below it, except bones shorter than
    // 2% of height (they ride on their parent) and the jaw (keyed, carried by the head).
    let below: Vec<usize> = { let mut v = vec![root]; v.extend(rig.descendants(root)); v.sort(); v };
    let contact_bones: Vec<usize> = c.contacts.iter().filter_map(|k| rig.find(&k.bone)).collect();
    // every bone of a chain that ends in a contact bone is a "leg"
    let mut leg = vec![false; rig.bones.len()];
    for &cb in &contact_bones { let mut b = Some(cb); while let Some(x) = b { if x == root { break; } leg[x] = true; b = rig.bones[x].parent; } }
    let name_has = |b: usize, w: &[&str]| { let l = rig.bones[b].name.to_lowercase(); w.iter().any(|x| l.contains(x)) };
    let mut sim_of = vec![None; rig.bones.len()];
    let mut links: Vec<Link> = vec![];
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let mut mbj = MultibodyJointSet::new();
    let mut ij = ImpulseJointSet::new();
    let ground_grp = InteractionGroups::new(Group::GROUP_2, Group::GROUP_1, InteractionTestMode::And);
    let body_grp = InteractionGroups::new(Group::GROUP_1, Group::GROUP_2, InteractionTestMode::And);
    // radii, as fractions of height (no mesh volume yet)
    let radius_of = |b: usize| -> f64 {
        if b == root || name_has(b, &["spine", "chest", "pelvis", "torso", "rib"]) { 0.13 * h }
        else if name_has(b, &["neck"]) { 0.08 * h }
        else if name_has(b, &["head", "skull"]) { 0.07 * h }
        else if name_has(b, &["tail"]) { 0.035 * h }
        else if leg[b] {
            if contact_bones.contains(&b) { (rig.bones[b].tail.z.min(rig.bones[b].head.z) - gz).clamp(0.01, 0.04 * h) } else { 0.045 * h }
        } else { 0.04 * h }
    };
    let mut vols = vec![];
    for &b in &below {
        let len = rig.len(b);
        if b != root && (len < 0.02 * h || name_has(b, &["jaw", "mandible"])) { continue; }
        let r = radius_of(b);
        vols.push((b, len, r, std::f64::consts::PI * r * r * (len + 4.0 / 3.0 * r)));
    }
    let vtot: f64 = vols.iter().map(|x| x.3).sum();
    let density = o.mass / vtot;
    for &(b, len, r, vol) in &vols {
        let bn = &rig.bones[b];
        let mut p = bn.parent; let mut parent = None;
        while let Some(x) = p { if let Some(l) = sim_of[x] { parent = Some(l); break; } p = rig.bones[x].parent; }
        if b != root && parent.is_none() { continue; }
        let rb = bodies.insert(RigidBodyBuilder::dynamic().translation(rv(bn.head)).can_sleep(false).build());
        let seg = bn.tail - bn.head;
        let col = ColliderBuilder::capsule_from_endpoints(rm::Vector::ZERO, rv(seg), r).density(density).friction(1.2)
            .collision_groups(body_grp).build();
        colliders.insert_with_parent(col, rb, &mut bodies);
        sim_of[b] = Some(links.len());
        links.push(Link { bone: b, parent, handle: rb, joint: None, mass: density * vol, center: bn.head + seg * 0.5, len, radius: r,
            loose: name_has(b, &["tail", "ear"]), kp: 0.0, kd: 0.0, tmax: 0.0 });
    }
    // floor
    let gb = bodies.insert(RigidBodyBuilder::fixed().translation(rm::Vector::new(0.0, 0.0, gz - 1.0)).build());
    colliders.insert_with_parent(ColliderBuilder::cuboid(200.0, 200.0, 1.0).friction(1.2).collision_groups(ground_grp).build(), gb, &mut bodies);
    // joints and gains
    let mass_tot: f64 = links.iter().map(|l| l.mass).sum();
    let n_legs = contact_bones.len().max(1) as f64;
    for i in 0..links.len() {
        let Some(p) = links[i].parent else { continue };
        let anchor = rig.bones[links[i].bone].head;
        // inertia of everything below this joint about the joint
        let mut inertia = 0.0;
        for j in 0..links.len() {
            let mut a = Some(j); let mut inside = false;
            while let Some(x) = a { if x == i { inside = true; break; } a = links[x].parent; }
            if inside { let l = &links[j]; inertia += l.mass * ((l.center - anchor).length_squared() + l.len * l.len / 12.0 + 0.4 * l.radius * l.radius); }
        }
        // a leg joint also carries its share of the body's weight
        if leg[links[i].bone] {
            let tip = contact_bones.iter().find(|&&cb| rig.is_ancestor(links[i].bone, cb) || cb == links[i].bone).map(|&cb| rig.bones[cb].tail).unwrap_or(anchor);
            inertia += mass_tot / n_legs * (tip - anchor).length_squared();
        }
        let (f, z) = if links[i].loose { (o.loose, 0.35) } else { (o.stiff, 1.0) };
        let w = std::f64::consts::TAU * f;
        links[i].kp = inertia * w * w;
        links[i].kd = inertia * 2.0 * z * w;
        links[i].tmax = links[i].kp * 1.0; // saturates past 1 rad of error
        let mut jb = SphericalJointBuilder::new().local_anchor1(rv(anchor - rig.bones[links[p].bone].head)).local_anchor2(rm::Vector::ZERO).contacts_enabled(false);
        for ax in [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ] {
            jb = jb.motor_model(ax, MotorModel::ForceBased).motor_velocity(ax, 0.0, links[i].kd).motor_max_force(ax, links[i].tmax);
        }
        links[i].joint = mbj.insert(links[p].handle, links[i].handle, jb, true);
        if links[i].joint.is_none() { return Err(format!("physics: could not join {} to its parent", rig.bones[links[i].bone].name)); }
    }
    let r0 = sim_of[root].unwrap();
    let rest_root = rig.bones[root].head;
    // --- target signals -----------------------------------------------------------------------
    let tw = |f: usize, b: usize| c.frames[f].w[b];
    let kin_root = |f: usize| c.frames[f].heads[root];
    let samp_root = |t: f64| { let x = (t * fps).clamp(0.0, (n - 1) as f64); let i = (x.floor() as usize).min(n - 2); let u = x - i as f64; kin_root(i).lerp(kin_root(i + 1), u) };
    let samp_w = |t: f64, b: usize| { let x = (t * fps).clamp(0.0, (n - 1) as f64); let i = (x.floor() as usize).min(n - 2); let u = x - i as f64; tw(i, b).slerp(tw(i + 1, b), u) };
    let kin_vel = |t: f64| (samp_root(t + 0.5 / fps) - samp_root(t - 0.5 / fps)) * fps;
    // planted per frame, from the script
    let planted: Vec<bool> = (0..n).map(|f| c.contacts.iter().any(|k| k.start <= f && f <= k.end)).collect();
    let mut flights = vec![];
    let mut f = 1;
    while f < n {
        if planted[f - 1] && !planted[f] {
            let a = f - 1; let mut b = f; while b < n && !planted[b] { b += 1; }
            if b < n {
                let (t0, t1) = (a as f64 / fps, b as f64 / fps);
                let (p0, p1) = (kin_root(a), kin_root(b));
                let tt = t1 - t0;
                let v0 = (p1 - p0) / tt + DVec3::Z * (G * tt / 2.0);
                let push_from = (t0 - 0.2).max(0.0);
                let keyed_apex = (a..=b).map(|x| kin_root(x).z).fold(f64::MIN, f64::max) - p0.z;
                flights.push(Flight { push_from, t0, t1, p_push: samp_root(push_from), v_push: kin_vel(push_from), p0, v0, keyed_apex });
            }
            f = b;
        }
        f += 1;
    }
    // the root path the helper follows: keyed, except the push before each take-off, which is
    // rebuilt so the body leaves the ground with the speed the flight needs (Hermite curve).
    let target_root = |t: f64| -> (DVec3, DVec3, DVec3) {
        for fl in &flights {
            if t >= fl.push_from && t <= fl.t0 {
                let tt = fl.t0 - fl.push_from; let u = ((t - fl.push_from) / tt).clamp(0.0, 1.0);
                let (h00, h10, h01, h11) = (2.0 * u.powi(3) - 3.0 * u * u + 1.0, u.powi(3) - 2.0 * u * u + u, -2.0 * u.powi(3) + 3.0 * u * u, u.powi(3) - u * u);
                let (d00, d10, d01, d11) = (6.0 * u * u - 6.0 * u, 3.0 * u * u - 4.0 * u + 1.0, -6.0 * u * u + 6.0 * u, 3.0 * u * u - 2.0 * u);
                let (a00, a10, a01, a11) = (12.0 * u - 6.0, 6.0 * u - 4.0, -12.0 * u + 6.0, 6.0 * u - 2.0);
                let p = fl.p_push * h00 + fl.v_push * (h10 * tt) + fl.p0 * h01 + fl.v0 * (h11 * tt);
                let v = (fl.p_push * d00 + fl.v_push * (d10 * tt) + fl.p0 * d01 + fl.v0 * (d11 * tt)) / tt;
                let a = (fl.p_push * a00 + fl.v_push * (a10 * tt) + fl.p0 * a01 + fl.v0 * (a11 * tt)) / (tt * tt);
                return (p, v, a);
            }
        }
        let p = samp_root(t);
        let v = kin_vel(t);
        let a = (kin_vel(t + 0.5 / fps) - kin_vel(t - 0.5 / fps)) * fps;
        (p, v, a)
    };
    // whole-body inertia about the root, for the helper torque
    let body_i: f64 = links.iter().map(|l| l.mass * ((l.center - rest_root).length_squared() + l.len * l.len / 12.0)).sum();
    // --- simulate -----------------------------------------------------------------------------
    let mut pipeline = PhysicsPipeline::new();
    let mut params = IntegrationParameters::default();
    params.dt = 1.0 / fps / SUB as f64;
    let (mut islands, mut broad, mut narrow) = (IslandManager::new(), BroadPhaseBvh::new(), NarrowPhase::new());
    let mut ccd = CCDSolver::new();
    let mut soft = SoftBodySet::new();
    let grav = rm::Vector::new(0.0, 0.0, -G);
    let tips: Vec<(usize, DVec3)> = contact_bones.iter().filter_map(|&b| sim_of[b].map(|l| (l, rig.bones[b].tail - rig.bones[b].head))).collect();
    // After a landing, a planted paw that is on the floor is held there by a ball joint to the floor
    // (static friction with no limit) until the script lifts it. Before the first landing friction
    // alone holds the paws: pinning them there stopped the take-off.
    let mut pins: Vec<Option<ImpulseJointHandle>> = vec![None; tips.len()];
    let planted_bone = |b: usize, t: f64| { let f = ((t.max(0.0) * fps).round() as usize).min(n - 1); c.contacts.iter().any(|k| rig.find(&k.bone) == Some(b) && k.start <= f && f <= k.end) };
    let mut airborne_since: Option<f64> = None; // set at a scripted take-off, cleared on touchdown
    let mut touchdown: Option<f64> = None;
    let mut air_flight: Option<usize> = None; let mut delay = 0.0;
    let mut offset = DVec3::ZERO; // where the body really landed versus the keys
    let tq_max = 0.5 * mass_tot * G * h; let mut tq_peak: f64 = 0.0;
    let mut helper_peak: f64 = 0.0; let mut helper_sum = 0.0; let mut helper_n = 0usize;
    let mut track_err: f64 = 0.0; let mut track_sum = 0.0; let mut track_n = 0usize;
    let mut apex: Vec<f64> = vec![f64::MIN; flights.len()];
    let mut touch_times: Vec<Option<f64>> = vec![None; flights.len()];
    let mut out_rot: Vec<Vec<DQuat>> = vec![]; let mut out_root: Vec<DVec3> = vec![];
    let pre = (0.5 * fps) as i64; // settle on the first pose before frame 0
    for fi in -pre..(n as i64) {
        for sub in 0..SUB {
            let t_real = if fi < 0 { 0.0 } else { (fi as f64 + sub as f64 / SUB as f64) / fps };
            // Script time. While airborne the keys wait at the scripted landing; after the real
            // touchdown they resume from there, so a late landing delays everything after it.
            let t = match air_flight { Some(k) => (t_real - delay).min(flights[k].t1), None => t_real - delay };
            let in_flight = flights.iter().position(|fl| t > fl.t0 && t <= fl.t1);
            if let Some(k) = in_flight { if airborne_since.is_none() && touch_times[k].is_none() { airborne_since = Some(t_real); air_flight = Some(k); } }
            if let Some(t_air) = airborne_since {
                let low = tips.iter().any(|&(l, seg)| { let rb = &bodies[links[l].handle]; (gv(rb.translation()) + gq(rb.rotation()) * seg).z < gz + links[l].radius + 0.01 });
                if t_real - t_air > 0.05 && low {
                    let k = air_flight.unwrap();
                    airborne_since = None; air_flight = None; touchdown = Some(t_real);
                    touch_times[k] = Some(t_real);
                    delay = t_real - flights[k].t1;
                    let rp = gv(bodies[links[r0].handle].translation());
                    let kp = samp_root(t);
                    offset = DVec3::new(rp.x - kp.x, rp.y - kp.y, 0.0);
                }
            }
            for (k, &(l, seg)) in tips.iter().enumerate() {
                let b = links[l].bone;
                let sp = planted_bone(b, t) || (touchdown.is_some() && airborne_since.is_none() && t >= flights.last().map_or(0.0, |f| f.t1));
                let rb = &bodies[links[l].handle];
                let tip = gv(rb.translation()) + gq(rb.rotation()) * seg;
                if sp && touchdown.is_some() && pins[k].is_none() && airborne_since.is_none() && tip.z < gz + links[l].radius + 0.01 {
                    let j = SphericalJointBuilder::new().local_anchor1(rv(tip - DVec3::new(0.0, 0.0, gz - 1.0))).local_anchor2(rv(seg)).contacts_enabled(false);
                    pins[k] = Some(ij.insert(gb, links[l].handle, j, true));
                } else if !sp { if let Some(hd) = pins[k].take() { ij.remove(hd, true); } }
            }
            let scripted_planted = planted[((t.max(0.0) * fps).round() as usize).min(n - 1)] || (touchdown.is_some() && airborne_since.is_none() && t >= flights.last().map_or(0.0, |f| f.t1));
            let helper_w = if fi < 0 { 1.0 } else if airborne_since.is_some() || !scripted_planted { 0.0 } else {
                match touchdown { Some(td) => ((t_real - td) / 0.12).clamp(0.0, 1.0), None => 1.0 } } * o.helper;
            // joints: velocity command from the pose error (implicit PD through the motor)
            for i in 0..links.len() {
                let Some(p) = links[i].parent else { continue };
                let (bc, bp) = (links[i].bone, links[p].bone);
                let qt = samp_w(t, bp).inverse() * samp_w(t, bc);
                let qt2 = samp_w(t + 1.0 / fps / SUB as f64, bp).inverse() * samp_w(t + 1.0 / fps / SUB as f64, bc);
                let (rp, rc) = (gq(bodies[links[p].handle].rotation()), gq(bodies[links[i].handle].rotation()));
                let qa = rp.inverse() * rc;
                let err = log(qt * qa.inverse()); // parent frame
                let ff = if fi < 0 { DVec3::ZERO } else { log(qt2 * qt.inverse()) * (fps * SUB as f64) };
                let cmd = ff + err * (links[i].kp / links[i].kd);
                if fi >= 0 && !links[i].loose { let e = err.length().to_degrees(); track_err = track_err.max(e); track_sum += e; track_n += 1; }
                let (mb, id) = mbj.get_mut(links[i].joint.unwrap()).unwrap();
                let jd = &mut mb.link_mut(id).unwrap().joint.data;
                jd.set_motor_velocity(JointAxis::AngX, cmd.x, links[i].kd);
                jd.set_motor_velocity(JointAxis::AngY, cmd.y, links[i].kd);
                jd.set_motor_velocity(JointAxis::AngZ, cmd.z, links[i].kd);
            }
            // root helper: a force at the whole-body centre of mass (so it adds no spin) and a
            // torque on the root bone, both capped, both off in flight
            let com = links.iter().map(|l| gv(bodies[l.handle].center_of_mass()) * l.mass).sum::<DVec3>() / mass_tot;
            let rb = &mut bodies[links[r0].handle];
            rb.reset_forces(false); rb.reset_torques(false);
            if helper_w > 0.0 {
                let (mut pt, vt, at) = target_root(t);
                pt += offset;
                let (x, v) = (gv(rb.translation()), gv(rb.linvel()));
                let w = std::f64::consts::TAU * 2.0;
                let mut force = (at + (pt - x) * w * w + (vt - v) * 2.0 * w) * mass_tot * helper_w;
                // After a landing the body stays where it landed: the helper only holds it up and
                // damps it; along the floor the planted legs and friction do the work.
                if touchdown.is_some() { let damp = -v * mass_tot * 2.0 * w * helper_w; force.x = damp.x; force.y = damp.y; }
                let force = force.clamp_length_max(HELPER_MAX_FORCE * mass_tot * G);
                let qt = samp_w(t, root); let qn = samp_w(t + 1.0 / fps, root);
                let wt = log(qn * qt.inverse()) * fps;
                let e = log(qt * gq(rb.rotation()).inverse()).clamp_length_max(0.6);
                let wt_err = (wt - gv(rb.angvel())).clamp_length_max(6.0);
                let wr = std::f64::consts::TAU * 1.5;
                let torque = ((e * wr * wr + wt_err * 2.0 * wr) * body_i * HELPER_TORQUE_SHARE * helper_w).clamp_length_max(tq_max);
                rb.add_force_at_point(rv(force), rv(com), true);
                rb.add_torque(rv(torque), true);
                if fi >= 0 { let s = force.length() / (mass_tot * G); helper_peak = helper_peak.max(s); helper_sum += s; helper_n += 1; tq_peak = tq_peak.max(torque.length()); }
            }
            pipeline.step(grav, &params, &mut islands, &mut broad, &mut narrow, &mut bodies, &mut colliders, &mut ij, &mut mbj, &mut soft, &mut ccd, &(), &());
            if let Some(k) = air_flight { if airborne_since.is_some() { apex[k] = apex[k].max(gv(bodies[links[r0].handle].translation()).z); } }
        }
        if fi >= 0 {
            out_rot.push(links.iter().map(|l| gq(bodies[l.handle].rotation())).collect());
            out_root.push(gv(bodies[links[r0].handle].translation()));
        }
    }
    // --- back to frames ------------------------------------------------------------------------
    let mut frames = Vec::with_capacity(n);
    for f in 0..n {
        let mut wd = vec![DQuat::IDENTITY; s.driven.len()];
        let mut wb = vec![DQuat::IDENTITY; rig.bones.len()];
        for b in 0..rig.bones.len() {
            wb[b] = match sim_of[b] {
                Some(l) => out_rot[f][l],
                None => match rig.bones[b].parent {
                    // not simulated: keep the keyed rotation relative to its parent
                    Some(p) if below.contains(&b) => (wb[p] * tw(f, p).inverse() * tw(f, b)).normalize(),
                    _ => tw(f, b),
                },
            };
            if let Some(d) = s.of_bone[b] { wd[d] = wb[b]; }
        }
        let root_off = out_root[f] - rest_root;
        let (w, heads) = s.fk(&wd, root_off);
        let src = &c.frames[f];
        frames.push(Frame { w, heads, root_off, ik: src.ik.clone(), legs: src.legs.clone() });
    }
    // --- summary -------------------------------------------------------------------------------
    let mut parts = vec![format!("{} bodies {:.0}kg", links.len(), mass_tot)];
    for (k, fl) in flights.iter().enumerate() {
        let land = match touch_times[k] { Some(t) => format!("lands {:.2}s (keys {:.2}s)", t, fl.t1), None => "no touchdown".into() };
        let ap = if apex[k] > f64::MIN { apex[k] - fl.p0.z } else { 0.0 };
        parts.push(format!("flight {:.2}s..: rise {:.2}m above take-off (keys {:.2}m), {land}", fl.t0, ap.max(0.0), fl.keyed_apex.max(0.0)));
    }
    if flights.is_empty() { parts.push("no flight".into()); }
    let land_off = offset.length();
    if touchdown.is_some() { parts.push(format!("landed {:.2}m from keyed spot", land_off)); }
    parts.push(format!("helper force peak {:.2} mean {:.2} x weight, torque peak {:.0}% of cap", helper_peak, if helper_n > 0 { helper_sum / helper_n as f64 } else { 0.0 }, 100.0 * tq_peak / tq_max));
    parts.push(format!("pose error mean {:.1} max {:.1}deg", if track_n > 0 { track_sum / track_n as f64 } else { 0.0 }, track_err));
    Ok(Outcome { frames, summary: parts.join(", ") })
}

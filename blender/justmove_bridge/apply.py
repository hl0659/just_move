# SPDX-License-Identifier: GPL-3.0-or-later
"""clip.apply: write a jm.clip/1 onto a real rig.

Plain rigs (deform bones are free): the clip's rot/loc go straight onto the
pose bones, exactly as CONTRACT.md section 5 says. No math.

Control rigs (Rigify and friends): the clip is written for the deform
skeleton, but keys must land on the animator's controls. Here the bridge does
the one piece of math the contract did not foresee: it evaluates the contract's
own formula to get each deform bone's armature-space pose, then runs a closed
loop per frame: set control, let Blender evaluate the rig, measure the deform
side, correct. It needs to know only which control drives which bone, not how
the rig is wired. Whatever error is left is reported per bone.
"""
import math
import time
import bpy
from mathutils import Matrix, Quaternion, Vector

from . import rig as rigmod
from . import snapshot

ROT_TOL = math.radians(0.02)
POS_TOL = 2e-5
MAX_ITERS = 8


# ------------------------------------------------------------- rigify ------
RIGIFY_LIMBS = {
    # end bone stem: (upper, lower, end, ik control, ik base control, toe ik control)
    "foot": ("thigh", "shin", "foot", "foot_ik", "thigh_ik", "toe_ik"),
    "hand": ("upper_arm", "forearm", "hand", "hand_ik", "upper_arm_ik", None),
}


def rigify_limb_of(bone):
    """('foot'|'hand', side) when `bone` is the DEF end bone of a Rigify limb"""
    for stem in RIGIFY_LIMBS:
        for side in ("L", "R"):
            if bone == f"DEF-{stem}.{side}":
                return stem, side
    return None


def rigify_controls(arm, bones, ik_limbs=()):
    """Naming-convention lookup for generated Rigify rigs.
    Returns ({deform bone: {"control", "measure", "pos_control"}}, props, notes)."""
    pb = arm.pose.bones
    table, props, notes = {}, [], []
    spine = sorted(b.name for b in pb if b.name.startswith("DEF-spine"))
    for b in bones:
        if not b.startswith("DEF-"):
            continue
        base = b[4:]
        org = "ORG-" + base
        measure = org if org in pb else b
        stem, _, side = base.rpartition(".")
        if side not in ("L", "R"):
            stem, side = base, ""
        suffix = ("." + side) if side else ""
        is_spine = base.startswith("spine")
        if is_spine:
            measure = b
            cands = [base.replace("spine", "spine_fk", 1)]
            if spine and b == spine[-1]:
                cands.insert(0, "head")
            cands += ["neck" if (len(spine) >= 3 and b == spine[-3]) else ""]
        else:
            cands = [stem + "_fk" + suffix, base, stem + "_master" + suffix]
        ctrl = next((c for c in cands if c and c in pb), None)
        if ctrl is None:
            # deform bone with no control of its own (e.g. the second neck segment,
            # twist segments): it follows the rig; measured and reported, not driven
            table[b] = {"control": None, "measure": measure}
            continue
        e = {"control": ctrl, "measure": measure}
        if is_spine and "_fk" in ctrl:
            # Rigify's spine controls overlap (each moves several bones), so these
            # are solved together as one block
            e["block"] = "spine"
            tw = "tweak_" + base
            if tw in pb:
                # the FK controls cannot twist neighbouring spine bones against each
                # other; the tweak control can, so it joins the solve
                e["dofs"] = [(ctrl, 'r'), (tw, 'r')]
        if base == "spine" and "torso" in pb:
            e["pos_control"] = "torso"
        table[b] = e
    # Neck: Rigify's neck is a bendy chain between the neck and head controls, so
    # the base of the head drifts centimetres from where a rigid chain puts it.
    # Solve neck segments and head together, tweak controls included, and match
    # joint positions as well as rotations.
    head_b = spine[-1] if spine else None
    neck_bs = [x for x in spine[:-1] if not (table.get(x) or {}).get("block") and
               ("spine_fk" + x[len("DEF-spine"):]) not in pb]
    if head_b in table and "head" in pb and "neck" in pb and neck_bs and any(x in table for x in neck_bs + [head_b]):
        dofs = [("neck", 'r')]
        for x in neck_bs + [head_b]:
            tw = "tweak_" + x[4:]
            if tw in pb:
                dofs += [(tw, 'r')] + ([(tw, 't')] if x != neck_bs[0] else [])
        dofs.append(("head", 'r'))
        for i, x in enumerate(neck_bs + [head_b]):
            ctrl = "head" if x == head_b else ("neck" if i == 0 else "tweak_" + x[4:])
            if ctrl not in pb:
                ctrl = "neck"
            table[x] = {"control": ctrl, "measure": x, "block": "neck", "dofs": dofs, "match_pos": i > 0,
                        "passive_target": x not in bones}
        notes.append("Rigify neck and head solved together with the neck tweak controls so the head base lands where the clip puts it")
    ik_parents = set()
    used_ik = []
    for stem, side in ik_limbs:
        up, low, end, ikc, ikbase, toeik = RIGIFY_LIMBS[stem]
        names = [f"DEF-{x}.{side}" for x in (up, low, end)]
        ctrl, base, parent = f"{ikc}.{side}", f"{ikbase}.{side}", f"{up}_parent.{side}"
        if not all(n in table for n in names) or ctrl not in pb or base not in pb or parent not in pb:
            notes.append(f"IK asked for {stem}.{side} but the clip or rig lacks the needed bones; FK used")
            continue
        # the IK control itself is placed exactly from the target; the solver
        # only has to find the knee/elbow swivel on the base control
        dofs = [(base, 'r')]
        for n in names:
            table[n] = {"control": base, "measure": table[n]["measure"], "block": f"ik_{stem}.{side}",
                        "dofs": dofs}
        table[names[2]].update(match_pos=True, seed_control=ctrl)
        toe = f"DEF-toe.{side}"
        if toeik and toe in table and f"{toeik}.{side}" in pb:
            table[toe] = dict(table[toe], control=f"{toeik}.{side}")
        ik_parents.add(parent)
        used_ik.append(f"{stem}.{side}")
    n_fk = 0
    for p in pb:
        if "IK_FK" in p.keys():
            val = 0.0 if p.name in ik_parents else 1.0
            n_fk += val == 1.0
            props.append({"bone": p.name, "prop": "IK_FK", "value": val})
    if props:
        notes.append(f"Rigify IK/FK switches keyed on the first frame: IK controls keyed for {used_ik or 'no limbs'}, "
                     f"FK controls for the other {n_fk} limbs")
    return table, props, notes


def resolve_controls(arm, bones, overrides=None, ik_limbs=()):
    table, props, notes = {}, [], []
    if "rig_id" in arm.data:
        table, props, notes = rigify_controls(arm, bones, ik_limbs)
    for k, v in (overrides or {}).items():
        if isinstance(v, str):
            v = {"control": v}
        table[k] = dict({"measure": k}, **v)
    unresolved = []
    out = {}
    for b in bones:
        if b in table:
            out[b] = table[b]
        else:
            out[b] = {"control": b, "measure": b}
            pbone = arm.pose.bones[b]
            if any(not c.mute for c in pbone.constraints):
                unresolved.append(b)
    for b, e in table.items():
        if b not in out and e.get("block") and e.get("passive_target"):
            out[b] = e     # untracked bone that takes part in a block solve
    return out, props, notes, unresolved


# ------------------------------------------------------------- helpers -----
def _quat(v):
    q = Quaternion(v)
    q.normalize()
    return q


def _reset_pose(arm):
    """Contract: bones without a track stay at identity. Whatever pose or old
    animation the file had is in the snapshot; here every bone goes to rest."""
    moved = 0
    for pb in arm.pose.bones:
        if (pb.location.length > 1e-7 or abs(pb.rotation_quaternion.w - 1) > 1e-7 and pb.rotation_mode == 'QUATERNION'
                or (pb.rotation_mode not in ('QUATERNION', 'AXIS_ANGLE') and Vector(pb.rotation_euler).length > 1e-7)
                or (pb.scale - Vector((1, 1, 1))).length > 1e-7):
            moved += 1
        pb.location = (0, 0, 0)
        pb.rotation_quaternion = (1, 0, 0, 0)
        pb.rotation_euler = (0, 0, 0)
        pb.rotation_axis_angle = (0, 0, 1, 0)
        pb.scale = (1, 1, 1)
    return moved


def _new_action(arm, name, replace):
    if replace:
        old = bpy.data.actions.get(name)
        if old is not None:
            # snapshots hold their own copies, so the old one can go
            bpy.data.actions.remove(old)
    act = bpy.data.actions.new(name)
    act["jm_created"] = True
    if arm.animation_data is None:
        arm.animation_data_create()
    arm.animation_data.action = act
    return act


def _finish_scene(clip, f0, n):
    sc = bpy.context.scene
    fps = float(clip.get("fps", 30))
    sc.render.fps = max(1, int(round(fps)))
    sc.render.fps_base = sc.render.fps / fps
    sc.frame_start = f0
    sc.frame_end = f0 + n - 1
    for mk in clip.get("markers") or []:
        nm = "JM:" + str(mk.get("name", ""))
        old = sc.timeline_markers.get(nm)
        if old:
            sc.timeline_markers.remove(old)
        sc.timeline_markers.new(nm, frame=f0 + int(mk["frame"]))
    sc.frame_set(f0)


def _verify(arm, clip, f0, unit=1.0):
    """Read back the heads the core predicted. Returns (max_err_m, worst, n). Points are in
    scene units; `unit` (metres per unit, from the clip) turns the error into metres."""
    ver = clip.get("verify") or {}
    frames = ver.get("frames") or []
    heads = ver.get("heads") or {}
    if not frames or not heads:
        return None, None, 0
    sc = bpy.context.scene
    mw = rigmod.frame_matrix(arm)
    worst = {"bone": None, "frame": None, "error_m": 0.0}
    count = 0
    for i, f in enumerate(frames):
        sc.frame_set(f0 + int(f))
        for b, pts in heads.items():
            pb = arm.pose.bones.get(b)
            if pb is None or i >= len(pts):
                continue
            d = ((mw @ pb.head) - Vector(pts[i])).length * unit
            count += 1
            if d >= worst["error_m"]:
                worst = {"bone": b, "frame": f0 + int(f), "error_m": round(d, 6)}
    sc.frame_set(f0)
    return worst["error_m"], worst, count


# ---------------------------------------------------------- direct path ----
def _apply_direct(arm, tracks, n, f0, scale):
    nkeys = 0
    changed_modes = []
    for t in tracks:
        pb = arm.pose.bones[t["bone"]]
        if pb.rotation_mode != 'QUATERNION':
            changed_modes.append(pb.name)
            pb.rotation_mode = 'QUATERNION'
        rot, loc = t.get("rot"), t.get("loc")
        for i in range(n):
            if rot:
                pb.rotation_quaternion = rot[min(i, len(rot) - 1)]
                pb.keyframe_insert("rotation_quaternion", frame=f0 + i)
                nkeys += 1
            if loc:
                l = loc[min(i, len(loc) - 1)]
                pb.location = (l[0] / scale, l[1] / scale, l[2] / scale)
                pb.keyframe_insert("location", frame=f0 + i)
                nkeys += 1
    return nkeys, changed_modes


# --------------------------------------------------------- control path ----
def _fk_targets(arm, tracks, i, scale, order, parents, tmap):
    """Armature-space pose matrices of the described skeleton at clip frame i,
    from the contract formula M = Mp * inv(Rp) * R * T(loc) * Rot(rot)."""
    pose = {}
    for b in order:
        bone = arm.data.bones[b]
        t = tmap.get(b)
        basis = Matrix.Identity(4)
        if t is not None:
            if t.get("rot"):
                basis = _quat(t["rot"][min(i, len(t["rot"]) - 1)]).to_matrix().to_4x4()
            if t.get("loc"):
                l = t["loc"][min(i, len(t["loc"]) - 1)]
                basis = Matrix.Translation((l[0] / scale, l[1] / scale, l[2] / scale)) @ basis
        p = parents[b]
        if p is None:
            pose[b] = bone.matrix_local @ basis
        else:
            pb = arm.data.bones[p]
            pose[b] = pose[p] @ pb.matrix_local.inverted() @ bone.matrix_local @ basis
    return pose


def _key_value(pb, store):
    m = pb.rotation_mode
    if m == 'QUATERNION':
        q = pb.rotation_quaternion.copy()
        prev = store.get("prev")
        if prev is not None and prev.dot(q) < 0:
            q.negate()
        store["prev"] = q
        return "rotation_quaternion", tuple(q)
    if m == 'AXIS_ANGLE':
        return "rotation_axis_angle", tuple(pb.rotation_axis_angle)
    e = pb.rotation_euler.copy()
    prev = store.get("prev")
    if prev is not None:
        e.make_compatible(prev)
    store["prev"] = e
    return "rotation_euler", tuple(e)


def _rotvec(q):
    """rotation vector (axis * angle, radians) of a quaternion, shortest way"""
    if q.w < 0:
        q = -q
    ang = 2 * math.acos(max(-1.0, min(1.0, q.w)))
    v = Vector((q.x, q.y, q.z))
    if v.length < 1e-12:
        return Vector((0, 0, 0))
    return v.normalized() * ang


def _solve_block(arm, view_layer, bones, table, pose, pos_bones, cache):
    import os
    """Solve a group of bones whose controls overlap. Black box: probe how each
    control degree of freedom moves the measured bones (finite differences),
    then damped least squares. The probe is reused across frames and redone
    only when progress stalls."""
    import numpy as np
    pbs = arm.pose.bones
    dofs = []      # (control name, kind 'r'|'t', axis)
    seen = set()

    def add(c, kind):
        if (c, kind) not in seen:
            seen.add((c, kind))
            dofs.extend((c, kind, k) for k in range(3))
    match_pos = set()
    for b in bones:
        e = table[b]
        if e.get("dofs"):
            for c, kind in e["dofs"]:
                add(c, kind)
        else:
            add(e["control"], 'r')
        if b in pos_bones:
            add(e.get("pos_control", e["control"]), 't')
        if b in pos_bones or e.get("match_pos"):
            match_pos.add(b)
    pos_bones = match_pos
    key = tuple(bones)
    updates = 0

    def errors():
        out = []
        for b in bones:
            meas = pbs[table[b]["measure"]]
            out += list(_rotvec(pose[b].to_quaternion() @ meas.matrix.to_quaternion().inverted()))
            if b in pos_bones:
                out += list((pose[b].translation - meas.matrix.translation) * 10.0)  # weight: 0.1 m ~ 1 rad
        return np.array(out)

    def state():
        out = []
        for b in bones:
            meas = pbs[table[b]["measure"]]
            out.append((meas.matrix.to_quaternion(), meas.matrix.translation.copy()))
        return out

    def nudge(dof, amount):
        # increments live in the control's own basis, so they do not depend on
        # the evaluated state of parent controls
        c, kind, k = dof
        pb = pbs[c]
        l, q, sc = pb.matrix_basis.decompose()
        ax = Vector((0, 0, 0)); ax[k] = 1.0
        if kind == 'r':
            q = q @ Quaternion(ax, amount)
        else:
            l = l + ax * amount
        pb.matrix_basis = Matrix.LocRotScale(l, q, sc)

    def probe():
        nonlocal updates
        view_layer.update(); updates += 1
        base = state()
        ctrl_names = {d[0] for d in dofs}
        saved = {c: pbs[c].matrix_basis.copy() for c in ctrl_names}
        cols = []
        for d in dofs:
            eps = 0.05 if d[1] == 'r' else 0.02
            nudge(d, eps)
            view_layer.update(); updates += 1
            col = []
            for bi, b in enumerate(bones):
                meas = pbs[table[b]["measure"]]
                col += list(_rotvec(meas.matrix.to_quaternion() @ base[bi][0].inverted()) / eps)
                if b in pos_bones:
                    col += list((meas.matrix.translation - base[bi][1]) * 10.0 / eps)
            cols.append(col)
            pbs[d[0]].matrix_basis = saved[d[0]]
        view_layer.update(); updates += 1
        Jm = np.array(cols).T
        if os.environ.get("JM_DEBUG_BLOCK"):
            print("PROBE", bones, [d for d in dofs if d[2] == 0], "sv", np.linalg.svd(Jm, compute_uv=False).round(3).tolist(), flush=True)
            if len(bones) == 4:
                np.set_printoptions(linewidth=250, precision=2, suppress=True); print(Jm, flush=True)
        return Jm

    # IK-style blocks: put the IK control where the end bone should be (exact,
    # from the rest offset between control and bone), then only the swivel is left
    seeded = False
    for b in bones:
        e = table[b]
        if e.get("seed_control"):
            if not seeded:
                view_layer.update(); updates += 1
            ctrl = pbs[e["seed_control"]]
            meas_rest = arm.data.bones[e["measure"]].matrix_local
            ctrl.matrix = pose[b] @ meas_rest.inverted() @ ctrl.bone.matrix_local
            seeded = True
    J = None if seeded else cache.get(key)   # IK is too nonlinear to reuse an old probe
    if J is None:
        J = cache[key] = probe()
    view_layer.update(); updates += 1
    e = errors()
    last = float(np.abs(e).max())
    import os
    dbg = os.environ.get("JM_DEBUG_BLOCK")
    fresh = seeded          # is J a probe of the current state?
    probes = 0
    it = 0
    while last > ROT_TOL * 2 and it < 14:
        it += 1
        if dbg:
            print("BLOCK", bones[0], "it", it, "err", round(last, 4), flush=True)
        saved = {c: pbs[c].matrix_basis.copy() for c in {d[0] for d in dofs}}
        lam = 1e-4
        dx = np.linalg.solve(J.T @ J + lam * np.eye(J.shape[1]), J.T @ e)
        big = float(np.abs(dx).max())
        if big > 0.6:
            dx *= 0.6 / big
        def take(step):
            for c, mb in saved.items():
                pbs[c].matrix_basis = mb
            by_ctrl = {}
            for d, v in zip(dofs, step):
                by_ctrl.setdefault(d[0], []).append((d, float(v)))
            for c, items in by_ctrl.items():
                pb = pbs[c]
                l, q, sc = pb.matrix_basis.decompose()
                w = Vector((0, 0, 0)); tr = Vector((0, 0, 0))
                for (cn, kind, k), v in items:
                    if kind == 'r':
                        w[k] = v
                    else:
                        tr[k] = v
                if w.length > 1e-12:
                    q = q @ Quaternion(w.normalized(), w.length)
                pb.matrix_basis = Matrix.LocRotScale(l + tr, q, sc)
        take(dx)
        view_layer.update(); updates += 1
        e2 = errors()
        now = float(np.abs(e2).max())
        halvings = 0
        while now >= last and fresh and halvings < 4:   # backtrack along a trusted direction
            halvings += 1
            dx = dx * 0.5
            take(dx)
            view_layer.update(); updates += 1
            e2 = errors()
            now = float(np.abs(e2).max())
        if now > last * 0.7:
            if fresh:
                if now >= last:          # a fresh probe could not improve: keep the better state and stop
                    for c, mb in saved.items():
                        pbs[c].matrix_basis = mb
                    view_layer.update(); updates += 1
                    break
                if now > last * 0.98:
                    last = now
                    break
            elif probes < 3:
                if now >= last:
                    for c, mb in saved.items():
                        pbs[c].matrix_basis = mb
                    now = last
                J = cache[key] = probe()
                probes += 1
                fresh = True
                e = errors()
                last = float(np.abs(e).max())
                continue
        e = e2
        last = now
        fresh = False
    return it, updates


def _apply_controls(arm, tracks, n, f0, scale, table, props, notes, act_name, replace, unit=1.0):
    arm.animation_data.action = None
    _reset_pose(arm)
    view_layer = bpy.context.view_layer
    desc = rigmod.described_bones(arm)
    names = {b.name for b in desc}
    parents = {}
    for b in desc:
        p = rigmod.described_parent(arm, b, names)
        parents[b.name] = p.name if p else None
    tmap = {t["bone"]: t for t in tracks}
    extra = [b for b in table if b not in tmap]          # untracked bones that join a block solve
    solve = [t["bone"] for t in tracks] + extra
    # hierarchy order over the described skeleton, limited to ancestors of tracked bones
    needed = set()
    for b in solve:
        x = b
        while x is not None and x not in needed:
            needed.add(x)
            x = parents.get(x)
    order, placed = [], set()

    def _place(x):
        if x in placed:
            return
        if parents[x] is not None:
            _place(parents[x])
        placed.add(x)
        order.append(x)
    for b in arm.data.bones:
        if b.name in needed:
            _place(b.name)
    depth = {}
    for b in order:
        p = parents[b]
        while p is not None and p not in tmap:
            p = parents[p]
        depth[b] = 0 if p is None else depth[p] + 1
    blocks = {}
    for b in [x for x in order if x in table]:
        blk = table[b].get("block")
        if blk:
            blocks.setdefault(blk, []).append(b)
    in_block = {b for bs in blocks.values() for b in bs}
    levels = {}
    for t in tracks:
        b = t["bone"]
        if b in in_block or table[b]["control"] is None:
            continue
        levels.setdefault(depth[b], []).append(b)
    plan = []
    for k in sorted(set(levels) | {min(depth[b] for b in bs) for bs in blocks.values()}):
        for bs in blocks.values():
            if min(depth[b] for b in bs) == k:
                plan.append(("block", bs))
        if k in levels:
            plan.append(("level", levels[k]))

    muted = []
    for m in rigmod.bound_meshes(arm):
        for mod in m.modifiers:
            if mod.type == 'ARMATURE' and mod.show_viewport:
                mod.show_viewport = False
                muted.append(mod)
    prop_done = []
    for p in props:
        pb = arm.pose.bones.get(p["bone"])
        if pb is None or p["prop"] not in pb.keys():
            notes.append(f"prop {p['bone']}[{p['prop']}] not found, skipped")
            continue
        old = pb[p["prop"]]
        pb[p["prop"]] = type(old)(p["value"])
        prop_done.append(p)
    arm.update_tag()

    # a deform bone whose position must be driven: has loc, or has no tracked ancestor
    pos_bones = {b for b in tmap if tmap[b].get("loc") or depth[b] == 0}
    controls = []
    loc_controls = set()
    for t in [{"bone": b} for b in solve]:
        e = table[t["bone"]]
        if e["control"] is None:
            continue
        for c, kind in e.get("dofs") or []:
            if c not in controls:
                controls.append(c)
            if kind == 't':
                loc_controls.add(c)
        if e.get("seed_control"):
            if e["seed_control"] not in controls:
                controls.append(e["seed_control"])
            loc_controls.add(e["seed_control"])
        if e["control"] not in controls:
            controls.append(e["control"])
        if t["bone"] in pos_bones:
            pc = e.get("pos_control", e["control"])
            if pc not in controls:
                controls.append(pc)
            loc_controls.add(pc)
    samples = {c: {"rot": [], "loc": [], "path": None} for c in controls}
    stores = {c: {} for c in controls}
    err_rot = {b: 0.0 for b in solve}
    err_rot_f = {b: None for b in solve}
    err_pos = {b: 0.0 for b in solve if b in pos_bones or table[b].get("match_pos")}
    err_head = {b: 0.0 for b in solve}
    iters_used = 0
    updates = 0
    jac_cache = {}

    for i in range(n):
        pose = _fk_targets(arm, tracks, i, scale, order, parents, tmap)
        for kind, lvl in plan:
            if kind == "block":
                used, upd = _solve_block(arm, view_layer, lvl, table, pose, pos_bones, jac_cache)
                iters_used = max(iters_used, used)
                updates += upd
                continue
            for it in range(MAX_ITERS):
                view_layer.update()
                updates += 1
                moved = False
                for b in lvl:
                    e = table[b]
                    meas = arm.pose.bones[e["measure"]]
                    tq = pose[b].to_quaternion()
                    if b in pos_bones:
                        pctrl = arm.pose.bones[e.get("pos_control", e["control"])]
                        dp = pose[b].translation - meas.matrix.translation
                        if dp.length > POS_TOL:
                            cm = pctrl.matrix.copy()
                            cm.translation = cm.translation + dp
                            pctrl.matrix = cm
                            moved = True
                            if pctrl.name != e["control"]:
                                continue  # re-evaluate before rotating a different control
                    dq = tq @ meas.matrix.to_quaternion().inverted()
                    ang = dq.angle
                    if ang > math.pi:
                        ang = 2 * math.pi - ang
                    if ang > ROT_TOL:
                        ctrl = arm.pose.bones[e["control"]]
                        cl, cq, cs = ctrl.matrix.decompose()
                        ctrl.matrix = Matrix.LocRotScale(cl, dq @ cq, cs)
                        moved = True
                if not moved:
                    break
                iters_used = max(iters_used, it + 1)
        view_layer.update()
        updates += 1
        for b in solve:
            meas = arm.pose.bones[table[b]["measure"]]
            dq = pose[b].to_quaternion() @ meas.matrix.to_quaternion().inverted()
            a = dq.angle
            if a > math.pi:
                a = 2 * math.pi - a
            a = math.degrees(a)
            if a > err_rot[b]:
                err_rot[b], err_rot_f[b] = a, f0 + i
            d = (pose[b].translation - meas.matrix.translation).length * scale * unit
            err_head[b] = max(err_head[b], d)
            if b in err_pos:
                err_pos[b] = max(err_pos[b], d)
        for c in controls:
            pb = arm.pose.bones[c]
            path, val = _key_value(pb, stores[c])
            samples[c]["path"] = path
            samples[c]["rot"].append(val)
            samples[c]["loc"].append(tuple(pb.location))

    _new_action(arm, act_name, replace)
    nkeys = 0
    for p in prop_done:
        arm.pose.bones[p["bone"]].keyframe_insert(f'["{p["prop"]}"]', frame=f0)
        nkeys += 1
    for c in controls:
        pb = arm.pose.bones[c]
        s = samples[c]
        for i in range(n):
            setattr(pb, s["path"], s["rot"][i])
            pb.keyframe_insert(s["path"], frame=f0 + i)
            nkeys += 1
            if c in loc_controls:
                pb.location = s["loc"][i]
                pb.keyframe_insert("location", frame=f0 + i)
                nkeys += 1
    for mod in muted:
        mod.show_viewport = True
    follow = {}
    ik_report = {}
    for b in solve:
        e = {"control": table[b]["control"] or "(none, passive)", "rot_err_deg_max": round(err_rot[b], 3),
             "head_err_m_max": round(err_head[b], 5)}
        if b in err_pos:
            e["pos_err_m_max"] = round(err_pos[b], 5)
        blk = str(table[b].get("block", ""))
        if blk.startswith("ik_"):
            # an IK limb has one free parameter (the swivel); bone twist is the rig's
            # own. Judge it by where the joints are and by the end bone's rotation.
            ik_report.setdefault(blk[3:], {})[b] = e
            ok = err_head[b] <= 0.01 and (not table[b].get("match_pos") or err_rot[b] <= 1.0)
            if not ok:
                e["frame"] = err_rot_f[b]
                follow[b] = e
        elif err_rot[b] > 1.0 or err_pos.get(b, 0) > 0.002 or err_head[b] > 0.005:
            e["frame"] = err_rot_f[b]
            follow[b] = e
    worst_b = max(err_rot, key=lambda k: err_rot[k])
    return nkeys, {
        "controls_keyed": len(controls),
        "control_follow_worst": {"bone": worst_b, "control": table[worst_b]["control"],
                                 "deg": round(err_rot[worst_b], 3), "frame": err_rot_f[worst_b]},
        "control_follow_over_tolerance": follow,
        "control_follow_tolerance": {"rot_deg": 1.0, "pos_m": 0.002, "any_joint_position_m": 0.005,
                                     "ik_limbs": "joint position 0.01 m, end bone rotation 1 deg"},
        "ik_limbs": ik_report,
        "solver": {"max_iters_used": iters_used, "max_iters": MAX_ITERS, "depsgraph_updates": updates},
        "props_set": prop_done,
    }


# ----------------------------------------------------------------- entry ---
def apply_clip(arm, clip, action=None, start_frame=None, replace=True, controls=None,
               take_snapshot=True, ik="none"):
    t0 = time.time()
    if clip.get("format") != "jm.clip/1":
        raise ValueError(f"expected format jm.clip/1, got {clip.get('format')!r}")
    tracks = [t for t in clip.get("tracks") or [] if t.get("rot") or t.get("loc")]
    if not tracks:
        raise ValueError("clip has no tracks with rot or loc")
    missing = [t["bone"] for t in tracks if t["bone"] not in arm.pose.bones]
    if missing:
        raise ValueError(f"clip bones not on armature {arm.name!r}: {missing[:8]}"
                         f"{' ...' if len(missing) > 8 else ''}")
    n = int(clip.get("frame_count") or 0)
    longest = max(len(t.get("rot") or t.get("loc")) for t in tracks)
    warnings = []
    if n <= 0:
        n = longest
    for t in tracks:
        for k in ("rot", "loc"):
            if t.get(k) and len(t[k]) != n:
                warnings.append(f"track {t['bone']} {k} has {len(t[k])} samples, clip says {n}; last sample held")
    sc = bpy.context.scene
    f0 = int(start_frame) if start_frame is not None else int(sc.frame_start)
    act_name = action or ("JM_" + str(clip.get("name", "clip")))
    scale, nonuniform = rigmod.uniform_scale(arm)
    if nonuniform:
        warnings.append("armature object has non-uniform scale; loc tracks may be off")
    # metres per scene unit as the core used it (clip v1.3); older clips are metre rigs
    unit = float(clip.get("unit_m") or 1.0)

    names = [t["bone"] for t in tracks]
    # which limbs get IK controls (Rigify only, experimental, see SHORTCUTS.md B4):
    # "none" (default, FK controls), "auto" = limbs the clip marks as in contact,
    # "legs", "arms", "all". A limb whose IK controls cannot follow goes back to FK.
    ik_limbs = []
    if "rig_id" in arm.data and ik != "none":
        contact_bones = {c.get("bone") for c in clip.get("contacts") or []}
        for b in names:
            limb = rigify_limb_of(b)
            if limb is None:
                continue
            if (ik == "all" or (ik == "legs" and limb[0] == "foot") or (ik == "arms" and limb[0] == "hand")
                    or (ik == "auto" and b in contact_bones)):
                ik_limbs.append(limb)
    table, props, notes, unresolved = resolve_controls(arm, names, controls, ik_limbs)
    if unresolved:
        warnings.append(f"{len(unresolved)} constrained bones have no known control and were keyed "
                        f"directly; constraints may override the keys: {unresolved[:6]}")
    via_controls = any(e["control"] != b or e["measure"] != b for b, e in table.items())
    passive = [b for b, e in table.items() if e["control"] is None]
    if passive:
        notes.append(f"{len(passive)} tracked bones have no control on this rig and follow it passively: {passive[:6]}")

    snap = snapshot.take(arm, label=f"before {act_name}") if take_snapshot else None
    extra = {}
    if arm.animation_data is None:
        arm.animation_data_create()
    arm.animation_data.action = None
    was_posed = _reset_pose(arm)
    if was_posed:
        notes.append(f"{was_posed} bones were posed or animated before; all bones were reset to rest first "
                     f"(the previous state is in the snapshot)")
    if via_controls:
        nkeys, extra = _apply_controls(arm, tracks, n, f0, scale, table, props, notes, act_name, replace, unit)
        # an IK limb that could not follow is redone with FK controls, and said so
        bad_ik = sorted({table[b]["block"][3:] for b in extra["control_follow_over_tolerance"]
                         if str(table[b].get("block", "")).startswith("ik_")})
        if bad_ik:
            keep = [l for l in ik_limbs if f"{l[0]}.{l[1]}" not in bad_ik]
            worst_ik = {b: e for b, e in extra["control_follow_over_tolerance"].items()
                        if str(table[b].get("block", "")).startswith("ik_")}
            table, props, notes2, unresolved = resolve_controls(arm, names, controls, keep)
            notes[:] = [x for x in notes if not x.startswith("Rigify IK/FK")] + notes2
            notes.append(f"IK controls could not follow the clip on {bad_ik} (worst {worst_ik}); "
                         f"those limbs were redone with FK controls")
            nkeys, extra = _apply_controls(arm, tracks, n, f0, scale, table, props, notes, act_name, True, unit)
        mode = "controls (closed loop)"
    else:
        _new_action(arm, act_name, replace)
        nkeys, changed = _apply_direct(arm, tracks, n, f0, scale)
        if changed:
            notes.append(f"{len(changed)} bones switched to quaternion rotation mode")
        mode = "direct"
    _finish_scene(clip, f0, n)
    vmax, vworst, vcount = _verify(arm, clip, f0, unit)
    if vcount == 0:
        warnings.append("clip had no verify block; nothing was checked against the core's prediction")
    result = {
        "action": arm.animation_data.action.name,
        "frames": [f0, f0 + n - 1],
        "verify_max_error_m": vmax,
        # extras beyond the contract
        "verify_worst": vworst,
        "verify_points": vcount,
        "unit_m": unit,
        "mode": mode,
        "rig_family": rigmod.family(arm),
        "tracks": len(tracks),
        "keys_written": nkeys,
        "snapshot": snap["snapshot"] if snap else None,
        "notes": notes,
        "warnings": warnings,
        "seconds": round(time.time() - t0, 2),
    }
    result.update(extra)
    return result


def readback(arm, frames=None, bones=None):
    """pose.readback: head positions as Blender evaluates them (constraints on)."""
    sc = bpy.context.scene
    if not frames:
        frames = [sc.frame_current]
    if not bones:
        bones = [b.name for b in rigmod.described_bones(arm)]
    missing = [b for b in bones if b not in arm.pose.bones]
    if missing:
        raise ValueError(f"bones not on armature: {missing[:8]}")
    cur = sc.frame_current
    mw = rigmod.frame_matrix(arm)
    heads = {b: [] for b in bones}
    tails = {b: [] for b in bones}
    for f in frames:
        sc.frame_set(int(f))
        for b in bones:
            pb = arm.pose.bones[b]
            heads[b].append([round(x, 6) for x in (mw @ pb.head)])
            tails[b].append([round(x, 6) for x in (mw @ pb.tail)])
    sc.frame_set(cur)
    return {"heads": heads, "tails": tails, "frames": [int(f) for f in frames]}

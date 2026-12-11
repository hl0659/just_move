# SPDX-License-Identifier: GPL-3.0-or-later
"""mesh.measure: contact and penetration numbers taken from the real, deformed
mesh (not from bone positions). Bridge extension, not in CONTRACT.md v1.

The bridge only measures. Which bones form a "foot" or a "hand" comes from the
caller (the core's rig profile)."""
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from . import rig as rigmod


def _weights(mesh_ob, bone_sets):
    """per group: boolean mask of vertices mostly weighted to that group's bones"""
    n = len(mesh_ob.data.vertices)
    idx_to_name = {g.index: g.name for g in mesh_ob.vertex_groups}
    sums = {k: np.zeros(n, dtype=np.float32) for k in bone_sets}
    total = np.zeros(n, dtype=np.float32)
    lookup = {}
    for k, bones in bone_sets.items():
        for b in bones:
            lookup.setdefault(b, []).append(k)
    for v in mesh_ob.data.vertices:
        for g in v.groups:
            nm = idx_to_name.get(g.group)
            total[v.index] += g.weight
            for k in lookup.get(nm, ()):
                sums[k][v.index] += g.weight
    total[total == 0] = 1.0
    return {k: (s / total) > 0.5 for k, s in sums.items()}


def measure(arm, frames=None, groups=None, pairs=None, floor_z=0.0, contact_eps=0.01,
            max_depth=0.12):
    sc = bpy.context.scene
    if not frames:
        frames = list(range(sc.frame_start, sc.frame_end + 1))
    frames = [int(f) for f in frames]
    groups = groups or {}
    pairs = pairs or []
    meshes = rigmod.bound_meshes(arm)
    if not meshes:
        raise ValueError(f"no mesh is bound to armature {arm.name!r}; nothing to measure")
    for g, bones in groups.items():
        miss = [b for b in bones if b not in arm.data.bones]
        if miss:
            raise ValueError(f"group {g!r} names bones not on the armature: {miss[:6]}")
    for a, b in pairs:
        if a not in groups or b not in groups:
            raise ValueError(f"pair [{a}, {b}] uses a group that was not defined")
    masks = [_weights(m, groups) for m in meshes]
    empty = [g for g in groups if not any(mk[g].any() for mk in masks)]
    cur = sc.frame_current

    body_min = []
    gmin = {g: [] for g in groups}
    slide = {g: 0.0 for g in groups}
    slide_max = {g: {"m": 0.0, "frame": None} for g in groups}
    prev = {g: None for g in groups}
    pen = {f"{a}>{b}": {"max_depth_m": 0.0, "frame": None, "verts": 0, "frames_hit": 0} for a, b in pairs}

    for f in frames:
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        cos, tris, offs = [], [], 0
        gsel = {g: [] for g in groups}
        tri_owner = []
        for mi, m in enumerate(meshes):
            eo = m.evaluated_get(dg)
            me = eo.to_mesh()
            n = len(me.vertices)
            co = np.empty(n * 3, dtype=np.float64)
            me.vertices.foreach_get("co", co)
            mw = np.array(eo.matrix_world)
            co = co.reshape(n, 3) @ mw[:3, :3].T + mw[:3, 3]
            same = n == len(m.data.vertices)
            if pairs:
                me.calc_loop_triangles()
                t = np.empty(len(me.loop_triangles) * 3, dtype=np.int32)
                me.loop_triangles.foreach_get("vertices", t)
                tris.append(t.reshape(-1, 3) + offs)
            for g in groups:
                mk = masks[mi][g] if same else np.zeros(n, dtype=bool)
                gsel[g].append(mk)
            cos.append(co)
            offs += n
            eo.to_mesh_clear()
        co = np.concatenate(cos)
        body_min.append(float(co[:, 2].min()) - floor_z)
        for g in groups:
            mk = np.concatenate(gsel[g])
            if not mk.any():
                gmin[g].append(None)
                continue
            pts = co[mk]
            z = pts[:, 2] - floor_z
            gmin[g].append(float(z.min()))
            support = z < (z.min() + 0.01)
            in_contact = z.min() < contact_eps
            if in_contact and prev[g] is not None and prev[g][2]:
                both = support & prev[g][1]
                if both.any():
                    d = np.linalg.norm(pts[both, :2] - prev[g][0][both, :2], axis=1).mean()
                    slide[g] += float(d)
                    if d > slide_max[g]["m"]:
                        slide_max[g] = {"m": round(float(d), 5), "frame": f}
            prev[g] = (pts, support, in_contact)
        if pairs:
            tri = np.concatenate(tris)
            for a, b in pairs:
                ma = np.concatenate(gsel[a])
                mb = np.concatenate(gsel[b])
                tb = tri[mb[tri].all(axis=1)]
                if not ma.any() or len(tb) == 0:
                    continue
                used = np.unique(tb)
                remap = -np.ones(len(co), dtype=np.int64)
                remap[used] = np.arange(len(used))
                bvh = BVHTree.FromPolygons([tuple(p) for p in co[used]], [tuple(int(x) for x in r) for r in remap[tb]])
                deepest, count = 0.0, 0
                for p in co[ma]:
                    loc, nor, _, dist = bvh.find_nearest(Vector(p), max_depth)
                    if loc is None:
                        continue
                    if (Vector(p) - loc).dot(nor) < -1e-4:
                        count += 1
                        deepest = max(deepest, dist)
                key = f"{a}>{b}"
                if count:
                    pen[key]["frames_hit"] += 1
                    pen[key]["verts"] = max(pen[key]["verts"], count)
                if deepest > pen[key]["max_depth_m"]:
                    pen[key]["max_depth_m"] = round(deepest, 4)
                    pen[key]["frame"] = f
    sc.frame_set(cur)

    def runs(vals):
        out, start = [], None
        for i, v in enumerate(vals):
            on = v is not None and v < contact_eps
            if on and start is None:
                start = frames[i]
            if not on and start is not None:
                out.append([start, frames[i - 1]])
                start = None
        if start is not None:
            out.append([start, frames[-1]])
        return out

    res_groups = {}
    for g in groups:
        vals = [v for v in gmin[g] if v is not None]
        if not vals:
            res_groups[g] = {"error": "no vertices are weighted to these bones"}
            continue
        lowest = min(vals)
        res_groups[g] = {
            "min_height_m": round(lowest, 4),
            "floor_penetration_m": round(max(0.0, -lowest), 4),
            "lowest_frame": frames[gmin[g].index(lowest)],
            "contact_runs": runs(gmin[g]),
            "slide_total_m": round(slide[g], 4),
            "slide_max_step": slide_max[g],
        }
    bm = min(body_min)
    return {
        "frames": [frames[0], frames[-1]], "frames_measured": len(frames),
        "floor_z": floor_z, "contact_eps_m": contact_eps,
        "body": {"min_height_m": round(bm, 4), "floor_penetration_m": round(max(0.0, -bm), 4),
                 "frame": frames[body_min.index(bm)]},
        "groups": res_groups,
        "self_penetration": pen,
        "meshes": [m.name for m in meshes],
        "empty_groups": empty,
    }

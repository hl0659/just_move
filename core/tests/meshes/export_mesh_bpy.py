import bpy, json, sys
src, out = sys.argv[-2], sys.argv[-1]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
arm = next(o for o in bpy.data.objects if o.type == 'ARMATURE')
bones, bidx, V, T, I, W = [], {}, [], [], [], []
for o in bpy.data.objects:
    if o.type != 'MESH' or o.find_armature() != arm: continue
    me = o.data; me.calc_loop_triangles(); base = len(V); mw = o.matrix_world
    gname = {g.index: g.name for g in o.vertex_groups}
    for v in me.vertices:
        p = mw @ v.co; V.append([round(c, 5) for c in p])
        infl = sorted(((g.weight, gname[g.group]) for g in v.groups if gname.get(g.group) in arm.data.bones and g.weight > 0), reverse=True)[:4]
        s = sum(w for w, _ in infl) or 1.0
        ii, ww = [], []
        for w, n in infl:
            if n not in bidx: bidx[n] = len(bones); bones.append(n)
            ii.append(bidx[n]); ww.append(round(w / s, 4))
        while len(ii) < 4: ii.append(0); ww.append(0.0)
        I.append(ii); W.append(ww)
    for t in me.loop_triangles: T.append([base + i for i in t.vertices])
json.dump({"format": "jm.mesh/1", "name": arm.name, "vertices": V, "triangles": T, "skin": {"bones": bones, "indices": I, "weights": W},
           "note": "base mesh, no decimation; exported by a stand-alone bpy script, not by the bridge"}, open(out, "w"), separators=(",", ":"))
print(len(V), len(T), len(bones))

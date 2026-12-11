# SPDX-License-Identifier: GPL-3.0-or-later
"""render.views: quick multi-view previews an LLM can look at.

Renders in a throwaway scene so the user's scene, camera, lights and render
settings are never touched. Views are orthographic and share one fixed framing
across all requested frames, so root motion and scale changes stay visible."""
import os
import tempfile
import time
import bpy
import numpy as np
from mathutils import Vector, Matrix

from . import rig as rigmod

VIEWS = {
    # direction the camera looks along (world). Character faces -Y, left is +X.
    "front": Vector((0, 1, 0)),
    "back": Vector((0, -1, 0)),
    "side": Vector((-1, 0, 0)),       # seen from the character's left
    "left": Vector((-1, 0, 0)),
    "right": Vector((1, 0, 0)),
    "top": Vector((0, 0, -1)),
    "three_quarter": Vector((-0.6, 0.75, -0.3)),
}


_ENGINE_ALIASES = {
    "cycles": "CYCLES",
    "workbench": "BLENDER_WORKBENCH",
    "blender_workbench": "BLENDER_WORKBENCH",
    "eevee": "BLENDER_EEVEE",
    "blender_eevee": "BLENDER_EEVEE",
    "blender_eevee_next": "BLENDER_EEVEE_NEXT",
}


def pick_engine(engine="auto"):
    if engine and str(engine).lower() != "auto":
        return _ENGINE_ALIASES.get(str(engine).strip().lower(), engine)
    env = os.environ.get("JM_RENDER_ENGINE")
    if env:
        return _ENGINE_ALIASES.get(env.strip().lower(), env)
    # Workbench needs a GPU context. Background Blender on a machine without
    # one exits hard when asked for it, so headless falls back to Cycles on CPU.
    return "CYCLES" if bpy.app.background else "BLENDER_WORKBENCH"


def _companion_armatures(arm):
    """Find companion armatures parented to or constrained to `arm` (e.g. a split
    MetaHuman head rig following the body rig) so previews render the whole character."""
    out = []
    for o in bpy.data.objects:
        if o == arm or o.type != 'ARMATURE' or o.hide_render:
            continue
        linked = (o.parent == arm)
        if not linked:
            for c in o.constraints:
                if getattr(c, "target", None) == arm:
                    linked = True
                    break
        if not linked and o.pose:
            for pb in o.pose.bones:
                for c in pb.constraints:
                    if getattr(c, "target", None) == arm:
                        linked = True
                        break
                if linked:
                    break
        if linked:
            out.append(o)
    return out


def _eval_points(objs, dg):
    pts = []
    for o in objs:
        eo = o.evaluated_get(dg)
        me = eo.to_mesh()
        n = len(me.vertices)
        co = np.empty(n * 3, dtype=np.float32)
        me.vertices.foreach_get("co", co)
        co = co.reshape(n, 3)
        m = np.array(eo.matrix_world, dtype=np.float32)
        pts.append(co @ m[:3, :3].T + m[:3, 3])
        eo.to_mesh_clear()
    return np.concatenate(pts) if pts else np.zeros((0, 3), dtype=np.float32)


def _stick_mesh(arm, name):
    """Fallback body when no mesh is bound: one octahedron per deform bone."""
    verts, faces = [], []
    mw = arm.matrix_world
    for pb in arm.pose.bones:
        if not pb.bone.use_deform:
            continue
        h, t = mw @ pb.head, mw @ pb.tail
        L = (t - h).length
        if L < 1e-5:
            continue
        m3 = (mw @ pb.matrix).to_3x3().normalized()
        x, z = m3.col[0], m3.col[2]
        r = min(L * 0.2, 0.05)
        mid = h + (t - h) * 0.2
        base = len(verts)
        verts += [h, mid + x * r, mid + z * r, mid - x * r, mid - z * r, t]
        for a, b in ((1, 2), (2, 3), (3, 4), (4, 1)):
            faces.append((base, base + a, base + b))
            faces.append((base + 5, base + b, base + a))
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], faces)
    return me


def _clay(name, color, cell):
    """One override material for the whole preview: clay on the character, a
    checker on the floor (told apart by object pass index, so no user object
    or material is modified)."""
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1.0)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = next((n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED'), None)
    if bsdf:
        bsdf.inputs["Roughness"].default_value = 0.7
        chk = nt.nodes.new("ShaderNodeTexChecker")
        chk.inputs["Scale"].default_value = 1.0 / cell
        chk.inputs["Color1"].default_value = (0.62, 0.62, 0.64, 1)
        chk.inputs["Color2"].default_value = (0.42, 0.42, 0.46, 1)
        co = nt.nodes.new("ShaderNodeTexCoord")
        nt.links.new(co.outputs["Object"], chk.inputs["Vector"])
        info = nt.nodes.new("ShaderNodeObjectInfo")
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = 'RGBA'
        mix.clamp_factor = True
        mix.inputs["A"].default_value = (*color, 1.0)
        nt.links.new(info.outputs["Object Index"], mix.inputs["Factor"])
        nt.links.new(chk.outputs["Color"], mix.inputs["B"])
        nt.links.new(mix.outputs["Result"], bsdf.inputs["Base Color"])
    return mat


def _read_png(path):
    img = bpy.data.images.load(path)
    w, h = img.size
    px = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    return px.reshape(h, w, 4)


def _write_png(arr, path):
    h, w, _ = arr.shape
    img = bpy.data.images.new("jm_sheet", w, h, alpha=True)
    img.pixels.foreach_set(arr.astype(np.float32).ravel())
    img.filepath_raw = path
    img.file_format = 'JPEG' if path.lower().endswith((".jpg", ".jpeg")) else 'PNG'
    img.save()
    bpy.data.images.remove(img)


def render_views(arm, frames=None, views=None, size=512, sheet=True, engine="auto",
                 out_dir=None, shading="clay", samples=8, sheet_format="png"):
    t0 = time.time()
    user_scene = bpy.context.scene
    if not frames:
        frames = [user_scene.frame_current]
    frames = [int(f) for f in frames]
    views = views or ["front", "side", "three_quarter"]
    bad = [v for v in views if v not in VIEWS]
    if bad:
        raise ValueError(f"unknown views {bad}; have {sorted(VIEWS)}")
    size = int(max(64, min(2048, size)))
    out_dir = out_dir or tempfile.mkdtemp(prefix="jm_render_")
    os.makedirs(out_dir, exist_ok=True)
    eng = pick_engine(engine)
    companions = _companion_armatures(arm)
    arms = [arm] + companions
    seen_m = set()
    meshes = []
    for a in arms:
        for m in rigmod.bound_meshes(a):
            if not m.hide_render and m.name not in seen_m:
                seen_m.add(m.name)
                meshes.append(m)
    stick = not meshes
    notes = []
    if stick:
        notes.append("no mesh is bound to this armature; rendered a stick figure built from deform bones")
    cur_frame = user_scene.frame_current

    # --- framing: union of body bounds over all requested frames
    dg = bpy.context.evaluated_depsgraph_get()
    lo = np.array([1e9] * 3)
    hi = -lo
    for f in frames:
        user_scene.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        if stick:
            mw = arm.matrix_world
            p = np.array([list(mw @ pb.head) for pb in arm.pose.bones] +
                         [list(mw @ pb.tail) for pb in arm.pose.bones])
        else:
            p = _eval_points(meshes, dg)
        lo = np.minimum(lo, p.min(axis=0))
        hi = np.maximum(hi, p.max(axis=0))
    lo[2] = min(lo[2], 0.0)
    center = Vector(((lo + hi) / 2).tolist())
    ext = Vector((hi - lo).tolist())
    radius = ext.length / 2

    tmp = bpy.data.scenes.new("JM_preview_tmp")
    made = {"objects": [], "meshes": [], "mats": [], "cams": [], "lights": [], "worlds": []}
    images = []
    try:
        tmp.render.engine = eng
        tmp.render.resolution_x = tmp.render.resolution_y = size
        tmp.render.resolution_percentage = 100
        tmp.render.image_settings.file_format = 'PNG'
        tmp.render.film_transparent = False
        tmp.render.fps = user_scene.render.fps
        tmp.render.fps_base = user_scene.render.fps_base
        if eng == 'CYCLES':
            tmp.cycles.device = 'CPU'
            tmp.cycles.samples = int(samples)
            tmp.cycles.use_denoising = False
            tmp.cycles.max_bounces = 2
            tmp.cycles.use_adaptive_sampling = False
        elif eng == 'BLENDER_WORKBENCH':
            tmp.display.shading.light = 'STUDIO'
            tmp.display.shading.color_type = 'MATERIAL'
            tmp.display.shading.show_shadows = True
        world = bpy.data.worlds.new("JM_preview_world")
        made["worlds"].append(world)
        world.use_nodes = True
        bg = world.node_tree.nodes.get("Background")
        if bg:
            bg.inputs[0].default_value = (0.82, 0.84, 0.88, 1)
            bg.inputs[1].default_value = 0.9
        tmp.world = world
        cell = 0.25
        clay = _clay("JM_preview_clay", (0.80, 0.45, 0.25), cell)
        made["mats"].append(clay)
        if not stick:
            for m in meshes:
                tmp.collection.objects.link(m)
            # the armature (and any constrained companion rigs) must be in the scene's depsgraph
            for a in arms:
                tmp.collection.objects.link(a)
            if shading == "clay":
                tmp.view_layers[0].material_override = clay
            else:
                notes.append("shading=material uses the character's own materials; textures may slow the render")
        stick_ob = None
        if stick:
            me = bpy.data.meshes.new("JM_preview_stick")
            stick_ob = bpy.data.objects.new("JM_preview_stick", me)
            tmp.collection.objects.link(stick_ob)
            made["objects"].append(stick_ob)
        # floor
        fs = max(ext.x, ext.y, 1.0) * 3
        fme = bpy.data.meshes.new("JM_preview_floor")
        fme.from_pydata([(center.x - fs, center.y - fs, 0), (center.x + fs, center.y - fs, 0),
                         (center.x + fs, center.y + fs, 0), (center.x - fs, center.y + fs, 0)], [], [(0, 1, 2, 3)])
        fob = bpy.data.objects.new("JM_preview_floor", fme)
        fme.materials.append(clay)
        fob.pass_index = 1
        tmp.collection.objects.link(fob)
        made["objects"].append(fob); made["meshes"].append(fme)
        # light
        sun = bpy.data.lights.new("JM_preview_sun", 'SUN')
        sun.energy = 3.0
        sun.angle = 0.2
        sob = bpy.data.objects.new("JM_preview_sun", sun)
        sob.rotation_euler = (0.9, 0.0, -0.6)
        tmp.collection.objects.link(sob)
        made["objects"].append(sob); made["lights"].append(sun)
        # camera
        cam = bpy.data.cameras.new("JM_preview_cam")
        cam.type = 'ORTHO'
        cob = bpy.data.objects.new("JM_preview_cam", cam)
        tmp.collection.objects.link(cob)
        tmp.camera = cob
        made["objects"].append(cob); made["cams"].append(cam)
        cam.clip_start = 0.01
        cam.clip_end = radius * 8 + 10

        tiles = {}
        for f in frames:
            # both scenes: the preview scene renders, but the pose it sees is the
            # one the user's scene last evaluated (found the hard way: without
            # this every row showed the same frame)
            user_scene.frame_set(f)
            tmp.frame_set(f)
            if stick:
                old = stick_ob.data
                new = _stick_mesh(arm, "JM_preview_stick")
                new.materials.append(clay)
                stick_ob.data = new
                bpy.data.meshes.remove(old)
            for v in views:
                d = VIEWS[v].normalized()
                cob.location = center - d * (radius * 3 + 2)
                cob.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
                # ortho scale: fit the bounds as seen from this direction
                if v == "top":
                    span = max(ext.x, ext.y)
                elif v in ("front", "back"):
                    span = max(ext.x, ext.z)
                elif v in ("side", "left", "right"):
                    span = max(ext.y, ext.z)
                else:
                    span = ext.length
                cam.ortho_scale = max(span * 1.12, 0.2)
                path = os.path.join(out_dir, f"f{f:04d}_{v}.png")
                tmp.render.filepath = path
                bpy.ops.render.render(write_still=True, scene=tmp.name)
                tiles[(f, v)] = path
                images.append({"frame": f, "view": v, "path": path})
        result_images = images
        if sheet and len(images) > 1:
            gap = 4
            rows, cols = len(frames), len(views)
            H = rows * size + (rows - 1) * gap
            W = cols * size + (cols - 1) * gap
            canvas = np.ones((H, W, 4), dtype=np.float32)
            canvas[..., :3] = 0.1
            for r, f in enumerate(frames):
                for c, v in enumerate(views):
                    tile = _read_png(tiles[(f, v)])
                    y0 = (rows - 1 - r) * (size + gap)   # image rows are bottom-up
                    x0 = c * (size + gap)
                    canvas[y0:y0 + size, x0:x0 + size] = tile
            ext = "jpg" if str(sheet_format).lower() in ("jpg", "jpeg") else "png"
            sheet_path = os.path.join(out_dir, f"sheet_f{frames[0]:04d}-{frames[-1]:04d}.{ext}")
            _write_png(canvas, sheet_path)
            for p in tiles.values():
                try:
                    os.remove(p)
                except OSError:
                    pass
            result_images = [{"frame": frames[0], "view": "sheet", "path": sheet_path,
                              "rows_frames": frames, "cols_views": views, "tile": size}]
    finally:
        bpy.data.scenes.remove(tmp)
        for me in [m for m in bpy.data.meshes if m.name.startswith("JM_preview_stick")]:
            made["meshes"].append(me)
        for o in made["objects"]:
            if o.name in bpy.data.objects:
                bpy.data.objects.remove(o)
        for coll, key in ((bpy.data.meshes, "meshes"), (bpy.data.materials, "mats"),
                          (bpy.data.cameras, "cams"), (bpy.data.lights, "lights"), (bpy.data.worlds, "worlds")):
            for d in made[key]:
                try:
                    if d.users == 0:
                        coll.remove(d)
                except ReferenceError:
                    pass
        user_scene.frame_set(cur_frame)
    return {"images": result_images, "engine": eng, "notes": notes, "floor_checker_m": 0.25,
            "seconds": round(time.time() - t0, 2)}

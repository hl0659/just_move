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


class _Preview:
    """A throwaway scene that renders the animated character with one fixed framing.
    The user's scene, camera, lights and render settings are never touched."""

    def __init__(self, arm, frames, size, engine="auto", shading="clay", samples=8,
                 facing="-Y"):
        self.arm = arm
        self.user_scene = bpy.context.scene
        self.cur_frame = self.user_scene.frame_current
        self.size = int(max(64, min(2048, size)))
        self.eng = pick_engine(engine)
        self.notes = []
        # views are defined for a character facing -Y; turn them for one facing +Y
        self.flip = str(facing).strip().upper() in ("+Y", "Y")
        if self.flip:
            self.notes.append("character faces +Y: views are turned 180 degrees so 'front' still shows its face")
        companions = _companion_armatures(arm)
        self.arms = [arm] + companions
        seen_m = set()
        self.meshes = []
        for a in self.arms:
            for m in rigmod.bound_meshes(a):
                if not m.hide_render and m.name not in seen_m:
                    seen_m.add(m.name)
                    self.meshes.append(m)
        self.stick = not self.meshes
        if self.stick:
            self.notes.append("no mesh is bound to this armature; rendered a stick figure built from deform bones")
        # framing: union of body bounds over the frames (sampled, so long clips stay quick)
        sample = frames if len(frames) <= 48 else frames[::max(1, len(frames) // 48)] + [frames[-1]]
        lo = np.array([1e9] * 3)
        hi = -lo
        for f in sample:
            self.user_scene.frame_set(f)
            dg = bpy.context.evaluated_depsgraph_get()
            if self.stick:
                mw = arm.matrix_world
                p = np.array([list(mw @ pb.head) for pb in arm.pose.bones] +
                             [list(mw @ pb.tail) for pb in arm.pose.bones])
            else:
                p = _eval_points(self.meshes, dg)
            lo = np.minimum(lo, p.min(axis=0))
            hi = np.maximum(hi, p.max(axis=0))
        lo[2] = min(lo[2], 0.0)
        self.center = Vector(((lo + hi) / 2).tolist())
        self.ext = Vector((hi - lo).tolist())
        self.radius = self.ext.length / 2
        self.made = {"objects": [], "meshes": [], "mats": [], "cams": [], "lights": [], "worlds": []}
        self.tmp = tmp = bpy.data.scenes.new("JM_preview_tmp")
        try:
            self._build(shading, samples)
        except Exception:
            self.close()
            raise

    def _build(self, shading, samples):
        tmp, eng, made = self.tmp, self.eng, self.made
        tmp.render.engine = eng
        tmp.render.resolution_x = tmp.render.resolution_y = self.size
        tmp.render.resolution_percentage = 100
        tmp.render.image_settings.file_format = 'PNG'
        tmp.render.film_transparent = False
        tmp.render.fps = self.user_scene.render.fps
        tmp.render.fps_base = self.user_scene.render.fps_base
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
        self.clay = clay = _clay("JM_preview_clay", (0.80, 0.45, 0.25), cell)
        made["mats"].append(clay)
        if not self.stick:
            for m in self.meshes:
                tmp.collection.objects.link(m)
            # the armature (and any constrained companion rigs) must be in the scene's depsgraph
            for a in self.arms:
                tmp.collection.objects.link(a)
            if shading == "clay":
                tmp.view_layers[0].material_override = clay
            else:
                self.notes.append("shading=material uses the character's own materials; textures may slow the render")
        self.stick_ob = None
        if self.stick:
            me = bpy.data.meshes.new("JM_preview_stick")
            self.stick_ob = bpy.data.objects.new("JM_preview_stick", me)
            tmp.collection.objects.link(self.stick_ob)
            made["objects"].append(self.stick_ob)
        center, ext = self.center, self.ext
        fs = max(ext.x, ext.y, 1.0) * 3
        fme = bpy.data.meshes.new("JM_preview_floor")
        fme.from_pydata([(center.x - fs, center.y - fs, 0), (center.x + fs, center.y - fs, 0),
                         (center.x + fs, center.y + fs, 0), (center.x - fs, center.y + fs, 0)], [], [(0, 1, 2, 3)])
        fob = bpy.data.objects.new("JM_preview_floor", fme)
        fme.materials.append(clay)
        fob.pass_index = 1
        tmp.collection.objects.link(fob)
        made["objects"].append(fob); made["meshes"].append(fme)
        sun = bpy.data.lights.new("JM_preview_sun", 'SUN')
        sun.energy = 3.0
        sun.angle = 0.2
        sob = bpy.data.objects.new("JM_preview_sun", sun)
        sob.rotation_euler = (0.9, 0.0, -0.6 + (3.14159265 if self.flip else 0.0))
        tmp.collection.objects.link(sob)
        made["objects"].append(sob); made["lights"].append(sun)
        cam = bpy.data.cameras.new("JM_preview_cam")
        cam.type = 'ORTHO'
        self.cam = cam
        self.cob = cob = bpy.data.objects.new("JM_preview_cam", cam)
        tmp.collection.objects.link(cob)
        tmp.camera = cob
        made["objects"].append(cob); made["cams"].append(cam)
        cam.clip_start = 0.01
        cam.clip_end = self.radius * 8 + 10

    def set_frame(self, f):
        # both scenes: the preview scene renders, but the pose it sees is the
        # one the user's scene last evaluated (found the hard way: without
        # this every row showed the same frame)
        self.user_scene.frame_set(f)
        self.tmp.frame_set(f)
        if self.stick:
            old = self.stick_ob.data
            new = _stick_mesh(self.arm, "JM_preview_stick")
            new.materials.append(self.clay)
            self.stick_ob.data = new
            bpy.data.meshes.remove(old)

    def shoot(self, v, path):
        ext = self.ext
        d = VIEWS[v].normalized()
        if self.flip:
            d = Vector((-d.x, -d.y, d.z))
        self.cob.location = self.center - d * (self.radius * 3 + 2)
        self.cob.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
        # ortho scale: fit the bounds as seen from this direction
        if v == "top":
            span = max(ext.x, ext.y)
        elif v in ("front", "back"):
            span = max(ext.x, ext.z)
        elif v in ("side", "left", "right"):
            span = max(ext.y, ext.z)
        else:
            span = ext.length
        self.cam.ortho_scale = max(span * 1.12, 0.2)
        self.tmp.render.filepath = path
        bpy.ops.render.render(write_still=True, scene=self.tmp.name)
        return path

    def close(self):
        if self.tmp and self.tmp.name in bpy.data.scenes:
            bpy.data.scenes.remove(self.tmp)
        self.tmp = None
        for me in [m for m in bpy.data.meshes if m.name.startswith("JM_preview_stick")]:
            self.made["meshes"].append(me)
        for o in self.made["objects"]:
            if o.name in bpy.data.objects:
                bpy.data.objects.remove(o)
        for coll, key in ((bpy.data.meshes, "meshes"), (bpy.data.materials, "mats"),
                          (bpy.data.cameras, "cams"), (bpy.data.lights, "lights"), (bpy.data.worlds, "worlds")):
            for d in self.made[key]:
                try:
                    if d.users == 0:
                        coll.remove(d)
                except ReferenceError:
                    pass
        self.user_scene.frame_set(self.cur_frame)


def _check_views(views):
    bad = [v for v in views if v not in VIEWS]
    if bad:
        raise ValueError(f"unknown views {bad}; have {sorted(VIEWS)}")


def render_views(arm, frames=None, views=None, size=512, sheet=True, engine="auto",
                 out_dir=None, shading="clay", samples=8, sheet_format="png", facing="-Y"):
    t0 = time.time()
    if not frames:
        frames = [bpy.context.scene.frame_current]
    frames = [int(f) for f in frames]
    views = views or ["front", "side", "three_quarter"]
    _check_views(views)
    out_dir = out_dir or tempfile.mkdtemp(prefix="jm_render_")
    os.makedirs(out_dir, exist_ok=True)
    pv = _Preview(arm, frames, size, engine, shading, samples, facing)
    size = pv.size
    images = []
    try:
        tiles = {}
        for f in frames:
            pv.set_frame(f)
            for v in views:
                path = pv.shoot(v, os.path.join(out_dir, f"f{f:04d}_{v}.png"))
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
        pv.close()
    return {"images": result_images, "engine": pv.eng, "notes": pv.notes, "floor_checker_m": 0.25,
            "seconds": round(time.time() - t0, 2)}


def _encode_mp4(frame_paths, out_path, fps, fps_base, width, height):
    """Join PNG frames into an H.264 MP4 with Blender's own video writer (no ffmpeg install
    needed), through the sequencer of a throwaway scene."""
    sc = bpy.data.scenes.new("JM_video_tmp")
    try:
        sc.render.resolution_x, sc.render.resolution_y = width, height
        sc.render.resolution_percentage = 100
        sc.render.fps, sc.render.fps_base = fps, fps_base
        sed = sc.sequence_editor_create()
        coll = sed.strips if hasattr(sed, "strips") else sed.sequences
        folder = os.path.dirname(frame_paths[0])
        strip = coll.new_image("frames", frame_paths[0], 1, 1)
        for p in frame_paths[1:]:
            strip.elements.append(os.path.basename(p))
        assert os.path.dirname(frame_paths[-1]) == folder
        sc.frame_start, sc.frame_end = 1, len(frame_paths)
        sc.render.use_sequencer = True
        ims = sc.render.image_settings
        if "media_type" in ims.bl_rna.properties:
            ims.media_type = 'VIDEO'
        else:
            ims.file_format = 'FFMPEG'
        sc.render.ffmpeg.format = 'MPEG4'
        sc.render.ffmpeg.codec = 'H264'
        sc.render.ffmpeg.constant_rate_factor = 'HIGH'
        sc.render.ffmpeg.ffmpeg_preset = 'GOOD'
        sc.render.ffmpeg.audio_codec = 'NONE'
        sc.render.filepath = out_path
        sc.render.use_file_extension = False
        bpy.ops.render.render(animation=True, scene=sc.name)
    finally:
        bpy.data.scenes.remove(sc)
    if not os.path.isfile(out_path) or os.path.getsize(out_path) == 0:
        raise RuntimeError(f"the video writer produced no file at {out_path}")


def render_video(arm, frame_start=None, frame_end=None, views=None, size=384, engine="auto",
                 out_path=None, shading="clay", samples=8, facing="-Y", step=1, keep_frames=False):
    """render.video: an MP4 of the animation, every view side by side in each frame, one fixed
    framing for the whole clip, at the scene's frame rate (divided by `step`)."""
    t0 = time.time()
    sc = bpy.context.scene
    fs = int(sc.frame_start if frame_start is None else frame_start)
    fe = int(sc.frame_end if frame_end is None else frame_end)
    if fe < fs:
        raise ValueError(f"frame_end {fe} is before frame_start {fs}")
    step = max(1, int(step))
    frames = list(range(fs, fe + 1, step))
    if len(frames) > 3000:
        raise ValueError(f"{len(frames)} frames is too many for a preview (max 3000); raise step")
    views = views or ["three_quarter", "side"]
    _check_views(views)
    size = int(max(64, min(1024, size)))
    size += size % 2                      # H.264 needs even dimensions
    out_path = os.path.abspath(out_path or os.path.join(tempfile.mkdtemp(prefix="jm_video_"), "preview.mp4"))
    if not out_path.lower().endswith(".mp4"):
        raise ValueError("out_path must end in .mp4")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    if os.path.exists(out_path):
        os.remove(out_path)               # never hand back a stale video
    work = tempfile.mkdtemp(prefix="jm_video_frames_")
    pv = _Preview(arm, frames, size, engine, shading, samples, facing)
    gap = 4
    W = len(views) * size + (len(views) - 1) * gap
    W += W % 2
    paths = []
    try:
        for i, f in enumerate(frames):
            pv.set_frame(f)
            canvas = np.ones((size, W, 4), dtype=np.float32)
            canvas[..., :3] = 0.1
            for c, v in enumerate(views):
                tile_path = pv.shoot(v, os.path.join(work, f"tile_{v}.png"))
                canvas[:, c * (size + gap):c * (size + gap) + size] = _read_png(tile_path)
            p = os.path.join(work, f"frame_{i:05d}.png")
            _write_png(canvas, p)
            paths.append(p)
    finally:
        pv.close()
    _encode_mp4(paths, out_path, sc.render.fps, sc.render.fps_base * step, W, size)
    if not keep_frames:
        for p in os.listdir(work):
            try:
                os.remove(os.path.join(work, p))
            except OSError:
                pass
        try:
            os.rmdir(work)
        except OSError:
            pass
    return {"path": out_path, "frames": len(frames), "frame_range": [fs, fe], "step": step,
            "fps": round(sc.render.fps / (sc.render.fps_base * step), 3), "views": views,
            "size": [W, size], "engine": pv.eng, "notes": pv.notes,
            "seconds": round(time.time() - t0, 2)}

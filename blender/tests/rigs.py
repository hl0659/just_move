"""Test rigs. Real characters are downloaded into tests/.cache (not committed);
see blender/RIGS.md for sources and licenses."""
import os
import urllib.request
import bpy

CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".cache")

SOURCES = {
    "xbot": ("Xbot.glb", "https://raw.githubusercontent.com/mrdoob/three.js/dev/examples/models/gltf/Xbot.glb"),
    "cesium_man": ("CesiumMan.glb", "https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/CesiumMan/glTF-Binary/CesiumMan.glb"),
    "seed_san": ("Seed-san.vrm", "https://raw.githubusercontent.com/vrm-c/vrm-specification/master/samples/Seed-san/vrm/Seed-san.vrm"),
}
ALL = ["xbot", "cesium_man", "seed_san", "rigify"]


def fetch(key):
    name, url = SOURCES[key]
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, name)
    if not os.path.exists(path) or os.path.getsize(path) < 1000:
        urllib.request.urlretrieve(url, path)
    return path


def _proxy_body(arm):
    """Rigify ships no character mesh, so build a blocky body skinned rigidly to
    the DEF bones. Good enough to see the pose and to measure against."""
    verts, faces, owners = [], [], []
    for b in arm.data.bones:
        if not b.use_deform or b.length < 0.02:
            continue
        n = b.name
        if any(k in n for k in ("lip", "brow", "lid", "nose", "ear.", "DEF-ear", "cheek", "chin", "jaw", "tongue",
                                "teeth", "forehead", "temple", "eye", "breast")):
            continue
        r = max(0.008, min(0.05, b.length * 0.2))
        if "spine" in n:
            r = 0.10 if n not in ("DEF-spine.004", "DEF-spine.005") else 0.05
        if n == "DEF-spine.006":
            r = 0.085
        m = b.matrix_local
        base = len(verts)
        for y in (0.0, b.length):
            for sx, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                verts.append(tuple(m @ __import__("mathutils").Vector((sx * r, y, sz * r))))
                owners.append(n)
        q = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        faces += [tuple(base + i for i in f) for f in q]
    me = bpy.data.meshes.new("ProxyBody")
    me.from_pydata(verts, [], faces)
    ob = bpy.data.objects.new("ProxyBody", me)
    bpy.context.scene.collection.objects.link(ob)
    groups = {}
    for i, n in enumerate(owners):
        g = groups.get(n) or ob.vertex_groups.new(name=n)
        groups[n] = g
        g.add([i], 1.0, 'REPLACE')
    mod = ob.modifiers.new("Armature", 'ARMATURE')
    mod.object = arm
    ob.parent = arm
    return ob


def load(key):
    """Reset Blender to an empty file and load the rig. Returns the armature name."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if key == "rigify":
        import addon_utils
        addon_utils.enable("rigify", default_set=True, persistent=True)
        bpy.ops.object.armature_human_metarig_add()
        meta = bpy.context.object
        bpy.ops.pose.rigify_generate()
        arm = bpy.data.objects["rig"]
        bpy.data.objects.remove(meta)
        _proxy_body(arm)
        bpy.context.view_layer.objects.active = arm
        return arm.name
    bpy.ops.import_scene.gltf(filepath=fetch(key))
    arms = [o for o in bpy.data.objects if o.type == 'ARMATURE']
    bpy.context.view_layer.objects.active = arms[0]
    return arms[0].name

# SPDX-License-Identifier: GPL-3.0-or-later
"""Describe a rig as jm.rig/1 (CONTRACT.md section 3). Facts only: the Rust
core decides which bone is which."""
import bpy
from mathutils import Matrix, Vector


def get_armature(name=None):
    if name:
        ob = bpy.data.objects.get(name)
        if ob is None or ob.type != 'ARMATURE':
            raise ValueError(f"no armature object named {name!r}")
        return ob
    ob = getattr(bpy.context, "active_object", None)
    if ob is not None and ob.type == 'ARMATURE':
        return ob
    arms = [o for o in bpy.data.objects if o.type == 'ARMATURE']
    if not arms:
        raise ValueError("no armature in the file")
    # no active armature: prefer the one that deforms the most mesh, then by name
    arms.sort(key=lambda a: (-sum(len(m.data.vertices) for m in bound_meshes(a)), a.name))
    return arms[0]


def bound_meshes(arm):
    return [o for o in bpy.data.objects if o.type == 'MESH' and
            any(m.type == 'ARMATURE' and m.object == arm for m in o.modifiers)]


def is_control_rig(arm):
    """True when deform bones are driven by something else (constraints), so
    keys must go on controls rather than on the deform bones themselves."""
    if "rig_id" in arm.data:
        return True
    deform = [pb for pb in arm.pose.bones if pb.bone.use_deform]
    constrained = sum(1 for pb in deform if any(not c.mute for c in pb.constraints))
    return bool(deform) and constrained > len(deform) * 0.25


def family(arm):
    if "rig_id" in arm.data:
        return "rigify"
    return "control" if is_control_rig(arm) else "plain"


def described_bones(arm):
    """Bones the core gets to see. Plain rigs: every bone. Control rigs: the
    deform skeleton (what the mesh follows); the bridge works out which
    controls to key."""
    if is_control_rig(arm):
        return [b for b in arm.data.bones if b.use_deform]
    return list(arm.data.bones)


def described_parent(arm, bone, names):
    """Nearest ancestor the core can see. On Rigify the deform bones of a limb
    hang off ORG/MCH helpers, so an ORG ancestor stands in for its DEF twin;
    otherwise arms and legs would look detached from the spine."""
    p = bone.parent
    while p is not None:
        if p.name in names:
            return p
        if p.name.startswith("ORG-"):
            twin = "DEF-" + p.name[4:]
            if twin in names and twin != bone.name:
                return arm.data.bones[twin]
        p = p.parent
    return None


def frame_matrix(arm):
    """Object rotation and scale without translation's effect removed: we
    describe the rig in world space so FBX-style imports (object rotated 90
    degrees, scaled 0.01) still arrive Z-up and in metres. Clip rot/loc are
    relative to each bone's own rest frame, so they are unaffected by this."""
    return arm.matrix_world.copy()


# Same rule as the core (core/src/rig.rs CM_GUESS_HEIGHT): a skeleton taller than this many
# scene units, in a scene that states no unit scale, is taken to be in centimetres.
CM_GUESS_HEIGHT = 20.0


def stated_unit(arm=None):
    """Metres per Blender unit if the scene says so (Scene > Units > Unit Scale), else None."""
    us = bpy.context.scene.unit_settings
    if us.system != 'NONE' and abs(us.scale_length - 1.0) > 1e-9 and us.scale_length > 0:
        return float(us.scale_length)
    return None


def metres_per_unit(arm):
    """Metres per world unit for this armature: the scene's unit scale when set, else a guess
    from the skeleton's height (centimetre rigs are ~100-250 units tall)."""
    u = stated_unit(arm)
    if u is not None:
        return u
    mw = arm.matrix_world
    # heads only: imported tails are often junk (glTF tails can be metres long)
    zs = [(mw @ b.head_local).z for b in arm.data.bones]
    if zs and max(zs) - min(zs) > CM_GUESS_HEIGHT:
        return 0.01
    return 1.0


def uniform_scale(arm):
    s = arm.matrix_world.to_scale()
    return (abs(s.x) + abs(s.y) + abs(s.z)) / 3.0, max(s) - min(s) > 1e-4 * max(abs(max(s)), 1e-9)


def _v(v, nd=6):
    return [round(float(x), nd) for x in v]


def scene_info():
    sc = bpy.context.scene
    arms = [o.name for o in bpy.data.objects if o.type == 'ARMATURE']
    active = None
    if arms:
        active = get_armature().name
    return {"armatures": arms, "active": active,
            "fps": sc.render.fps / sc.render.fps_base, "frame_start": sc.frame_start,
            "frame_end": sc.frame_end, "file": bpy.data.filepath or None}


def describe(arm):
    mw = frame_matrix(arm)
    r3 = mw.to_quaternion().to_matrix()
    bones = described_bones(arm)
    names = {b.name for b in bones}
    out = []
    for b in bones:
        p = described_parent(arm, b, names)
        rest = r3 @ b.matrix_local.to_3x3()
        out.append({
            "name": b.name,
            "parent": p.name if p else None,
            "head": _v(mw @ b.head_local),
            "tail": _v(mw @ b.tail_local),
            "rest": [_v(row, 7) for row in rest],
            "deform": bool(b.use_deform),
            "connected": bool(b.use_connect and b.parent is p),
            "inherit_rotation": bool(b.use_inherit_rotation),
        })
    scale, nonuniform = uniform_scale(arm)
    meshes = bound_meshes(arm)
    warnings = []
    if nonuniform:
        warnings.append("armature object has non-uniform scale; translations may be off")
    heads = [mw @ b.head_local for b in bones]
    if heads:
        span = max((max(h[i] for h in heads) - min(h[i] for h in heads)) for i in range(3))
        long_bones = [b.name for b in bones if b.length * scale > span * 0.6]
        if long_bones:
            warnings.append(f"{len(long_bones)} bones have implausible lengths (tails far outside the skeleton, "
                            f"typical of glTF imports); trust heads and child heads, not tails")
    lo = hi = None
    if meshes:
        dg = bpy.context.evaluated_depsgraph_get()
        zs = []
        for m in meshes:
            for c in m.bound_box:
                zs.append((m.matrix_world @ Vector(c)).z)
        lo, hi = min(zs), max(zs)
    desc = {
        "format": "jm.rig/1",
        "name": arm.name,
        "ground_z": 0.0,
        "bones": out,
        # extras beyond the contract, safe to ignore
        "x_bridge": {
            "space": "world (armature object transform applied)",
            "family": family(arm),
            "described": "deform skeleton" if is_control_rig(arm) else "all bones",
            "total_bones": len(arm.data.bones),
            "object_scale": round(scale, 6),
            "meshes": [{"name": m.name, "verts": len(m.data.vertices)} for m in meshes],
            "mesh_z_range": [round(lo, 4), round(hi, 4)] if meshes else None,
            "warnings": warnings,
        },
    }
    # (v1.3) only when the scene states it; otherwise the core guesses from the height
    unit = stated_unit(arm)
    if unit is not None:
        desc["unit_m"] = unit
    return desc


def build(desc, name=None):
    """rig.build (bridge extension): make an armature from a jm.rig/1 object.
    For trying clips on a rig that exists only as a description (tests, the
    core's synthetic creatures). Bones only, no mesh."""
    if desc.get("format") != "jm.rig/1":
        raise ValueError("expected a jm.rig/1 object")
    data = bpy.data.armatures.new(name or desc.get("name") or "Armature")
    ob = bpy.data.objects.new(data.name, data)
    bpy.context.scene.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode='EDIT')
    try:
        made = {}
        for b in desc["bones"]:
            eb = data.edit_bones.new(b["name"])
            head, tail = Vector(b["head"]), Vector(b["tail"])
            length = max((tail - head).length, 0.01)
            eb.head = head
            eb.tail = head + Vector((0, length, 0))
            m = Matrix(b["rest"]).to_4x4()
            m.translation = head
            eb.matrix = m
            eb.length = length
            eb.use_deform = b.get("deform", True)
            made[b["name"]] = eb
        for b in desc["bones"]:
            if b.get("parent"):
                made[b["name"]].parent = made[b["parent"]]
                made[b["name"]].use_connect = False
                made[b["name"]].use_inherit_rotation = b.get("inherit_rotation", True)
    finally:
        bpy.ops.object.mode_set(mode='OBJECT')
    return {"armature": ob.name, "bones": len(data.bones)}

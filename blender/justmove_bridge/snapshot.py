# SPDX-License-Identifier: GPL-3.0-or-later
"""Snapshots of an armature's animation state so any apply can be rolled back.

A snapshot keeps: a full copy of the assigned action (fake user, so it survives
save), the action slot name, every pose bone's basis transform and numeric
custom properties, and the scene frame range. Stored inside the .blend so it
survives a save and reload."""
import json
import time
import bpy

KEY = "justmove_snapshots"


def _load(arm):
    raw = arm.get(KEY)
    return json.loads(raw) if raw else []


def _store(arm, snaps):
    arm[KEY] = json.dumps(snaps)


def take(arm, label=""):
    snaps = _load(arm)
    sid = (max((s["id"] for s in snaps), default=0)) + 1
    ad = arm.animation_data
    act = ad.action if ad else None
    copy_name = None
    slot_name = None
    token = None
    if act is not None:
        token = f"{sid}-{time.time_ns()}"
        cp = act.copy()
        cp.name = f"JM_snap{sid}_{act.name}"[:63]
        cp.use_fake_user = True
        copy_name = cp.name
        act["jm_token"] = token
        slot = getattr(ad, "action_slot", None)
        slot_name = slot.name_display if slot is not None else None
    pose = {}
    for pb in arm.pose.bones:
        e = {
            "loc": list(pb.location), "quat": list(pb.rotation_quaternion),
            "euler": list(pb.rotation_euler), "aa": list(pb.rotation_axis_angle),
            "scale": list(pb.scale), "mode": pb.rotation_mode,
        }
        props = {k: pb[k] for k in pb.keys() if isinstance(pb[k], (int, float))}
        if props:
            e["props"] = props
        pose[pb.name] = e
    sc = bpy.context.scene
    snaps.append({
        "id": sid, "label": label,
        "action_copy": copy_name,
        "action_orig": act.name if act else None,
        "token": token,
        "slot": slot_name,
        "frame_range": [sc.frame_start, sc.frame_end, sc.frame_current],
        "fps": [sc.render.fps, sc.render.fps_base],
        "pose": pose,
    })
    _store(arm, snaps)
    return {"snapshot": sid, "label": label, "saved_action": copy_name}


def listing(arm):
    return [{"id": s["id"], "label": s["label"], "action": s["action_orig"]} for s in _load(arm)]


def _assign(arm, act, slot_name=None):
    if arm.animation_data is None:
        arm.animation_data_create()
    ad = arm.animation_data
    ad.action = act
    if act is not None and hasattr(ad, "action_slot") and len(getattr(act, "slots", [])):
        pick = None
        for s in act.slots:
            if slot_name and s.name_display == slot_name:
                pick = s
        if pick is None:
            for s in act.slots:
                if s.target_id_type in ('OBJECT', 'UNSPECIFIED'):
                    pick = s
                    break
        if pick is not None and ad.action_slot != pick:
            ad.action_slot = pick


def restore(arm, sid=None):
    """Restore snapshot `sid` (default: latest) and drop it and any newer ones."""
    snaps = _load(arm)
    if not snaps:
        raise ValueError("no snapshots on this armature")
    if sid is None:
        sid = snaps[-1]["id"]
    snap = next((s for s in snaps if s["id"] == sid), None)
    if snap is None:
        raise ValueError(f"no snapshot {sid}; have {[s['id'] for s in snaps]}")
    removed_action = None
    cur = arm.animation_data.action if arm.animation_data else None
    if snap["action_copy"]:
        cp = bpy.data.actions.get(snap["action_copy"])
        if cp is None:
            raise ValueError(f"snapshot action {snap['action_copy']} is gone from the file")
        orig = snap["action_orig"]
        old = bpy.data.actions.get(orig)
        if old is not None and old.get("jm_token") == snap.get("token"):
            # the very action that was assigned is still in the file; Just Move
            # never edits existing actions, so hand it back as it is
            _assign(arm, old, snap["slot"])
        else:
            work = cp.copy()
            if "jm_token" in work:
                del work["jm_token"]
            if old is not None and old is not cur:
                old.name = orig + ".replaced"
            if cur is not None and cur.name == orig:
                cur.name = orig + ".undone"
            work.name = orig
            work.use_fake_user = False
            _assign(arm, work, snap["slot"])
    else:
        if arm.animation_data:
            arm.animation_data.action = None
    now = arm.animation_data.action if arm.animation_data else None
    if cur is not None and cur != now and cur.users == 0 and not cur.use_fake_user and (
            cur.get("jm_created") or cur.name.endswith(".undone")):
        removed_action = cur.name
        bpy.data.actions.remove(cur)
    for name, e in snap["pose"].items():
        pb = arm.pose.bones.get(name)
        if pb is None:
            continue
        pb.rotation_mode = e["mode"]
        pb.location = e["loc"]
        pb.rotation_quaternion = e["quat"]
        pb.rotation_euler = e["euler"]
        pb.rotation_axis_angle = e["aa"]
        pb.scale = e["scale"]
        for k, v in e.get("props", {}).items():
            try:
                pb[k] = v
            except Exception:
                pass
    sc = bpy.context.scene
    for mk in [m for m in sc.timeline_markers if m.name.startswith("JM:")]:
        sc.timeline_markers.remove(mk)
    if snap.get("fps"):
        sc.render.fps, sc.render.fps_base = snap["fps"]
    sc.frame_start, sc.frame_end = snap["frame_range"][0], snap["frame_range"][1]
    sc.frame_set(snap["frame_range"][2])
    kept = [s for s in snaps if s["id"] < sid]
    for s in snaps:
        if s["id"] >= sid and s["action_copy"]:
            a = bpy.data.actions.get(s["action_copy"])
            if a is not None:
                a.use_fake_user = False
                if a.users == 0:
                    bpy.data.actions.remove(a)
    _store(arm, kept)
    return {"restored": sid, "action": snap["action_orig"], "removed_action": removed_action,
            "remaining_snapshots": [s["id"] for s in kept]}

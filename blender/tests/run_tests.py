"""Bridge tests. Run:  python blender/tests/run_tests.py [rig ...]
Needs Blender's Python (`pip install bpy`, or `blender -b --python ... --`).
Writes renders and a JSON summary into blender/tests/out/."""
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
import bpy  # noqa: E402
from justmove_bridge import server  # noqa: E402
import rigs  # noqa: E402
import synth  # noqa: E402

OUT = os.path.join(HERE, "out")
FAILS = []


def call(method, **params):
    r = server.handle({"id": 1, "method": method, "params": params})
    if not r["ok"]:
        raise RuntimeError(f"{method}: {r['error']}")
    return json.loads(json.dumps(r["result"]))  # must survive JSON


def check(cond, msg):
    print(("  ok   " if cond else "  FAIL ") + msg, flush=True)
    if not cond:
        FAILS.append(msg)


def _fcurves(act):
    if hasattr(act, "layers") and len(act.layers):
        out = []
        for layer in act.layers:
            for strip in layer.strips:
                for bag in strip.channelbags:
                    out += list(bag.fcurves)
        return out
    return list(act.fcurves)


def action_state(arm):
    ob = bpy.data.objects[arm]
    act = ob.animation_data.action if ob.animation_data else None
    pose = [tuple(round(x, 6) for x in pb.matrix_basis.to_quaternion()) for pb in ob.pose.bones]
    return (act.name if act else None, pose)


def test_rig(key):
    print(f"== {key}", flush=True)
    t0 = time.time()
    arm = rigs.load(key)
    summary = {"rig": key}
    info = call("scene.info")
    check(arm in info["armatures"], "scene.info lists the armature")
    rig = call("rig.describe", armature=arm)
    check(rig["format"] == "jm.rig/1" and len(rig["bones"]) > 5, f"rig.describe: {len(rig['bones'])} bones, family {rig['x_bridge']['family']}")
    zs = [b["head"][2] for b in rig["bones"]]
    height = max(zs) - min(zs)
    check(0.8 < height < 2.5, f"described in metres, Z up (skeleton height {height:.2f} m)")
    summary.update(family=rig["x_bridge"]["family"], bones=len(rig["bones"]), height_m=round(height, 3))

    before = action_state(arm)
    kw = {}
    if key == "rigify":
        # ask only for what a Rigify rig can do: its second neck segment has no
        # control, and fingers, knees and elbows only bend (see SHORTCUTS.md B-rows)
        kw = dict(exclude=("DEF-spine.005",), bend_only=("f_", "thumb", "shin", "forearm"))
    clip = synth.make_clip(rig, frames=24, name=f"synth_{key}", **kw)
    res = call("clip.apply", clip=clip, armature=arm, start_frame=1)
    if key == "rigify":
        ob = bpy.data.objects[arm]
        paths = {fc.data_path for fc in _fcurves(ob.animation_data.action)}
        check(any('"upper_arm_fk.L"' in p for p in paths) and any('"thigh_fk.L"' in p for p in paths),
              "Rigify limbs keyed on FK controls")
        check(any('"torso"' in p and p.endswith("location") for p in paths), "Rigify root motion keyed on the torso control")
        check(not any('"DEF-' in p or '"ORG-' in p or '"MCH-' in p for p in paths), "no keys on deform or mechanism bones")
        check(not res["control_follow_over_tolerance"], "every tracked bone followed its control within tolerance")
    print("  apply:", json.dumps({k: res[k] for k in res if k not in ("notes", "props_set")})[:900], flush=True)
    for n in res.get("notes", []):
        print("  note:", n)
    for w in res.get("warnings", []):
        print("  warning:", w)
    check(res["frames"] == [1, 24], "frames reported as scene frames")
    check(res["verify_points"] > 0, f"verify compared {res['verify_points']} predicted head positions")
    # plain rigs must match to 1 mm. On Rigify the keys go through controls and a
    # solver; with this deliberately awkward clip it lands within 1 to 2 mm, so 3 mm.
    tol = 0.003 if key == "rigify" else 0.001
    check(res["verify_max_error_m"] is not None and res["verify_max_error_m"] <= tol,
          f"verify_max_error_m {res['verify_max_error_m']} <= {tol} (worst {res['verify_worst']})")
    summary.update(mode=res["mode"], verify_max_error_m=res["verify_max_error_m"], verify_worst=res["verify_worst"],
                   apply_seconds=res["seconds"], tracks=res["tracks"])
    if "control_follow_worst" in res:
        summary["control_follow_worst"] = res["control_follow_worst"]
        summary["control_follow_over_tolerance"] = res["control_follow_over_tolerance"]

    bones = list(clip["verify"]["heads"])[:5]
    rb = call("pose.readback", armature=arm, frames=[1, 7, 13], bones=bones)
    check(all(len(rb["heads"][b]) == 3 for b in bones), "pose.readback returns one head per frame")

    r = call("render.views", armature=arm, frames=[1, 7, 13, 19], views=["front", "side", "three_quarter"],
             size=256, out_dir=os.path.join(OUT, key))
    img = r["images"][0]
    check(img["view"] == "sheet" and os.path.getsize(img["path"]) > 5000, f"render.views sheet in {r['seconds']} s ({r['engine']})")
    summary.update(render_seconds=r["seconds"], sheet=os.path.relpath(img["path"], HERE))
    from justmove_bridge import render as _render
    import numpy as np
    px = _render._read_png(img["path"])
    tile = img["tile"]
    top, second = px[-tile:, :tile], px[-(2 * tile + 4):-(tile + 4), :tile]
    diff = float(np.abs(top - second).mean())
    check(diff > 0.002, f"sheet rows show different frames (mean pixel difference {diff:.4f})")
    check("JM_preview_tmp" not in bpy.data.scenes and not [o for o in bpy.data.objects if o.name.startswith("JM_preview")],
          "render left nothing behind in the file")

    m = call("mesh.measure", armature=arm, frames=list(range(1, 25, 2)))
    check("min_height_m" in m["body"], f"mesh.measure body min height {m['body']['min_height_m']} m at frame {m['body']['frame']}")
    summary["mesh_min_height_m"] = m["body"]["min_height_m"]

    snaps = call("snapshot.list", armature=arm)["snapshots"]
    check(len(snaps) == 1, "apply took one snapshot")
    call("snapshot.restore", armature=arm)
    after = action_state(arm)
    check(after == before, "snapshot.restore brings back the previous action and pose exactly")
    check(not [a for a in bpy.data.actions if a.name.startswith("JM_")], "restore removed the applied action and the snapshot copy")
    summary["seconds"] = round(time.time() - t0, 1)
    return summary


def test_measure():
    """mesh.measure against known answers: sink the character 5 cm and push a hand into the chest."""
    print("== mesh.measure", flush=True)
    arm = rigs.load("xbot")
    rig = call("rig.describe", armature=arm)
    hips = "mixamorig:Hips"
    ident = [1, 0, 0, 0]
    feet = {"foot.L": ["mixamorig:LeftFoot", "mixamorig:LeftToeBase"], "foot.R": ["mixamorig:RightFoot", "mixamorig:RightToeBase"]}
    hb = next(b for b in rig["bones"] if b["name"] == hips)
    import numpy as np
    down_local = (np.array(hb["rest"]).T @ np.array([0, 0, -1.0])).tolist()   # world down in the hips rest frame
    def clip_for(depth, slide=0.0):
        side_local = (np.array(hb["rest"]).T @ np.array([1.0, 0, 0])).tolist()
        loc = [[down_local[k] * depth + side_local[k] * slide * f for k in range(3)] for f in range(4)]
        return {"format": "jm.clip/1", "name": "sink", "fps": 24, "frame_count": 4,
                "tracks": [{"bone": hips, "rot": [ident] * 4, "loc": loc}]}
    call("clip.apply", clip=clip_for(0.0), armature=arm, start_frame=1)
    m0 = call("mesh.measure", armature=arm, frames=[1, 2, 3, 4], groups=feet)
    call("clip.apply", clip=clip_for(0.05, slide=0.01), armature=arm, start_frame=1)
    m1 = call("mesh.measure", armature=arm, frames=[1, 2, 3, 4], groups=feet)
    d = m0["groups"]["foot.L"]["min_height_m"] - m1["groups"]["foot.L"]["min_height_m"]
    check(abs(d - 0.05) < 0.001, f"sinking the root 5 cm lowers the measured foot by {d * 100:.2f} cm")
    check(abs(m1["body"]["floor_penetration_m"] - (0.05 - m0["body"]["min_height_m"])) < 0.001,
          f"floor penetration reported as {m1['body']['floor_penetration_m']} m")
    sl = m1["groups"]["foot.L"]["slide_total_m"]
    check(abs(sl - 0.03) < 0.002, f"sliding the root 1 cm per frame for 3 frames is measured as {sl * 100:.2f} cm of foot slide")
    check(m1["groups"]["foot.L"]["contact_runs"] == [[1, 4]], "foot contact run covers all frames")
    # self penetration: rest pose has none, then drive the left hand into the chest
    groups = {"hand.L": ["mixamorig:LeftHand"] + [b["name"] for b in rig["bones"] if b["name"].startswith("mixamorig:LeftHand") and b["name"] != "mixamorig:LeftHand"],
              "torso": ["mixamorig:Spine", "mixamorig:Spine1", "mixamorig:Spine2", "mixamorig:Hips"]}
    call("clip.apply", clip=clip_for(0.0), armature=arm, start_frame=1)
    p0 = call("mesh.measure", armature=arm, frames=[1], groups=groups, pairs=[["hand.L", "torso"]])["self_penetration"]["hand.L>torso"]
    check(p0["verts"] == 0, "rest pose: hand does not penetrate the torso")
    ob = bpy.data.objects[arm]
    # put the hand bone in the middle of the chest (glTF bones are not connected, so it can be moved)
    hand = ob.pose.bones["mixamorig:LeftHand"]
    bpy.context.scene.frame_set(1)
    m = hand.matrix.copy()
    m.translation = ob.pose.bones["mixamorig:Spine2"].head
    hand.matrix = m
    hand.keyframe_insert("location", frame=1)
    bpy.context.scene.frame_set(1)
    best = call("mesh.measure", armature=arm, frames=[1], groups=groups, pairs=[["hand.L", "torso"]])["self_penetration"]["hand.L>torso"]
    check(best["verts"] > 0 and best["max_depth_m"] > 0.005,
          f"a hand moved into the chest is detected (deepest {best['max_depth_m']} m, {best['verts']} hand vertices inside)")


def test_centimetre_rig():
    """A rig whose scene units are centimetres (Unreal/FBX style, ~180 units tall) must still be
    measured and verified in metres: the 1 cm contact tolerance stays 1 cm."""
    print("== centimetre rig", flush=True)
    arm = rigs.load("xbot")
    ob = bpy.data.objects[arm]
    ob.scale = ob.scale * 100.0
    bpy.context.view_layer.update()
    rig = call("rig.describe", armature=arm)
    hz = [b["head"][2] for b in rig["bones"]]
    check(max(hz) - min(hz) > 100, f"test rig is in centimetres ({max(hz) - min(hz):.0f} units tall)")
    check("unit_m" not in rig, "scene states no unit, so the core is left to guess")
    hips = "mixamorig:Hips"
    hb = next(b for b in rig["bones"] if b["name"] == hips)
    import numpy as np
    down_local = (np.array(hb["rest"]).T @ np.array([0, 0, -1.0])).tolist()
    feet = {"foot.L": ["mixamorig:LeftFoot", "mixamorig:LeftToeBase"]}
    def clip_for(depth_units):
        loc = [[down_local[k] * depth_units for k in range(3)] for f in range(2)]
        head = [hb["head"][0] + 1.0, hb["head"][1], hb["head"][2] - depth_units]  # 1 unit (1 cm) off in x on purpose
        return {"format": "jm.clip/1", "name": "sink", "fps": 24, "frame_count": 2, "unit_m": 0.01,
                "tracks": [{"bone": hips, "rot": [[1, 0, 0, 0]] * 2, "loc": loc}],
                "verify": {"frames": [0, 1], "heads": {hips: [head, head]}}}
    r0 = call("clip.apply", clip=clip_for(0.0), armature=arm, start_frame=1)
    m0 = call("mesh.measure", armature=arm, frames=[1, 2], groups=feet)
    r1 = call("clip.apply", clip=clip_for(5.0), armature=arm, start_frame=1)
    m1 = call("mesh.measure", armature=arm, frames=[1, 2], groups=feet)
    check(abs(r1["verify_max_error_m"] - 0.01) < 0.001, f"a 1 cm verify error is reported as {r1['verify_max_error_m']} m")
    check(m1.get("unit_m") == 0.01, f"mesh.measure took the rig as centimetres (unit_m {m1.get('unit_m')})")
    d = m0["groups"]["foot.L"]["min_height_m"] - m1["groups"]["foot.L"]["min_height_m"]
    check(abs(d - 0.05) < 0.001, f"sinking the root 5 cm lowers the measured foot by {d * 100:.2f} cm")
    check(m0["groups"]["foot.L"]["contact_runs"] == [[1, 2]], f"standing foot is in contact (runs {m0['groups']['foot.L']['contact_runs']})")


def test_build_and_stick():
    """rig.build round trip, and the stick-figure preview used when no mesh is bound."""
    print("== rig.build + stick preview", flush=True)
    desc = json.load(open(os.path.join(HERE, "fixtures", "rig_cesium_man.json")))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    b = call("rig.build", rig=desc)
    back = {x["name"]: x for x in call("rig.describe", armature=b["armature"])["bones"]}
    import numpy as np
    err = max(float(np.abs(np.array(x["head"]) - np.array(back[x["name"]]["head"])).max()) for x in desc["bones"])
    rerr = max(float(np.abs(np.array(x["rest"]) - np.array(back[x["name"]]["rest"])).max()) for x in desc["bones"])
    check(err < 1e-4 and rerr < 1e-4, f"rig.build then rig.describe gives the same heads and rest axes (max diff {max(err, rerr):.1e})")
    clip = synth.make_clip(call("rig.describe", armature=b["armature"]), frames=8, name="stick")
    res = call("clip.apply", clip=clip, armature=b["armature"])
    check(res["verify_max_error_m"] < 0.001, "clip applies and verifies on the built rig")
    r = call("render.views", armature=b["armature"], frames=[1, 5], views=["front", "side"], size=128, out_dir=os.path.join(OUT, "stick"))
    check(os.path.getsize(r["images"][0]["path"]) > 2000 and r["notes"], "stick-figure preview renders and says it is a stick figure")
    check(not [m for m in bpy.data.meshes if m.name.startswith("JM_preview")], "stick preview left no meshes behind")
    # a character facing +Y: turn the rig object around; with facing="+Y" its three-quarter view
    # must show the same silhouette as the unturned rig's plain three-quarter view
    import numpy as np
    from justmove_bridge import render as _render
    def mask(**kw):
        r = call("render.views", armature=b["armature"], frames=[5], views=["three_quarter"], size=256, samples=64,
                 out_dir=os.path.join(OUT, "facing"), **kw)
        px = _render._read_png(r["images"][0]["path"])
        m = (px[..., 0] - px[..., 2]) > 0.2             # the orange clay, not the grey floor or sky
        d = m.copy()                                    # grow by 2 px: the stick figure is thin
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                d |= np.roll(np.roll(m, dy, 0), dx, 1)
        return d
    def iou(a, c):
        return float((a & c).sum()) / max(1.0, float((a | c).sum()))
    plain = mask()
    ob = bpy.data.objects[b["armature"]]
    ob.rotation_euler[2] += 3.14159265
    bpy.context.view_layer.update()
    turned, wrong = mask(facing="+Y"), mask()
    ob.rotation_euler[2] -= 3.14159265
    bpy.context.view_layer.update()
    same, other = iou(plain, turned), iou(plain, wrong)
    # Cycles noise on a thin stick figure keeps the overlap of two identical views near 0.84 at 64
    # samples; turning the wrong way gives under 0.1
    check(plain.sum() > 200 and same > 0.75 and same > other + 0.5,
          f"facing=+Y shows a turned-around character from its own front (silhouette overlap {same:.3f}; without it {other:.3f})")

    # MP4 preview of the whole clip
    vid = os.path.join(OUT, "stick", "preview.mp4")
    os.makedirs(os.path.dirname(vid), exist_ok=True)
    with open(vid, "wb") as fh:
        fh.write(b"stale")
    v = call("render.video", armature=b["armature"], frame_start=1, frame_end=8, views=["three_quarter", "side"], size=96, out_path=vid)
    clipm = bpy.data.movieclips.load(v["path"])
    n, size = clipm.frame_duration, tuple(clipm.size)
    bpy.data.movieclips.remove(clipm)
    check(v["frames"] == 8 and n == 8 and size == (196, 96) and os.path.getsize(vid) > 1000,
          f"render.video writes an MP4 with every frame and both views side by side ({n} frames, {size[0]}x{size[1]}, {v['seconds']} s)")
    check("JM_video_tmp" not in bpy.data.scenes and "JM_preview_tmp" not in bpy.data.scenes, "render.video left no scenes behind")
    try:
        call("render.video", armature=b["armature"], frame_start=5, frame_end=1)
        check(False, "render.video rejects an empty frame range")
    except RuntimeError:
        check(True, "render.video rejects an empty frame range")


def test_mesh_export():
    """mesh.export: skinning the exported rest mesh by hand must reproduce Blender's deformed mesh."""
    print("== mesh.export", flush=True)
    import numpy as np
    arm = rigs.load("cesium_man")
    rig = call("rig.describe", armature=arm)
    r = call("mesh.export", armature=arm, path=os.path.join(OUT, "mesh_cesium_man.json"))
    mesh = json.load(open(r["path"]))
    V = np.array(mesh["vertices"]); T = np.array(mesh["triangles"])
    W = np.array(mesh["skin"]["weights"]); I = np.array(mesh["skin"]["indices"])
    check(mesh["format"] == "jm.mesh/1" and T.max() < len(V) and len(W) == len(V), f"export has {len(V)} vertices, {len(T)} triangles, {len(mesh['skin']['bones'])} bones")
    check(float(np.abs(W.sum(axis=1) - 1).max()) < 0.01, "weights are normalised")
    clip = synth.make_clip(rig, frames=6, name="skin")
    call("clip.apply", clip=clip, armature=arm, start_frame=1)
    # linear blend skinning from the description + clip, no Blender
    names, by = synth.order(rig)
    tm = {t["bone"]: t for t in clip["tracks"]}
    f = 3
    pose = {}
    for n in names:
        basis = np.eye(4)
        if n in tm:
            basis[:3, :3] = synth.qmat(tm[n]["rot"][f])
            if tm[n].get("loc"):
                basis[:3, 3] = tm[n]["loc"][f]
        p = by[n]["parent"]
        pose[n] = (synth.rest4(by[n]) if p is None else pose[p] @ np.linalg.inv(synth.rest4(by[p])) @ synth.rest4(by[n])) @ basis
    skin = [pose[b] @ np.linalg.inv(synth.rest4(by[b])) for b in mesh["skin"]["bones"]]
    Vh = np.c_[V, np.ones(len(V))]
    out = np.zeros((len(V), 3))
    for k in range(4):
        M = np.array([skin[i] for i in I[:, k]])
        out += W[:, k:k + 1] * np.einsum("nij,nj->ni", M, Vh)[:, :3]
    bpy.context.scene.frame_set(1 + f)
    dg = bpy.context.evaluated_depsgraph_get()
    from justmove_bridge import render as _r, rig as _rig
    actual = _r._eval_points(_rig.bound_meshes(bpy.data.objects[arm]), dg)
    err = float(np.linalg.norm(out - actual, axis=1).max())
    check(err < 0.002, f"skinning the export outside Blender matches Blender's deformed mesh (max {err * 1000:.2f} mm)")
    r2 = call("mesh.export", armature=arm, max_triangles=500, path=os.path.join(OUT, "mesh_small.json"))
    check(r2["triangles"] <= 500 and "holes" in r2["note"], "max_triangles is honoured and the note says how")


def test_addon():
    print("== add-on", flush=True)
    import justmove_bridge
    try:
        justmove_bridge.register()
        ok = hasattr(bpy.ops.justmove, "start") and "JM_PT_panel" in dir(bpy.types)
        justmove_bridge.unregister()
    except Exception as e:
        ok = False
        print("   ", e)
    check(ok, "add-on registers and unregisters its operators and panel")


def test_headless():
    """Real process, real socket: start headless.py, talk to it, shut it down."""
    import socket
    import subprocess
    print("== headless server", flush=True)
    srv = socket.socket(); srv.bind(("127.0.0.1", 0)); port = srv.getsockname()[1]; srv.close()
    script = os.path.join(os.path.dirname(HERE), "headless.py")
    args = ["--port", str(port), "--open", rigs.fetch("cesium_man")]
    # inside Blender, sys.executable is Blender's bundled python, which has no bpy: start Blender itself
    cmd = ([bpy.app.binary_path, "-b", "--factory-startup", "--python", script, "--"] + args
           if bpy.app.binary_path else [sys.executable, script] + args)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    ready = False
    t0 = time.time()
    while time.time() - t0 < 60:
        line = proc.stdout.readline()
        if "JM_BRIDGE_READY" in line:
            ready = True
            break
        if not line and proc.poll() is not None:
            break
    check(ready, "headless.py prints JM_BRIDGE_READY")
    if ready:
        c = socket.create_connection(("127.0.0.1", port)); f = c.makefile("rwb")
        def rpc(i, m, **p):
            f.write((json.dumps({"id": i, "method": m, "params": p}) + "\n").encode()); f.flush()
            return json.loads(f.readline())
        r = rpc(1, "rig.describe")
        check(r["ok"] and r["result"]["format"] == "jm.rig/1" and len(r["result"]["bones"]) == 19, "rig.describe over the socket")
        clip = synth.make_clip(r["result"], frames=8, name="sock")
        r = rpc(2, "clip.apply", clip=clip)
        check(r["ok"] and r["result"]["verify_max_error_m"] < 0.001, "clip.apply over the socket verifies")
        r = rpc(3, "shutdown")
        check(r["ok"], "shutdown accepted")
        c.close()
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        proc.kill()
    check(proc.returncode == 0, "headless server exits cleanly")


def test_errors():
    print("== errors", flush=True)
    r = server.handle({"id": 9, "method": "nope"})
    check(r["ok"] is False and "unknown method" in r["error"], "unknown method is an error, not a crash")
    r = server.handle({"id": 9, "method": "clip.apply", "params": {"clip": {"format": "jm.clip/1", "tracks": [{"bone": "NoSuchBone", "rot": [[1, 0, 0, 0]]}]}}})
    check(r["ok"] is False and "NoSuchBone" in r["error"], "clip naming a missing bone is refused and names it")
    r = server.handle({"id": 9, "method": "clip.apply", "params": {"clip": {"format": "other"}}})
    check(r["ok"] is False, "wrong clip format is refused")


def test_socket():
    import socket
    import threading
    print("== socket", flush=True)
    s = server.Server(port=0)
    s.sock = None
    srv = socket.socket(); srv.bind(("127.0.0.1", 0)); port = srv.getsockname()[1]; srv.close()
    s.port = port
    s.start()
    got = {}

    def client():
        c = socket.create_connection(("127.0.0.1", port))
        f = c.makefile("rwb")
        for i, m in enumerate(["ping", "scene.info"]):
            f.write((json.dumps({"id": i, "method": m}) + "\n").encode()); f.flush()
            got[m] = json.loads(f.readline())
        c.close()
    th = threading.Thread(target=client); th.start()
    t0 = time.time()
    while th.is_alive() and time.time() - t0 < 10:
        s.poll(0.05)
    th.join(1)
    s.stop()
    check(got.get("ping", {}).get("ok") and got["ping"]["result"]["host"] == "blender", "ping over TCP NDJSON")
    check(got.get("scene.info", {}).get("id") == 1, "responses come back in order with their ids")


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    keys = argv or rigs.ALL
    os.makedirs(OUT, exist_ok=True)
    results = []
    for k in keys:
        try:
            results.append(test_rig(k))
        except Exception as e:
            import traceback; traceback.print_exc()
            FAILS.append(f"{k}: crashed: {e}")
            results.append({"rig": k, "crashed": str(e)})
    if not argv:
        test_measure()
        test_centimetre_rig()
        test_build_and_stick()
        test_mesh_export()
        test_addon()
        test_headless()
    test_errors()
    test_socket()
    with open(os.path.join(OUT, "summary.json"), "w") as fh:
        json.dump({"results": results, "failures": FAILS}, fh, indent=1)
    print(f"\n{len(FAILS)} failures")
    for f in FAILS:
        print("  -", f)
    sys.exit(1 if FAILS else 0)

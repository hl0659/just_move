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
    if key == "rigify":
        # mark the feet as contacts so the legs go through IK controls
        clip["contacts"] = [{"effector": f"foot.{s}", "bone": f"DEF-foot.{s}", "start": 0, "end": 23} for s in "LR"]
    res = call("clip.apply", clip=clip, armature=arm, start_frame=1)
    if key == "rigify":
        ob = bpy.data.objects[arm]
        paths = {fc.data_path for fc in _fcurves(ob.animation_data.action)}
        check(any('"foot_ik.L"' in p and p.endswith("location") for p in paths), "Rigify legs keyed on IK foot controls")
        check(any('"upper_arm_fk.L"' in p for p in paths), "Rigify arms keyed on FK controls")
        check(not any('"DEF-' in p or '"ORG-' in p or '"MCH-' in p for p in paths), "no keys on deform or mechanism bones")
    print("  apply:", json.dumps({k: res[k] for k in res if k not in ("notes", "props_set")})[:900], flush=True)
    for n in res.get("notes", []):
        print("  note:", n)
    for w in res.get("warnings", []):
        print("  warning:", w)
    check(res["frames"] == [1, 24], "frames reported as scene frames")
    check(res["verify_points"] > 0, f"verify compared {res['verify_points']} predicted head positions")
    tol = 0.001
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
    test_errors()
    test_socket()
    with open(os.path.join(OUT, "summary.json"), "w") as fh:
        json.dump({"results": results, "failures": FAILS}, fh, indent=1)
    print(f"\n{len(FAILS)} failures")
    for f in FAILS:
        print("  -", f)
    sys.exit(1 if FAILS else 0)

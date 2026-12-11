"""Acceptance: apply the core's clips to real rigs and report what happened.

  python blender/tests/acceptance.py <clips dir> [--out blender/acceptance] [--ik auto|none|legs|all] [rig ...]

Expects <clips dir>/<clipname>_<rig>.clip.json for each rig in tests/rigs.py.
Writes per rig a contact sheet PNG and one report.json with the numbers the
bridge measured. Nothing here judges whether the motion is good; it records
whether the rig did what the clip says, and what the mesh did."""
import argparse
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
import bpy  # noqa: E402
from justmove_bridge import server  # noqa: E402
import rigs  # noqa: E402


def call(method, **params):
    r = server.handle({"id": 1, "method": method, "params": params})
    if not r["ok"]:
        raise RuntimeError(f"{method}: {r['error']}")
    return r["result"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("clips")
    ap.add_argument("rigs", nargs="*")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(HERE), "acceptance"))
    ap.add_argument("--ik", default="none")
    ap.add_argument("--size", type=int, default=320)
    ap.add_argument("--save-blend", action="store_true")
    a = ap.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:])
    os.makedirs(a.out, exist_ok=True)
    report = {}
    for key in a.rigs or rigs.ALL:
        built = None
        if key.endswith(".json"):
            # a rig that exists only as a jm.rig/1 description: build its bones
            built, key = key, os.path.basename(key)[len("rig_"):-len(".json")]
        hits = glob.glob(os.path.join(a.clips, f"*_{key}.clip.json"))
        if not hits:
            report[key] = {"error": "no clip for this rig"}
            continue
        clip = json.load(open(hits[0]))
        if built:
            bpy.ops.wm.read_factory_settings(use_empty=True)
            arm = call("rig.build", rig=built)["armature"]
        else:
            arm = rigs.load(key)
        n = clip["frame_count"]
        res = call("clip.apply", clip=clip, armature=arm, start_frame=1, ik=a.ik)
        marks = [1 + int(m["frame"]) for m in clip.get("markers") or []]
        frames = sorted(set([1, n] + marks + [1 + round(n * k / 7) for k in range(1, 7)]))
        frames = [min(max(1, f), n) for f in frames]
        if len(frames) > 8:
            keep = set([1, n] + marks)
            rest = [f for f in frames if f not in keep]
            frames = sorted(keep | set(rest[::2]))[:8]
        rr = call("render.views", armature=arm, frames=frames, views=["front", "side", "three_quarter"],
                  size=a.size, out_dir=os.path.join(a.out, "_tmp_" + key), sheet_format="jpg")
        sheet = os.path.join(a.out, f"{clip['name']}_{key}.jpg")
        os.replace(rr["images"][0]["path"], sheet)
        try:
            os.rmdir(os.path.join(a.out, "_tmp_" + key))
        except OSError:
            pass
        groups = {}
        ob = bpy.data.objects[arm]
        for c in clip.get("contacts") or []:
            b = c["bone"]
            fam = [b] + [x.name for x in ob.data.bones[b].children_recursive if x.use_deform]
            groups[c["effector"]] = fam
        if built:
            m = {"skipped": "bones only, no mesh to measure", "body": None, "groups": None}
        else:
            m = call("mesh.measure", armature=arm, frames=list(range(1, n + 1)), groups=groups)
        entry = {
            "clip": os.path.basename(hits[0]),
            "apply": {k: v for k, v in res.items() if k != "props_set"},
            "sheet": os.path.basename(sheet),
            "sheet_rows_frames": frames,
            "sheet_cols_views": ["front", "side", "three_quarter"],
            "render_seconds": rr["seconds"], "render_engine": rr["engine"],
            "mesh": m,
        }
        report[key] = entry
        if a.save_blend:
            call("file.save", path=os.path.join(a.out, f"{clip['name']}_{key}.blend"))
        print(f"== {key}: verify_max_error_m={res['verify_max_error_m']} mode={res['mode']} "
              f"apply={res['seconds']}s render={rr['seconds']}s", flush=True)
        for k in ("control_follow_worst", "control_follow_over_tolerance", "notes", "warnings"):
            if res.get(k):
                print("  ", k, json.dumps(res[k])[:1200], flush=True)
        print("   mesh:", json.dumps({"body": m["body"], "groups": m["groups"]})[:900], flush=True)
        for nn in rr.get("notes") or []:
            print("   render note:", nn)
        entry["render_notes"] = rr.get("notes")
    with open(os.path.join(a.out, "report.json"), "w") as fh:
        json.dump(report, fh, indent=1)


if __name__ == "__main__":
    main()

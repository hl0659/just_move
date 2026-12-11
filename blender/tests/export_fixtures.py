"""Write rig descriptions and mesh exports for the test rigs.

  python blender/tests/export_fixtures.py

Committed to tests/fixtures/: every rig_*.json (bone names and positions only), and mesh_*.json only where the
license allows redistribution (CesiumMan, CC BY 4.0 (c) Cesium; the Rigify stand-in body, built by this repo).
Xbot (Mixamo, Adobe) and Seed-san (VRM Public License) meshes go to tests/.cache/ and are not committed."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from justmove_bridge import server  # noqa: E402
import rigs  # noqa: E402

REDISTRIBUTABLE = {"cesium_man", "rigify"}

for key in rigs.ALL:
    arm = rigs.load(key)
    r = server.handle({"id": 1, "method": "rig.describe", "params": {"armature": arm}})["result"]
    with open(os.path.join(HERE, "fixtures", f"rig_{key}.json"), "w") as fh:
        json.dump(r, fh, separators=(",", ":"))
    out = os.path.join(HERE, "fixtures" if key in REDISTRIBUTABLE else ".cache", f"mesh_{key}.json")
    m = server.handle({"id": 2, "method": "mesh.export", "params": {"armature": arm, "path": out}})
    print(key, len(r["bones"]), "bones;", m["result"] if m["ok"] else m["error"], flush=True)

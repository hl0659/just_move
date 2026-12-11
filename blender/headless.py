# SPDX-License-Identifier: GPL-3.0-or-later
"""Run the bridge without the Blender UI.

  blender -b character.blend --python blender/headless.py -- [--port 9877] [--open model.glb]
  python blender/headless.py --open model.glb        (with the `bpy` pip module)

Serves the same socket protocol as the add-on until it receives {"method": "shutdown"}.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy  # noqa: E402
from justmove_bridge import server  # noqa: E402


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else (
        sys.argv[1:] if not bpy.app.binary_path or os.path.basename(sys.argv[0]) == "headless.py" else [])
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--open", default=None, help=".blend / .glb / .gltf / .vrm / .fbx to load first")
    ap.add_argument("--empty", action="store_true", help="start from an empty file")
    a = ap.parse_args(argv)
    if a.empty or (a.open and not a.open.lower().endswith(".blend")):
        bpy.ops.wm.read_factory_settings(use_empty=True)
    if a.open:
        r = server.handle({"id": 0, "method": "file.open", "params": {"path": os.path.abspath(a.open)}})
        if not r["ok"]:
            print("JM_BRIDGE_ERROR", r["error"], flush=True)
            sys.exit(2)
    s = server.Server(a.port)
    port = s.start()
    print(f"JM_BRIDGE_READY 127.0.0.1:{port}", flush=True)
    s.serve_forever()


if __name__ == "__main__":
    main()

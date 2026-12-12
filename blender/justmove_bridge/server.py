# SPDX-License-Identifier: GPL-3.0-or-later
"""Bridge socket (CONTRACT.md section 6): newline-delimited JSON over TCP on
127.0.0.1. The core is the client. All Blender work happens on Blender's main
thread: in the UI a timer polls the socket, headless a plain loop does."""
import json
import os
import select
import socket
import traceback
import bpy

from . import rig, apply, render, measure, snapshot

BRIDGE_VERSION = "0.1"
DEFAULT_PORT = 9877


def _arm(p):
    return rig.get_armature(p.get("armature"))


def m_ping(p):
    return {"host": "blender", "version": bpy.app.version_string, "bridge": BRIDGE_VERSION,
            "background": bool(bpy.app.background), "methods": sorted(METHODS)}


def m_scene_info(p):
    return rig.scene_info()


def m_rig_describe(p):
    return rig.describe(_arm(p))


def m_clip_apply(p):
    clip = p.get("clip")
    if isinstance(clip, str):
        with open(clip, "r", encoding="utf-8") as fh:
            clip = json.load(fh)
    if not isinstance(clip, dict):
        raise ValueError("params.clip must be a jm.clip/1 object or a path to one")
    return apply.apply_clip(_arm(p), clip, action=p.get("action"), start_frame=p.get("start_frame"),
                            replace=p.get("replace", True), controls=p.get("controls"),
                            take_snapshot=p.get("snapshot", True), ik=p.get("ik", "none"))


def m_render_views(p):
    return render.render_views(_arm(p), frames=p.get("frames"), views=p.get("views"),
                               size=p.get("size", 512), sheet=p.get("sheet", True),
                               engine=p.get("engine", "auto"), out_dir=p.get("out_dir"),
                               shading=p.get("shading", "clay"), samples=p.get("samples", 8),
                               sheet_format=p.get("sheet_format", "png"), facing=p.get("facing", "-Y"))


def m_render_video(p):
    return render.render_video(_arm(p), frame_start=p.get("frame_start"), frame_end=p.get("frame_end"),
                               views=p.get("views"), size=p.get("size", 384), engine=p.get("engine", "auto"),
                               out_path=p.get("out_path"), shading=p.get("shading", "clay"),
                               samples=p.get("samples", 8), facing=p.get("facing", "-Y"),
                               step=p.get("step", 1))


def m_pose_readback(p):
    return apply.readback(_arm(p), frames=p.get("frames"), bones=p.get("bones"))


def m_mesh_measure(p):
    return measure.measure(_arm(p), frames=p.get("frames"), groups=p.get("groups"), pairs=p.get("pairs"),
                           floor_z=p.get("floor_z", 0.0), contact_eps=p.get("contact_eps", 0.01),
                           unit_m=p.get("unit_m"))


def m_mesh_export(p):
    return measure.export_mesh(_arm(p), max_triangles=p.get("max_triangles", 30000), path=p.get("path"))


def m_snapshot_take(p):
    return snapshot.take(_arm(p), label=p.get("label", ""))


def m_snapshot_list(p):
    return {"snapshots": snapshot.listing(_arm(p))}


def m_snapshot_restore(p):
    return snapshot.restore(_arm(p), p.get("id"))


def m_rig_build(p):
    desc = p.get("rig")
    if isinstance(desc, str):
        with open(desc, "r", encoding="utf-8") as fh:
            desc = json.load(fh)
    return rig.build(desc, p.get("name"))


def m_file_open(p):
    path = p["path"]
    ext = os.path.splitext(path)[1].lower()
    if ext == ".blend":
        bpy.ops.wm.open_mainfile(filepath=path)
    elif ext in (".glb", ".gltf", ".vrm"):
        bpy.ops.import_scene.gltf(filepath=path)
    elif ext == ".fbx":
        bpy.ops.import_scene.fbx(filepath=path)
    else:
        raise ValueError(f"cannot open {ext!r} files; use .blend, .glb, .gltf, .vrm or .fbx")
    return rig.scene_info()


def m_file_save(p):
    path = p.get("path") or bpy.data.filepath
    if not path:
        raise ValueError("file has never been saved; give a path")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    return {"path": path}


METHODS = {
    "ping": m_ping,
    "scene.info": m_scene_info,
    "rig.describe": m_rig_describe,
    "clip.apply": m_clip_apply,
    "render.views": m_render_views,
    "render.video": m_render_video,
    "pose.readback": m_pose_readback,
    # bridge extensions (not in CONTRACT.md v1)
    "mesh.measure": m_mesh_measure,
    "mesh.export": m_mesh_export,
    "snapshot.take": m_snapshot_take,
    "snapshot.list": m_snapshot_list,
    "snapshot.restore": m_snapshot_restore,
    "rig.build": m_rig_build,
    "file.open": m_file_open,
    "file.save": m_file_save,
}


def handle(req):
    rid = req.get("id") if isinstance(req, dict) else None
    try:
        if not isinstance(req, dict) or "method" not in req:
            raise ValueError("request must be an object with a method")
        fn = METHODS.get(req["method"])
        if fn is None:
            raise ValueError(f"unknown method {req['method']!r}; have {sorted(METHODS)}")
        return {"id": rid, "ok": True, "result": fn(req.get("params") or {})}
    except Exception as e:  # report, never crash the host
        traceback.print_exc()
        return {"id": rid, "ok": False, "error": f"{type(e).__name__}: {e}"}


class Server:
    def __init__(self, port=None):
        self.port = int(port or os.environ.get("JM_BRIDGE_PORT") or DEFAULT_PORT)
        self.sock = None
        self.clients = {}
        self.stop_requested = False

    def start(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            # Windows: SO_REUSEADDR there lets a second Blender bind the same port too, and the
            # core's requests then go to whichever one Windows picks. Exclusive use makes the
            # second instance fail to start instead.
            s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("127.0.0.1", self.port))
        s.listen(4)
        s.setblocking(False)
        self.sock = s
        return self.port

    def stop(self):
        for c in list(self.clients):
            try:
                c.close()
            except OSError:
                pass
        self.clients.clear()
        if self.sock:
            self.sock.close()
            self.sock = None

    def poll(self, timeout=0.0):
        if self.sock is None:
            return
        rl, _, _ = select.select([self.sock] + list(self.clients), [], [], timeout)
        for s in rl:
            if s is self.sock:
                c, _ = s.accept()
                c.setblocking(False)
                self.clients[c] = b""
                continue
            try:
                data = s.recv(1 << 20)
            except BlockingIOError:
                continue
            except OSError:
                data = b""
            if not data:
                self.clients.pop(s, None)
                s.close()
                continue
            buf = self.clients[s] + data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    req = json.loads(line.decode("utf-8"))
                except Exception as e:
                    resp = {"id": None, "ok": False, "error": f"bad JSON: {e}"}
                else:
                    if isinstance(req, dict) and req.get("method") == "shutdown" and bpy.app.background:
                        resp = {"id": req.get("id"), "ok": True, "result": {"stopping": True}}
                        self.stop_requested = True
                    else:
                        resp = handle(req)
                s.setblocking(True)
                try:
                    s.sendall((json.dumps(resp, separators=(",", ":")) + "\n").encode("utf-8"))
                finally:
                    s.setblocking(False)
            if s in self.clients:
                self.clients[s] = buf

    def serve_forever(self):
        while not self.stop_requested:
            self.poll(0.25)
        self.stop()


_server = None


def _tick():
    if _server is None:
        return None
    try:
        _server.poll(0.0)
    except Exception:
        traceback.print_exc()
    return 0.05


def start_ui_server(port=None):
    global _server
    if _server is not None:
        return _server.port
    _server = Server(port)
    _server.start()
    bpy.app.timers.register(_tick, persistent=True)
    return _server.port


def stop_ui_server():
    global _server
    if _server is not None:
        if bpy.app.timers.is_registered(_tick):
            bpy.app.timers.unregister(_tick)
        _server.stop()
        _server = None


def is_running():
    return _server is not None

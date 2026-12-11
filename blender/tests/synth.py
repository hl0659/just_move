"""Test-only reference: build a jm.clip/1 for any jm.rig/1 and predict bone head
positions with the CONTRACT.md section 5 formula, independently of Blender.
This stands in for the Rust core until its real clips exist, and stays as a
cross-check of the bridge against the written contract."""
import math
import numpy as np

SKIP = ("lip", "brow", "lid", "nose", "ear.", "DEF-ear", "cheek", "chin", "jaw", "tongue", "teeth", "forehead",
        "temple", "eye", "breast", "hair", "bag", "wire", "pole", "robo", "heel", "pelvis", "palm")


def qmat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axis_quat(axis, ang):
    s = math.sin(ang / 2)
    return [math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s]


def rest4(b):
    m = np.eye(4)
    m[:3, :3] = np.array(b["rest"])
    m[:3, 3] = b["head"]
    return m


def order(rig):
    by = {b["name"]: b for b in rig["bones"]}
    out, seen = [], set()

    def visit(n):
        if n in seen:
            return
        p = by[n]["parent"]
        if p:
            visit(p)
        seen.add(n)
        out.append(n)
    for b in rig["bones"]:
        visit(b["name"])
    return out, by


def make_clip(rig, frames=24, amp_deg=28.0, name="synth", max_tracks=40, twist=True, exclude=(), bend_only=()):
    names, by = order(rig)
    kids = {n: 0 for n in names}
    for n in names:
        p = by[n]["parent"]
        while p:
            kids[p] += 1
            p = by[p]["parent"]
    length = lambda b: float(np.linalg.norm(np.array(b["tail"]) - np.array(b["head"])))
    cands = [n for n in names if by[n].get("deform", True) and length(by[n]) > 0.03
             and not any(k in n.lower() for k in SKIP)
             and not n.rsplit(".", 1)[-1].isdigit() or n.startswith("DEF-spine")]
    cands = [n for n in cands if by[n].get("deform", True) and n not in exclude][:max_tracks]
    root = max(cands, key=lambda n: kids[n])
    tracks = []
    for k, n in enumerate(cands):
        rot = []
        for f in range(frames):
            ph = 2 * math.pi * f / frames
            a = math.radians(amp_deg) * math.sin(ph + k * 0.7) * (0.35 if n == root else 1.0)
            ax = [(1, 0, 0), (0, 0, 1), (0.6, 0, 0.8)][k % 3]
            if twist and k % 4 == 0:
                ax = (0.5, 0.5, 0.7071)
            if any(k in n for k in bend_only):
                ax = (1, 0, 0)
            q = axis_quat(ax, a)
            rot.append([round(x, 7) for x in q])
        t = {"bone": n, "rot": rot}
        if n == root:
            # loc is in the bone's rest frame; bone +Y is head->tail
            t["loc"] = [[0.03 * math.sin(2 * math.pi * f / frames), -0.05 * (1 - math.cos(2 * math.pi * f / frames)), 0.0]
                        for f in range(frames)]
        tracks.append(t)
    clip = {"format": "jm.clip/1", "name": name, "fps": 24, "frame_count": frames,
            "rig_name": rig["name"], "tracks": tracks}
    vf = sorted({0, frames // 4, frames // 2, (3 * frames) // 4, frames - 1})
    heads = predict_heads(rig, clip, vf)
    ends = [n for n in cands if kids[n] <= 3 or n == root]
    clip["verify"] = {"frames": vf, "heads": {n: heads[n] for n in cands}}
    return clip


def predict_heads(rig, clip, frames):
    names, by = order(rig)
    tmap = {t["bone"]: t for t in clip["tracks"]}
    rest = {n: rest4(by[n]) for n in names}
    rest_inv = {n: np.linalg.inv(rest[n]) for n in names}
    out = {n: [] for n in names}
    for f in frames:
        pose = {}
        for n in names:
            basis = np.eye(4)
            t = tmap.get(n)
            if t is not None:
                if t.get("rot"):
                    basis[:3, :3] = qmat(t["rot"][f])
                if t.get("loc"):
                    basis[:3, 3] = t["loc"][f]
            p = by[n]["parent"]
            if p is None:
                pose[n] = rest[n] @ basis
            else:
                pose[n] = pose[p] @ rest_inv[p] @ rest[n] @ basis
            out[n].append([float(x) for x in pose[n][:3, 3]])
    return out

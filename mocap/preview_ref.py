#!/usr/bin/env python3
"""Draw a jm.ref/1 file as stick figures (front and side view) on a contact
sheet, optionally next to the matching video frames. A quick visual check
that needs no Blender.  Requires: opencv-python-headless, numpy.

  python preview_ref.py roar.json -o roar_sheet.png [--video roar.mp4 --start 0] [--frames 0,15,30]
"""
import argparse
import json
import sys

import cv2
import numpy as np

EDGES = [
    ("hips", "spine"), ("spine", "chest"), ("chest", "neck"), ("neck", "head"),
    ("chest", "upper_arm.L"), ("upper_arm.L", "lower_arm.L"), ("lower_arm.L", "hand.L"),
    ("chest", "upper_arm.R"), ("upper_arm.R", "lower_arm.R"), ("lower_arm.R", "hand.R"),
    ("hips", "upper_leg.L"), ("upper_leg.L", "lower_leg.L"), ("lower_leg.L", "foot.L"), ("foot.L", "toe_tip.L"),
    ("hips", "upper_leg.R"), ("upper_leg.R", "lower_leg.R"), ("lower_leg.R", "foot.R"), ("foot.R", "toe_tip.R"),
]


def colour(a, b):
    if a.endswith(".L") or b.endswith(".L"):
        return (60, 60, 230)  # left = red (BGR)
    if a.endswith(".R") or b.endswith(".R"):
        return (230, 140, 40)  # right = blue
    return (40, 40, 40)


def draw(points, f, axis, size, centre, span, contacts):
    """axis 0: front view (looking along +Y, character's left on image right is flipped so it reads like a mirror-free front view);
    axis 1: side view (looking along -X, character faces left)."""
    img = np.full((size, size, 3), 255, np.uint8)
    scale = 0.9 * size / span

    def px(p):
        h = -p[0] if axis == 0 else p[1]
        return int(size / 2 + (h - (-centre[0] if axis == 0 else centre[1])) * scale), int(size * 0.95 - p[2] * scale)

    cv2.line(img, (0, int(size * 0.95)), (size, int(size * 0.95)), (170, 170, 170), 1)
    for a, b in EDGES:
        if a in points and b in points:
            cv2.line(img, px(points[a][f]), px(points[b][f]), colour(a, b), 3, cv2.LINE_AA)
    if "head" in points:
        cv2.circle(img, px(points["head"][f]), int(0.09 * scale), (40, 40, 40), 2, cv2.LINE_AA)
    for c in contacts:
        if c["start"] <= f <= c["end"] and c["effector"] in points:
            cv2.circle(img, px(points[c["effector"]][f]), 7, (40, 170, 40), -1, cv2.LINE_AA)
    cv2.putText(img, "front" if axis == 0 else "side", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (90, 90, 90), 1, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("ref")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--video", help="source video, to show the matching frames")
    ap.add_argument("--start", type=float, default=0.0, help="video time of ref frame 0, seconds")
    ap.add_argument("--frames", help="comma-separated ref frames (default: the ref's keys, else 6 evenly spaced)")
    ap.add_argument("--size", type=int, default=320)
    a = ap.parse_args()

    ref = json.load(open(a.ref, encoding="utf-8"))
    if ref.get("format") != "jm.ref/1":
        sys.exit("not a jm.ref/1 file")
    pts = ref["points"]
    n = ref["frame_count"]
    if a.frames:
        frames = [int(x) for x in a.frames.split(",")]
    elif ref.get("keys"):
        frames = ref["keys"]
        if len(frames) > 8:
            frames = [frames[round(i * (len(frames) - 1) / 7)] for i in range(8)]
    else:
        frames = [round(i * (n - 1) / 5) for i in range(6)]
    frames = [f for f in frames if 0 <= f < n]

    allp = np.array([pts[k] for k in pts])  # joints x frames x 3
    hips = np.array(pts["hips"])
    reach = float(np.abs(allp[..., :2] - hips[None, :, :2]).max())  # widest horizontal reach from the hips
    span = max(float(allp[..., 2].max()) * 1.05, 2.1 * reach, 1.0)
    cap = cv2.VideoCapture(a.video) if a.video else None
    cols = []
    for f in frames:
        centre = pts["hips"][f]
        tiles = []
        if cap is not None:
            cap.set(cv2.CAP_PROP_POS_MSEC, (a.start + f / ref["fps"]) * 1000.0)
            ok, bgr = cap.read()
            tile = np.full((a.size, a.size, 3), 255, np.uint8)
            if ok:
                s = a.size / max(bgr.shape[:2])
                small = cv2.resize(bgr, (int(bgr.shape[1] * s), int(bgr.shape[0] * s)))
                y0 = (a.size - small.shape[0]) // 2
                x0 = (a.size - small.shape[1]) // 2
                tile[y0:y0 + small.shape[0], x0:x0 + small.shape[1]] = small
            tiles.append(tile)
        tiles.append(draw(pts, f, 0, a.size, centre, span, ref.get("contacts", [])))
        tiles.append(draw(pts, f, 1, a.size, centre, span, ref.get("contacts", [])))
        col = np.vstack(tiles)
        cv2.putText(col, f"f{f} {f / ref['fps']:.2f}s", (8, a.size - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        cols.append(col)
    cv2.imwrite(a.out, np.hstack(cols))
    print(f"{len(frames)} frames -> {a.out}")


if __name__ == "__main__":
    main()

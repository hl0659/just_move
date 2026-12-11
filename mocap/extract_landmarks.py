#!/usr/bin/env python3
"""Video -> per-frame 3D body landmarks (JSON), using MediaPipe Pose Landmarker.

This is deliberately the ONLY Python in the video-to-motion path besides the
Blender add-on: it runs the neural pose estimator and dumps raw landmarks.
All solving (rotations, root motion, contacts, cleanup, key reduction) is done
by the Rust crate `jm-mocap`.

Backend: MediaPipe Pose Landmarker "heavy" (BlazePose GHUM 3D).
  code:  Apache-2.0 (google-ai-edge/mediapipe)
  model: Apache-2.0 per Google's model card
         https://storage.googleapis.com/mediapipe-assets/Model%20Card%20BlazePose%20GHUM%203D.pdf
Limits (see SHORTCUTS.md): single person, body only (no fingers beyond
thumb/index/pinky knuckles, no face), depth is a monocular estimate.

Output schema ("jm-landmarks/1"):
{
  "schema": "jm-landmarks/1",
  "backend": "mediapipe-pose-landmarker-heavy",
  "source": "<video file name>",
  "fps": <float>, "width": <int>, "height": <int>,
  "landmark_names": [33 names],
  "frames": [
    {"t": <seconds>,
     "world": [[x,y,z,visibility] * 33] | null,   # metres, hip-centred, x right, y DOWN, z away from camera
     "image": [[x,y,z,visibility] * 33] | null}   # x,y normalised to [0,1] of frame, y down
  ]
}
A frame with no detection has world = image = null (the solver fills gaps and
reports how many).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import urllib.request

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
    "pose_landmarker_{variant}/float16/latest/pose_landmarker_{variant}.task"
)

LANDMARK_NAMES = [
    "nose", "left_eye_inner", "left_eye", "left_eye_outer", "right_eye_inner",
    "right_eye", "right_eye_outer", "left_ear", "right_ear", "mouth_left",
    "mouth_right", "left_shoulder", "right_shoulder", "left_elbow",
    "right_elbow", "left_wrist", "right_wrist", "left_pinky", "right_pinky",
    "left_index", "right_index", "left_thumb", "right_thumb", "left_hip",
    "right_hip", "left_knee", "right_knee", "left_ankle", "right_ankle",
    "left_heel", "right_heel", "left_foot_index", "right_foot_index",
]


def ensure_model(path: str | None, variant: str) -> str:
    if path:
        if not os.path.isfile(path):
            sys.exit(f"model file not found: {path}")
        return path
    cache = os.path.join(
        os.environ.get("JM_CACHE", os.path.join(os.path.expanduser("~"), ".cache", "just_move")),
        f"pose_landmarker_{variant}.task",
    )
    if not os.path.isfile(cache):
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        url = MODEL_URL.format(variant=variant)
        print(f"downloading {url}", file=sys.stderr)
        tmp = cache + ".part"
        urllib.request.urlretrieve(url, tmp)
        os.replace(tmp, cache)
    return cache


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("video")
    ap.add_argument("-o", "--out", required=True, help="output landmarks JSON")
    ap.add_argument("--model", help="path to a pose_landmarker .task file (downloaded if omitted)")
    ap.add_argument("--variant", default="heavy", choices=["lite", "full", "heavy"])
    ap.add_argument("--start", type=float, default=0.0, help="start time in seconds")
    ap.add_argument("--end", type=float, default=None, help="end time in seconds")
    ap.add_argument("--min-confidence", type=float, default=0.5)
    args = ap.parse_args()

    try:
        import cv2
        import mediapipe as mp
    except ImportError as e:
        sys.exit(f"missing dependency ({e}); run: pip install mediapipe opencv-python-headless")

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        sys.exit(f"cannot open video: {args.video}")
    fps = cap.get(cv2.CAP_PROP_FPS)
    if not fps or fps != fps or fps <= 0:
        sys.exit("video reports no frame rate; re-encode it with a constant frame rate (ffmpeg -r 30)")
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    opts = mp.tasks.vision.PoseLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=ensure_model(args.model, args.variant)),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_poses=1,
        min_pose_detection_confidence=args.min_confidence,
        min_pose_presence_confidence=args.min_confidence,
        min_tracking_confidence=args.min_confidence,
    )

    frames = []
    detected = 0
    with mp.tasks.vision.PoseLandmarker.create_from_options(opts) as landmarker:
        idx = -1
        while True:
            ok, bgr = cap.read()
            if not ok:
                break
            idx += 1
            # Timestamps are derived from the frame index, i.e. a constant
            # frame rate is assumed (variable-frame-rate video should be
            # re-encoded first).
            t = idx / fps
            if t < args.start:
                continue
            if args.end is not None and t > args.end:
                break
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            res = landmarker.detect_for_video(image, int(round(t * 1000)))
            if res.pose_world_landmarks:
                detected += 1
                world = [[lm.x, lm.y, lm.z, lm.visibility] for lm in res.pose_world_landmarks[0]]
                img = [[lm.x, lm.y, lm.z, lm.visibility] for lm in res.pose_landmarks[0]]
            else:
                world = img = None
            frames.append({"t": round(t - args.start, 6), "world": world, "image": img})
    cap.release()

    if not frames:
        sys.exit("no frames decoded in the requested range")
    if detected == 0:
        sys.exit("no person detected in any frame")

    doc = {
        "schema": "jm-landmarks/1",
        "backend": f"mediapipe-pose-landmarker-{args.variant}",
        "source": os.path.basename(args.video),
        "fps": fps,
        "width": width,
        "height": height,
        "landmark_names": LANDMARK_NAMES,
        "frames": frames,
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(doc, f, separators=(",", ":"))
    print(f"{len(frames)} frames, {detected} with a detected person -> {args.out}", file=sys.stderr)


if __name__ == "__main__":
    main()

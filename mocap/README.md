# mocap: reference video to editable motion

The fallback path for motions that are hard to author from primitives ("feral roar", a specific
dance move, a stunt). Give it a video of someone doing the motion; it produces a `jm.ref/1` file
(CONTRACT.md section 7) that the core can use as a layer, plus a short list of key poses and a
numeric report so an LLM can see what it got and edit it instead of treating it as a black box.

```
video ──extract_landmarks.py──▶ landmarks.json ──jm-mocap (Rust)──▶ name.json         jm.ref/1
        (MediaPipe, Python)      33 points/frame                     name.keys.json    sparse key poses
                                                                     name.report.json  numbers + warnings
```

Python is used only to run the neural pose estimator. Everything else is Rust.

## Use

```
pip install mediapipe opencv-python-headless        # once
cargo build --release                               # in this folder

target/release/jm-mocap video roar.mp4 -o out/roar.json --start 2.0 --end 5.5
python preview_ref.py out/roar.json -o out/roar_sheet.png --video roar.mp4 --start 2.0   # optional look
```

The first run downloads the pose model (30 MB) to `~/.cache/just_move`. `jm-mocap solve
landmarks.json -o out.json` runs only the Rust half on an existing landmark file. The command prints
a report like this (about 120 tokens, same spirit as the core's per-op report):

```
ok ref pushup | 60f@30 1.97s
input: 60 src frames @30.0fps, 0 without person, longest gap 0.00s
root: travel left +0.01 fwd +0.00 up -0.01 m | standing hips height 0.82m | turned -94deg to face fwd
ground: tilt removed 9.3deg from 212 support samples
contacts: 7 (foot.L foot.R hand.L hand.R) | slide 0.110->0.004 m/s | pen 0.099->0.000 m | lock on
keys: 19 (max err 8.0deg 0.008m)
warn: low visibility (occluded or out of frame, treat as guesses): lower_arm.L, hand.L, lower_leg.L, foot.L; ...
```

Useful flags: `--root full|no-depth|none` (how much travel to keep), `--cutoff 7` (smoothing, Hz),
`--fov 60` (camera field of view), `--no-foot-lock`, `--no-level`, `--keep-camera-facing`,
`--no-rotations`, `--strict` (only contract v1 fields), `--key-tol 8 --max-keys 40`, `--json`.

### Filming tips (they matter more than any setting)

One person, whole body in frame including the feet, camera still and roughly level at chest height,
3 to 5 m away. A three-quarter view beats a pure side view: limbs hidden behind the body are guessed.

## What the solver does

1. **Resample** to the output frame rate and bridge frames with no detection (reported).
2. **Root trajectory**: per frame, the translation that best explains the 2D landmarks as a pinhole
   projection of the 3D ones (weighted least squares). Depth is smoothed much harder than the rest.
3. **Smooth** landmarks with a zero-phase Butterworth low-pass.
4. **Rotations** for 17 bones (hips, spine, chest, neck, head, arms, legs, hands, feet), relative to
   a T-pose with palms down and toes forward. Twist comes from the elbow/knee bend plane, the knuckle
   line and the heel-toe line.
5. **Face forward**: turn the result so the performer starts facing the contract's forward (-Y),
   whatever the camera angle was.
6. **Level the ground**: fit a plane through planted feet and hands, rotate it flat, put it at z = 0.
   This removes camera pitch and roll where the footprints make them observable.
7. **Contacts** for feet and hands from height and speed, then **lock** them: each planted limb is
   pinned to one spot on the floor with two-bone IK, eased in and out.
8. **Key reduction**: the fewest frames from which the motion can be rebuilt within a tolerance.
   Contact changes are always keys.

### Output notes

- `points` holds the 17 bone heads plus `toe_tip.L/R`; `confidence` is the estimator's visibility.
- `rotations` are world-space, relative to the T-pose, `[w,x,y,z]`, in contract space.
- `contacts` and `keys` are additions that contract v1 does not define (omit with `--strict`).
- `name.keys.json` (`jm-mocap.keys/1`) has, per key: time, hips position, which limbs are planted,
  which bones moved most since the previous key, and local rotations. This is the "motion as
  reference keys" route: the LLM reads a dozen timed poses and re-authors or exaggerates them in the
  language, instead of layering the raw capture.

## Tests

`cargo test` builds known motions, turns them into the landmarks an estimator would report, and
checks the solver against the truth: rotations round-trip exactly on 200 random poses; root travel
is recovered; a noisy walk gets contacts and feet that stop sliding; a camera pitched 12 degrees is
levelled to within 1.5 degrees; the result is the same from any camera side; the output follows the
contract's axes. There is no test against real motion-capture ground truth (see SHORTCUTS.md).

## Options researched (2026-12-11) and why this one

Checked for: quality, whether it can run on an ordinary PC, and whether both code **and weights**
allow use in a public tool. "Verified" means I read the licence text or model card today.

| Option | What it is | Licence situation | Verdict |
| --- | --- | --- | --- |
| **MediaPipe Pose Landmarker (BlazePose GHUM 3D)** | 33 3D body landmarks per frame, real time on CPU | Code Apache-2.0. Model card says "Licensed under Apache License, Version 2.0" (verified, [model card](https://storage.googleapis.com/mediapipe-assets/Model%20Card%20BlazePose%20GHUM%203D.pdf)) | **Used.** Clean licence, pip install, no GPU. Weakest accuracy of the list, no fingers. |
| GVHMR, WHAM, TRAM, 4DHumans | State-of-the-art video to SMPL body motion, world-grounded | Output and weights depend on the SMPL body model, which is licensed for non-commercial research only (from my prior knowledge, not re-read today) | Not usable as the default of a public tool. A user who holds a licence could still feed their output in through `jm.ref/1`. |
| SAM 3D Body (Meta) | Single-image full-body mesh recovery on the MHR rig, no SMPL | "SAM License" for code and weights (text not read today, so commercial terms unconfirmed); weights gated on Hugging Face; per-image, needs a GPU | Best candidate for a higher-quality second backend. Not integrated: licence unread, GPU needed, no temporal model. |
| Kimodo (NVIDIA) | Text and constraints to motion, diffusion | Code Apache-2.0; SOMA/G1 checkpoints under "NVIDIA Open Model" licence, SMPL-X checkpoint under an R&D licence (per its README; terms not read today). Needs about 17 GB VRAM, or 3 GB with the text encoder on CPU | Most promising text-to-motion option for ordinary motions. Not integrated. Unlikely to know "feral roar". |
| HY-Motion 1.0 (Tencent) | Text to motion, flow matching | Licence not confirmed; trained partly on video processed with GVHMR; outputs SMPL-H | Not integrated. |
| Open motion libraries (CMU mocap, 100STYLE, others) | Retrieve a similar clip and adapt it | CMU states free use; 100STYLE is CC BY 4.0 (both from prior knowledge, not re-read today). AMASS, LAFAN1, Bandai-Namco, Mixamo redistribution are restricted | Sensible next input: a BVH importer feeding the same cleanup would unlock them. Not built. |

The design keeps the estimator swappable: anything that can write `jm-landmarks/1` (33 landmarks) or
its own `jm.ref/1` plugs in without touching the core.

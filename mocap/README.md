# mocap: reference video to editable motion

The fallback path for motions that are hard to author from primitives ("feral roar", a specific
dance move, a stunt). Give it a video of someone doing the motion; it produces a `jm.ref/1` file
(CONTRACT.md section 7) that the core can use as a layer, plus a short list of key poses and a
numeric report so an LLM can see what it got and edit it instead of treating it as a black box.

```
video ──extract_landmarks.py──▶ landmarks.json ──jm-mocap (Rust)──▶ name.json         jm.ref/1
        (MediaPipe, Python)      33 points/frame                     name.keys.json    sparse key poses
                                                                     name.jm           top key poses as a script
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
a report like this (about 150 tokens, same spirit as the core's per-op report):

```
ok ref serve | 89f@30 2.93s
input: 89 src frames @29.8fps, 0 without person, longest gap 0.00s, 10 glitch bone-frames repaired
root: travel left -0.21 fwd +0.10 up +0.10 m | standing hips height 0.79m | turned -150deg to face fwd
ground: tilt removed 5.3deg from 55 support samples
contacts: 4 (foot.L foot.R) | slide 0.386->0.001 m/s | pen 0.089->0.000 m | lock on
keys: 40 (max err 21.2deg 0.038m) | top 4: 0.94m, top 8: 0.33m, top 16: 0.20m
warn: estimator confused front/back on 5 upper-body and 0 lower-body frames; mirrored back for continuity, check turns there; 14 frames where a planted foot/hand was out of reach by up to 0.021m (it was pulled in); key limit reached: keys rebuild the motion to within 21.2deg / 0.038m only
```

Useful flags: `--root full|no-depth|none` (how much travel to keep), `--cutoff 7` (smoothing, Hz),
`--fov 60` (camera field of view), `--no-foot-lock`, `--no-level`, `--keep-camera-facing`,
`--no-flip-repair`, `--no-despike`,
`--no-rotations`, `--strict` (only contract v1 fields), `--key-tol 0.05 --key-rot-tol 20 --max-keys 40`, `--json`.

### Motion-capture files (BVH)

```
target/release/jm-mocap bvh walk.bvh -o out/walk.json --start 0.5 --end 4
```

Reads a BVH file (clips from open mocap libraries, or the export of any other capture tool,
including better video-mocap systems than the built-in one), converts its rotations to the
contract's T-pose convention, and runs the same contact detection and key reduction. Joints are
recognised by name; name any it misses with `--map upper_arm.L=JointName`. Mocap is assumed level
and planted, so tilt fitting is off and `--lock` is opt-in.

`jm-mocap demo -o out/demo.json` runs the solver on a built-in synthetic walk: no video, no Python.

### Filming tips (they matter more than any setting)

One person, whole body in frame including the feet, camera still and roughly level at chest height,
3 to 5 m away. A three-quarter view beats a pure side view: limbs hidden behind the body are guessed.

## What the solver does

1. **Resample** to the output frame rate and bridge frames with no detection (reported).
2. **Undo front/back confusion**: when the estimator mistakes front for back for a stretch (common
   while someone turns around) it reports the mirror pose. The solver picks, per frame, the pose or
   its mirror that keeps the sequence continuous. Counted in the report.
3. **Root trajectory**: per frame, the translation that best explains the 2D landmarks as a pinhole
   projection of the 3D ones (weighted least squares). Depth is smoothed much harder than the rest.
4. **Smooth** landmarks with a zero-phase Butterworth low-pass.
5. **Rotations** for 17 bones (hips, spine, chest, neck, head, arms, legs, hands, feet), relative to
   a T-pose with palms down and toes forward. Twist comes from the elbow/knee bend plane, the knuckle
   line and the heel-toe line. Glitches of up to three frames are repaired, then rotations are smoothed.
6. **Face forward**: turn the result so the performer starts facing the contract's forward (-Y),
   whatever the camera angle was.
7. **Level the ground**: fit a plane through planted feet and hands, rotate it flat, put it at z = 0.
   This removes camera pitch and roll where the footprints make them observable.
8. **Contacts** for feet and hands from height and speed, then **lock** them: each planted limb is
   pinned to one spot on the floor with two-bone IK, eased in and out.
9. **Key reduction**: frames from which the motion can be rebuilt (smooth spline through the keys)
   within a tolerance on joint positions. Keys are **ranked**: the first few are the main poses,
   later ones add detail, and the file says how far off each summary size is.

### Output notes

- `points` holds the 17 bone heads plus `toe_tip.L/R`; `confidence` is the estimator's visibility.
- `rotations` are world-space, relative to the T-pose, `[w,x,y,z]`, in contract space.
- `contacts` and `keys` are additions that contract v1 does not define (omit with `--strict`).
- `name.keys.json` (`jm-mocap.keys/1`) has, per key: time, rank, hips position, which limbs are
  planted, which bones moved most since the previous key, and local rotations. This is the "motion as
  reference keys" route: the LLM reads a dozen timed poses and re-authors or exaggerates them in the
  language, instead of layering the raw capture.

## Key poses as a script

`name.jm` holds the most important key poses (12 by default, `--script-keys N`) as a script in the
core's language: one `pose` per key with root offset and joint values, `at` lines with linear
eases, and the detected `contact` intervals. `jm compile --script name.jm --rig rig.json` accepts
it as is. This is the editable route: rename poses, drop keys, push values, change eases. The other
route keeps every frame: `ref name from "name.json"` then `layer name 0s..3s contacts`.

Checked by hand against the core (commit c39fdba, `rig_xbot`): both routes compile, planted feet do
not slide, and the script lands within 4 to 7 cm of the layered capture at the frames compared.
Expect to clean it up: captured twist values are noisy and the core's report will list joints
outside a normal range (15 on the 3 s tennis serve). See SHORTCUTS.md V29 to V32.

## Tests

`cargo test` (15 tests) builds known motions, turns them into the landmarks an estimator would
report, and checks the solver against the truth: rotations round-trip exactly on 200 random poses;
root travel is recovered; a noisy walk gets contacts and feet that stop sliding; a camera pitched
12 degrees is levelled; the result is the same from any camera side; a stretch of front/back
confusion is mirrored back exactly; rotation glitches are removed while real moves stay; the output
follows the contract's axes. For BVH: a known motion written out in centimetres with an A-pose rest
comes back exactly; unknown joint names fail with a usable message. There is no test against real
motion-capture ground truth for the video path (see SHORTCUTS.md).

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
| Open motion libraries (CMU mocap, 100STYLE, others) | Retrieve a similar clip and adapt it | CMU states free use; 100STYLE is CC BY 4.0 (both from prior knowledge, not re-read today). AMASS, LAFAN1, Bandai-Namco, Mixamo redistribution are restricted | **Importer built** (`jm-mocap bvh`), checked on two CMU clips. Finding the right clip is still manual. |

The design keeps the estimator swappable: anything that can write `jm-landmarks/1` (33 landmarks) or
its own `jm.ref/1` plugs in without touching the core.

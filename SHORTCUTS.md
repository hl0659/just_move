# Shortcuts, stubs and known gaps

Hayden's rule: nothing gets cut quietly. **Every** stub, shortcut, fake, hard-coded value, skipped check,
untested path or drift from the objective goes here, in the same commit that introduces it.
The coordinator reads this file before anything is called done.

How to add an entry: append a row to your thread's table. Do not delete rows; when something is fixed,
set Status to `fixed` and say in which commit.

Columns: **What** (the shortcut), **Why** (honest reason), **Impact** (what a user would notice),
**Status** (`open` / `fixed in <sha>`).

## Core (Rust) thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |
| C0 | Contract written before any code existed | Siblings needed something stable in the first 15 minutes | Details may shift once the code meets real rigs; changes go in the CONTRACT.md changelog | open |

## Blender bridge thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |

## Video-to-motion thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |
| V1 | Body only, one person: 17 bones (hips, spine, chest, neck, head, arms, legs, hands, feet). No fingers, face/jaw, toes, clavicles (`shoulder`) or `upper_chest` | The only pose estimator whose code and weights I could verify as Apache-2.0 (MediaPipe) outputs 33 body landmarks and nothing more | A roar gets no open jaw or clawed fingers from the video; those must be authored in the language. Shrugs show up as arm motion, not shoulder motion | open |
| V2 | Depth is a single-camera guess. Toward/away travel is smoothed at 1.5 Hz; camera field of view is assumed (60 deg, `--fov`) | No second view to measure depth | Lunges toward the camera are softened; travel distances scale with the FOV guess. Limbs hidden behind the body are guesses and are listed in the report as low visibility, but still used as-is | open |
| V3 | Torso is solved as one segment: pelvis from the hip line, chest from the shoulder line, `spine` and `neck` are halfway blends | Landmarks give no points along the spine | Spine curl (hunching, arching) is under-represented, which matters for a roar. Should be exaggerated in the language | open |
| V4 | Twist of a nearly straight arm or leg is weakly observed; falls back to knuckle/foot direction, then the previous frame. Hand orientation comes from three noisy landmarks | Geometry: a straight limb has no bend plane | Forearm/hand roll can wobble or be wrong on straight arms | open |
| V5 | Ground levelling assumes flat ground and that a foot or hand rests on it for part of the clip; tilt is capped at 25 deg and is not recovered in directions the footprints do not span (damped to zero) | Camera pitch cannot be measured otherwise from one view | Steep downward camera angles leave the figure leaning (seen on the test clip filmed from above: clamp hit, warning printed). Clips that are all airborne get a wrong floor | open |
| V6 | Contacts are feet and hands only, from fixed thresholds (7 % of hips height, 0.6 hips heights/s). Knees, elbows, back, head on the floor are not contacts | Time; thresholds picked by eye on two clips | Crawls on knees or rolls are not pinned and may sink or float | open |
| V7 | Contact lock pins position only; foot/hand orientation is not flattened, and a target out of reach is pulled in (counted in the report) | Simple analytic two-bone IK | On the push-up clip the knees end up slightly bent where the real legs are straight (planted feet moved a few cm onto the floor while hips stayed put) | open |
| V8 | Key reduction measures error against its own smooth interpolation (Catmull-Rom style spline through the keys), which may not match the core's easing; `*.keys.json` (`jm-mocap.keys/1`) is this thread's own format | The core's easing model and DOF decomposition were not on main while I built this | Keys cannot yet be pasted into the language as `pose` statements; converting quaternions to the contract's bend/side/twist numbers needs the core's exact convention, and I did not guess it | open |
| V9 | `jm.ref/1` output adds `contacts` and `keys`, which CONTRACT.md v1 does not define (`--strict` omits them) | Contacts and key frames are the main cleanup results and the contract has no place for them | If the core rejects unknown fields, use `--strict`; proposed as a contract addition in the PR | open |
| V10 | `rotations` assume the normalized T-pose has palms down, toes forward and identity bone frames. Not checked against the core's implementation or in Blender | Core code was not on main yet; no Blender in my environment | If the core's convention differs, arm/leg twist from video will be off by a fixed angle until aligned. `--no-rotations` gives points only | open |
| V11 | Real-video testing is three clips: a 2 s side-view push-up (looks right), a 3 s tennis serve with a turn and a jump (poses match by eye), and a 27 s walk filmed from above and behind (poor: tilt clamp, feet out of frame). No roar clip, no comparison against real mocap ground truth, judged by eye from stick-figure sheets only. Automated tests are synthetic | No licence-clear test footage reachable from the build machine; the two clips are third-party samples, so they are not committed | Accuracy on real footage is demonstrated, not measured | open |
| V12 | The estimator stays in Python (`extract_landmarks.py`); everything else is Rust | MediaPipe has no Rust runtime | Users need Python with `mediapipe` and `opencv` installed for the video path | open |
| V13 | `jm-mocap` is its own crate and binary (`mocap/`), not wired into `jm` or the MCP server | Core crate was not on main yet | An LLM cannot call video-to-motion through MCP yet; it has to run the CLI | open |
| V14 | No "find a video" step: the user or LLM must supply a file. Timestamps assume a constant frame rate | Downloading arbitrary web video raises rights questions that are the user's call | User must provide or record the reference clip; variable-frame-rate phone video should be re-encoded first | open |
| V15 | Text-to-motion models (Kimodo, HY-Motion), a higher-quality estimator (SAM 3D Body) and open mocap libraries were researched, not integrated. Several licence statements in `mocap/README.md` are from prior knowledge or a README summary and are marked as not re-read | Need a GPU and weights from a host blocked on the build machine; licence texts unread | Only one backend today. Do not rely on the README table as legal review | open |
| V16 | Pose model weights are downloaded on first run from Google's storage, not vendored. Crate licence field says `MIT OR Apache-2.0`, which was my placeholder: Hayden has not chosen a licence for the repo | Keep the repo small; licence is Hayden's decision | First run needs network. Licence field must be confirmed before publishing | open |
| V17 | Body smoothing default 7 Hz (effective about 5.6 Hz after the two-pass filter) | Estimator jitter needs it | Very sharp hits are softened; raise `--cutoff` for snappy motion | open |
| V18 | When the performer starts lying down, "forward" is taken as the head-end direction | Facing is undefined for a horizontal body | A motion starting supine faces head-first rather than feet-first | open |
| V19 | `preview_ref.py` has no automated test | It is a viewing aid | Could break unnoticed | open |
| V20 | Front/back confusion repair is a continuity heuristic: per frame it keeps the estimator's pose or its mirror (left/right swapped, depth inverted about the shoulder or hip line), upper and lower body separately, whichever makes the sequence smoothest | The estimator mislabelled 5 frames mid-turn on the tennis clip, which showed up as the torso snapping round in one frame | It fixes minority stretches only: if the estimator is wrong for most of a clip, the wrong reading wins. The mirror is an approximation of what the estimator would have said. Repairs are counted in the report | open |
| V21 | Rotation glitch repair (`despike`) replaces runs of up to 3 frames that jump more than 25 deg away from both neighbours; rotations are then low-passed like the landmarks | Thresholds picked on one clip | A genuine 1 to 3 frame snap-and-return (a very fast head shake at low frame rate) would be flattened; `--no-despike` turns it off | open |
| V22 | Key reduction does not compress fast, noisy motion much: the 3 s serve still needs the 40-key cap to reach 4 cm / 21 deg, and its best 8-pose summary is off by up to 0.33 m at the worst joint | Captured motion is dense by nature; greedy insertion is not optimal | For fast actions the LLM should layer the reference and adjust it, and treat the key list as a guide to timing, not as a full replacement | open |
| V23 | Core thread's branch had no code when this was finished, so nothing here has been run against `jm` | Timing between threads | First real integration may surface format mismatches | open |
| V24 | BVH importer (`jm-mocap bvh`) recognises joints by a name table (CMU, Mixamo and DAZ/Poser style names); anything else needs `--map canonical=Joint`. No structure-based detection, no search or download of mocap libraries | Names cover the common public libraries; the core already owns real rig mapping | Unusual skeletons fail with a message listing the unmatched bones and the file's joints. The user still has to find and supply the file | open |
| V25 | BVH: only the 17 modelled bones are carried. Clavicles, a second neck joint, extra spine joints, toes and fingers are folded into fixed offsets | Same 17-bone body as the video path | Measured on two CMU clips: rebuilt joints are within 1.6 cm of the file, except the head (up to 8 cm) where the file has two neck joints. Shrugs and finger motion in the source are lost | open |
| V26 | BVH: rotations are converted to the T-pose convention by the shortest arc from each limb's T-pose direction to its rest direction, which assumes the file's rest pose has no built-in limb twist; foot contact points are guessed from ankle and toe joints; units are guessed (stature outside 1.2 to 2.3 is rescaled to 1.7 m) | BVH carries no twist reference or units | Files with an unusual rest pose can come out with a constant forearm or shin twist offset. Verified exactly only on a synthetic round trip with an A-pose rest | open |
| V27 | BVH: ground tilt fitting is off and contact locking is opt-in (`--lock`); contacts are still detected and exported | Mocap is already level and planted; my guessed foot points moved clean feet by a few cm when locking was on | Slight foot slide in the source stays unless `--lock` is passed | open |
| V28 | BVH tested on a synthetic round trip plus two CMU clips fetched from a third-party GitHub mirror (not committed) | No licence-checked copy reachable here | The CMU check is a local, optional test (`JM_BVH_SAMPLE=...`), not part of `cargo test` | open |


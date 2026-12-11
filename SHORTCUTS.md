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
| C0 | Contract written before any code existed, then revised once (v1.1) | Siblings needed something stable in the first 15 minutes | Changes are listed in the CONTRACT.md changelog; one is not additive (rig space) | open |
| C1 | Nothing in **this** thread ran inside Blender. The bridge thread applied my clips in Blender 5.x headless and measured core-versus-Blender joint error: Xbot 0.006 mm, Cesium Man 0.001 mm, Seed-san 0.002 mm, synthetic wolf 0.004 mm, Rigify 2.5 mm (it keys Rigify's FK controls; finger base twist was the cause and is changed in the core since, not yet re-measured). A Rust test also rebuilds poses with the pose-bone formula (under 0.02 mm on 7 rigs) | No Blender in my workflow; the bridge thread owns that | The retargeting contract holds on those five rigs. Rigify needs a re-run after the finger change; Rigify IK legs are FK-keyed only (bridge entry B4) | open |
| C2 | I only looked at stick-figure SVGs. The bridge thread rendered the roar on real meshes and read it as correct (coil forward, arch back, arms wide, feet planted, wolf head up, jaw open, tail up) | Renders live in the bridge PR | I have not looked at those renders myself; Hayden should | open |
| C3 | The feral roar and creature roar scripts were written by me in this thread. Cold test added later: two fresh model instances, given only the binary and `jm help`, each wrote a different motion (drunk stagger on Rigify, startled animal on the wolf; see `examples/cold_tests/`) | No second model at first | Two cold runs is a small sample, both were Claude, neither looked at a picture, and neither motion was the roar itself. Their friction list drove `step`, `contact rest`, joined contacts, richer `look` and a help rewrite, and nobody has cold-tested the tool since those changes | open |
| C4 | Roar has no jaw on Xbot, Seed-san and Cesium Man, and no face (snarl, brows) anywhere | Those rigs have no jaw bone; facial bones are only reachable as raw chains | On those rigs the roar is body-only. The report warns `jaw is not mapped` | open |
| C5 | Joint limits are a hand-typed table of typical human ranges (`canon.rs`), not from a cited source, and exist only for humanoid bones | Time | Limit warnings are a rough guide. Creature chains get no limit check at all | open |
| C6 | After IK only elbow and knee flex are limit-checked | Decomposing solved limb rotations back into joint values is not written | A solved shoulder or hip can be in an impossible pose without a warning | open |
| C7 | Self-intersection uses capsules with hard-coded radii (fractions of height), humanoid only, forearm/hand/leg/torso/head only | No mesh in the core | Misses most real mesh overlaps and can false-alarm on thin or bulky characters. The bridge's `mesh.measure` is the real check and the core does not call it yet | open |
| C8 | Balance (`com`) uses rounded textbook segment masses and a guessed heel; humanoid only | Time | A guide, not physics. Creature rigs always report `no ground support`, which is wrong wording for a standing quadruped | open |
| C9 | Ground is a flat plane; penetration checks joints only, measured relative to the rest pose | No mesh, no scene geometry in the core | A foot sole or a knee mesh can sink without a warning | open |
| C10 | Foot pins assume the rest pose stands on the floor; pinned feet are kept flat (yaw only) | Simplest correct-looking default | No heel-lift, toe-roll or slopes while a foot is pinned | open |
| C11 | Humanoid IK is two-bone only (thigh+shin, upper arm+forearm); chains use FABRIK with no joint limits and no bend-direction control | Time | Chain legs can fold the wrong way on unusual rest shapes. The wolf roar reports 3800 deg/s on a wrist bone during the snap; I left it visible instead of smoothing it | open |
| C12 | `spring`, `overshoot` and `shake` are per-joint-angle signal effects (spring filter, decaying sine, three summed sines), not physical simulation | A real secondary-dynamics solver is a project of its own | Tails and hair drag plausibly but do not collide or respond to root acceleration | open |
| C13 | Mapper thresholds and name synonyms are hard-coded and tuned on 4 real rigs (Xbot, Rigify, Seed-san, Cesium Man) plus 3 synthetic ones | That is every rig I had | Unusual naming (non-English, numbered bones) falls back to structure, which is weaker. Low scores are shown, never hidden | open |
| C14 | No real creature rig was tested. The wolf is synthetic. Creature rigs get no semantic labels (the mapper does not know which chain is a leg or a head beyond its name) | No freely licensed quadruped export was available in time | Creature support is proven on one made-up skeleton. The model has to read chain names to know what is what | open |
| C15 | A rig that does not face -Y is only warned about, not corrected. A humanoid mapped with spine not upright is demoted to creature | Time | Sideways-facing rigs will animate wrongly until the bridge or user turns them | open |
| C16 | Torso keeps at most 3 mapped bones and neck 1; extra spine and neck bones are reachable only as chains and do not share `torso bend` | Simple structural rule | Long-spined rigs bend in fewer places than they could | open |
| C17 | Thumb curl axis is one fixed diagonal; finger spread weights and the `stand` base pose are hard-coded numbers | Hands differ a lot between rigs; no time to fit per rig | Fists and splayed claws will need per-rig touch-up. Rigify fingers reportedly only bend on the bridge side | open |
| C18 | Reference import: `confidence` ignored, no smoothing, limb twist not recovered from points, head follows the neck unless `head_top` is sent, hands copy the forearm, no fingers or jaw | Time | Raw video pose noise goes straight into the animation. Tested by exporting my own roar as jm.ref/1 and re-importing it on other rigs, and with the video thread's synthetic walk fixture; never with motion from an actual video | open |
| C19 | No tool to turn a reference frame into `pose { ... }` statements (the video thread asked) | Time | Reference motion can be layered and offset but not converted into editable poses | open |
| C20 | MCP server is hand-written JSON-RPC, tested by piping requests into it, not with a real MCP client. All tool parameters are typed as strings | No client here | May need small fixes on first connection to Claude Desktop or similar | open |
| C21 | `host_*` socket client: the bridge thread drove its headless server with my binary on Xbot (ping, scene, rig, 27 ops, apply, render) and it worked first try. `host_render --size` was ignored from the CLI (fixed after); not re-tested since the fix, and never run against the interactive add-on | No Blender session of my own | Likely fine; one fix unverified | open |
| C22 | Control rigs, constraints, bone scale and `inherit_rotation: false` are not handled in the core (the last has untested code) | The bridge resolves control rigs | A rig whose deform bones are driven by constraints needs the bridge's solve | open |
| C23 | Clips are dense (a key on every frame for every moving bone) | Exact and simple | Hard to hand-edit in Blender afterwards; files are 170-190 KB for 3 seconds | open |
| C24 | Sessions are plain files; undo history grows without limit; two processes on one session would clobber each other | Time | Fine for one model at a time | open |
| C25 | Report length (about 100 tokens) was eyeballed, not measured with a tokenizer; long warning lists make it longer | Time | Some reports will run over | open |
| C26 | `Cargo.toml` says MIT OR Apache-2.0 and there is no LICENSE file | Placeholder; Hayden has not chosen a licence | Needs his decision before the repo is advertised | open |
| C27 | README has a new top section, but the old lift-prototype text is still below it, and that prototype is not in this repo | Did not want to delete Hayden's text without asking | Confusing lower half of the front page | open |
| C28 | Eyes have joint values defined but nothing tests them; `reach` is implemented but has no test | Time | May be wrong | open |
| C29 | `step` moves the plant along a straight line with a sine arc; no heel strike, toe-off or foot yaw | First version, added after the cold test | Steps read as mechanical |  open |
| C30 | Cold-test requests not done: a hold statement, a second body handle for a quadruped's chest, `look` over a time range, slide for `reach`, a named error for unknown CLI flags, pin-moved warnings when an edit shifts an FK-derived plant | Time | The help text now explains the workarounds instead |  open |
| C31 | The humanoid feral roar still plants its feet from the posed stance (FK at 0s), not `rest`, because the script widens the stance first | Intentional, but it is the fragile contact mode | Editing keys at 0s moves the plants |  open |
| C32 | The no-Blender renderer is a small software rasterizer: orthographic views only, flat per-triangle shading, one grey for meshes, no textures, materials, hair cards or transparency; the shadow is a flat projection straight down | Built in under an hour; the aim is a picture a model can judge a pose from, not a beauty render | Cannot judge anything that depends on materials, facial detail or perspective. `host_render` still does that | open |
| C33 | Mannequin capsule radii are hard-coded fractions of rig height and bone length; every chain bone gets the same thin radius, so a creature is a wire-thin body with thicker legs; face-rig bones (Rigify) draw as clutter on the head | No mesh means no volume information | Mannequin sheets cannot show self-contact or silhouette faithfully; use `host_mesh` for that | open |
| C34 | Real-mesh rendering was tested on ONE real character (Cesium Man, 3273 vertices; rigid vertices keep bone distance to 1e-6 m, picture checked by eye). The fixture was exported by my own bpy script (`core/tests/meshes/export_mesh_bpy.py`), not through the bridge's `mesh.export`; `jm host_mesh` against the live bridge was never run. Xbot, Seed-san and Rigify meshes were not rendered by the core | Bridge `mesh.export` landed minutes before the deadline; Xbot's mesh cannot be redistributed | First live `host_mesh` call may need a fix. Linear blend skinning only: no shape keys, no dual quaternion, no modifiers, so candy-wrapper twists show where Blender would hide them | open |
| C35 | I looked at three rendered sheets myself (Rigify mannequin, wolf mannequin, Cesium Man mesh). No fresh model has yet been asked to judge or fix a motion from these sheets alone, and the MCP image reply was only checked by piping JSON (image decodes as PNG), not in a real client | Time | "Good enough for an LLM to judge" is my reading, not a measured result | open |
| C36 | The tiny 3x5 bitmap font in the sheet labels is hand-drawn; no camera choice beyond six fixed views; framing is fixed over the whole clip so a travelling character gets small | Time | Labels are legible at 256 px per cell but ugly | open |
| C37 | Floor penetration and slide checks use bone joints, not the mesh. The bridge measured the cold-test drunk stagger on the real Rigify mesh: soles go 3.2 cm (foot.R) and 2.8 cm (foot.L) into the floor around scene frame 54 while my report said 0 | The core has no sole geometry unless a mesh is loaded, and does not use the mesh for checks yet | A clean core report does not guarantee clean feet on the real mesh; run the bridge's `mesh.measure` | open |
| C38 | Timings were measured once each on this cloud container (4 cores, no GPU), not averaged; Blender timings are the bridge thread's, Cycles on CPU. Rigify `clip.apply` takes 24 to 30 s (bridge solves the control rig per frame) | Time | Numbers on a desktop with a GPU will differ; Rigify apply is the slow step | open |

## Blender bridge thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |

## Video-to-motion thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |

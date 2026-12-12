# Just Move contract (v1.6)

Owner: the Rust core thread. Siblings (Blender bridge, video-to-motion) build against this file as it
stands on `main`. Any change is announced in the **Changelog** at the bottom, never made silently.

The binary is `jm` (crate `core/`). Everything the core reads or writes is JSON with a `format` tag.

## 0. Roles

| Piece | Owns | Language |
| --- | --- | --- |
| core (`jm`) | rig auto-mapping, motion language, compile to clip, numeric checks, CLI, LLM-facing MCP server | Rust |
| bridge | Blender add-on: describe rigs, apply clips, render views, read poses back | Python (thin) |
| video | reference video to `jm.ref/1` motion the core can use as a layer | any |

The LLM talks to **one** MCP server: `jm mcp` (stdio). `jm` reaches Blender through the bridge socket
(section 6). The add-on holds no motion logic: no retargeting, no IK, no checks.

## 1. Spaces and units

- Core space: right-handed, **+Z up**, character faces **-Y**, character's **left is +X**. Metres.
- (v1.4) A rig that faces **+Y** in its file is detected (`facing` in the profile) and turned 180
  degrees about Z inside the core, so `fwd`, `side` and preview views mean the character's own front.
  Clips are bone-local and unaffected; `verify.heads` stay in the rig.describe space.
- (v1.1) The bridge describes the rig in **world space with the armature object's rotation and
  scale applied** ("rig.describe space"), because imported rigs often carry a 0.01 scale or a 90
  degree object rotation. Everything the core sends back (`verify.heads`) is in that same space.
  `rot` is unaffected; the bridge divides `loc` by the object scale.
- (v1.3) **Units.** Positions in `jm.rig/1`, `jm.clip/1` (`loc`, `verify.heads`) and `jm.mesh/1` are in
  the host's own world units. `unit_m` says how many metres one unit is (1 for metres, 0.01 for
  centimetres). The core converts to metres on load and back on export, so every figure the core
  or the bridge reports with an `_m` suffix, and every `m` value in the language, is real metres.
  If a rig states no `unit_m`, a skeleton whose joints span more than 20 units in height is taken as
  centimetres and the profile says so.
- Quaternions are `[w, x, y, z]`. Vectors are `[x, y, z]`. Matrices are row-major 3x3 `[[..],[..],[..]]`.
- Time is frames at the clip's `fps`; frame 0 is the first frame. The bridge chooses the scene start frame.

## 2. Canonical skeleton

VRM 1.0 humanoid bones, renamed snake_case with `.L` / `.R`. Required bones are marked `*`.

| Canonical | VRM | Canonical | VRM |
| --- | --- | --- | --- |
| `hips`* | hips | `shoulder.L/R` | left/rightShoulder |
| `spine`* | spine | `upper_arm.L/R`* | left/rightUpperArm |
| `chest` | chest | `lower_arm.L/R`* | left/rightLowerArm |
| `upper_chest` | upperChest | `hand.L/R`* | left/rightHand |
| `neck` | neck | `upper_leg.L/R`* | left/rightUpperLeg |
| `head`* | head | `lower_leg.L/R`* | left/rightLowerLeg |
| `jaw` | jaw | `foot.L/R`* | left/rightFoot |
| `eye.L/R` | left/rightEye | `toes.L/R` | left/rightToes |

Fingers, per side: `thumb_metacarpal`, `thumb_proximal`, `thumb_distal`, and for each of
`index`, `middle`, `ring`, `little`: `<f>_proximal`, `<f>_intermediate`, `<f>_distal` (all `.L/.R`).

Canonical parent order: hips > spine > chest > upper_chest > neck > head > (jaw, eyes);
upper_chest > shoulder > upper_arm > lower_arm > hand > fingers; hips > upper_leg > lower_leg > foot > toes.
A missing optional bone is skipped and its children attach to the nearest mapped ancestor.

**Named chains** cover everything that is not humanoid (tail, ears, wings, tentacles, extra limbs, hair).
A chain is an ordered list of rig bones, parent first, with a name (`tail`, `ear.L`, `wing.R`, ...).

(v1.1) **Any rig is first-class.** Every animatable bone that is not a canonical humanoid bone is put
in a chain (a run of single-child bones; a lone bone is a chain of one), named from the bones' shared
name tokens. A rig that is not an upright humanoid (quadruped, snake, bird, prop) gets
`"humanoid": false`, an empty `map`, and is driven entirely through chains and `bone:NAME`
selectors, with IK and ground contact available on any chain (`contact chain:fore.L ...`).
The profile's `root_bone` is the bone that body translation (`root`) moves: hips on a humanoid, the
deepest bone carrying at least 80% of the skeleton otherwise. Bones the mapper treats as helpers
(names containing twist, roll, ik, pole, ctrl, end, nub, target, helper, mch, tweak, top) are never
animated and follow their parents.

### Zero pose

All humanoid joint values are measured from a **normalized T-pose**: arms straight along +/-X, legs
straight along -Z, everything else as in the rig's rest pose. The core computes the per-bone
normalization from the rig's rest pose, so A-pose and T-pose rigs give the same result for the same
script. The bridge never needs to know about this.

### Joint degrees of freedom (degrees, mirrored so the same number is symmetric on L and R)

| Bones | DOF | Positive means |
| --- | --- | --- |
| hips, spine, chest, upper_chest, neck, head | `bend` / `side` / `twist` | forward flex / lean to character's left / turn to character's left |
| shoulder | `raise` / `swing` | shrug up / forward |
| upper_arm | `raise` / `swing` / `twist` | up from horizontal / forward / internal rotation (thumb down) |
| lower_arm | `bend` / `twist` | elbow flex / pronate |
| hand | `bend` / `side` / `twist` | flex toward palm / toward thumb / pronate |
| upper_leg | `swing` / `spread` / `twist` | forward flex / abduct / toes out |
| lower_leg | `bend` | knee flex |
| foot | `bend` / `side` / `twist` | toes up / sole inward / toes out |
| toes | `bend` | toes up |
| jaw | `open` | mouth opens |
| finger bones | `curl` / `spread` | flex to palm / fan away from middle finger |
| chain bones, level (tail, wing, quadruped spine) | `bend` / `side` / `twist` | tip lifts / tip swings to character's left (centre chains) or forward (`.L`/`.R` chains) / about its own length |
| chain bones, upright or hanging (ear, leg) | `bend` / `side` / `twist` | tips forward / tips to character's left / about its own length |
| root (hips translation) | `x` / `fwd` / `up` | left / forward / up, in fractions of rig height |

## 3. Rig description `jm.rig/1` (bridge to core)

```json
{
  "format": "jm.rig/1",
  "name": "Armature",
  "ground_z": 0.0,
  "bones": [
    {
      "name": "mixamorig:Hips",
      "parent": null,
      "head": [0.0, 0.0, 1.0],
      "tail": [0.0, 0.0, 1.1],
      "rest": [[1,0,0],[0,0,-1],[0,1,0]],
      "deform": true,
      "connected": false,
      "inherit_rotation": true
    }
  ]
}
```

- `head`, `tail`: rest positions in rig.describe space (section 1), in the host's units.
- (v1.3) `unit_m` (optional): metres per unit. The bridge sends it only when the Blender scene states
  a unit scale other than 1; otherwise the core guesses (section 1).
- (v1.1) **Tails are not trusted.** glTF and FBX imports carry meaningless tails. If most parent
  tails do not sit on a child's head, the core rebuilds every tail from child head positions and
  says so in the profile warnings. Bone direction and length always come from heads.
- `rest`: the bone's rest orientation in armature space, i.e. Blender `bone.matrix_local.to_3x3()`.
  Columns are the bone's local X, Y, Z axes; Blender bones point along local +Y.
- `ground_z`: floor height in armature space. If unknown, omit it and the core uses the lowest foot/toe point.
- Send **all** bones, in any order. `deform`, `connected`, `inherit_rotation` are optional (default true/false/true).
- For control rigs (Rigify, Auto-Rig Pro): send the bones that should receive keys. See SHORTCUTS.md for what
  is and is not handled.

## 4. Rig profile `jm.profile/1` (core output, savable, shareable)

```json
{
  "format": "jm.profile/1",
  "rig_name": "Armature",
  "rig_fingerprint": "b3f1...",
  "height": 1.72,
  "map": { "hips": {"bone": "mixamorig:Hips", "score": 0.97, "why": "name+hier"} },
  "chains": { "tail": ["Tail1", "Tail2", "Tail3"] },
  "humanoid": true,
  "root_bone": "mixamorig:Hips",
  "unmapped_required": [],
  "warnings": []
}
```

`rig_fingerprint` is a hash of bone names and hierarchy, so a saved profile is matched to a rig again.
A user or LLM may edit `map` and `chains` by hand; the core trusts a profile it is given.

## 5. Clip `jm.clip/1` (core to bridge)

Dense: one sample per frame for every animated bone. The bridge writes keys; it does no math.

```json
{
  "format": "jm.clip/1",
  "name": "feral_roar",
  "fps": 30,
  "frame_count": 73,
  "rig_name": "Armature",
  "rig_fingerprint": "b3f1...",
  "unit_m": 1.0,
  "tracks": [
    {
      "bone": "mixamorig:Hips",
      "canonical": "hips",
      "rot": [[1,0,0,0], "... frame_count entries"],
      "loc": [[0,0,0], "... frame_count entries, present only on bones that translate"]
    }
  ],
  "contacts": [ {"effector": "foot.L", "bone": "mixamorig:LeftFoot", "start": 0, "end": 72} ],
  "markers": [ {"frame": 15, "name": "anticipation"} ],
  "verify": {
    "frames": [0, 24, 72],
    "heads": { "mixamorig:Head": [[0,0,1.6], [0,-0.1,1.5], [0,0,1.6]] }
  }
}
```

**Meaning of `rot` and `loc`** (this is the whole retargeting contract):

- `rot` is the bone's rotation relative to its rest pose, expressed in the bone's own rest frame.
  In Blender: `pose_bone.rotation_mode = 'QUATERNION'; pose_bone.rotation_quaternion = rot[f]`.
- `loc` is the translation in the same frame: `pose_bone.location = loc[f]`.
- Formally `M_pose = M_parent_pose * inv(M_parent_rest) * M_rest * T(loc) * R(rot)`, the standard
  Blender pose-bone basis with rotation inheritance on. Bones without a track stay at identity.
- Scale is never animated.
- Quaternions are sign-continuous along a track (no flips between neighbouring frames).

(v1.1) `canonical` is the canonical bone name, or `chain:NAME[i]` for a chain bone. Tracks are only
emitted for bones that move; the bridge resets every other bone to identity.

`verify` holds head positions (rig.describe space) the core predicts for a few frames. After applying a clip
the bridge should read the same bones back and report the largest distance (`clip.apply` result,
section 6). A mismatch above 1 mm means the two sides disagree about the rig, and is a bug to report,
not to hide.

## 6. Bridge socket protocol (core is client, add-on is server)

- TCP on `127.0.0.1:9877` (env `JM_BRIDGE_PORT` overrides). Newline-delimited JSON, UTF-8, one
  request per line, one response per line, strictly in order.
- Request: `{"id": 1, "method": "rig.describe", "params": {}}`
- Response: `{"id": 1, "ok": true, "result": {...}}` or `{"id": 1, "ok": false, "error": "text"}`

| Method | Params | Result |
| --- | --- | --- |
| `ping` | none | `{"host": "blender", "version": "4.2.0", "bridge": "0.1"}` |
| `scene.info` | none | `{"armatures": ["Armature"], "active": "Armature", "fps": 30, "frame_start": 1}` |
| `rig.describe` | `{"armature": "Armature"}` (optional, default active) | a `jm.rig/1` object |
| `clip.apply` | `{"clip": <jm.clip/1>, "armature": "...", "action": "name", "start_frame": 1, "replace": true}` | `{"action": "name", "frames": [1, 73], "verify_max_error_m": 0.0002}` |
| `render.views` | `{"armature": "...", "frames": [1, 24], "views": ["front", "side", "top", "three_quarter"], "size": 512}` | `{"images": [{"frame": 1, "view": "front", "path": "/abs/x.png"}]}` |
| `render.video` (v1.4) | `{"armature": "...", "frame_start": 1, "frame_end": 97, "views": ["three_quarter", "side"], "size": 384, "out_path": "/abs/x.mp4"}` | `{"path": "/abs/x.mp4", "frames": 97, "fps": 30, ...}` |
| `pose.readback` | `{"armature": "...", "frames": [1, 24], "bones": ["..."]}` | `{"heads": {"bone": [[x,y,z], ...]}}` (rig.describe space as of v1.1, i.e. world, evaluated with constraints) |

(v1.1) Bridge extensions, defined by the bridge thread and documented in `blender/`: `mesh.measure`
(real-mesh floor contact, slide and self-penetration), `snapshot.take` / `snapshot.list` /
`snapshot.restore`, `file.open` / `file.save`, `shutdown` (headless). `clip.apply` may return extra
fields. The core does not call these yet.

Frames in bridge params are **scene frames** (`start_frame` + clip frame). Paths are absolute on the
Blender machine. `render.views` should be fast (workbench or EEVEE, small size); several frames and views
may be tiled into one contact sheet, in which case return one image with `"view": "sheet"`.
(v1.4) `render.video` params: `frame_start`, `frame_end` (scene frames, default the scene range), `views`
(default `["three_quarter", "side"]`), `size` (pixels per view, even, 64-1024), `step` (every Nth frame;
playback stays real time), `engine`, `facing`, `out_path` (absolute `.mp4`). Blender renders every frame
with one fixed framing, tiles the views side by side and writes H.264 itself; returns `{"path", "frames",
"frame_range", "step", "fps", "views", "size", "engine", "notes", "seconds"}`. `jm host_video` calls it.

The same data can travel as files when no socket is available:
`jm map rig.json -o profile.json`, `jm compile roar.jm --rig rig.json --profile profile.json -o clip.json`.

## 7. Reference motion `jm.ref/1` (video thread to core)

For motion that comes from a video or any pose estimator. The core turns it into a layer that the
language can then trim, exaggerate, pin and check like any other motion.

```json
{
  "format": "jm.ref/1",
  "name": "roar_take3",
  "fps": 30,
  "frame_count": 90,
  "space": "jm",
  "points": {
    "hips": [[x,y,z], "..."], "head": [[x,y,z], "..."], "hand.L": [[x,y,z], "..."]
  },
  "confidence": { "hand.L": [0.9, "..."] },
  "source": {"kind": "video", "estimator": "name+version", "notes": "free text"}
}
```

- `points`: 3D joint positions per frame, keyed by canonical bone name; the point is the bone's **head**
  (so `lower_arm.L` is the elbow, `hand.L` the wrist, `head` the base of the skull). Extra keys allowed:
  `head_top`, `toes.L/R` tip as `toe_tip.L/R`, `finger_tip.L/R` (middle fingertip).
- `space: "jm"` means section 1 axes (Z up, facing -Y, left +X). Scale is free: the core rescales by
  hip-to-head distance. Root motion is taken from `hips`.
- Minimum useful set: hips, spine or chest, head, both upper_arm / lower_arm / hand, both
  upper_leg / lower_leg / foot. Missing joints keep the base pose.
- `confidence` is optional, 0..1 per frame; low-confidence samples are bridged by the core.
- Twist about a bone's own axis cannot be recovered from points alone. Estimators that output rotations
  may add `"rotations": {"<canonical>": [[w,x,y,z], ...]}`: world-space rotation of the bone
  **relative to the normalized T-pose** (section 2). When present it wins over `points` for that bone.

(v1.1) Optional extra fields, as the video tool emits them: `"contacts": [{"effector": "foot.L",
"start": 12, "end": 40}]` (inclusive reference frames; used when the layer says `contacts`) and
`"keys": [frame, ...]` (ignored by the core for now). Unknown fields are ignored. The floor is
z = 0. Root height is matched at the hip joints (midpoint of the two `upper_leg` points) scaled by
leg length; horizontal travel is taken from `hips` relative to the layer's first frame.
`confidence` is read but **not used yet** (see SHORTCUTS.md).

In the language: `ref roar_take3 from "roar_take3.json"` then
`layer roar_take3 0s..3s [from 0.5s] [speed 1] [gain 1.2] [contacts]`. The core can also write this
format from any compiled clip (`jm compile ... --ref_out file.json`), which moves a motion from one
rig to another.

## 8. Motion language (summary; full grammar in `docs/LANGUAGE.md`)

Line-based, `#` comments, `;` separates statements on one line. Times are `0.5s` or `12f`.
Lengths are fractions of rig height (portable across rigs) unless suffixed `m`.

```
clip feral_roar fps 30 len 2.4s base stand
pose crouch { root up -0.10 fwd 0.02; torso bend 40; upper_arm raise -50 swing 20; lower_arm bend 80 }
contact foot.L 0s..2.4s
at 0.5s crouch ease inout
at 0.8s roar ease out overshoot 0.15
shake head twist amp 5 freq 9 0.8s..1.6s
lag lower_arm,hand 0.05s
spring chain:tail f 2.5 z 0.3
reach hand.L 1.0s..1.4s to head+(0.1 -0.1 0.0)
contact chain:fore.L 0s..3s rest
step foot.L 1s..1.3s by (0.15 0)
at 1s { chain:tail bend 40; bone:"jaw lower" bend -30 }
limb fore tuck 0.6s..0.9s
move 0.5s..0.7s by (0 0.2 0.1) ease in
phase flight 0.6s..1.0s
balance 0s..2s
leap 0.7s dist 1.6 rise 0.3
```

## 9. Per-op report `jm.report/1`

Every op (statement added, changed or removed) returns this. Text form is about 100 tokens; `--json`
gives the same fields as an object.

```
ok #7 at 0.8s roar | feral_roar 73f@30 2.40s
delta: 23 bones f15-48, max rot 62deg head @f24, max pos 0.21m hand.L @f24
slide: 0.000m | pen: 0.000m | gaps: 0 | limits: 1 (head.bend -52 < -45 @f24)
vel: 840deg/s lower_arm.L @f22 | com: margin 0.06m
warn: none
```

JSON fields: `ok`, `op`, `error`, `clip {name, frames, fps, seconds}`,
`delta {bones, frame_range, max_rot_deg {value, bone, frame}, max_pos_m {...}}`,
`checks {foot_slide_m [{effector, max, frame}], penetration_m {max, point, frame},
contact_gaps [{effector, max_m, frame}], crouch [{effector, min_pct, frame}], joint_limits [{bone, dof, value, limit, frame}],
max_ang_vel {deg_s, bone, frame}, com_margin_m {min, frame, phase?}, self_hits [{a, b, depth_m, frame}],
flow {stall {speed, frame, around}?, flights [{from, to, fall_m_s2, speed_min, speed_max, ballistic}], jolt {dv_m_s, frame}?},
flung [{limb, from, to}], phases [{name, from, to, rise_m?, note?}]}`,
`warnings [text]`.

A failed op changes nothing and returns `ok: false` with a one-line error naming the token.

## 10. Mesh `jm.mesh/1` and review without Blender (v1.2)

The core draws shaded PNG contact sheets itself (`jm render`, MCP `jm_render` returns the image), so a
model can look at a motion with no Blender running. With no mesh it draws a mannequin of capsules on
the bones. With a mesh it skins the real character (linear blend, top 4 weights).

Bridge method `mesh.export`, params `{"armature": "...", "max_triangles": 30000, "path": optional}`.
The bridge always writes a file and returns `{"path", "vertices", "triangles", "bones", "note", "bytes"}`.
The file holds:

```json
{"format": "jm.mesh/1", "name": "Armature",
 "vertices": [[x, y, z], ...],
 "triangles": [[a, b, c], ...],
 "skin": {"bones": ["bone name", ...], "indices": [[i, i, i, i], ...], "weights": [[w, w, w, w], ...]},
 "note": "free text: base mesh, thinning, ..."}
```

Vertices are rest positions in the same space as `jm.rig/1`. All meshes bound to the armature are
merged, base mesh without modifiers. `indices` point into `skin.bones`; weights are normalised and
padded with weight 0. Over `max_triangles` the bridge keeps an evenly spaced subset of triangles
(holes, not decimation) and says so in `note`. `jm host_mesh` stores the file in the session; after
that `jm render` needs no Blender.

## 11. Critic pass (`jm critique`)

The core prepares the material; it never calls a model. `jm critique -s S --intent "..."` writes
into `<session>/critic/` (or `--out`): `keys.png` (up to 12 key moments, 6 per band, side and
three-quarter rows, one shared camera), `strip.png` (every Nth frame from the side, about 30 cells,
camera follows the body), `motion.png` (body height and travel, limb-end speeds, limb-end heights
with authored contacts, largest per-frame joint rotation), `facts.md`, `prompt.md` and
`request.json`:

```json
{"format": "jm.critic_request/1", "script_hash": "16 hex", "intent": "...", "body": "quadruped",
 "prompt": "full prompt text", "images": [{"file": "keys.png", "what": "..."}],
 "response_schema": {"JSON schema of the verdict"}}
```

The critic answers with a verdict:

```json
{"verdict": "pass" | "revise", "summary": "...",
 "issues": [{"severity": "must_fix" | "should_fix" | "nitpick", "time": "0.80-1.00s", "part": "forelegs",
             "seen": "...", "fix": "...", "confidence": "high" | "medium" | "low"}]}
```

`critique --verdict JSON_OR_PATH` extracts the first JSON object with a `verdict` field from the
text, normalises severities, sets `verdict` to `revise` exactly when there is a must-fix issue, and
stores it in `critic/verdict.json` (plus `critic/history.jsonl`) with the script hash of the package
it judged. With `JM_CRITIC_CMD` set (or `--run "command"`), `critique` runs
`command "<package dir>"` itself and reads the verdict from its stdout. Over MCP, `inline: true`
returns the images and prompt in the tool result for hosts that cannot start a second model.

## Changelog

- v1 (2026-12-11): first version.
- v1.1 (2026-12-11), all additive except the first item:
  - Section 1: the rig is described in world space with the armature object transform applied
    (bridge thread's finding on imported rigs), not raw armature space.
  - Section 2: any rig is first-class. Every non-canonical bone is in a named chain; creature rigs
    have `humanoid: false`; chain axes are defined from the bone's own direction; `root_bone`.
  - Section 3: tails are not trusted and are rebuilt from child heads when they look meaningless.
  - Section 4: profile gains `humanoid` and `root_bone`.
  - Section 5: `canonical` may be `chain:NAME[i]`; only moving bones get tracks.
  - Section 6: bridge extension methods listed.
  - Section 7: optional `contacts` and `keys`; how root motion is scaled; `--ref_out`.
  - Section 8: `bone:NAME`, `chain:NAME[i]`, chain effectors, `ref` / `layer`, `step`, `contact ... rest`.
  - Section 9: report also carries `joint_limit_count` and `airborne_frames`.
- v1.2 (2026-12-11), additive: section 10, `jm.mesh/1`, bridge method `mesh.export`, core `render`.
- v1.3 (2026-12-11), additive: `unit_m` on `jm.rig/1` and `jm.clip/1`; centimetre rigs are converted
  so `_m` figures are metres (Hayden's troll and goblin are 225 units tall and reported "225 m").
  `clip.apply`'s `verify_max_error_m` and `mesh.measure` are in metres too; `mesh.measure` takes an
  optional `unit_m`. Section 6 text fixed: `pose.readback` has returned world space since v1.1.
- v1.4 (2026-12-11), additive: profile `facing` ("-Y" default, "+Y" turned inside the core, section 1);
  `render.views` takes `facing`; bridge method `render.video` (MP4 of a frame range) and core `host_video`;
  core `video` (MP4 from the core renderer, no Blender);
  `step ... peak SHARE` (section 8); report `checks.crouch` (section 9).
- v1.5 (2026-12-11), additive: section 8 statements `limb`, `move`, `phase`, `balance` and recipes
  `leap`, `pounce`, `shakeoff`; core commands `limbs` and `expand`. Section 9: `com_margin_m` is now
  given for creatures too (capsule estimate) and carries `phase` when the low point is in a launch,
  flight, contact or strike phase; new `checks.flow`, `checks.flung`, `checks.phases`; creature limb
  joints appear in `joint_limits` with dof `fold(solved)` or `backward(solved)`.
- v1.6 (2026-12-11), additive: section 11 (critic): core `critique`, `jm.critic_request/1`, the verdict
  format. (PR 9 left its number to the merge, since PRs 5 and 7 both called their change v1.3.)

# Just Move

**Type a motion to your LLM. Get a finished animation on your rig in Blender.**

"Feral roar." "Drunk stagger." "Startled animal." You say it, the model animates it. Just Move gives
a language model what it needs to do that well: a short motion language, numbers back after every
statement so it can see what it did wrong, pictures it can look at in a fifth of a second, and a
Blender bridge that lands the result on your own rig.

It works on humanoids (Mixamo, Rigify, VRM, Unreal-style and unnamed skeletons are mapped
automatically, so one script runs on all of them) and on anything else: quadrupeds, tails, wings and
jaws are driven through named bone chains.

![Feral roar on Cesium Man, drawn by the core with no Blender running](examples/renders/feral_roar_cesium_man_mesh.png)

*The feral roar from `examples/feral_roar.jm`, rendered by the Rust core alone in 0.2 seconds.*

> **Status: one day old.** It was built in a single sprint on 2026-12-11. The roar acceptance test
> passes on six humanoid rigs and a synthetic wolf, and the Blender bridge reproduces the core's
> poses to within micrometres on plain rigs. A lot is still rough. Every stub, shortcut and untested
> path is written down in [SHORTCUTS.md](SHORTCUTS.md). Read it before you trust anything here.

## How it works

```
 you ── "feral roar" ──▶ your LLM
                           │  writes the motion one statement at a time
                           ▼
                  core/  jm  (Rust)  ──▶ numeric report after every statement
                           │         ──▶ shaded contact sheet, no Blender needed
                           ▼  jm.clip/1
                  blender/  bridge add-on  ──▶ keyframes on your rig, checked bone by bone
                           ▲
                  mocap/  video or BVH  ──▶ reference motion the model can layer in and edit
```

| Part | What it is |
| --- | --- |
| [`core/`](core) | The Rust core, binary `jm`. Rig auto-mapping, the motion language, the compiler (FK, IK, contacts, steps, secondary motion), the checks, the software renderer, a CLI and an MCP server. |
| [`blender/`](blender) | A thin Python add-on. Describes rigs, applies clips (through the animator's controls on Rigify), verifies the result, measures the real mesh, renders, snapshots for undo. It holds no motion logic. |
| [`mocap/`](mocap) | The fallback for motion that is easier to show than to say. Turns a video or a BVH file into reference motion, key poses and a report. |
| [`CONTRACT.md`](CONTRACT.md) | The file formats and the protocol between the three. |
| [`docs/LANGUAGE.md`](docs/LANGUAGE.md) | The motion language, written for the model. `jm help` prints it. |

### The language

Poses are named and build on each other, timing is keyed with easing, and feet stay put because
you say so. This is the middle of the roar:

```
clip feral_roar fps 30 len 3.2s base stand
pose ready : stand { upper_leg spread 9 twist 14; root up -0.015 }
pose roar : ready {
  root up -0.06 fwd 0.045
  torso bend -27; neck bend -16; head bend -28
  upper_arm raise -34 swing -32 twist -35; lower_arm bend 62 twist -45
  fingers curl 38 spread 26
  jaw open 36
}
```

Joint values are degrees from a T-pose and mean the same thing on every rig. On a creature you
write `chain:tail bend 20` or `chain:fore.L[1] bend -30` instead.

### The feedback loop

Every statement answers in about 9 milliseconds with a report of roughly 100 tokens:

```
ok #2 at 0.6s { upper_arm.R raise 60; lower_arm.R bend 70 } | wave 61f@30.0 2.0s
delta: 24 bones f1-60, max rot 141.4deg lower_arm.R @f18, max pos 1.068m little_distal.R @f18
slide: foot.L 0.0m foot.R 0.0m | pen: 0 | gaps: 0
limits: 0
vel: 339.0deg/s upper_arm.R @f10 | com: margin 0.035m @f0
warn: none
```

That is what moved, foot slide, floor penetration, reach gaps, joint limits, peak speed and balance.
A statement that fails changes nothing. `look` gives joint positions as numbers, `render` gives a
picture, and `undo`, `checkpoint` and `rollback` make experiments cheap.

## Quick start

### 1. The core alone (no Blender)

You need [Rust](https://rustup.rs).

```sh
cd core && cargo build --release && cargo test
J=target/release/jm

$J rig_map tests/rigs/rig_xbot.json        # how a real Mixamo export maps

# compile the roar for a rig, write the clip and a shaded contact sheet
$J compile ../examples/feral_roar.jm --rig tests/rigs/rig_cesium_man.json \
   --mesh tests/meshes/mesh_cesium_man.json --out roar.clip.json --png roar.png

# a creature, driven through chains only
$J compile ../examples/creature_roar.jm --rig tests/rigs/rig_demo_wolf.json --png wolf.png

# or build a motion the way a model does, one statement at a time
$J new -s demo tests/rigs/rig_rigify.json
$J op -s demo 'clip wave fps 30 len 2s'
$J op -s demo 'at 0.6s { upper_arm.R raise 60; lower_arm.R bend 70 }'
$J look -s demo 0.6s
$J render -s demo --out wave.png
$J video -s demo --out wave.mp4 --open   # MP4 preview to watch, every frame, no Blender
```

### 2. Give it to your LLM

`jm mcp` is an MCP server over stdio. Add it to any MCP client:

```json
{ "mcpServers": { "just-move": { "command": "/path/to/just_move/core/target/release/jm", "args": ["mcp"] } } }
```

The model should call `jm_help` first. It returns the whole language reference. `jm_render` returns
the image itself, so the model can see its own work. `jm_video` writes an MP4 preview for you
to watch (the model gets the file path; it cannot watch video itself). Any agent with a shell can use the CLI
instead; the commands are the same.

### 3. On your rig in Blender

Blender 4.2 or newer. Install the `blender/justmove_bridge` folder as an add-on, open the sidebar in
the 3D viewport, tab **Just Move**, and press **Start bridge**. Or run it headless:

```sh
blender -b character.blend --python blender/headless.py -- --port 9877
```

Then, from the core:

```sh
$J host_rig -s roar            # read the rig from Blender and map it
$J host_mesh -s roar           # optional, once: fetch the mesh so `render` draws the real character
$J op -s roar '...'            # author the motion
$J host_apply -s roar          # bake keyframes; the bridge checks every bone against the core
$J host_render -s roar --times 0s,1s
$J host_video -s roar --out roar.mp4   # MP4 of the applied clip, rendered by Blender
```

In Blender the **Just Move** sidebar tab also has a **Render MP4 preview** button for the active armature.

More in [blender/README.md](blender/README.md).

### 4. From a video or mocap file

```sh
cd mocap && cargo build --release
pip install mediapipe opencv-python-headless
target/release/jm-mocap video roar.mp4 -o out/roar.json --start 2.0 --end 5.5
target/release/jm-mocap bvh walk.bvh -o out/walk.json
```

In a script, `ref r from "out/roar.json"` and `layer r 0s..3s contacts` bring it in. Keys written
on top act as offsets, so the model can edit a capture instead of treating it as a black box. More
in [mocap/README.md](mocap/README.md).

## How fast is it

Measured on 2026-12-11 on a 4-core cloud machine with no GPU, one run each.

| Step | Time |
| --- | --- |
| Map a rig | 3 ms |
| One statement with its report | 9 ms average, 12 ms worst (Rigify, 160 bones) |
| Compile the whole roar and export the clip | 5 to 9 ms |
| Contact sheet without Blender, 6 frames by 3 views at 256 px | 0.15 s mannequin, 0.22 s real mesh |
| Same at 512 px | 0.66 to 0.74 s |
| Blender start with a character loaded | 0.5 to 0.75 s |
| MP4 preview without Blender, all 97 frames of the roar, 3 views at 320 px | 3.0 s mannequin, 3.3 s real mesh (Cesium Man) |
| MP4 preview in Blender, same clip and size (Cycles on CPU) | 51 s (291 renders at 0.17 s each). Workbench on a desktop GPU should be much faster; not measured |
| Apply the 97-frame roar in Blender | 0.04 to 0.14 s on plain rigs, 24 to 30 s on Rigify |
| Blender render of the same sheet (Cycles on CPU) | 2.1 to 3.5 s at 256 px, 6.6 to 8.9 s at 512 px |

From prompt to finished motion took about 2 minutes in two cold tests, where a fresh model was given
only the binary and `jm help` and made 8 to 12 tool calls. Almost all of that is the model thinking.

## What has been tested

- **Mapping:** Mixamo Xbot, Rigify, Seed-san (VRM) and Cesium Man from real Blender exports, plus
  three synthetic rigs. All humanoids map completely. The synthetic wolf maps to named chains.
- **The roar:** zero foot slide, penetration and reach gaps on all six humanoid rigs and on the wolf.
- **In Blender:** the core's clips land within 0.000001 to 0.000006 m on plain rigs and 0.0006 m on
  Rigify, measured by the bridge.
- **Cold tests:** two fresh models each wrote a motion from the help text alone
  ([examples/cold_tests](examples/cold_tests)).
- `cargo test` in `core/` runs 33 tests (about 1.5 minutes from clean; dependencies are built optimised even in debug). `python blender/tests/run_tests.py` runs the bridge on all rigs.

## Honest limits

The full list is [SHORTCUTS.md](SHORTCUTS.md), one table per part. The ones that matter most:

- **The creature path has only seen a synthetic wolf.** No real quadruped rig has been tested.
- **The example motions were written by the model that built the tool.** Quality on arbitrary
  prompts and with other models is unproven beyond the two cold tests.
- **Rigify is slow and not exact.** Applying a clip takes 24 to 30 seconds, and finger bases are
  still up to about 12 degrees off.
- **The core checks joints, not skin.** A clean report does not guarantee clean feet: one test motion
  sank its soles 3 cm into the floor on the real mesh. The bridge's `mesh.measure` catches this.
- **The built-in renderer is for judging poses.** Flat grey shading, no materials, no perspective.
  It has been tested on one real mesh, and `host_mesh` has not yet been run against a live bridge.
- **Secondary motion is signal processing** (springs, overshoot, shake), not physics.
- **The MCP server has only been tested by piping JSON into it**, not with a real client.
- **Video capture is single-camera pose estimation**, with the noise that implies.

## Licence

To be decided. Cesium Man (`core/tests/meshes`, `blender/tests/fixtures`) is © Cesium, CC BY 4.0;
other test rigs and their terms are listed in [blender/RIGS.md](blender/RIGS.md).

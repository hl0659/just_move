# Just Move bridge for Blender

The Blender side of Just Move. It lets the `jm` core (and through it an LLM) work on the rigs in a Blender file:

- **describe** a rig as `jm.rig/1`
- **apply** a `jm.clip/1` as keyframes, on the animator's controls when the rig has them
- **check** the result against what the core predicted, bone by bone
- **measure** floor contact, foot slide and self-penetration on the real deformed mesh
- **render** small multi-view contact sheets the LLM can look at, and MP4 previews for a person to watch
- **snapshot** and restore, so every apply can be undone

The bridge holds no motion logic. What a roar is lives in the core. The protocol is in `CONTRACT.md` section 6.

## Run it

In Blender (4.2 or newer): install the `justmove_bridge` folder as an add-on, open the sidebar in the 3D viewport,
tab **Just Move**, press **Start bridge**. It listens on `127.0.0.1:9877` (`JM_BRIDGE_PORT` overrides).

Without the UI:

    blender -b character.blend --python blender/headless.py -- --port 9877
    python blender/headless.py --open character.glb        # with `pip install bpy`

It prints `JM_BRIDGE_READY 127.0.0.1:9877` and serves until it receives `{"method": "shutdown"}`.

Then, from the core: `jm host_ping`, `jm host_rig -s t`, `jm op -s t --text "..."`, `jm host_apply -s t`,
`jm host_render -s t --times 0s,1s`, `jm host_video -s t --out t.mp4`.

The sidebar tab also has **Render MP4 preview**: the scene's frame range of the active armature, written next to
the .blend as `<name>_jm_preview.mp4`. Blender is busy until it finishes.

## Methods

Contract methods: `ping`, `scene.info`, `rig.describe`, `clip.apply`, `render.views`, `pose.readback`.

Bridge extensions:

| Method | Params | Result |
| --- | --- | --- |
| `mesh.measure` | `armature`, `frames`, `groups` `{name: [bones]}`, `pairs` `[[a, b]]`, `floor_z`, `contact_eps` | per group: lowest height, floor penetration, contact runs, foot slide; per pair: deepest self-penetration and frame; whole body floor penetration |
| `mesh.export` | `armature`, `max_triangles` (30000), `path` | writes the skinned rest mesh as `jm.mesh/1` and returns its path, so the core can draw the real character without Blender. Over the limit it subsamples triangles (holes), it does not decimate |
| `snapshot.take` / `snapshot.list` / `snapshot.restore` | `armature`, `label` / `id` | `clip.apply` takes one automatically; restore brings back action, pose, switches, frame range and fps |
| `rig.build` | `rig` (a `jm.rig/1` object or path), `name` | builds a bones-only armature from a description |
| `file.open` / `file.save` | `path` | `.blend`, `.glb`, `.gltf`, `.vrm`, `.fbx` |
| `render.video` | `armature`, `frame_start`, `frame_end` (scene range), `views` (`three_quarter`, `side`), `size` (384), `step` (1), `engine`, `facing` (`-Y`), `out_path` (.mp4) | renders every frame with one fixed framing, views side by side, and writes an H.264 MP4 with Blender's own writer. An old file at `out_path` is deleted first. Returns `path`, `frames`, `fps`, `size`, `seconds` |
| `shutdown` | | headless only |

Extra `clip.apply` params: `ik` (`none` default, `auto`, `legs`, `arms`, `all`; Rigify only, experimental),
`controls` (`{bone: {control, measure}}` to say which control drives a bone on a rig the bridge does not know),
`snapshot` (default true).

Extra `clip.apply` results: `mode` (`direct` or `controls (closed loop)`), `verify_worst`, `verify_points`,
`keys_written`, `notes`, `warnings`, and on control rigs `control_follow_worst`, `control_follow_over_tolerance`
(every bone that did not end up where the clip says, with degrees and frame) and `solver`.

Extra `render.views` params: `sheet` (default true: one image, rows are frames, columns are views),
`sheet_format` (`png` or `jpg`), `engine` (`auto`, `CYCLES`, `BLENDER_WORKBENCH`, `BLENDER_EEVEE`), `shading`
(`clay` or `material`), `samples`, `out_dir`, `facing` (`+Y` turns the views for a character that faces +Y).

## How clips land on a rig

**Plain rigs** (Mixamo, VRM, game skeletons: deform bones are free). `rot` and `loc` go straight onto the pose
bones as the contract says. `loc` is divided by the armature object's scale, since imports often carry 0.01.

**Control rigs** (Rigify today). The core sees the deform skeleton. The bridge turns the clip into armature-space
targets with the contract's own formula, then for every frame sets controls, lets Blender evaluate the whole rig,
measures where the deform side really is, and corrects until it matches. Where controls overlap (Rigify's spine)
it probes how each control moves the bones and solves them together. It never needs to know how the rig is wired,
only which control belongs to which bone, and it reports whatever error is left instead of hiding it.

Rigs are described in world space (object rotation and scale applied), because imported armatures are often
Y-up centimetres in their own space. Bone tails from glTF imports are junk; a warning says so.

## Tests

    python blender/tests/run_tests.py            # all rigs, about 1 minute
    python blender/tests/acceptance.py <clips dir> [rig ...]   # the core's clips on real rigs, sheets + report.json

`tests/synth.py` is an independent Python reading of the contract's pose formula. The tests build a clip with it
for each rig, apply it through the bridge and require the bones to land within 1 mm of its prediction.
Rigs and licenses: `RIGS.md`. Results of the last acceptance run: `acceptance/`.

Known gaps are listed in `SHORTCUTS.md` at the repo root, bridge table.

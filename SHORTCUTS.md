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
| B1 | Previews in this workspace were rendered with Cycles on CPU. The Workbench path, which is the default inside a normal Blender window, was never executed | The container has no GPU or EGL; asking for Workbench kills the process | Renders on a user's machine go through code that has not run once. Could fail or look different | open |
| B2 | The add-on has never run inside the Blender UI. Only register/unregister and the same server code in headless mode were tested, on Blender 5.3.1 (`pip install bpy`). `bl_info` claims 4.2+, untested | No display here | The panel, the timer that polls the socket, and behaviour while the user is working in the viewport are unproven | open |
| B3 | On Rigify, keys go on FK controls (plus `torso` and the spine tweak controls); limbs are switched to FK with `IK_FK=1` keyed on the first frame | FK controls reproduce the clip to millimetres | An animator who prefers IK hands and feet gets FK keys; tweak controls carry keys, which some animators dislike | open |
| B4 | IK controls are not keyed by default, although the brief said to key IK controls when present. `ik=auto/legs/arms/all` exists but is experimental: on the roar the Rigify IK leg put the knee 2.5 to 8 cm from where the clip wants it, so the limb falls back to FK and says so | Could not make the swivel solve converge in the time; did not want to ship feet that are right with knees that are wrong | No IK keys. Planted feet rely on dense FK keys (measured slide on Rigify roar: 4 mm total over 97 frames) | open |
| B5 | Rigify finger base joints cannot twist about their own axis. The roar's finger spread leaves up to 24 degrees of error on `DEF-f_*.01` bones | Rig limitation; reported in `control_follow_over_tolerance`, not corrected | Fingers on Rigify are less splayed than the clip asks; hand positions end up 2.5 mm off the core's prediction | open |
| B6 | Only Rigify has a control lookup. Any other control rig (Auto-Rig Pro, MetaHuman control rig, custom) is detected by constraints and then keyed directly on its constrained bones with a warning, which will usually not work. The `controls` override param for such rigs is untested | No such rigs available to test; a generic control finder was not built | "Any rig" currently means any plain skeleton plus Rigify | open |
| B7 | MetaHuman, Unreal Mannequin, Auto-Rig Pro, Character Creator and DAZ rigs were not tested at all | No freely licensed files reachable from here | Unknown behaviour on the rigs Hayden uses for Ashen Spire (MetaHuman) | open |
| B8 | The Rigify test body is a blocky stand-in mesh built by the test | Rigify ships no character mesh | Mesh measurements and renders on Rigify are of boxes, not a skinned character | open |
| B9 | The Mixamo test character is downloaded from the three.js repo at test time | Adobe does not allow redistributing Mixamo characters standalone | Tests need network on first run; the file's license should be checked before anyone ships it | open |
| B10 | The bridge does math on control rigs (evaluates the contract's pose formula, runs a solver), and divides `loc` by object scale on all rigs. The contract said no math in Python | Keys on controls cannot be computed without evaluating the rig inside Blender | None for results; it is a second implementation of the pose formula that must stay in step with the core (the verify check would catch drift) | open |
| B11 | Rigs are described in world space, not armature space as CONTRACT v1 said (core agreed, v1.1). A character whose object is turned to face another way is not re-aligned to face -Y | Imported armatures are often Y-up centimetres in their own space | A rotated character may get motion aimed along the wrong heading unless the core detects facing | open |
| B12 | `ground_z` is always reported as 0.0 | Assumed the floor is the world origin plane | Characters standing on a raised floor get wrong contact numbers | open |
| B13 | `mesh.measure` penetration is a heuristic: a vertex counts as inside when the nearest surface of the other group faces away, within 12 cm. Vertices belong to a group when over half their weight is on its bones. Slow Python loop per vertex | Exact inside tests need watertight meshes, which characters are not | Can miss deep or thin penetrations and can flag near-misses; slow on dense meshes; if modifiers change vertex count the group comes back empty (reported) | open |
| B14 | Contact sheets have no frame or view labels drawn on them (layout is in the JSON). Clay shading ignores the character's materials. 8 samples, noisy | No text drawing without a GPU context; speed | The LLM must read row and column meaning from the JSON | open |
| B15 | When no mesh is bound, the preview is a stick figure made from deform bones | Better than refusing | Creature rigs without a mesh are hard to read | open |
| B16 | `clip.apply` resets every bone to rest first, including bones the clip does not track (face, props), and switches tracked bones to quaternion mode on plain rigs | Contract: untracked bones stay at identity | A hand-posed face is cleared by an apply. It is in the snapshot, and restore brings it back, but nothing merges it | open |
| B17 | Snapshots cover the armature's action, pose, numeric bone properties, frame range and fps. They do not cover NLA tracks, drivers, constraints or other objects. NLA strips on the armature keep playing on top of an applied clip | Kept to what apply changes | Rigs animated through the NLA may show mixed motion | open |
| B18 | The socket has no authentication and `file.open`/`file.save` take any path. Bound to 127.0.0.1 only | Contract specifies a plain local socket | Any local process can drive Blender while the bridge is running | open |
| B19 | Requests run one at a time on Blender's main thread. Rigify roar (97 frames, 51 bones) takes 43 s to apply, during which the UI would freeze | Closed-loop solve re-evaluates the rig many times per frame | Slow iteration on control rigs; plain rigs take under 0.1 s | open |
| B20 | Untested: non-uniform object scale (warned), bones with inherit rotation off on control rigs, linked or library-override rigs, several armatures in one file, Rigify rigs other than the default human, Rigify with custom bone names | Time | Unknown | open |
| B21 | Preview bug found and fixed during this work: every row of a contact sheet showed the same frame. A test now compares rows | Preview scene rendered the pose from the user's scene | None now; noted because early sheets in this thread were wrong | fixed in this PR |
| B22 | No Python MCP server was written, although the thread brief asked for one | CONTRACT.md gives the single MCP server to the core (`jm mcp`); a second one would split the LLM's interface | None; the bridge is reached through `jm` | open |

## Video-to-motion thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |

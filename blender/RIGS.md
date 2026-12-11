# Test rigs and their licenses

Nothing here is committed to the repo except the bone descriptions in `tests/fixtures/` (names, positions and axes
of bones, exported with `rig.describe`). The model files are downloaded into `tests/.cache/` by `tests/rigs.py`.

| Key | What | Source | License | Why it is in the set |
| --- | --- | --- | --- | --- |
| `xbot` | Mixamo "X Bot", 67 bones, `mixamorig:` names | three.js examples, `examples/models/gltf/Xbot.glb` | Mixamo character by Adobe. Adobe allows royalty-free use of Mixamo characters in projects but not redistributing them as a standalone asset, which is why it is fetched and never committed. Check Adobe's terms before shipping it anywhere. | Real Mixamo naming, armature object scaled 0.01, junk bone tails from glTF import |
| `cesium_man` | CesiumMan, 19 bones, no fingers, odd names (`Skeleton_arm_joint_L__3_`) | Khronos glTF-Sample-Assets | CC BY 4.0, (c) 2017 Cesium | Sparse skeleton, unhelpful names, armature parented under a rotated object |
| `seed_san` | Seed-san VRM 1.0 sample, 132 bones incl. hair, bag and a robot arm | vrm-c/vrm-specification `samples/Seed-san` | VRM Public License 1.0, model by VirtualCast, Inc. | VRM humanoid plus many non-humanoid bones |
| `rigify` | Rigify human, generated from Blender's bundled metarig, 706 bones of which 160 deform | Blender's Rigify add-on | Rigify is GPL; the rig is generated at test time | A real control rig: keys must land on controls, not deform bones |
| (wolf) | `rig_demo_wolf.json`, 33 bones | written by the core thread | project's own | Non-humanoid; bones only, built with `rig.build` |

Not covered, because no freely licensed file could be fetched here: MetaHuman, Unreal Mannequin, Auto-Rig Pro,
Character Creator, DAZ. The Rigify body mesh is a blocky stand-in built by the test (`tests/rigs.py`), because
Rigify ships no character mesh.

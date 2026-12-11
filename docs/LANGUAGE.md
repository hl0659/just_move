# Just Move motion language

You write a motion as a short script. Every statement you add comes back with a numeric report, so
you can see what moved and what broke before adding the next one. This file is what `jm help` and
the MCP tool `jm_help` return.

## Workflow

1. `host_rig` (Blender) or `new --rig rig.json` starts a session and prints the mapping: whether the
   rig is a **humanoid** (canonical bone names work) or a **creature** (everything is chains), which
   chains exist, and the root bone. Read it. Low-confidence lines deserve a look.
2. `op "clip NAME fps 30 len 3s base stand"` first, then contacts, poses and keys, one `op` at a time.
3. Read each report. Fix what it flags with `set N "..."`, `del N` or `undo`.
4. `look 0.9s` gives joint positions as numbers; `svg` or `host_render` gives pictures.
5. `checkpoint NAME` before experiments, `rollback NAME` to return.
6. `host_apply` bakes it in Blender (or `export` writes the clip file).

How to build a motion that reads well: block the big poses first (anticipation, the action, the
settle), get the timing right with `ease`, then add `overshoot`, `lag`, `spring` and `shake`. Pin
feet with `contact` before moving the root, or they will slide.

## Grammar

```
script    = clip { statement }
clip      = "clip" NAME ["fps" NUM] ["len" TIME] ["base" ("stand" | "tpose")]
statement = pose | at | contact | reach | lag | spring | shake | osc | wave | mark | ref | layer
pose      = "pose" NAME [":" PARENT] "{" { assign (";" | newline) } "}"
assign    = SELECTOR VALUE NUM { VALUE NUM }
at        = "at" TIME (NAME | "{" assigns "}") ["ease" EASE] ["overshoot" NUM] ["settle" TIME] ["only" SELECTORS]
contact   = "contact" EFFECTOR RANGE
reach     = "reach" EFFECTOR RANGE "to" [ANCHOR "+"] "(" LEFT FWD UP ")" ["blend" TIME]
lag       = "lag" SELECTORS TIME ["step"]
spring    = "spring" SELECTORS ["f" HZ] ["z" DAMPING]
shake     = "shake" SELECTORS VALUE ["amp" NUM] ["freq" HZ] [RANGE] ["seed" INT]
osc       = "osc" SELECTORS VALUE ["amp" NUM] ["freq" HZ] ["phase" DEG] [RANGE]
wave      = "wave" CHAIN VALUE ["amp" NUM] ["freq" HZ] ["phase" DEG_PER_BONE] [RANGE]
mark      = "mark" TIME NAME
ref       = "ref" NAME "from" PATH
layer     = "layer" NAME RANGE ["from" TIME] ["speed" NUM] ["gain" NUM] ["contacts"]

TIME      = NUM "s" | NUM "f"            0.5s, 12f
RANGE     = TIME ".." TIME               0.9s..2.1s
SELECTORS = SELECTOR { "," SELECTOR }    no spaces around commas
EASE      = linear | in | out | inout | in3 | out3 | inout3 | snap | step
EFFECTOR  = foot.L | foot.R | hand.L | hand.R | chain:NAME
```

`#` starts a comment. `;` or a newline ends a statement. Names with spaces go in quotes:
`bone:"head 1"`. Lengths are fractions of the rig's height unless suffixed `m` (`0.1` or `0.18m`).

## Selectors

| Selector | Means |
| --- | --- |
| `head`, `jaw`, `hips`, `spine`, `chest`, `upper_chest`, `neck` | one canonical bone |
| `upper_arm.L`, `foot.R` | one side |
| `upper_arm`, `upper_arm.*` | both sides, mirrored so one number is symmetric |
| `torso` | spine + chest + upper_chest; the value is **shared out** between them |
| `arms`, `legs` (with optional `.L` / `.R`) | the three limb bones (for lag, spring) |
| `fingers`, `thumb`, `index`, `middle`, `ring`, `little` (optional side) | finger groups; `curl` and `spread` are weighted per joint |
| `chain:tail`, `chain:ear.L`, `chain:ear.*` | a named chain; `bend/side/twist` values are shared out along it |
| `chain:tail[2]` | one bone of a chain, counted from 0 at the root end |
| `bone:NAME`, `bone:"Some Name"` | any animatable rig bone by its own name |
| `root` | body translation: `x` (left), `fwd`, `up` (or `drop`) |
| `all` | every animated bone (for lag, spring) |

A canonical bone the rig does not have is skipped with a warning, so one script can run on many rigs.
On a creature rig there are no canonical bones: use `chain:` and `bone:`.

## Joint values (degrees)

Zero is a normalized T-pose: arms straight out, legs straight down, whatever the rig's own rest pose.
`base stand` starts from arms at the sides instead.

| Bones | Values | Positive means |
| --- | --- | --- |
| hips, spine, chest, upper_chest, neck, head, torso | `bend` `side` `twist` | forward / lean to own left / turn to own left |
| shoulder | `raise` `swing` | shrug / forward |
| upper_arm | `raise` `swing` `twist` | up (0 = horizontal, -80 = at the side) / forward / thumb rolls down |
| lower_arm | `bend` `twist` | elbow flex / pronate |
| hand | `bend` `side` `twist` | toward palm / toward thumb / pronate |
| upper_leg | `swing` `spread` `twist` | knee forward / leg out / toes out |
| lower_leg | `bend` | knee flex |
| foot | `bend` `side` `twist` | toes up / sole inward / toes out |
| toes | `bend` | toes up |
| jaw | `open` | open |
| fingers, thumb | `curl` `spread` | close / fan out |
| chain and `bone:` on a non-canonical bone | `bend` `side` `twist` | see below |

Chain bones take their axes from the direction the bone points at rest:

- Bone lying roughly level (tail, spine of a quadruped, wing, snout): `bend` lifts the tip; `side`
  swings the tip to the character's left (centre chains) or forward (`.L` / `.R` chains).
- Bone standing roughly upright or hanging (ear, leg, antenna): `bend` tips it forward, `side` tips
  it to the character's left.
- `twist` always turns the bone about its own length.

Rotation order is fixed per bone (see `core/src/canon.rs`): the first-listed value is applied
outermost. For the upper arm that makes `raise -80 swing 30` "arm at the side, swung forward 30".

## Statements

**pose** names a set of values. `pose b : a { ... }` starts from `a`. A pose that descends from
`stand` or `tpose` is a *full* pose: keying it also returns every other animated joint to the base
pose. A pose with no parent only touches what it lists.

**at** keys a pose at a time. Motion into the key uses `ease` (default `inout`; `snap` is a violent
attack). `overshoot 0.15` swings 15% past and rings down over `settle` (default 0.3s). `only` limits
the key to some bones. `at 1s { head bend -20 }` keys values inline. Before its first key a joint
moves from the base pose.

**contact** pins a foot, hand or chain tip where forward kinematics has it at the start of the range.
Feet and ground-level chain tips are snapped to the floor and kept flat. Legs and arms use two-bone
IK (knees forward, elbows back unless your pose already bends them another way); chains use FABRIK
over every bone of the chain, keeping the last bone's orientation. Move `root` and the limbs follow.

**reach** sends an effector to a point: `reach hand.L 1s..1.5s to head+(0.05 0.1 0)` (offset is
left, forward, up from the anchor bone) or `to (0.2 0.3 1.0)` measured from the floor under the root.

**lag** delays bones so they trail: `lag lower_arm,hand 0.05s step` (each selected bone further
down the limb adds another delay). **spring** runs the selected joints through a damped spring
(`f` in Hz, `z` damping; lower `z` is looser) for drag and settle. **shake** adds seeded tremor,
**osc** a sine, **wave** a sine travelling down a chain. All three fade in and out over their range.

**ref / layer** bring in reference motion (`jm.ref/1`, for example from the video tool) for the
bones it covers; your own values then act as offsets on top of it. `gain 1.3` exaggerates it,
`contacts` turns the reference's contact intervals into pins.

## The report

```
ok #12 at 0.98s roar ease snap overshoot 0.14 | feral_roar 97f@30 3.2s
delta: 54 bones f22-70, max rot 96deg upper_arm.L @f29, max pos 0.61m hand.L @f29
slide: foot.L 0.0m foot.R 0.0m | pen: 0 | gaps: 0
limits: 1 (jaw.open 41.2 vs 40.0 @f33)
vel: 1022deg/s upper_arm.L @f23 | com: margin 0.032m @f32
hits: hand.Lxhand.R 0.042m @f18
warn: none
```

- **delta**: what this op changed. "no change" on a pose definition is normal: poses move nothing
  until keyed.
- **slide**: how far a planted foot or pinned chain drifts along the floor. Should be about 0.
- **pen**: deepest any joint goes below the floor, compared with the rest pose.
- **gaps**: a pinned or reaching limb that cannot get there (too far). Lower the root or move less.
- **limits**: joint values outside a normal human range (humanoid bones only). A warning, not a ban.
- **vel**: fastest joint. Above roughly 1500 deg/s is a snap or a pop; check that frame.
- **com**: distance from the centre of mass to the edge of the feet's support area. Negative means
  the character would topple (humanoid only).
- **hits**: body parts passing through each other, from a capsule estimate (humanoid only).
- **warn**: things that were skipped, such as a bone this rig does not have.

A failed op starts with `ERR`, names the problem, and changes nothing.

## Example

See `examples/feral_roar.jm` (humanoid) and `examples/creature_roar.jm` (quadruped, chains only).

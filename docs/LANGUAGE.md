# Just Move motion language

You write a motion as a short script. Every statement you add comes back with a numeric report, so
you can see what moved and what broke before adding the next one. This file is what `jm help` and
the MCP tool `jm_help` return.

## Workflow

Command line form: `jm COMMAND -s SESSION [main argument] [--option value]`, for example
`jm new -s roar rig.json`, `jm op -s roar 'at 1s { head bend 20 }'`, `jm set -s roar 7 '...'`,
`jm look -s roar 0.5s,0.9s`. Over MCP the same commands are tools named `jm_op`, `jm_look`, ...

1. `host_rig` (Blender) or `new rig.json` starts a session and prints the mapping: whether the
   rig is a **humanoid** (canonical bone names work) or a **creature** (everything is chains), which
   chains exist, the root bone, and the **limbs** the tool found (legs, fore or hind, arms, tails, free
   limbs such as wings) with which way each joint folds. Read it. Low-confidence lines deserve a look.
   `limbs` prints the limb list again with every limb state.
2. `op "clip NAME fps 30 len 3s base stand"` first, then contacts, poses and keys, one `op` at a time.
3. Read each report. Fix what it flags with `set N "..."`, `del N` or `undo`.
4. `look 0.9s` (or `look 0.5s,0.9s,1.3s`) gives joint positions, solved knee and elbow flex, body
   lean and which pins are active, as numbers. `show` prints the numbered script; with the `#N `
   numbers removed it is a valid script file.
   **Look at it:** `render` draws a shaded contact sheet with no Blender in about 0.2 s: one column
   per time, one row per view, labelled with frame and time, left side red and right side blue on
   the mannequin. `render --times 0s,0.6s,1.1s --views front,side,three_quarter --size 256 --out x.png`
   (views: front, back, side, side_r, three_quarter, top). It draws a capsule mannequin unless
   `host_mesh` has fetched the rig's real mesh once, then it draws the real character.
   `host_render` is the slower Blender render with materials; `svg` is a stick-figure sheet.
   **Show the person:** `video` writes an MP4 of the whole clip (same renderer, every frame, views
   side by side, real-time playback) for the user to watch; `video --follow` keeps a travelling body
   centred, `--from 0.5s --to 2s` and `--every 2` shorten it, `--open` starts their video player.
   `host_video` has Blender render the real character instead (clay, one fixed framing, default views
   three_quarter and side, same `--from`, `--to`, `--every`, `--open`); run `host_apply` first. You cannot
   watch an MP4 yourself: use `render` for your own checks and hand the video to the person.
5. `checkpoint NAME` before experiments, `rollback NAME` to return.
6. **Before a person sees it, run the critic.** `critique "what the user asked for, in their words"`
   writes a package (key-moment sheet, filmstrip, motion graphs, facts, prompt) for a *separate*
   model to judge, because you wrote the motion and will see what you meant. Give the prompt and the
   images to a sub-agent with no other context, or another provider (`tools/critic/jm_critic.py`,
   or set `JM_CRITIC_CMD` and `critique` runs it itself). Record the answer with
   `critique --verdict '<its JSON>'`; you get a fix list. Fix every must-fix item, run `critique`
   again, and only show work that passed. `critique --status true` shows the last verdict and
   whether the script changed since.
7. `host_apply` bakes it in Blender (or `export` writes the clip file).

How to build a motion that reads well: block the big poses first (anticipation, the action, the
settle), get the timing right with `ease`, then add `overshoot`, `lag`, `spring` and `shake`. Pin
feet with `contact` (or `limb ... plant`) before moving the root, or they will slide.

Let the tool do the anatomy. Say what a limb does with `limb` (tuck, reach, plant, push...) rather
than bending its joints one by one: the tool knows which way each joint folds on this rig. Move the
body with `move` and mark a jump's airborne part with `phase flight`, so it flies on a true arc instead
of easing to a stop at your keys. For whole actions there are recipes (`leap`, `pounce`, `shakeoff`);
`expand N` shows the statements a recipe stands for, and you can paste them in and edit them, or
build your own verb the same way.

## Grammar

```
script    = clip { statement }
clip      = "clip" NAME ["fps" NUM] ["len" TIME] ["base" ("stand" | "tpose")]
statement = pose | at | contact | step | reach | lag | spring | shake | osc | wave | mark | ref | layer | physics
pose      = "pose" NAME [":" PARENT] "{" { assign (";" | newline) } "}"
assign    = SELECTOR VALUE NUM { VALUE NUM }
at        = "at" TIME (NAME | "{" assigns "}") ["ease" EASE] ["overshoot" NUM] ["settle" TIME] ["only" SELECTORS]
contact   = "contact" EFFECTOR RANGE ["rest"]
step      = "step" EFFECTOR RANGE "by" "(" LEFT FWD ")" ["lift" LENGTH] ["peak" SHARE]
reach     = "reach" EFFECTOR RANGE "to" [ANCHOR "+"] "(" LEFT FWD UP ")" ["blend" TIME]
lag       = "lag" SELECTORS TIME ["step"]
spring    = "spring" SELECTORS ["f" HZ] ["z" DAMPING]
shake     = "shake" SELECTORS VALUE ["amp" NUM] ["freq" HZ] [RANGE] ["seed" INT]
osc       = "osc" SELECTORS VALUE ["amp" NUM] ["freq" HZ] ["phase" DEG] [RANGE]
wave      = "wave" CHAIN VALUE ["amp" NUM] ["freq" HZ] ["phase" DEG_PER_BONE] [RANGE]
mark      = "mark" TIME NAME
ref       = "ref" NAME "from" PATH
layer     = "layer" NAME RANGE ["from" TIME] ["speed" NUM] ["gain" NUM] ["contacts"]
physics   = "physics" ["mass" KG] ["stiff" HZ] ["loose" HZ] ["helper" 0..1]
limb      = "limb" LIMBS STATE RANGE ["fold" 0..1] ["aim" "(" OUT FWD UP ")"] ["curl" | "keep"] ["in" TIME]
            ["out" TIME] ["drive" ("active" | "braced" | "limp")] ["alt" (STATE | "mirror" | "(" OUT FWD UP ")")]
            ["freq" HZ] ["ease" EASE] ["rest"]
move      = "move" RANGE "by" "(" LEFT FWD UP ")" ["ease" EASE]
phase     = "phase" NAME RANGE ["g" M_PER_S2]
balance   = "balance" RANGE ["margin" LENGTH]
leap      = "leap" TIME ["dist" LENGTH] ["rise" LENGTH] ["from" TIME]          TIME = take-off
pounce    = "pounce" TIME ["dist" LENGTH] ["rise" LENGTH] ["from" TIME] ["miss"]
shakeoff  = "shakeoff" RANGE ["freq" HZ] ["amp" DEG]
LIMBS     = limb names or groups, comma separated: legs fore hind arms tail free limbs (each with
            optional .L / .R), foot.L hand.R chain:NAME chain:NAME.*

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
| `torso` | spine + chest + upper_chest; the value is split **equally** between them (30 gives 10 each) |
| `arms`, `legs` (with optional `.L` / `.R`) | the three limb bones (for lag, spring) |
| `fingers`, `thumb`, `index`, `middle`, `ring`, `little` (optional side) | finger groups; `curl` and `spread` are weighted per joint |
| `chain:tail`, `chain:ear.L`, `chain:ear.*` | a named chain; a value is split equally along it, so the chain curves evenly. For a straight chain that hinges at its base use `chain:tail[0]` |
| `chain:tail[2]`, `chain:leg.*[1]` | one bone of a chain, counted from 0 at the root end; `.*[i]` is that bone on both sides |
| `bone:NAME`, `bone:"Some Name"` | any animatable rig bone by its own name |
| `root` | body translation: `x` (left), `fwd`, `up` (or `drop`) |
| `all` | every animated bone (for lag, spring) |

A canonical bone the rig does not have is skipped with a warning, so one script can run on many rigs.
On a creature rig there are no canonical bones: use `chain:` and `bone:`. The mapping names chains
from the rig's own bone names and cannot tell you which is the neck or a leg; `look 0s` lists every
chain's joints from root to tip, which shows where each one sits. A chain often runs through several
body parts (a neck chain may end in the skull). `root` moves the root bone only (hips or pelvis); to
lower a quadruped's chest, bend the spine chain or lower the root and let the pinned legs fold.
One side only works the same way as both: `upper_arm.L swing 20` and `upper_arm.R swing 20` both
swing forward.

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

Folding a leg chain by hand (you rarely need to: `limb ... tuck` and the other limb states know the
fold directions, and `limbs` lists them): each bone's `bend` is measured from its parent, and "forward" is the character's
front, so a joint that folds the other way takes the opposite sign. On a dog or wolf foreleg tucked up
under the chest in a leap, the upper arm swings back, the forearm folds forward and up, and the paw
curls back: `chain:fore.*[1] bend -35; chain:fore.*[2] bend 110; chain:fore.*[3] bend -120` on a
four-bone foreleg (checked on one rig; confirm with `look`, which shows the paw's height). Canids do not
leap with forelegs stretched forward: they tuck them in flight and reach forward and down only just
before touchdown, while the hind legs drive the push-off and leave the floor last.

Rotation order is fixed per bone: the first value listed in the table row is applied outermost. For the upper arm that makes `raise -80 swing 30` "arm at the side, swung forward 30".

## Statements

**pose** names a set of values. `pose b : a { ... }` starts from `a`. A pose that descends from
`stand` or `tpose` is a *full* pose: keying it also returns every other animated joint to the base
pose. A pose with no parent only touches what it lists.

**at** keys a pose at a time. Motion into the key uses `ease` (default `inout`; `snap` is a violent
attack). `overshoot 0.15` swings 15% past and rings down over `settle` (default 0.3s). `only` limits
the key to some bones (use it to overshoot the head but not the body). `at 1s { head bend -20 }`
keys values inline. Overshoot applies to every value in the key, root travel included.

There is no hold statement: a joint always interpolates from its previous key (or from the base
pose at 0s) to the next one. To keep something still until 1s and then move it, key it twice:
`at 1s { jaw open 0 }` then `at 1.2s { jaw open 30 }`. To freeze a pose, key it again later:
`at 1.45s alert` ... `at 2.5s alert`. `snap` covers about 97% of the move in the first half of the
interval and does not overshoot by itself. A key past the end of the clip is accepted with a warning.

**curve** gives one joint value its own timing, added on top of the keys:
`curve torso bend 24 1.72s..3.5s rise 0.2s out3 fall 1.3s` starts at 0 at 1.72s, reaches +24 after
`rise` (easing `out3`), holds, and falls back so it is 0 again at 3.5s (falling over `fall`, default
easing `inout`). Without `rise`/`fall` it is a smooth bump over the range; `hold` keeps the amount to the
end. Curves on the same value add up. A group selector shares the amount like a pose does (`torso`
over the spine, `fingers` over the knuckles); root amounts are a share of body height or metres with `m`.
Why: when every joint arrives at the same key it also stops there, and the body stalls on that frame
(the robotic look). Give each part its own clock: the hips load, then the knee chambers, then the arms
counter. Block with poses if you like, then layer curves; or write a whole move in curves on `stand`.

**stagger** (default `stagger 0.02s`): keyed joints arrive later the further they are from the root,
0.02s per level of the skeleton (the head arrives about 0.12s after the hips, a hand about 0.15s), so
keyed poses do not start and stop every joint on the same frame. `stagger 0s` turns it off; a `lag` on a
joint replaces it there. It shifts keys only, not curves, osc, shake or wave. Joints keyed at 0s hold
that pose until their delay has passed. A key near the end of the clip reaches distal joints after it ends.

**mark** names a moment (`mark 0.98s roar`); markers travel with the clip into Blender.

**contact** pins a foot, hand or chain tip. Where it pins, in order of precedence:
`contact foot.L 0s..2s rest` pins at the rig's rest-pose position (the safe choice at the start of a
clip, and for creature paws); a contact that starts where a `step` or another contact on the same
effector ends continues from that exact spot; otherwise it pins where your poses (forward
kinematics) put the effector at the start of the range. That last case depends on your keys: if a
key at that moment bends the spine or hips, the foot is planted where that pose throws it, and
editing keys around the start of the range moves the plant. Prefer `rest` or `step` when it matters.
At the ends of a range the limb blends to and from its keyed pose over 0.1s (no blend at the clip's
ends or where ranges join).
Feet and ground-level chain tips are snapped to the floor and kept flat. Legs and arms use two-bone
IK (knees forward, elbows back unless your pose already bends them another way). Chains keep their own
shape: every joint folds further or straightens by the same share of the bend it has in your pose, then
the chain swings onto the target, so a knee or hock never flips to the other side and never bends past
straight. The last bone keeps its orientation. A nearly straight chain (a tail) uses FABRIK. Move
`root` and the limbs follow.

**step** moves a planted foot or paw to a new plant: `step foot.L 1.0s..1.3s by (0.15 0)` travels
0.15 of body height to the character's left along an arc (`lift`, default 0.04). Put a `contact` on
each side of it and move `root` over the same time:

```
contact foot.L 0s..1s rest;  step foot.L 1s..1.3s by (0.15 0);  contact foot.L 1.3s..4s
```

The arc is symmetric unless you give `peak`: `peak 0.8` puts the top of the arc at 80% of the step's
time, the rise eases out, and the drop after it speeds up like a falling weight, fastest at the floor.
That is a stomp: `step foot.R 0.4s..1.4s by (0 0.03) lift 0.2 peak 0.8`. Key the body's drop on the
landing frame or just after it, not before: a body that bottoms out while the foot is still in the air
reads as weightless.

**reach** sends an effector to a point: `reach hand.L 1s..1.5s to head+(0.05 0.1 0)` (offset is
left, forward, up from the anchor bone) or `to (0.2 0.3 1.0)` measured from the floor point under the root bone's **rest** position (not
its animated one). `look` prints positions relative to the rig's origin, which can differ. The
report's `gaps` covers reaches; `slide` covers contacts only.

**lag** delays bones so they trail: `lag lower_arm,hand 0.05s step` (each selected bone further
down the limb adds another delay). **spring** runs the selected joints through a damped spring
(`f` in Hz, `z` damping; lower `z` is looser) for drag and settle. **shake** adds seeded tremor,
**osc** a sine, **wave** a sine travelling down a chain. All three fade in and out over their range.

**physics** (prototype, creature rigs only tested) turns your keys into *targets*. A simulated body,
one capsule per bone with ball joints and muscle-like motors, chases your poses under gravity and
floor contact, and the simulated motion replaces the keyed one. Where every paw is off the floor (between
`contact` ranges) only gravity acts: the tool works out the take-off speed from where your keys put the
root at take-off and at the next contact, so the flight is a true arc and the speed carries through.
After the real touchdown your later keys resume from it (a late landing delays them), and the body keeps
the spot it landed on. Options: `mass 35` (kg), `stiff 6` (Hz, body joints), `loose 2.5` (Hz, tail and
ear bones, which then swing and settle), `helper 1` (0 turns the stance helper off). Put it last; one per
script. Every op re-simulates, about 5 s on a 3.6 s clip, so add it once the keys are blocked.
Read the `physics:` report line: rise and landing time versus your keys, how far from the keyed spot it
landed, how hard the helper pushed, and how far the body lagged behind your poses. While a paw is
planted a helper force on the root still follows your root keys (it stands in for balance control), so
standing and pushing off are only partly physical.

## Limbs

The tool finds the limbs itself. A chain whose tip reaches the floor is a **leg**; legs whose root is
ahead of the others are **fore**, the rest **hind**. A centre chain trailing behind the body is a
**tail**; other side chains are **free** limbs (wings, arms of a creature). On a humanoid the legs are
`foot.L/R` and the arms `hand.L/R`. Which way each joint folds is found from the rig: on a creature
from the zigzag the legs have in their rest pose (a leg folds like a Z, each joint the other way from
the next), on a humanoid from its joint ranges. `limbs` shows the result; "guessed" means the rig
gave no clue.

**limb** puts limbs in a state for a time range: `limb fore tuck 0.8s..1.0s`. A state is a few
parameters, and the named states are presets of them:

- **contact**: none, planted (pinned on the floor, like `contact`), gripping (held where the pose puts
  it) or sliding (touching the floor but carried along by the body).
- **drive**: active (follows your poses), braced (no lag, spring or shake: stiff) or limp (slack: put
  through a loose spring so it swings and settles).
- **fold**: how bent, as the distance from the limb's root to its tip over its straight length (0.3
  tightly folded, 1 straight). The tool spreads the fold over the joints, each the right way.
- **aim**: where the limb points, `(OUT FWD UP)` from its root to its tip, in the body's frame. OUT is
  away from the midline (left for a centre limb), added to how far the limb splays at rest.
- **timing**: `in` (default 0.12s, at most half the range) to move into the state from `t0`, `out`
  (0.15s) to let go after `t1`. A state that starts where the last one on the same limb ends hands
  over to it directly. `alt` swings between this state and another one (or its mirror) at `freq`.

| State | Contact | Drive | Fold | Aim (out fwd up) | Meaning |
| --- | --- | --- | --- | --- | --- |
| plant | planted | active | - | - | standing on it, bearing weight |
| support | planted | braced | - | - | propping, held stiff |
| push | planted | active | 0.97 | (0 -0.7 -1) | driving off: leaves the floor straight and behind |
| grip | gripping | active | - | - | holding on where the pose puts it |
| hang | gripping | limp | - | - | hanging from it, slack |
| drag | sliding | limp | - | - | scraping along the floor with the body |
| tuck | none | active | 0.5 | (0 -0.25 -1) | folded up under the body (a leap's forelegs) |
| curl | none | active | 0.3 | (0 0.3 -1) | folded tight |
| stow | none | active | 0.3 | (0 -1 0) | folded flat along the body (a wing at rest) |
| reach | none | active | 0.92 | (0 1 -0.7) | unfolded forward and down, ready to land or grab |
| strike | none | braced | 1 | (0 1 -0.2) | thrown straight out, `ease snap` |
| swing | none | active | 0.75 | (0 0.25 -1) | bent, passing under the body (a step in the air) |
| trail | none | active | 0.9 | (0 -1 -0.8) | left behind after pushing off |
| brace | none | braced | 0.85 | (0 0.5 -1) | set under the body for an impact |
| relax | none | limp | 0.85 | (0 0.05 -1) | hanging loosely |
| dangle | none | limp | 0.97 | (0 0 -1) | hanging straight down, slack |
| limp | none | limp | - | - | slack, shape unchanged |
| flail | none | limp | 0.8 | (0.3 0.6 -0.6), alternates | thrashing |
| dig | none | active | 0.9 | (0 1 -0.8), alternates with curl | pawing at the ground |
| whip | none | active | 0.95 | (0.7 -1 0.1), alternates with its mirror | a lashing tail |
| flap | none | active | 0.95 | (1 0 0.6), alternates with (1 0 -0.5) | a beating wing |
| glide | none | braced | 1 | (1 0 0) | a wing spread out |
| free | none | active | - | - | nothing preset: give `fold` and `aim` |

Any parameter can be changed in the statement: `limb foot.L free 0.8s..1.4s fold 0.6 aim (0 0.6 -1)`
lifts a humanoid's knee up in front; `limb hind push 0.5s..0.7s` and `limb fore plant 1.1s..3s` need no
`contact` statements of their own. `rest` on a planted state pins at the rest-pose spot. A state
overrides your poses on that limb's joints while it lasts; your poses still move the rest of the body.

**Guards** that run on their own and say so under `warn:` (you do not need to do anything, but read
them): a creature leg's middle joints are kept from going straight or backward and from folding past
their range ("joint guard"); a leg that is not pinned but whose tip went under the floor is lifted back
to it ("floor guard"); a foot blending into or out of a plant never passes through the floor.

## Body motion, phases and recipes

**move** shifts the whole body by an offset over a range (`move 0.5s..0.7s by (0 0.2 0.1) ease in`).
Moves add up and add to the `root` values of your poses, so full poses do not cancel them.

**phase** names a part of the action: anticipate, launch, flight, contact, recover, or any name. Phases
appear as markers and in the report. `phase flight T0..T1` is special: between take-off and landing
the body's centre of mass follows a ballistic arc (gravity `g`, default 9.81) from where it is at T0 to
where it is at T1, whatever your keys and moves say in between, and limbs swinging in the air do not
drag it off the arc. Put the take-off and landing where your moves put the body; the height of the arc
comes from gravity and the time in the air (0.4s in the air rises about 0.2m).

**balance** moves the body sideways and fore-aft (never up or down) over a range so its weight stays
`margin` (default 0.02 of height) inside what it stands on, for example while one foot is lifted. The
report's `warn:` line says how far it moved the body.

**Recipes** are verbs written with the statements above. Each is a starting point, not a black box:

- `leap 0.8s dist 1.6 rise 0.3` (TIME is take-off; dist and rise in heights or `m`): crouch, launch
  with the hind legs pushing and the forelegs leaving first, a ballistic flight with forelegs tucked and
  reaching just before touchdown, hind legs trailing, tucking and bracing, landing forelegs first, and
  an absorb and recover. The flight time comes from the rise; take-off and landing speeds match the
  flight, so the body does not stop at any key. On a biped it is a jump with the legs.
- `pounce 0.9s` is a lower, longer leap with a stalking crouch and the forelegs striking; add `miss`
  and the forelegs skid on past the landing instead of catching.
- `shakeoff 2s..2.8s freq 4.5 amp 30` is a wet-dog shake: a twist that runs from the head back along
  the body, legs planted and braced.

Recipes plant the legs from `from` (default 0s) at their rest spots, so start the clip standing.
They do not pose the head, neck, spine or tail: add your own poses for those. `expand N` prints a
recipe as statements; to build a new verb, write the same kind of statements yourself.

**ref / layer** bring in reference motion (`jm.ref/1`, for example from the video tool) for the
bones it covers; your own values then act as offsets on top of it. `gain 1.3` exaggerates it,
`contacts` turns the reference's contact intervals into pins.

## The report

```
ok #12 at 0.98s roar ease snap overshoot 0.14 | feral_roar 97f@30 3.2s
delta: 54 bones f22-70, max rot 96deg upper_arm.L @f29, max pos 0.61m hand.L @f29
slide: foot.L 0.0m foot.R 0.0m | pen: 0 | gaps: 0
crouch: none (planted legs shorter than 90% of standing)
limits: 1 (jaw.open 41.2 vs 40.0 @f33)
vel: 1022deg/s upper_arm.L @f23 | com: margin 0.032m @f32
hits: hand.Lxhand.R 0.042m @f18
warn: none
```

- **delta**: what this op changed, measured on world orientation and position, so a child bone
  carried by its parent counts as changed. "no change" on a pose definition is normal: poses move
  nothing until keyed. Bones the mapper could not name canonically appear as `chain:NAME[i]`, on
  humanoids too (twist segments, face bones).
- **slide**: how far a planted foot or pinned chain drifts along the floor. Should be about 0.
- **pen**: deepest any joint goes below the floor, compared with the rest pose.
- **gaps**: a pinned or reaching limb that cannot get there (too far). Lower the root or move less.
- **crouch**: planted legs whose hip-to-ankle distance falls below 90% of standing, at the worst
  frame. 80% is a clear crouch. Lowering `root` folds every planted leg, so a creature whose hips
  drop while its shoulders stay up crouches only at the back: check this line matches the intent.
- **limits**: joint values outside a normal human range (humanoid bones), and creature limb joints
  folded past their range or bent backward (`fold(solved)`, `backward(solved)`). A warning, not a ban.
- **vel**: fastest joint. Above roughly 1500 deg/s is a snap or a pop; check that frame.
- **com**: distance from the centre of mass to the edge of the feet's support area, at the worst
  frame. Negative means the character would topple there, which is expected mid-step when one foot
  is in the air, and during a launch or landing (the line says so). On creatures it is an estimate
  from the bones' lengths.
- **hits**: body parts passing through each other, from a capsule estimate (humanoid only).
- **flow**: how the body (its centre of mass) moves. `stall` is a dip in speed in the middle of a move
  (keys easing to a stop: the classic robotic look); `air fA-B` is a stretch with no leg on the floor,
  with how fast it falls (gravity is -9.8 m/s^2) and how its speed changes (a real flight keeps it);
  `jolt` is a sudden change of speed away from take-off and landing. `sync` lists frames in the middle of the
  action where most body joints (fingers, eyes and jaw excluded) are still at once: keys arriving
  together. Give those parts their own timing with `curve`, or raise `stagger`. "smooth" means none of these.
- **flung**: a limb held straight out while it touches nothing and no limb state says it should (a
  leg flung forward in a leap). Tuck it, swing it or say `reach`.
- **phases**: the phases, the flight's rise, and an anticipation that moves the same way as the action.
- **physics**: only with `physics`: see above.
- **warn**: things that were skipped, such as a bone this rig does not have, and the guards.

A failed op starts with `ERR`, names the problem, and changes nothing.

## Examples

Humanoid, a roar in three beats:

```
clip feral_roar fps 30 len 3.2s base stand
contact foot.L 0s..3.2s rest
contact foot.R 0s..3.2s rest
pose coil : stand { root up -0.13; hips bend 16; torso bend 39; head bend 16; upper_arm raise -52 swing 28; lower_arm bend 100; fingers curl 60 }
pose roar : stand { root up -0.06 fwd 0.045; torso bend -27; neck bend -16; head bend -28; upper_arm raise -34 swing -32; lower_arm bend 62; hand bend -38; fingers curl 38 spread 26; jaw open 36 }
at 0.55s coil ease inout
at 0.72s coil
at 0.98s roar ease snap overshoot 0.14 settle 0.4s
at 2.15s roar
at 3.2s stand ease inout
shake head twist amp 6 freq 6 0.95s..2.2s
lag lower_arm,hand 0.05s step
```

Quadruped, chains only (chain names come from the rig; yours will differ):

```
clip creature_roar fps 30 len 3s base tpose
contact chain:fore.L 0s..3s rest
contact chain:fore.R 0s..3s rest
contact chain:rear.L 0s..3s rest
contact chain:rear.R 0s..3s rest
pose neutral : tpose { }
pose roar : neutral { root up -0.06; chain:back bend 4; chain:throat bend 40; bone:mandible bend -36; chain:tail bend 48 }
at 0.95s roar ease snap overshoot 0.15
at 2.1s roar
at 3s neutral ease inout
wave chain:tail side amp 9 freq 2.2 phase 45 0.9s..2.4s
spring chain:tail f 2.5 z 0.35
```

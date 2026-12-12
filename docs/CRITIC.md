# Critic pass

A person should only ever have to judge taste. "Dogs don't jump like that" should be caught before
anyone sees the clip. `jm critique` is the last step before showing work: a **separate** model
looks at the motion against the user's intent and a checklist, and sends concrete fixes back to the
model that wrote it. The author does not grade its own work, because it sees what it meant.

## How it runs

```
jm critique -s wolf "A wolf lunges at the player: a real leap, a landing, then a head shake after the miss."
```

writes `<session>/critic/`:

| File | What the critic gets |
| --- | --- |
| `keys.png` | Up to 12 key moments (start, end, every `at` key, contact changes, apex, lowest point, worst pop), 6 per band, side and three-quarter rows. One camera for all cells, so height and travel compare. |
| `strip.png` | About 30 evenly spaced frames from the side, camera following the body, for timing and anything between keys. |
| `motion.png` | Graphs on one time axis: body height and travel speed; speed of each limb end; height of each limb end above the floor with the authored contacts as bars; the largest single-frame joint rotation (spikes are pops). Key times are dotted lines. |
| `facts.md` | Body type (detected: humanoid, quadruped, n-legged), key times, contacts, airborne spans, apex, worst pops, and the tool's own report. Lengths are in body heights so any rig unit works. |
| `prompt.md` | The critic prompt: intent, what each image is, how this body type moves, a 7-point checklist, what not to report, severity rules, and the JSON answer format. |
| `request.json` | The same as one machine-readable request (`jm.critic_request/1`, CONTRACT.md section 11). |

Who runs the critic is up to the host. The core never calls a model.

- **A sub-agent of the host** (Claude Code, any agent framework): give it only `prompt.md` and the
  three images. This is how the tests below were run.
- **Another provider:** `python tools/critic/jm_critic.py <package> --provider anthropic|gemini|openai --model <id>`
  (standard library only, key from the environment). Set
  `JM_CRITIC_CMD="python tools/critic/jm_critic.py --provider gemini --model <id>"` and
  `jm critique` runs the critic itself and records the verdict.
- **No second model available** (an MCP host that cannot start one): `jm_critique` with
  `inline: true` returns the images and prompt in the tool result so the host can judge them itself.
  That is weaker, and the tool says so.

`jm critique --verdict '<json or path>'` records the answer, enforces "revise exactly when there is a
must-fix", and prints a fix list. `--status true` shows the last verdict and whether the script
changed since. Building the package takes about 0.2-0.8 s on the real wolf mesh (20k triangles).

## Blind test on today's clips (2026-12-11)

Seven clips made today on Hayden's Ash Hound (wolf) and Highland Troll, rebuilt from their sessions
on the real meshes. The intent given is Hayden's own request for each. Packages were renamed
`case_1` to `case_7` in shuffled order; each critic was a fresh Claude Code sub-agent allowed to read
only its own `prompt.md` and images. Each clip was judged once by Opus 5.5 and once by Sonnet 5.5.

Known problems are the ones Hayden named, plus the causes the other threads found afterwards.

| Clip | Known (Hayden / diagnosis) | Opus | Sonnet |
| --- | --- | --- | --- |
| Wolf leap v1 | Bad: forelegs "popping all the way forward"; stalls mid-air | REVISE. Caught both: forelegs out straight through flight, mid-air speed drop then surge into landing. Also flagged the dead-stop landing | REVISE. Caught the forelegs and the 50 deg launch pop. Missed the mid-air stall (flagged the dead stop at landing instead). Said the head shake is missing as a beat |
| Wolf lunge (small) | Bad: "way too understated" for an attack | REVISE. Caught it: "reads as a shuffle, not a lunge", no coil, no push | REVISE. Caught it: "a 0.2-height shift reads as a sidestep" |
| Wolf howl v1 | Bad: hips dropped into a cower, hocks read as bent backwards | REVISE, but for the dead hold and head snap at 0.9 s. **Missed the cower** | REVISE, same reason. **Missed the cower** |
| Troll stomp v1 | Bad "start to finish": no anticipation, zombie arms, body bottoms out before the foot lands, ends hunched | REVISE. Caught all four. One false item: called a held key named "slam" a missing second stomp | REVISE. Caught no weight shift, zombie arms, frozen crouch. Called the impact weak rather than early |
| Wolf howl v2 | Better (Hayden) | **PASS** (should-fix only: neck starts its rise with no ease, body stiff) | REVISE: same ease-in start called must-fix |
| Troll stomp v2 | Better, still needs another pass | REVISE: 29 deg knee pop at lift-off, arm held out stiff | REVISE: strike too soft, deep hunch, same knee pop |
| Wolf leap v2 (forelegs tucked, physics) | Not judged yet | REVISE: forelegs out in front in flight | REVISE: same |

After this round I added two general lines to the prompt (posture carries the attitude of the
action; key names are the author's labels, not beats) and re-ran Opus on both howls. The cower was
**still missed**: the critic saw "the hind end lowers" and read it as part of a howl. Howl v2 went from
pass to revise on the same ease-in start. So the posture line did not help, and the pass/revise call on
borderline clips varies between runs.

### What that adds up to

- **Named defects caught:** 3 of 4 bad clips by both models (leap forelegs, understated lunge,
  zombie-arm stomp). The howl cower was missed in all 3 runs. Every bad clip got REVISE, but howl v1
  only for a different, smaller problem.
- **False alarms on improved clips:** howl v2, which Hayden called better, was blocked in 2 of 3 runs,
  over a real but small issue (the neck starts rising at full speed). Sonnet blocked all 7 clips;
  Opus passed one. There is no clip Hayden has approved as good, so a clean false-positive rate on
  good work **could not be measured**. Expect the critic to send good-but-imperfect work back at
  least once.
- **Are the must-fix items real?** I checked 8 of the 41 must-fix items against the frames and the
  scripts: 5 right (both 0.9 s pops, the troll v2 knee pop, the lunge jaw snap, the v1 forelegs),
  2 half right (troll v2 arm is out to the side for balance by design, not forward; leap v2 forelegs
  are folded at the elbow but point forward instead of tucking, not "straight like arms"), 1 wrong
  (the "missing second stomp"). The other 33 were not checked one by one.
- **Fixes are usable.** Almost every item names a time range, a part, a direction and an amount
  ("fold both forelegs up under the chest by about 0.85 s, reach only in the last 0.15 s").
- **Severity inflates.** Ease-in starts, small jitter and stiff holds were often called must-fix.
  That is the main source of over-blocking.

### Cost

Each sub-agent run used about 66k tokens and 15-50 s, most of that being the sub-agent's own setup.
A direct API call through `jm_critic.py` sends three images (about 1.4 MP in total) plus about 2.5k
words of text. That path was **not run** here (no API keys in this environment).

## Known limits

Listed in SHORTCUTS.md, critic table (K rows).

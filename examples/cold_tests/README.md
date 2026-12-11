# Cold tests

Two motions written by fresh model instances that were given only the `jm` binary and the output of
`jm help`. They were forbidden from reading the source, the docs folder or the examples.

- `drunk_stagger.jm` on the Rigify rig: "drunk stagger: sways, stumbles two steps to their left,
  nearly falls, catches themselves and straightens up with a hiccup". 8 tool calls.
- `startled_animal.jm` on the synthetic wolf: "sniffing the ground calmly, hears something, snaps its
  head up with ears pricked and tail stiff, freezes, then slowly relaxes". About 10 tool calls.

Both finished with clean or explained reports. Neither model looked at a picture; they judged the
pose from numbers only. The friction they reported led to `step`, `contact ... rest`, joined
contacts, compilable `show` output and a rewritten help text. These scripts predate `step`, which
is why the drunk stagger builds its steps by hand.

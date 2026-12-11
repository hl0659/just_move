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

## Video-to-motion thread

| # | What | Why | Impact | Status |
| --- | --- | --- | --- | --- |

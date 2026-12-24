# Review brief: M8-F1 (a design's firmware in the design's own folder)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-b1` at
6e3f35f (branch `wip/11-f1`), extension built and current: no edits, no commits, no `uv sync`, no checkout.
`git diff cd45b3e 6e3f35f`. Brief: `docs/briefs/round-11/m8-f1.md`. Spec: DES-059, DES-058, DES-040, FW-072, FW-005, FW-006, CTL-007,
CTL-008, FAC-024, TST-045, BLD-043, INV-021.

Scratch: `/home/user/scratch-11-f1-review/`, removed at the end, and of `/tmp/mechsim-native-build/` only the folders your own
runs made. `-n 2` at most, one pytest at a time, split so that none runs longer than a few minutes: a writer and another
reviewer share the four cores; 14 GB of disk. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`. Renode and
the ARM compiler are installed (see `tests/CLAUDE.md`, marker `renode`); one emulated run is enough. Call cap 50.

## Check, in this order

1. **The wrong controller in silence.** The costly error: a run whose recording comes from other C code than what lies in the design's
   folder now. Attack the keys, the in-process caches, the `.done` stamp and the content digest: two designs of one name, one design
   reached by two paths (a link, a relative path, another letter case), a folder moved and another put in its place, an edit
   with an old time stamp, an edited header, a file added, removed or renamed, an edit between two runs of one process, two
   processes at once, a build that was killed half way, native and then emulated, another tick rate. A linked folder inside the
   application folder: the digest and the build must treat it alike, and an `#include` through it?
2. **Invariant 8.** Can code in the folder include what an application of `firmware/app/` cannot: the simulator, a vendor HAL, the
   shipped `firmware/app/`, a file outside the folder by `..`, by an absolute path, by a macro, by a link? In a header with
   another suffix? Is each refused for host and chip, naming the file? Is the shipped applications' own check unchanged?
3. **The stale header (FAC-024, DES-058).** `validate` and the run agree in every case you try: a pin moved, a version changed, a
   header edited by hand, CRLF, one in a subfolder, a design whose wiring does not build, a design with parameters left open or
   set by the case or `--set`, a user's own catalog. Is there a design the shipped cases or the guide would lead to whose header is
   refused though its pins did not move, and is that refusal worth it (the first line carries the design's version)?
4. **`firmware.application`.** `..`, absolute, `.`, a link out, a file, an empty folder, Windows separators, letters outside ASCII, a
   space, the refused characters: refused where the text says, else built, host and chip. A design built in Python; a replay of an
   archive whose folder is gone. `mechsim channels`: `--out` onto a file that is not a header, a link, no `application`.
5. **Nothing else moves.** The gantry, the arm, the four-bar: same target names, same build folder names, no new define; one
   recording before and after equal in every numeric dataset (the runner worktree `/home/user/MechatronicsSimulator-10-v1` holds
   cd45b3e with a current extension; the archives may be compared with `h5py`).
6. **The guide.** Follow `designs/GUIDE.md` for its firmware part in a folder of your own, as a reader who knows nothing else.
7. **Landing 1's last commits, which no one has read:** `git diff d8e687a 11a3c0c -- mechsim tests` (the coordinator's): the presets CMake
   reads (`_preset_values`, `_READS_BY_ITSELF`, `_RUN_SETTINGS`), and two tests changed for Windows. A design that runs and is
   refused by it is the costly error there.

Settled, not yours: `_behind_tests` and `_sets_tests` in `preflight.py` go again in the fix round (more code than the case is
worth now that a design brings its own folder). Archiving the sources is brief C1.

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the file you used and the output) and the
fix; what you probed that held; what you did not check. Write the full text to `/home/user/coord-tools/review-m8-f1.md` as well.

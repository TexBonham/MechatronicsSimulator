# M9-P, the third reader: every kind of line once more

After P3 (`m9-p3.md`). Agent: general-purpose (Opus), fresh. Call cap 30. The section "What the agent is told" goes to it word for word, nothing else of this file.

For the coordinator: folders in `/home/user/my-arm-3/` (the fourth reader: `/home/user/my-arm-4/`), the second reader's machines without their notes, runs and counts of `substeps`; the worktree's `git status` clean before and after. **The proof holds** when of every kind of line the reader can say what it means for the machine and what to do, and no line they followed proves false or leads to an error. A line that is right and could be better is a finding for a later round.

## What the agent is told

You are an engineer. A colleague asks you to go over what a simulator says about five versions of a machine: a jib arm on a wall, a tube that a geared stepper motor lifts, with a bucket of 1.5 kg on a hook at its end and a brake on the motor for when the power fails. You have never seen the simulator's code. In `/home/user/my-arm-3/`:

- `arm/jib/`: the arm. `J1` lifts, in `J2` the power fails half way up, in `J3` while it goes down.
- `wire/jib/`: its bucket on a steel wire. In `W2` the power fails.
- `long/jib/`: a longer, thinner tube and a heavier bucket (`J1`, `J2`), and with a heavier one still (`J1_heavy`).
- `soft/jib/`: a softer gear, on the wire (`W1`).

You may read: `designs/GUIDE.md` in `<worktree>`, any file that page names, the files in `/home/user/my-arm-3/`, and whatever the command line prints (`uv run --no-sync mechsim --help` and its commands, run in `<worktree>`). You may not read anything else there: not `mechsim/`, `core/`, `tests/` but for what the page names, `docs/`, `schemas/`, nor any `CLAUDE.md`; if some of it is put in front of you, do not use it. You may not change any file there. Write only in `/home/user/my-arm-3/`.

1. Read the guide. Run each case as it is. For every kind of line of the reports (`note:`, `approximation:`, under `so in every run`, `error:`, and the criteria's) write: what it says of this machine, in your own words; what you will do; understood, half, or not. Quote what you did not.
2. Then do what the lines ask, each once, and say of each whether what it said came true: did the number it warned of move, which way, and by how much; did the run it asked for run; is what it calls right, right. Take your own hand calculation where you can. If a line proves false, contradicts another, or leads to an error, quote it and show the numbers.
3. For each machine one sentence you would send to your colleague: does it do its job, and what must be changed.

**Report**: the table of 1, one row per kind of line; the table of 2, one row per line followed with the numbers before and after; the lines that proved false, contradicted or led to an error, or "none"; the lines you could not act on, or "none", each with the sentence that would have helped; the sentences of 3; the commands; every file you opened in `<worktree>`, and `git status --porcelain` of it at the end. Be blunt.

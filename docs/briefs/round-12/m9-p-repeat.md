# M9-P again, narrow: can a reader act on what the report says?

The trial (`m9-p.md`) held but for one thing: of the report's lines one advised a run that ends in an error, and one was not understood (`m9-p-result.md`, items 1 and 10). This repeats that part alone, by another fresh reader, on the head that holds landing 5 with its review's fixes.

Agent: general-purpose (Opus), fresh. Call cap 40. The section "What the agent is told" goes to it word for word, nothing else of this file.

For the coordinator: the machine is the first reader's jib arm, copied to `/home/user/my-arm-2/jib/` without its runs, notes and output, J1 and J2 without `substeps` and as first written (the fixture has 10), the wire's case W1 beside them in `/home/user/my-arm-2/wire/jib/`; the worktree's `git status` clean before and after. **The proof holds** when the reader can say of every kind of line what it means for the arm and what to do, does what the lines say, and is led by them to a run whose lines ask for nothing more that can be had, without an error on the way that the lines led to.

## What the agent is told

You are an engineer who has just been given this simulator and, from a colleague who has left, a machine described for it: a jib arm on a wall, in `/home/user/my-arm-2/jib/`. You have never seen the simulator's code, and your colleague left no notes. Find out what the simulator says about this machine, and get numbers you would sign.

You may read: `designs/GUIDE.md` in `<worktree>`, any file that page names, the files in `/home/user/my-arm-2/`, and whatever the command line prints (`uv run --no-sync mechsim --help` and its commands, run in `<worktree>`). You may not read anything else there: not `mechsim/`, `core/`, `tests/` but for what the page names, `docs/`, `schemas/`, nor any `CLAUDE.md`; if some of it is put in front of you, do not use it. You may not change any file there. Write only in `/home/user/my-arm-2/`.

1. Read the guide, then the machine. Run both cases (`jib/cases/J1.yaml`, `J2.yaml`). Go through each report line by line. For every line write: what it says about this arm, what you will do, and whether you understood it (understood, half, not). Quote what you did not.
2. Do what the lines say, all of it, until no line asks for anything you can still do. Write down each run, what you changed and because of which line, and what moved in the numbers. If a line leads you into an error, or two lines contradict each other, or a line asks for the same thing again after you did it, say so and quote them.
3. The load on the hook, the stress in the tube at the wall, the motor's torque and how far the arm drops when the power fails: give the four numbers you would sign, and how sure you are of each because of what the lines said.
4. The same arm with its bucket on a wire is in `wire/jib/` (`W1.yaml`). Do the same there, shorter.
5. Change the machine twice, on copies, each time in a way that you think will bring out lines you have not seen (a longer or thinner tube, a heavier bucket, a belt or a softer gear, other parts), and read the new lines as in 1.

**Report**, in this order: the table of 1, over all runs one row per kind of line; every place where a line led you wrong, contradicted another, or left you not knowing what to do, with its words and the sentence that would have saved you; the four numbers; the runs in order with their commands; every file you opened in `<worktree>`, and `git status --porcelain` of it at the end. Be blunt.

# M9-P: the proof, a second kind of machine by someone who has only the guide

Round 12, milestone 9 (`plan.md`, wave 4; owner's plan decision 6 (A): a blocking item of the gate). Runs on the head that holds L2.

Agent: general-purpose (Opus), fresh. Call cap 60. The section "What the agent is told" goes to it word for word; nothing else of this file, no spec, no contract, no word of what earlier reviews found. Its first obstacle is the result, not a failure of the agent.

For the coordinator: a worktree with the head's extension built, its `git status` clean before and after; the agent's folder outside it. **The proof holds** when the first case passes on a machine of its own, no shipped file touched, and it can say of every kind of line in that report what it means for the arm and what to do. The power cut, the mistakes, the changed file and the wire are findings whatever comes of them. What it could not do or
had to guess becomes the fix brief.

## What the agent is told

You are an engineer who has just been given this simulator. You have never seen its code. Bring your own machine to it.

You may read: `designs/GUIDE.md` in `<worktree>`, any file that page names, and whatever the command line prints (`uv run --no-sync mechsim --help` and its commands, run in `<worktree>`). You may not read anything else there: not `mechsim/`, `core/`, `tests/` but for what the page names, `docs/`, `schemas/`, nor any `CLAUDE.md`; if some of it is put in front of you, do not use it. You may not change any file there. Everything you write goes in
`/home/user/my-arm/`.

**The machine.** A jib arm on a wall. An aluminium tube, 400 mm long, 25 mm outside and 21 mm inside, turns about a horizontal shaft at the wall, from 20 degrees below the horizontal to 60 above it. At its tip a hook, good for 3 kg, holds a bucket of 1.5 kg. A stepper motor turns the arm through a planetary gearbox on the shaft. A brake on the motor's shaft grips when it has no power. An encoder on the arm's shaft tells the controller
where the arm is, and a micro switch near the lower end that the arm is home.

**Your motor**, from its data sheet (no such part is shipped): two phases, 1.8 degrees a step, 2.8 A a phase, holding torque 1.26 N m, rotor inertia 300 g cm^2, mass 0.7 kg. Torque it can pull, driven at 24 V and 16 microsteps: 1.0 N m at 60 rpm, 0.95 N m at 300 rpm, 0.6 N m at 600 rpm. **Your gearbox**: 20 to 1, efficiency 0.85, play of 0.2 degrees at the output, 0.4 kg. **Your brake**: holds 1.0 N m, lets go 30 ms after it gets 24 V.
Whatever else a part file asks for, choose a value and note that you had to.

**What it must do.** From 10 degrees below the horizontal: go down to the switch, stop, then raise the arm with the bucket to 45 degrees above the horizontal and hold it there. You write the firmware. It passes when the arm ends within 0.5 degrees of 45, never passes 48, and never touches either end of its travel; when the whole move takes at most 8 s; when the motor has torque to spare throughout; when the hook carries no more than it
may; and when the tube is at least 3 times as strong as it needs to be. Make the simulator judge every one of these, not your eye.

**A second case.** The power fails while the arm is half way up. The arm may drop by 3 degrees at most.

Before the first run, work out by hand the torque the motor needs to hold the arm level, the load on the hook, and the stress in the tube at the wall; compare them with what the simulator records.

**Then, of the report of your passing run:** go through it line by line, every line, and say what it tells you about your arm and what you would do about it. Where you cannot say, say that, and quote the line.

**Then, on copies of your folder,** make eight mistakes someone could make with this machine, each alone, at least four of them in the wiring, the sensors or the switch, and see what `mechsim validate` says of it before you run it. Choose them yourself.

**Then** write your results down as a baseline, change one number in a file beside your design, run the suite again, and see whether you could tell from what it prints which file it was and what came of it.

**If you have the time:** let the bucket hang from the hook on 300 mm of steel wire, 2 mm thick, and say how far it swings.

**Report**, in this order:
1. Did it pass, both cases? The commands you ran and the report's lines.
2. Every place where you stopped: what you wanted, what the guide or a message said, what you did next, and what sentence would have saved you. Quote messages word for word. Say when you guessed.
3. Your hand numbers beside the simulator's.
4. The report, line by line: a table of the line (shortened), what it means for your arm, what you would do; mark each as understood, half understood or not understood.
5. The eight mistakes: what you changed, what `validate` said, whether the words told you what to do and whether they were true, and what a run did where `validate` was silent.
6. The changed file: what the suite printed, and whether it was enough.
7. The wire, or why not.
8. Every file you opened in `<worktree>`, and `git status --porcelain` of it at the end.
9. Your files, listed with their line counts.
Be blunt. Do not go easy on the guide.

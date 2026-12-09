# M4-X1b: the gantry's one baseline regeneration (G15's target on the continuum, the mirror case, the rows)

X1a and X1a2 moved the gantry onto the milestone 4 physics (static start on every case, the evaluation start at 2
ms, air, the hang point 3 cm along rail_y, release reference designs, ACC-038 reworded). Their re-review found that
G15's new rail_y target encoded an engine bias: ENG-052 put a carried couple's share on the segment after the foot's
node, so a load hung 3 cm off the joint read 4 percent low and its mirror image 7 percent apart (round 6 ruling 42).
E16 and E16b fixed the share in the engine and in both integrity tiers (the couple split by the lever rule between
the stations X_m = m l; G15's configuration at N = 8 reads 5.14882e-5 m against the continuum's 5.2287e-5 m, -1.53
percent, converging at second order; mirror 1.6e-16). This brief puts G15's target back on the continuum, adds the
mirror case, fixes the rows the re-review named, and regenerates the baseline once.

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-x1` on branch `wip/06-x1`; the coordinator has
merged the round head (with E16 and E16b) into it before your start, so the engine is the one you regenerate on. Read
first: root `CLAUDE.md` (tables), `test_cases/gantry/README.md` (the static start section and rail_y's settled
target), `test_cases/gantry/G15.yaml`, `test_cases/gantry/baseline.yaml` (its note), `docs/gantry-team-inputs.md`,
the rows ACC-030, ACC-038, SIG-033, TST-044, TST-048, ENG-052, BLD-019, INT-005, INT-006 (`docs/spec/`), round 6
rulings 42 and 57 and round 5 ruling 99 in `docs/queue.md` (read-only), and the review briefs
`docs/briefs/round-06/review-m4-x1a.md` and `m4-e16b.md` for context. Call cap 120. Commit once ("M4-X1b: the
gantry's baseline on the milestone 4 physics"), no trailer, no push.

You own: `test_cases/gantry/` (cases, README, `baseline.yaml`), `docs/gantry-team-inputs.md`, the gantry
acceptance tests in `tests/acceptance/`, the rows ACC-030, ACC-038, ACC-045, SIG-033 (its source and test text
only, no behaviour change), TST-048 (text only), and the traceability matrix. No engine, adapter, builder, schema
or design code; the design's data (`designs/gantry/`) only for the mirror copy, which lives in the test's temporary
folder, never in the repository. If anything needs code, stop and report it.

## 1. G15's rail_y target on the continuum

The target goes back to the closed form on the rail's section and supports (round 5 ruling 99 (b), the convention
of ACC-030 before X1a2), now with the load as it hangs: own weight w, the force F = 60.215891 N and the couple C =
1.6560697 N m (README's derivation, 3 cm hang point) at the foot s on the pinned-roller span. Superpose the closed
forms (own weight; a point force at s; a point couple at s: integrate the bending moment M(x) = C x / L left of the
foot and C x / L - C right of it twice with zero deflection at both supports, the couple's sign as the design's).
The criterion reads the chain's largest node-pose deflection (INT-006), which BLD-019's calibration makes the
continuum's midspan reading under a midspan load (within 0.03 percent): state which continuum quantity the target
is (its maximum over the span, or its value at mid-span) and why it is the one the calibrated reading represents;
check your number against E16's 5.2287e-5 m and say where they differ. Evaluate at the foot the run measures
(0.250024 m) and at 0.25 m; the band stays 2 percent (ACC-030). Record beside it, in README: the chain's own static
solution under the new share (from the engine at N = 8, or the review's chain script
`/home/user/scratch-06-e16-review/chain.py`, read-only, copy it to your scratch), the lumping error against the
continuum (about -1.53 percent), and G15's measured mean over 14 to 15 s with its distance from both. The measured
value must lie within 2 percent of the continuum target: if it does not, stop before the regeneration and report
(that is an engine finding, not a target to move). Rewrite the G15.yaml comment, README's rail_y section (the
X1a2 text explaining the chain's own target and ENG-052's old share becomes history in one sentence), the ACC-030
row's tolerance text, and the couple's entry in `docs/gantry-team-inputs.md`.

## 2. The mirror case

The re-review's guard against a couple bias at the design level: the same G15 run with the lift hung 3 cm off the
trolley's centre in -y instead of +y (a copy of the design in the test's temporary folder with the hang point's
sign flipped, the case unchanged). Mirrored loads must give the same settled rail_y deflection up to the asymmetries
that remain; derive the tolerance from them before you run (the foot 24 micrometres past mid-span; the payload's
residual swing in the window, which adds to one offset and subtracts from the other: the window's mean couple was
1.688 N m against 1.656 static, so the two runs' mean couples differ by about twice 0.03 N m; the slope of the
largest node deflection in C under E16's share, measured on the chain). Then run both and report the difference
against the bound. The test is an acceptance test marked `long_run` if G15's run is over a minute (it is, at 100
microseconds over 22 s: shorten the copy's end to 15 s if part (a) alone carries the window, and say so). Cite
ACC-030 and ENG-052.

## 3. The rows the re-review named

- SIG-033: its source text names the dynamometer check that verifies it (`test_sig_033_pull_out_follows_the_catalog_curve`,
  ACC-038's row); no behaviour change.
- TST-048: replace the advice to start after the decay with the rule X1a2 applied: a case's evaluation starts at
  two physics steps; the static start's residual (the drive's torque step, about 1.3 percent, and its decay) is
  judged, not waited out; a later start only for a named warm-up the case states, never across a designed event
  (G15's brake handover at 33 ms is the example). Keep the stepper limit above the rated load (ENG-054) as it is.
- ACC-038: its harness test allows the pull-out up to `published + tolerance` while the row says between T_p - r /
  omega_d and T_p: make the test's upper bound T_p plus the bisection's resolution (7.7e-5 N m) and say so in the
  row, or show why the row is wrong.

## 4. ACC-045, if it converts

ACC-045 (criterion 6: rerunning any case with the same seed gives identical results; milestone M1) is still a stub.
If one gantry case run twice with the same seed gives byte-identical archives (the shortest case; compare the
archive sha256 the baseline already records, and the recording files), convert it: the test runs the case twice,
compares, and a perturbed seed or case must differ. If it cannot convert without code, list why and leave it.

## 5. The regeneration

After items 1 to 4: `uv run mechsim suite test_cases/gantry/suite.yaml --write-baseline
test_cases/gantry/baseline.yaml` once (about 16 minutes: run it in the background and wait for its completion,
do not poll in a loop). Before it, write in README your prediction for every entry X1a, X1a2 and E16 move (status
and the order of the change, from the per-case runs X1a and X1a2 recorded and E16b's G16 attribution); after it,
compare: every moved entry is attributed to a named change (static start, evaluation start, air, hang point, the
couple's share), every status change explained; one not predicted is a finding to report, never a limit to move.
Update the baseline's `note` and README's baseline note (the regeneration's date, what it covers, the statuses that
changed). The invariant tier's baseline check must pass after it.

Two records the E16b re-review asked for, from the regenerated runs (README, the integrity section): (a) G8's
rail_x safety factor at the clamped root, where the stub bound U = |F| l / 2 + 2 |C| now covers the whole first
segment (2.64 to 5.74 N m, a correction: under E16 station 0 is the parent, so a couple with its foot in [l/2, l)
leaves no clean sample left of it): the factor against 1.5 and whether the bound governs it; (b) G16's rail_y
safety factor (30.294 before E16, 30.118 after E16b): the governing row's foot, couple and half-segment, so the
-0.58 percent is confirmed on the case, not only in size.

## Commands

`MECHSIM_JOBS=4 tools/locked_build.sh sync` first (cold build of the extension on the merged head; foreground with
a 10 minute timeout, rerun if it times out). Runs: `uv run mechsim run designs/gantry/design.yaml
test_cases/gantry/G15.yaml --out /home/user/scratch-06-x1b/<name>` (scratch `/home/user/scratch-06-x1b/`, create it).
Tests while iterating: `uv run pytest tests/acceptance -q -n 4 -m "not long_run" -k "gantry or acc"`, your new long
test once by name with `-m long_run`, `uv run pytest tests/invariant -q -n 4`, `uv run pytest tests/unit -q -n 4 -k
"baseline or case or schema"`, ruff, format, mypy, `python3 tools/traceability.py --write` then the check. No full
suite (W-09). Delete nothing outside your worktree and scratch; foreground commands are limited to 10 minutes.

## Report

Under 300 words: G15's target with its derivation (the quantity, the number at both feet, E16's figure), the
chain's own value, the measured value and its distances; the mirror bound and the measured difference; the rows
changed; ACC-045's state; the regeneration's prediction against the result (entries moved, statuses changed, each
attributed); the remaining strict expected failures in the gantry acceptance tests with their reasons; the commit
hash and call count.

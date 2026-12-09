# M4-X1a: the gantry on the milestone 4 physics (part one: design and cases; ACC-026 stays expected-fail)

The round's physics is in: the static start (ENG-054, fit for the gantry at the rated and overload loads, round 6
ruling 37), air drag (ENG-053, E13), the face-contact manifold with frozen-rate friction (E14), the consistent
Free-joint update (E15), the efficiency loss (E10), the carried-load check over the travel (C4). This brief moves
the gantry's design and cases onto it and records what moves. Part two (X1b) regenerates the baseline once and
converts what can be converted; the generalized-alpha tier stays off for every case (its adapter brief E12c is
parked on two of the owner's rulings).

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-x1` on branch `wip/06-x1`, cut from the sixth
integration head (`wip/06-land6`). Read first: root `CLAUDE.md` (tables), `designs/gantry/` (the design, its
`integrity.yaml`, README), `test_cases/gantry/` (README, every case, `suite.yaml`, `baseline.yaml`),
`docs/gantry-team-inputs.md`, `mechsim/testing/CLAUDE.md` (run configuration: `physics.static_start`,
`integrity.evaluate_from`, `signals.slow_path`), the rows ENG-053, ENG-054, TST-044, TST-048, ACC-026, ACC-037,
ACC-038, BLD-036, BLD-042, DES-048, DES-049 (`docs/spec/`), round 6 rulings 26, 28, 33, 34, 37, 41 and round 5
rulings 62, 64, 81, 82, 86, 87, 91, 93 in `docs/queue.md`, the diagnosis `docs/briefs/round-06/report-g16-light.md`
(the payload rubbing the upright, and its follow-up section). Call cap 150; at the cap stop and write a handoff
note for X1b. Commit once ("M4-X1a: the gantry on the milestone 4 physics"), no trailer, no push.

You own: `designs/gantry/` (the design's data only: no new schema), `test_cases/gantry/*.yaml` (not
`baseline.yaml`: X1b regenerates it), `test_cases/gantry/README.md`, `docs/gantry-team-inputs.md`,
`tests/acceptance/` gantry tests that the case changes touch, the reference designs of ruling 62
(`designs/rope_pendulum`, `rope_spring`, `cantilever_beam`, `simple_beam`) and their tests, the ACC rows' text
where a case's evaluation changes (R-18). No engine, adapter, builder or schema code: if a case needs code, stop
and report it.

## 1. Static start on every gantry case

Every gantry case requests `physics.static_start: true`, so a run starts from the static equilibrium of its start
pose with the drives published at tick 0 (ruling 26), instead of releasing belts, rails and ropes from unstretched
(round 5 rulings 86, 87, 91: G16's lift belt started unstretched, the rope snatched to 79 N against 44.5 N
static). Then each case's `integrity.evaluate_from`, today 1 s because the release transient had to pass first:
derive per case the earliest evaluation start the static start allows (at least 2 h, TST-048's validation
minimum; after the stepper's first-tick transient where a drive reads the held-to-solved jump as speed, about 30
ms at the rated load and absent at 4.536 and 7 kg by the E11f review: measure it per case), and set it there with
its derivation in the case's comment; where a case needs the 1 s for a reason other than the release (a case's
own warm-up), keep it and say why. Payloads above the rated load (G16's sweep members) have the stepper limit of
ruling 37 above it: state which members it touches and what they show.

Measure, per case, before and after (the before is the sixth head without your change): the scored values and
statuses; the peak rope tension in the first 0.1 s; the largest belt E9 ratio or loss bound; G16's before-span
notes per motor. A case whose status changes is a finding to report with its cause, never a limit to move.

## 2. Air in the gantry's environment

State the environment's air density (1.204 kg/m^3 at 20 degrees C and sea level: cite the source you read, or
label it "placeholder, not sourced") and give the payload and the rope their drag data from their declared shapes
(BLD-036, BLD-042; the defaults are placeholders, not sourced, ruling 41: list in `docs/gantry-team-inputs.md` what
the gantry team must supply). Measure G12's swing values with and without (the plan's derived expectation: drag
alone cannot meet the settle limit; kappa about 1.4e-3 per cycle; ACC-026 stays a strict expected failure with the
measured settle time recorded, round 5 ruling 64). Report every other case's change from drag (should be in the
sixth digit or below: the gantry moves slowly).

## 3. The payload rubbing the upright (round 6 ruling 28)

At home the trolley holds the payload box flush against the frame upright (its face at y = 0.05 m, the upright's
face plane), so it rubs through the lift in G16, G5, G6, G7 and, after G7's re-home, the swinging payload strikes
it (84.6 N on the shipped design; 52.7 N even with a 1 cm gap). The diagnosis's follow-up measured the effect of a
1 cm gap: no status change in six cases. Which part moves is the gantry team's (the upright, the home position or
the hang point); the planned default for the placeholder geometry is the smallest change that clears the swing
the cases produce: derive the clearance from G7's worst swing after the re-home (rope length, peak swing angle,
the payload's half-width) with a margin, and apply it by moving the home position away from the upright if the
cases' targets allow it, else the hang point (say which and why). Verify with the rule INT-016 (the clearance
design rule, B3) if it can be told about the payload, and by the contact rows in every case's archive (zero
frame-payload rows). Record the change and the question in `docs/gantry-team-inputs.md`.

## 4. The reference designs (round 5 ruling 62)

The reference designs (rope pendulum, rope spring, cantilever beam, simple beam) are drafts with open parameters
so a perturbed run can be made with `--set`; the release guards no longer cover them and the oracle constants are
settable against fixed criteria. Make them release designs with every parameter fixed; the tests that need a
perturbed run make a copy in the test's temporary folder with the parameter changed. The ruling's low items
(the S1 perturbed run failing on the target band, not the settle time; the tier 1 limits table indexing nodes by
layout; perturbed runs not exercising the frequency criteria or R1's amplitude; the unused catalog section
`steel_bar_10mm_1m`): address the first and third in the tests, list the others in the report.

## 5. ACC-038 (the stepper's pull-out torque against its published curve)

Read the row, the stepper parts in the catalog (`mechsim/library/catalog/`) with their curves and sources, and
the signal layer's stepper model (`core/signals/`): build the acceptance test (a run or a signal-layer harness
that sweeps the step rate at a fixed load and finds the pull-out torque at each speed) against the published curve
of the part the gantry uses, with the tolerance proposed in the row and derived (the curve's own reading accuracy;
the model's microstep and current-ripple terms): if the model cannot be compared with the curve without code,
stop at the derivation and report what is missing.

## Commands

`MECHSIM_JOBS=4 tools/locked_build.sh sync` first (cold). Runs: `uv run mechsim run designs/gantry/design.yaml
test_cases/gantry/<case>.yaml --out /home/user/scratch-06-x1/<before|after>/<case>` (G12 takes about 5 minutes; the
others 20 s to 2 minutes); the suite once at the end (`uv run mechsim suite test_cases/gantry/suite.yaml`; time it).
Tests: `uv run pytest tests/acceptance -q -n 4 -m "not long_run" -k "gantry or acc or reference_design or
rope_pendulum or beam"`, `uv run pytest tests/unit -q -n 4 -k "design or case or schema or baseline"`, the
invariant tier, ruff, format, mypy, `python3 tools/traceability.py`. The baseline comparison will report moved
entries: expected, X1b regenerates; list them. No full suite (W-09).

## Report

The agent file's template, under 300 words, plus: the per-case table (evaluation start before and after, status
before and after, the largest scored change), the rope's first-0.1 s peak before and after, G12's swing and settle
with and without drag, the clearance derivation and the chosen change, ACC-038's state, and the handoff note for
X1b if you reach the cap.

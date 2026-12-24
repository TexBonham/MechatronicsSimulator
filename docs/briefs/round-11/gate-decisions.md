# Milestone 8 gate: decisions for the owner

**Ruled 2026-12-24: "Defaults, close and PR", every recommendation below taken, every item to confirm confirmed.** Record: `docs/queue.md`, "Owner answers, milestone 8 gate". "Defaults" takes every recommendation. Reviewed by the gate review; its report and the audit's are summarised under "The gate" below.

## Needs your choice

| # | Decision | Choices | Recommendation |
|---|---|---|---|
| 1 | A tool loaded above its rating (INT-039), at `fail`: the report flags it, the case still passes and the command ends with 0, as with every check that runs after the run (a safety factor below the minimum too) unless a criterion asks for it. No criterion can ask for the rating. The trial's reader: "a script would ship that machine" | (a) keep the one rule, and add a quantity a criterion can read, `rated_load:<tool>`; (b) `fail` fails the case, for this check; (c) for every such check; (d) leave | (a), next milestone |
| 2 | Mistakes that validate and run without a word: one motor coil wired, two coils crossed, a step signal on a plain digital output, an encoder without power, an IMU on no bus, no ground wires, a switch beyond the joint's end stops, a switch on its wrong side | (a) `validate` warns of those the files show, and does not refuse; (b) refuses; (c) leave, as the guide says | (a), next milestone |
| 3 | Small repairs of `validate` and the baseline, one brief: the rules `validate` and the run both state go into one module; with it the firmware's include rule and a wrong rope part beside an open value, which only the run refuses today; a type's mistakes told in one pass, not three; a baseline entry `pass` or `fail` never replaced by `not_run` when a case no longer fits its edited design | (a) do it; (b) leave | (a), next milestone |
| 4 | The report's `approximation:` lines are written for the simulator's authors (requirement numbers, formulas). The trial's reader could use one of nine | (a) each in plain words with what to do, the detail kept in the archive; (b) leave | (a), next milestone |
| 5 | Two runs of one design file with different parts files have one `design_hash`, so a suite's report and its baseline call them the same design; the archives differ. The firmware folder and `integrity.yaml` behave alike. An archive also lacks `integrity.yaml`, a materials override, STEP files and hulls | (a) a second digest over everything beside the design, in report and baseline, and those files in the archive; (b) leave, as REC-030 states | (a), next milestone |
| 6 | The recorded forces of a payload held by a weld, of contacts and of air drag are still those at the step's start, as a rope's were before E1. On a 2 kg load at 1 ms: a weld made at 0.1 m/s records 2513 N where 196 N acted, for one step; a first contact 166 N where 202 N acted; drag is off by about 0.2 % of itself. At rest all are right. Correcting them moves stored recordings, G1's too | (a) one engine brief, stored values re-recorded once; (b) leave, as `eng.md` states | (a), next milestone |
| 7 | Two older faults of ropes, found by E1's review. One can snap on a tension that no step applied (eight segments, 50 N s of damping, 600 N breaking load: snapped while the payload had never been pulled). And one that hangs on a turning body can stop a run with "taut set did not settle" (a four-bar's coupler, 8 of 8 tries; a load hung off its centre and dropped 0.35 m): an error, never a wrong result. No shipped case meets either | (a) one engine brief, beside 6; (b) leave | (a), next milestone |
| 8 | The impact check finds no event in G7 and G9 any more. Its only ones came from the false peak; the real catch rises 8 N a step to 72.6 N, 3.7 times the payload's weight, and the check's threshold is a placeholder of 50 N in one step. Until it changes, the gantry's only two catches are not judged for impact | (a) a threshold on the rise over a time, not over one step; (b) a lower placeholder now; (c) leave | (a), with 6 |

## Confirm: contracts

| What | Where |
|---|---|
| A machine of the user's own, outside the repository, from the command line: the milestone's proof as a test, on the lift its first reader made (`tests/fixtures/lift/`) | ACC-055 |
| `firmware.application`: the design's C files in its own folder; a pin header that is not what the design makes now is refused, a version bump included; other firmware trees are not judged by `validate` | DES-059, FW-072, DES-040, FW-006, TST-045 |
| `mechsim channels` and its `--out` rules | FAC-024 |
| `catalog`: the design's own parts folder. The archive holds those files and the design's firmware; design, case, parts and firmware are the bytes that ran | DES-060, REC-030 |
| A type says what it senses (`senses`), holds (`acts_on`) and how it moves (`transmission`); a declaration nothing reads is refused | LIB-008, DES-043 |
| A parts-only catalog file writes `types: []`; a copy of a shipped file no longer validates, its names being taken; `schemas/component.json` allows empty `types` | LIB-007 |
| `validate` says of a design what a run would refuse before it starts, all at once, with the exceptions its row lists; of a case the same, an emulated one included; `--design` for a case outside the repository | DES-058, TST-030, FAC-010 |
| A criterion that reads a state as a number is refused before the run, where it used to run and end in error | TST-009 |
| A refused file is told one line an error, once a command; a field that does not exist names those that do | FAC-010, SCO-008, LIB-034 |
| `suite --write-baseline` writes nothing when the design is what kept a case from running | TST-027 |

## Confirm: behaviour that changed

| What | Where |
|---|---|
| A recorded joint reaction carries a rope's force as the step applied it: G7 and G9 read 72.6 N on the hook in place of 129.5 N. The gantry's baseline was regenerated: six measured values of G15 moved (`safety_factor_rail_x` 37.83 to 37.48, `safety_factor_rail_y` 21.75 to 21.50, peak deflections up by about 1 %), no status | ENG-047, `test_cases/gantry/README.md` |
| A belt part marked self-locking is refused; until now the flag was ignored | BLD-005 |
| The report names a stepper driven coarser than 16 microsteps or run to its curve's last speed, and says how near a tool came to its rating | SCO-033, INT-039 |
| A tier whose added values the built-in does not read is said so | SIG-031 |
| A sweep or a variation over a value the case leaves open runs; it never could | TST-026 |
| The guide is one page of 480 lines | `designs/GUIDE.md` |

## Confirm: tolerances

| # | Row | Proposed |
|---|---|---|
| C1 | INT-039, rated load | 1e-8 relative; a weld's first 25 h / ln(1 + w h) of each hold not counted (12.6 ms at 1 ms): a real peak in them is not seen, and the row says so |
| C2 | ENG-047, a rope's part of the recorded reactions | 1e-9 of the load's weight, the peak in the closed form |
| C3 | ACC-055, the lift against hand numbers | holding torque 1e-3, belt stretch and grip 1e-6 relative; end height 0.5 mm |

## The gate

| Check | Result |
|---|---|
| The proof (plan, decision 5) | Holds, twice. A fresh reader with only the guide and the command line: a belt-driven lift, its own motor, belt, gripper and firmware; hold 0.1062 N m, stretch 0.185 mm, grip 4.905 N by hand and by the simulator. The gate reviewer: a geared turntable with part types of its own, native and emulated, the same printed values. No file of the repository touched |
| Reference tier (Sonnet, from CI's logs) | No miss. C++ 925 of 925 entries on g++ and on clang, in two builds each; Python 408 passed; the emulator's 35 and 23 passed |
| Audit of the nine invariants (Opus, whole round) | No blocker. Two gaps, both repaired with tests: an archive held the case file as it read after the run; `validate` passed emulated cases that the run refuses. Six stale texts corrected |
| Review (Fable, whole round) | Pass with owner confirmations, after two items: a long test that counted runs wrongly (the product was right) and the audit's repairs. Both done and re-checked |
| Expected failures left | Eight, none new: PHY-024, ACC-025, ACC-026, ACC-038, three of the viewer, one of the controller |
| Cost | About 7.8M tokens of work against 5.15M planned with both amendments (11.3M as logged: a resumed run's row counts its whole transcript). What the trial found took about 1.4M that the plan had not named |

## For information, nothing to decide

- INT-039 does not judge a payload on a body fixed to the tool's body (a note says so), a design whose `integrity.yaml` does not list `rating`, nor a second tool without a payload.
- On the opt-in second-order solver at one step a tick a released payload of exactly the rating reads 1.0e-5 high and is flagged; at ten it is not.
- LIB-008's second half rests on equality with the shipped type, not on its reference tests run again under the new name.
- INV-022's digest takes a design's own parts and firmware files in (they are numbers by type), where S1 took the design's and the case's text out. No stored case has any.
- The gantry's placeholder hook (5 kg) stays flagged at `warn` until the gantry team names one.

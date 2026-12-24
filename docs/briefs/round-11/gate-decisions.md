# Milestone 8 gate: decisions for the owner

**Draft, 2026-12-24.** Filled in as the round's last pieces come in; put to the owner at the gate.

"Defaults" takes every recommendation.

## Needs your choice

| # | Decision | Choices | Recommendation |
|---|---|---|---|
| 1 | A tool loaded above its rating (INT-039) at severity `fail`: the report names it, the case still passes and the command ends with 0, as with every other check that runs after the run (a safety factor below the minimum too) unless a criterion asks for it; no criterion can ask for the rating. The trial's reader: "a script would ship that machine" | (a) keep the rule, and add a quantity a criterion can read, `rated_load:<tool>`, next milestone; (b) `fail` fails the case, for this check; (c) for all of them; (d) leave | (a) |
| 2 | The recorded forces of a payload held by a weld, of contacts and of air drag are still those at the step's start, as a rope's were before E1. On a 2 kg load at 1 ms: a weld made at 0.1 m/s records 2513 N where 196 N acted, for a step; a first contact 166 N where 201.5 N acted; drag 0.2 % to 1 % of itself. At rest all are right. Correcting them moves the stored recordings, G1's too | (a) one engine brief next milestone, stored values re-recorded once; (b) leave, as `eng.md` states | (a) |
| 3 | A case that passed in the baseline and no longer fits its edited design is written as `not_run` over the `pass` when a baseline is written | (a) never replace a `pass` or `fail` by `not_run`; (b) leave | (a) |
| 4 | `validate` restates rules the run also holds, in a module of its own, and tests keep the two equal | (a) one module both use, a small brief of the next milestone; (b) leave | (a) |
| 5 | Mistakes that validate and run without a word: one motor coil wired, two coils crossed, a step signal on a plain digital output, an encoder without power, an IMU on no bus, no ground wires; and from the trial a switch below the joint's end stop (both numbers are in the file) and a switch on its wrong side | (a) `validate` warns of those it can read from the files and does not refuse, next milestone; (b) refuses; (c) leave, as the guide says | (a) |
| 6 | A wrong rope part passes `validate` while another value of the design is still open; every run refuses it | (a) with 4; (b) leave | (a) |
| 7 | Two runs of one design file with different parts files have one `design_hash`, so a suite's report and its baseline call them the same design (the archives differ). The firmware folder and `integrity.yaml` behave alike. An archive also lacks `integrity.yaml`, a materials override, STEP files and hulls | (a) next milestone, one small brief: a second digest over everything beside the design, in the report and the baseline, and those files in the archive; (b) leave, as REC-030 states | (a) |
| 8 | A rope can snap on a tension no step applied (found by E1's review; older than this round): the snap test reads the law's tension at the step's end, damper included, on the step a light node of a slack chain goes taut. Eight segments, 50 N s, 600 N breaking load: snapped while the payload had never been pulled | (a) one small engine brief, with 2; (b) leave | (a) |
| 9 | With the false peak gone, the impact check finds no event in G7 and G9 any more: the real catch rises 8 N a step to 72.6 N, 3.7 times the payload's weight, and the check's step threshold is a placeholder of 50 N in one step (`integrity.yaml`) | (a) the threshold by the rise over a time, not over one step, with 2; (b) a lower placeholder now; (c) leave | (a) |
| 10 | A rope whose end hangs on a turning body can stop a run: "taut set did not settle within 50 passes". Seen on a four-bar's coupler (8 of 8 rigs tried), on a free load hung off its centre and dropped 0.35 m, and on one driven rod (1 of 12). It is an error with a report, never a wrong result, and older than this round; none of the shipped cases meets it | (a) one engine brief next milestone, with 8; (b) leave | (a) |
| 11 | The report's `approximation:` lines are written for the simulator's authors (requirement numbers, formulas): the trial's reader could use one of nine | (a) next milestone, each line in plain words with what to do, the detail kept in the archive; (b) leave | (a) |

## Confirm: contracts

| What | Where |
|---|---|
| `firmware.application`: the design's C files in its own folder; a pin header that is not what the design makes now is refused, a version bump included; other firmware trees are not judged by `validate` | DES-059, FW-072, DES-040, FW-006, TST-045 |
| `mechsim channels` and its `--out` rules | FAC-024 |
| `catalog`: the design's own parts folder; the archive's new entries | DES-060, REC-030 |
| A type says what it senses (`senses`), holds (`acts_on`) and how it moves (`transmission`); a declaration nothing reads is refused | LIB-008, DES-043 |
| A machine of the user's own, outside the repository, from the command line: the milestone's proof as a test, on the lift its first reader made (`tests/fixtures/lift/`) | ACC-055 |
| A parts-only catalog file writes `types: []`; a copy of a shipped file no longer validates, its names being taken; `schemas/component.json` allows empty `types` | LIB-007 |
| What `validate` refuses: everything a run would, all at once; `--design` for a case outside the repository | DES-058, FAC-010 |
| `suite --write-baseline` writes nothing when the design is what kept a case from running | TST-027 |
| `validate` on a case also says what the run would refuse of the case itself; a criterion that reads a state as a number is refused before the run, where it used to run and end in error | TST-030, TST-009 |
| A refused file is told one line an error, once per command; a field that does not exist names those that do | FAC-010, SCO-008, LIB-034 |

## Confirm: behaviour that changed

| What | Where |
|---|---|
| A belt part marked self-locking is refused; until now the flag was ignored | BLD-005 |
| A recorded joint reaction carries a rope's force as the step applied it: G7 and G9 read 72.6 N on the hook in place of 129.5 N | E1, `eng.md` |
| The report names a stepper driven coarser than 16 microsteps or run to its curve's last speed | SCO-033 |
| A tier whose added values the built-in does not read is said so | SIG-031 |

## Confirm: tolerances

| # | Row | Proposed |
|---|---|---|
| C1 | INT-039 rated load | 1e-8 relative; a weld's first 25 h / ln(1 + w h) of each hold not counted (12.6 ms at 1 ms), a real peak in them not seen, and the row says so |

## For information, nothing to decide

- INT-039 does not judge a payload on a body fixed to the tool's body (a note says so), a design whose `integrity.yaml` does not list `rating`, nor a second tool
  without a payload.
- On the opt-in second-order solver at one step a tick a released payload of exactly the rating reads 1.0e-5 high and is flagged; at ten it is not.
- LIB-008's second half rests on equality with the shipped type, not on its reference tests run again under the new name.
- The gantry's placeholder hook (5 kg) stays flagged at `warn` until the gantry team names one.

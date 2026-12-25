# scoring/: contract

Scoring (SCO). Reads a run's recording through `testing.driver.RecordView`, never the engine. `__init__.py` exports
nothing.

| File | Holds |
|---|---|
| `statistics.py` | `statistic(name, times, values) -> (value, worst_time)` for final, minimum, maximum, peak_absolute, period, and (SCO-027) mean, amplitude, period_about_mean, frequency_about_mean (Hz); a NaN sample raises `StatisticError` (SCO-029); `upward_crossings`, `window_indices`, `compare`, `within`, `StatisticError` |
| `score.py` | `score_run(case, recording, report, limits, sweep, run, integrity) -> CaseScore` (`variation`, `crossings` fields), `not_run(...)`, `run_failed(case, error, sweep)` (driver error from `run`: errored, end reason run_error, ran False), `CriterionResult`, `CaseScore` (`approximations` from the run report, printed in their plain texts, alike ones joined, what is so in every run last, SCO-013, `_approximation_text`; `notes` from `RunReport.notes`, printed `note:` / `- Note:` before them, INT-026), `SuiteScore.status`, `suite_baseline`, `regression_diff(suite_score, baseline, held)` (SCO-009), `diff_sections` (report order, SCO-010), `values_text(change.values)` (what ends a line of the diff, the terminal's and the Markdown's, where a value moved), `_told_once(report)` (the run's notes less those the report says elsewhere, SCO-008), `report_text`, `report_markdown(suite_score, diff | None)` (shareable Markdown, SCO-012), `ScoringError` |

## Rules

- Case passes only when every criterion passes; suite only when every run passes; any error makes it errored.
- A run error (`RunReport.reason == "run_error"`) errors every criterion (SCO-007); an unevaluable criterion errors.
- Period: upward zero crossings of the raw series, linear interpolation, (last - first) / (N - 1), N >= 2; `period_about_mean` / `frequency_about_mean` the same on the series minus the window mean; `mean` needs a window start (the settled value); `amplitude` = (max - min) / 2.
- `within` inclusive; limit text is the case's as written (`limits`), so baselines keep `${}` forms.
- Baseline from nominal runs only; pass/fail/error need a `RunIdentity` (archived run); unrun cases are `not_run`.
- Write a baseline with `testing.baseline.baseline_text`; identical archives give identical bytes (SCO-011).
- Diffs report newly passing, newly failing, unchanged, missing, added, in that order (SCO-010). `Change.files`, on the last
  change of a case in a group, is the line to print under it: the design's own files are not the baseline's, and which
  (`regression_diff(suite, baseline, held)`, `held` = files by `design_files_hash`, SCO-011, TST-027).
- `fault:<name>` (ruling 30): as a quantity 1 while the last `controller_fault` event at or before the sample names it, else 0; as an event each change to it.
- Structural (SCO-014): `safety_factor:<member>`, `deflection:<member>` read `IntegrityResults` (one sample at its
  time) through `_StructuralView`; never recomputed; missing results or member is an error. A deflection history
  (`deflection_series(member)` on the integrity report, `_DeflectionHistory` protocol) is read whole (SCO-028: maximum
  = peak, mean over a final window = settled). A NaN table value or sample is unevaluable: error with the reason (SCO-029).
- Rated load (SCO-014, INT-039): `rated_load:<tool>` (kg) is the rating check's row, one sample at its time, through
  `_StructuralView` and the `_RatedLoads` protocol (`rated_load(tool) -> (value, time) | None`, `unrated(tool)` the
  reason; the integrity report); `at_most` and `at_least` with the check's `ROUND_OFF` (`_rated_bound`), `below` and
  `above` strict; no row is an error with the reason.
- Swing (SCO-030): `swing:<a>.<b>` angle from gravity of the line a to b (unsigned), `swing:<a>.<b>.<axis>` signed in
  the vertical plane through that world axis (`_SwingView`, `score_run(..., gravity=)`, the runner passes
  `runner.design_gravity(build.design)`); body origins are the view's `kinematics.reference` origin plus the `pose:`
  displacement (TST-038); no gravity input or no reference poses is unevaluable. Payload names:
  `testing.schema.case_payload_body(senses, joints)`.
- Steppers (SCO-031, SCO-032): `missed_steps:<motor>` (full steps: commanded microsteps from the driver's step and dir
  pins less rotor travel, over the step angle, less the lead (2 / pi) asin(tau / T_hold)) and `torque_margin:<motor>`
  (N m: `available_torque(curve, omega)` less abs(shaft load torque column of the motor's transmission)) through
  `_StepperView`, from `score_run(..., stepper_drives=)` (`StepperDrive`, built by `runner.stepper_drives(build)`);
  each count relative to the first sample; a value criterion on one gets note `part <part>`; no description, driver,
  rotor or load column is unevaluable. With no sample at or before the start the span starts at the first sample when it rests (ruling
  97); a lone sample rests at speed 0; an empty record is unevaluable, naming it. Span (rulings 91, 93): both from the last rest sample (step pin idle,
  abs(speed) x interval < microstep / 10) at or before the case's `integrity.evaluate_from` (TST-044), missed steps
  differenced there and unevaluable unless the final sample rests; with a start above 0 a `note:` line per motor a
  criterion reads gives the count at that rest and the least margin before it (`_StepperView.before_line`).
- Printed, not stored (SCO-013): a note in its plain text where it has one (`run_lines.note_text`; `CaseScore.notes` holds the
  details), a measured value of unit 1 without it (`printed_text`; `measured_text` is the baseline's).
- Stepper range (SCO-033): `range_line(stepper, recording)`, one report note per motor below 16 microsteps or at 99 % of
  its curve's last speed (`COARSEST_MICROSTEPS`, `LAST_SPEED_SHARE`, LIB-022's rows); no effect on any status.
- Not valid (SCO-029, rulings 69, 72): `RecordingView.validity` flagged members: `safety_factor:` and a history-less `deflection:` unevaluable with `CarriedValidity.reason()`; a deflection history NaN after the flag time (`read_not_valid` names the reason); `integrity_not_valid` events are crossing lines with the reason and make an otherwise passing or errored case errored (`CaseScore.error` the reason).
- Crossings (SCO-015): each `integrity` event whose detail states tier 1 (ruling 26) is a `crossings` line (report `integrity crossing:`); a passing case
  with one fails; not baselined.
- Variations (SCO-019): titled `[variation seed <s>: <drawn>]`, a per-seed table after the sweep tables; not baselined.
- `interval` and `no_overlap` measures: `testing/CLAUDE.md`, Criteria on recorded events.

## Section index

| Section | File | Line |
|---|---|---|
| Errors and result types | score.py | 66 |
| Criteria | score.py | 138 |
| Structural and swing views | score.py | 265 |
| Steppers | score.py | 483 |
| Not valid, crossings and approximations | score.py | 786 |
| Case scoring | score.py | 853 |
| Criterion evaluation | score.py | 896 |
| Suite, baseline and report | score.py | 1191 |

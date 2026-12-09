# M4-B3b: clearance rule fix round (INT-016; review of f5a8c51: reject, one blocker)

Agent: module-writer (Opus), fresh, in the B3 worktree `/home/user/MechatronicsSimulator-06-b3` on `wip/06-b3`
(tip f5a8c51; its environment is built). Read first: the brief `docs/briefs/round-06/m4-b3.md`, the row
"Clearance (INT-016)" in `docs/spec/int.md`, `mechsim/integrity/rules/clearance.py`, `rules/plugin.py`
(`rule_inputs`), `tests/unit/test_clearance_rule.py`. The reviewer's scripts are in
`/home/user/scratch-06-b3-review/` (read them; they are the failing cases). Call cap 70. One new commit on top
("M4-B3b: clearance fix round"), no trailer, no push. Files: the B3 brief's, nothing else.

## Findings to fix (reviewer's numbers; reproduce each before you change anything)

1. Blocker, the cylinder's support function (`clearance.py:171-178`). When the query direction is parallel to
   the cylinder's axis the radial part is rounding residue, yet it is normalised to the full radius. Measured: a
   rotated cylinder (r 0.3 m, length 0.4 m) facing a sphere over its cap, true distance 0.45 m: 200 of 200
   orientations wrong (149 high, worst +0.298 m; 51 low, worst -0.177 m); axis-aligned cylinders are exact, which
   is why the shipped test and the gantry pass. Fix: take the radial part from the direction's components on the
   shape's own x and y axes and treat it as zero below a relative threshold (the support of a disc in a
   direction with no in-plane component is any point of the disc: the centre is the stable choice); state the
   threshold and why any value below it is exact to rounding. Oracles: the reviewer's 200 orientations (seeded),
   cap-on over a sphere, a box and another cylinder's cap, edge-on (rim against a plane-like box face, closed
   form), rim to rim of two tilted cylinders against a brute-force minimum over sampled rim points (never above
   it, within the sampling error below). The row names "the cylinder within its tolerance below" and gives none:
   state it (the test uses 1e-10 m: derive what the cylinder's error really is after the fix and put that).
2. Major, termination (`clearance.py:342-350`). The lower bound is sound, but the absolute 1e-10 m stop cannot be
   met near contact: 1 m boxes 1e-7 m apart and 10 m boxes 1e-5 m apart end in "did not converge". Rule: stop
   when abs(v) - bound <= 1e-10 m + 1e-12 times the pair's size (the larger shape's circumscribed radius: state
   it); when the iteration cap is reached or the simplex stops changing, return the lower bound (still never
   high) with the remaining gap in the detail (`distance_bound_gap`), and make it an error only when that gap
   exceeds 1e-6 of the pair's size. Oracles: the two failing cases return the gap within the stated tolerance;
   a sweep of two boxes from 1 m apart down to 1e-12 m and through contact (value monotone, never above the
   closed form, `overlap` set exactly when the closed form is zero or negative, to the stated tolerance).
3. Major (small), not-judged pairs are silent (`clearance.py:480`). Every pair the rule does not judge for a
   stated reason leaves a line in the run's report and the `validate` output: one line per ignored pair
   (`clearance: <a>/<b> not judged: ignored by the design`), one per excluded contact pair (item 4), and one
   summary line with the count of pairs joined directly by a joint. No row is flagged by them. Use the report
   path the other rules' notes take (read how the tip-over rule's note reaches the report).
4. Contact exclusions. The reviewer found the field: `build.physics.contacts.exclusions`, one field through
   `rule_inputs` (`plugin.py:76`). Read it: an excluded pair is an intended contact and is not judged (with its
   not-judged line), unless `include_jointed`-style opt-in is wanted: add no new parameter, state the rule in
   the row, and remove the "not read yet" sentence. A test with a design that declares an exclusion.
5. World shapes (the fixed environment, the gantry's floor) are not judged and the row does not say so: say so in
   the row as a stated limit (body against world clearance is an open item for the owner), and add the
   not-judged summary line (`world shapes not judged: <count>`).
6. A flag that comes from the between-samples bound alone: when the sampled distance is at or above
   `min_clearance` and the bounded value is below it, the row's note says so and names the parameter to raise
   (`samples_per_rotary_joint`), so a coarse grid reads as "sample finer", not as an interference (the
   reviewer's case: true 0.2500 m reads 0.1125 m at 9 samples and -0.0940 m at 4). The flag stays (never read
   high); only the note is added. Add the reviewer's three-joint case as a test at 9 and 33 samples (never above
   0.2500 m, within the bound).
7. Minor (T4): the 1e-9 m at `test_clearance_rule.py:155` and the whole-turn oracle (`:306`) are not in the row:
   put both there with where they come from.

## Commands

Filtered: `uv run pytest tests/unit -k "rules or clearance or int_stubs" -q -n 4`. At the end: the schema
staleness tests (`uv run pytest tests/invariant -q -n 4 -m "not long_run" -k "schema"`), `uv run mechsim validate
designs/gantry/design.yaml test_cases/gantry/G3.yaml` (the seven hook lines and the summary lines appear; no row
flagged), `uv run ruff check .`, `uv run ruff format --check .`, `uv run mypy`, `python3 tools/check_imports.py`,
`python3 tools/traceability.py`. No full suite (W-09).

## Report

Under 200 words: each finding with what changed and the measured number after the fix (the 200 orientations'
worst error; the near-contact gaps; the rule's time on the gantry).

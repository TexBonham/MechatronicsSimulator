# M4-B1b: bearing life fix round (handoff: the first run ended at 162 calls)

Agent: module-writer (Opus), fresh, in the existing worktree `../MechatronicsSimulator-06-b1` on `wip/06-b1`
(tip 6d99f8e, "M4-B1: bearing life check, bearing and fastener grade data"). Read first: `git show --stat HEAD`
in the worktree, the brief `docs/briefs/round-06/m4-b1.md` (in the main checkout at
`/home/user/MechatronicsSimulator`, read-only; this file is there too), `mechsim/integrity/checks/bearing.py`
whole, the bearing parts of `mechsim/integrity/inputs.py` and `plugin.py`, `mechsim/library/catalog/bearing.yaml`,
`tests/reference/test_integrity_bearing.py`, `tests/unit/test_integrity_bearing.py`, the INT-013 row and the
"Bearing life" check rule row (`docs/spec/int.md`). Same ownership as B1, plus the ruff `select` or `ignore` list
in `pyproject.toml` (item 9 only). Call cap 80. One commit "M4-B1 fix round: review findings", no trailer, no
push. Network access is open for the sources item 5 needs; cite what you fetch, never a remembered number.

The stage review accepted B1 with fixes; the invariant audit found one minor. Every closed form, every catalog
number against its source, and the gantry's reported results reproduced. What to fix:

1. MAJOR, the sharing rule (`bearing.py:70-76`). The reaction's moment is moved to the bearings' centroid before
   the joint's free components are removed, so drive force loads the bearings whenever the centroid is off the
   joint axis. Remove the free components (a prismatic joint's force along its axis; a revolute joint's moment
   about its axis) at the joint origin first, then transfer the remaining wrench to the centroid and share it.
   Oracles from the review, each a test: a prismatic joint along x with bearings at y = 0.2 m and a purely axial
   100 N reaction gives zero load on every bearing (the code gave plus and minus 200 N); a revolute joint with
   bearings at x = 0.1 and 0.3 m and F_y = 10 N at the origin gives 15 N and -5 N by statics (the code gave 5 and
   5): derive both in the comment block. Recorded reactions do carry drive force (the lift axis shows 101 N along
   its axis), so state in the row that free components are removed.
2. MAJOR (T4), the end-to-end tolerance. INT-013's cell says revolutions to 1e-9 and
   `tests/reference/test_integrity_bearing.py:278` asserts 3e-3 (measured 1.0e-3). Find the cause of the 1.0e-3
   (how travel is accumulated from the recorded coordinate, the first or last sample, a transient at the start)
   and either remove it or derive the bound from it; the row and the test then state the same derived number.
   Never a fitted bound.
3. MAJOR, the gantry's lives are not conservative. With the V-slot wheel bearing's Y factor a placeholder 0
   (`bearing.yaml:85`), the x axis drops an axial share of 85 N peak (43 N mean) per bearing against 18 N radial,
   and the reviewer estimates the life falls a hundredfold or more with catalogue factors. Implement the ISO 281
   dynamic equivalent load for a radial ball bearing as data: P = X F_r + Y F_a with X and Y taken from the
   part's factor table by the ratio F_a / F_r against e (for deep groove ball bearings the catalogue table is
   indexed by f_0 F_a / C_0; X = 1, Y = 0 at or below e). Source the table for the shipped radial ball parts from
   a manufacturer catalogue you fetch (Schaeffler or SKF general catalogue, deep groove ball bearings) with its
   URL, as catalog data with units and interpolation stated in the row. A part without a table keeps X = 1 and
   Y from its scalar field, and when that Y is 0 or absent while the bearing carries an axial share, the row
   carries the peak axial share, the flag `axial_load_not_counted` and a note that the life is not conservative.
   Oracles: at F_a = 0 the result is unchanged; at F_a / F_r below e, P = F_r; above e, P = X F_r + Y F_a with the
   table's own numbers at one tabulated point (exact) and one interpolated point (hand-computed). Re-run G15 and
   report the three axes' new lives and static factors; record the change and the wheel's axial loading in
   `docs/gantry-team-inputs.md`.
4. Minor: a bearing's axis defaults to the joint axis (`inputs.py:587`), which is wrong for a wheel on a
   prismatic joint (zero axial share by construction). The axis defaults to the joint axis on a revolute joint
   only; on a prismatic joint a rolling bearing must declare its axis (an error naming it otherwise); update the
   gantry's declarations with the wheels' real axis from the layout you shipped.
5. Minor: a distance-rated part on a revolute joint multiplies revolutions by metres with no error
   (`bearing.py:109,131`): refuse it by name. The default minimum static safety factor is 1 for ball parts and
   the source's value for roller parts (the review reads 1.5 in the source's row: verify and cite).
6. Minor (audit): `_static` returns a NaN row with no flag or note when a bearing has no loads
   (`bearing.py` about line 207): give it the note the life row gives, or raise `IntegrityError`, whichever
   matches how the life row treats the same state.
7. Minor: the end-to-end reference test uses one bearing at the origin with identity orientation and no moment,
   so frame rotation, the moment reference and sharing never cross the real stack. Add one run with two offset
   bearings on a joint whose frame is rotated against the world and a load that makes a moment, asserted against
   statics.
8. Minor: `designs/gantry/design.yaml` cites a "Bearings" section of `docs/gantry-team-inputs.md` that does not
   exist: add the section (it now also holds item 3's record) or fix the citation.
9. Style: the project forbids ternaries, and ruff's SIM108 asks for them. Add SIM108 to the ruff `ignore` list
   in `pyproject.toml` with a one-line reason, and keep the readable form you have.

Commands. Filtered: `uv run pytest tests/reference -k bearing -q`, `uv run pytest tests/unit -k "bearing or
fastener or integrity or catalog or design_schema" -q`, the schema staleness tests, one G15 run for item 3
(`uv run mechsim run test_cases/gantry/G15.yaml --design designs/gantry/design.yaml --out
/home/user/scratch-06-b1b/runs`). At the end: `uv run ruff check .`, `uv run ruff format --check .`,
`uv run mypy`, `python3 tools/check_imports.py`, `python3 tools/traceability.py`. No full suite here (W-09).

Report: the agent file's template, under 250 words, plus: the cause found in item 2; the factor table's source;
the gantry's lives and static factors before and after.

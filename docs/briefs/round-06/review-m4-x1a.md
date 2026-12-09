# Review: M4-X1a (the gantry on the milestone 4 physics, part one)

Reviewer: Fable (general-purpose), read-only. Review from the brief, the spec and the diff, never the writer's
summary. Commit 9ca752c on `wip/06-x1` in `/home/user/MechatronicsSimulator-06-x1` (`git show --stat HEAD`; base
561432e). The brief: `docs/briefs/round-06/m4-x1a.md`. The writer's before, after and no-drag runs and its
extraction script are in `/home/user/scratch-06-x1/` (read-only; a suite run may still be writing there). Rows:
ACC-026, ACC-037, ACC-038, TST-044, TST-048, ENG-053, ENG-054, BLD-036, BLD-042 as edited; round 6 rulings 26,
28, 37, 41 and round 5 rulings 62, 64, 81, 82 in `/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 35.
Change nothing; your scratch under `/home/user/scratch-06-x1-review/`. The worktree's environment is synced: a
gantry run takes 20 s to 2 minutes (G12 about 5 minutes); run at most four, one at a time.

This is the commit that changes the reference design's data and every gantry case, so the question throughout
is: did anything get easier to pass for a reason other than better physics? Check, with file:line and severity
(blocker, major, minor):
1. Static start on every case and the new evaluation starts (G1 0 to 2 ms; most cases 10 ms; G5 and G7/G9 20 ms;
   G6, G12, G15 40 ms; G16 70 ms). Each must be derived from the measured settling of the first-tick transient
   (the writer: about 6 ms with no payload, 13 to 20 ms at 1 to 2 kg, 34 to 38 ms at the rated and design loads,
   62 ms for G16's NEMA 17 member) and at least 2 h: read each case's comment and check the derivation against
   one run of your own (G6 or G15: the transient's end against the chosen start). Is a criterion now evaluated
   over samples it used to skip, and does any pass or fail depend on that (more samples can only make a peak
   criterion harder; check whether any criterion is a mean or a final value that could move the other way)?
2. G15's new failure: `settled_deflection_rail_y` 5.2272e-5 to 5.0864e-5 m against a target of 5.2288e-5 within 2
   percent, attributed to the 3 cm hang-point move (the carried load now sits 3 cm along rail_y from the trolley's
   joint while the closed-form target assumes it at the joint). Re-derive the target for the new geometry (the
   carried load's position on the simply supported span: the deflection under the load at its new position, from
   the row's formula) and say whether the measured 5.0864e-5 m matches it within the 2 percent: if it does, the
   failure is a stale target, not a physics change, and X1b should re-derive it (the writer left it, correctly);
   if not, find what else moved. Also the safety factor 24.0 to 21.6 on rail_y: consistent with the load's new
   lever?
3. The clearance (part 3): G7's worst swing at home after the re-home 0.0327 rad, the box's lower edge 0.42 m below
   the hook, 13.7 mm (13.75 measured), a margin of 2 rounded up to a 3 cm move of the hang point in +y. Check the
   derivation and that no frame-payload contact remains in any case's archive (the writer: none). Is moving the
   hang point (the lift's placement) a smaller change than moving home, as the writer argues (home moves every
   case's coordinates and shrinks the workspace)? It is placeholder geometry and the gantry team's choice: is
   it recorded as such in `docs/gantry-team-inputs.md` together with G15's target consequence?
4. Air (part 2): 1.204 kg/m^3 with its source "read this session" (which?), against the design's 25 degree C
   ambient placeholder (1.184 kg/m^3): logged for the gantry team; the drag data on the payload and rope labelled
   as placeholders; G12's swing changes in the fourth digit, settle unchanged and failing (ACC-026 still a strict
   expected failure with the measured values); other cases at most 1.2e-3 relative. Plausible against kappa?
5. ACC-038: the test compares the stepper model's pull-out torque with the catalog curve, which is also the
   model's own pull-out threshold: is the comparison circular (the writer says an independent check needs the
   electrical tier)? If it is, what does the test actually verify (that the model implements the curve it is
   given, at the rate points tested), and should the row say that rather than "matches its published curve"? The
   900 rpm point as a strict expected failure (the curve gives no torque above 900 rpm and the rotor overshoots
   past it): a defect in the model's handling of the curve's end, a fixture choice, or correct behaviour? The
   tolerance 0.01 N m proposed in the row: derived from what?
6. The reference designs (part 4, ruling 62): release designs with every value fixed; perturbed copies in the
   tests' temporary folders; S1's perturbed run now fails on settle time through an added damper: an added
   damper in a test's copy is fine; in a shipped design it would be a physics change: which is it?
7. The ten test files edited outside the brief's list (nine unit tests and the facade conformance test): for each,
   what changed; any tolerance widened, assertion removed or expected value replaced by the new output without a
   derivation is a blocker. A changed evaluation start or a moved hang point legitimately changes some expected
   values: each such change must cite its cause.
8. Invariants 2 and 3 (designs and cases validate; units; the gantry only under `designs/`, `test_cases/`); T4 and
   R-18 for the ACC rows; the baseline untouched (X1b's).

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do, and a
list of what X1b must do beyond the regeneration. Under 450 words.

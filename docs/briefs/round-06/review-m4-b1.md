# Review: M4-B1 (bearing life check, bearing and fastener grade data)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The commit under review is the tip of `wip/06-b1` in `/home/user/MechatronicsSimulator-06-b1` (`git show HEAD`).
The brief: `docs/briefs/round-06/m4-b1.md`. Spec rows: INT-013 and the check rules section (`docs/spec/int.md`),
the new LIB and DES rows the writer added (LIB-038, LIB-039, DES-054: read them), ADR 0009, ruling M4-5 in
`docs/queue.md`. Network access is open: fetch the cited datasheets. Call cap 25. Change nothing.

Check, with file:line and severity (blocker, major, minor):
1. The physics of `mechsim/integrity/checks/bearing.py`, re-derived: ISO 281 basic rating life L10 = (C / P)^p
   million revolutions, p = 3 ball and 10 / 3 roller; the motion-weighted equivalent load
   (sum(P^p dN) / sum(dN))^(1/p); the distance form for a recirculating guide ((C / P)^3 x 50 km for a 50 km
   rating basis: is the basis read from the part, and is a 100 km basis handled); the static safety factor
   C0 / max(P); the rigid-plate sharing rule for several bearings on one joint (force share plus the moment's
   share by the layout's second moments: derive it for a general planar layout and compare with the code,
   including bearings not symmetric about the centroid and a moment about the joint's free axis); which reaction
   components count as radial and axial and whether a prismatic joint's free-direction force is excluded; the
   design-load factor (INT-019) applied once; revolutions for a rolling wheel on a rail, travel / (pi d).
2. The oracles: each asserted number against its closed form (8 and 2^(10/3) = 10.0794 million revolutions at
   P = C / 2; P_eq = (9 / 2)^(1/3) P_1 = 1.650964 P_1; the four-bearing plate), and whether the end-to-end test
   is a test of the stack or of the formula alone.
3. Data (M4-5: sourced, datasheet-backed, flagged replaceable): fetch each cited source and compare every number
   in `mechsim/library/catalog/bearing.yaml` and `fastener_grade.yaml` with it: the V-slot wheel bearing
   (C 1472.36 N, C0 542.68 N, ooznest.co.uk/wheel-bearing), Schaeffler 625-2Z (C 1735 N, C0 671 N), HIWIN MGN12H
   (C 3720 N, C0 5880 N, 50 km basis), the ISO 898-1 proof and ultimate loads. A number that is not in its source
   is a major. Is anything marked sourced that is a placeholder, and are the placeholders (wheel rolling diameter
   21.75 mm, wheel layout) flagged in `docs/gantry-team-inputs.md`?
4. The gantry: bearings declared on the three prismatic joints; adding the check must only add rows (the writer
   reports every G15 baseline value unchanged: say how that is asserted). Are the reported lives plausible
   (x 1.87e12, y 7.12e12, lift 8.5e17 revolutions; static factors 29.9, 39.8, 1109) given loads of tens of
   newtons on bearings rated near 1.5 kN: check one by hand.
5. Errors (invariant 7): no recorded reaction, no C or C0, no rolling diameter, non-finite load, a bearing that
   never moves (life not evaluated with a note, never infinity or zero).
6. Invariant 2 (nothing gantry-specific in `mechsim/`), invariant 3 (units explicit, schemas regenerated, every
   YAML validates), R-18 (rows state what the code does; INT-013's tolerance cell carries the oracles, proposed),
   the new IDs follow their modules' sequences, and the deleted `tests/reference/test_int_stubs.py` held nothing
   but the converted stub. The writer avoided a ternary with a dict lookup where ruff's SIM108 asked for one: say
   whether the result is readable or whether a per-line ignore with a reason is better (the project forbids
   ternaries).

Report: verdict (accept, accept with fixes, reject), findings in the order above, under 400 words.

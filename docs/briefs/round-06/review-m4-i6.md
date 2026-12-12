# Review: M4-I6 (tier 2 buckling collapse and fastener break; INT-029, INT-030)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The work is the two commits on `wip/06-i6` in `/home/user/MechatronicsSimulator-06-i6` (f37a63f and 9379360:
`git diff wip/06-land1...wip/06-i6`, three dots; if the merge base makes that noisy use `git show` on each). The
brief: `docs/briefs/round-06/m4-i6.md`, with a follow-up that extended ownership to the driver's wiring call, the
post-run stiffness events and an ADR 0010 amendment. Spec rows: INT-023 to INT-031 and the check rule rows "Tier 1
party" to the two new tier 2 rows (`docs/spec/int.md`), ENG-032, ENG-033, ENG-035, ENG-042 (`eng.md`), PHY-008
(`phy.md`); ADR 0010 with its amendments; round 5 rulings 23, 26, 33, 34, 35, 53, 54, 72, 75 in `docs/queue.md`.
Probes go in `/home/user/scratch-06-ri6/`. Call cap 28. Change nothing in the repository.

Check, with file:line and severity (blocker, major, minor):
1. Buckling collapse: the trigger (axial compression strictly over P_cr = pi^2 E I / (K L)^2 with the party's own
   effective length factor; the physical limit, not the tier 1 flag at the minimum safety factor), at or after
   the evaluation start, once per member, never for a flagged member, never in tension; the request (every node
   spring of the member, k to r k, under one sequence number); the oracles: the exact crossing tick from the ramp
   (re-derive the tick), the 1 / r lateral deflection to 1e-9, bit-identity without the entry. Which axial force
   is compared: the member's recorded end load in the member frame, sign convention right? For a lumped chain of
   N = 8 the chain's own critical load is 0.9872 of Euler's (ENG-042): the party uses Euler's, so the chain has
   already begun to buckle laterally before the collapse fires: is that stated?
2. Fastener break: how a breakable fastening is built (`mechsim/builder/breakable.py`, the driver's call): the
   held body as a free body under world at its pose, welded to its parent by the existing payload weld,
   critically damped at 1000 Hz, fixed joints only, only for fastenings listed under the tier 2 entry. Is the
   weld's stiffness rule (k = m w^2 from the held body's mass) sound for a heavy assembly hanging off the body
   (the subtree's mass, not the body's), and is 1000 Hz resolved at a 1 ms step (x = omega h = 6.3: the scheme
   damps it, fine, but what static deflection and what dynamic error does it add, and does the approximation
   line state them truthfully)? A body welded to a moving parent: does the free body under world follow it
   correctly (the weld is to the parent body, not the world)? The breaking load from an explicit value or from
   grade, size and count out of the catalog table (ultimate load times count): correct, units, errors. The
   trigger (strictly over, at or after the evaluation start, once), the release, and the end-to-end run: the
   writer reports the mount breaking "at the evaluation start (request 100 ms, event 101 ms)": is that the
   oracle the brief asked for (a ramp crossing strictly between two ticks) or a break forced at the window's
   first tick, and is the tick derived?
3. The post-run checks after a collapse: per-member, per-spring stiffness in effect from the event's row
   (`mechsim/integrity/inputs.py`, `beam.py`, the new `MemberInputs.spring_stiffness` in `plugin.py`, which was
   outside the extended ownership: is the addition additive and right, cut correctly by `windowed` and `until`);
   the oracle r k theta, which the writer could only assert against the formula, not the party's own value.
4. Bit-identity for every run without the two entries (the writer compared G3 and P1 archives: sanity-check by
   reading what the driver now does when the entry is absent). The INT-030 "not built breakable" error path.
5. ADR 0010's dated amendment: accurate, complete, and flagged for the owner; INT-029 and INT-030 rows and the
   two check rule rows state the rules and their oracles (T4); ENG and PHY rows still true as worded.
6. Invariants 2, 4, 5 (does `core/integrity` include an adapter or engine header), 7; C++ rules; no test
   weakened. `Tier1Setup.yield_offset` now means "requests on": a renamed meaning under an old name is a trap:
   say what to do.

Report: verdict (accept, accept with fixes, reject), findings in the order above, then two lines for the owner
on what the ADR amendment changes. Under 450 words.

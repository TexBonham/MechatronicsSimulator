# M9-E2, fix round

On `wip/12-e2` from 876df18. From the invariant audit (items 1 to 3) and the stage review (`/home/user/coord-tools/review-m9-e2.md`, the rest).

1. **ENG-030, "Member end-load convention"** (`eng.md:508`) still says "from the step's start state, but for a rope's force": the forces of ropes, contacts, welds and the air are the ones the step applied (audit 1).
2. **The tolerance cells** of ENG-013, 020, 035 and 053 give 1e-9 and its scale without a reason (audit 3): say what the bound is for (the round-off of the balance's sum at the largest term, with its count of terms, or a margin named as such).
3. **INV-022 and the brief's digests** (audit 4): the brief expected G1's digest to move and it did not, since G1 carries nothing: the commit's message or `core/engine/CLAUDE.md` says so.

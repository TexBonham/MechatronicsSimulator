# M8-E1, fix round

On `wip/11-e1` from ebfb417. From the invariant audit (items 1 to 3) and the stage review (`/home/user/coord-tools/review-m8-e1.md`, the rest). No invariant is broken; items 1 to 3 are text.

1. ENG-047's new sentence is wider than the code: the held step of a static start and the second-order tier record the rope's force at the start. "A backward Euler step's recorded
   joint reactions carry ...; a caught one, with no drag, contact or weld on it, reads m (a - g)".
2. "from the step's start state" still stands for the member end loads in `docs/spec/eng.md:508` (ENG-030), `multibody_provider.hpp:95` and `member_loads.hpp:210`, though they are
   made of the corrected reactions: a rope's force as the step applied it, the poses the start's.
3. Two bounds of `core/engine/tests/test_rope_reaction.cpp` are in no spec row: 1e-9 of the carriage's own weight in the carried-member case, and 1e-9 of the load's weight in
   the tier case. State both in the tolerance cell they belong to.

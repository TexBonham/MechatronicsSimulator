# M8-U1 fix round

Review (Fable, `/home/user/coord-tools/review-m8-u1.md`, 218K, 35 calls): accept with fixes, no silent wrong result found. Audit
(Sonnet, 96K): invariants held. Items 1, 2 and 4 checked by the coordinator.

Branch `wip/11-u1` from e7279dd, worktree `/home/user/MechatronicsSimulator-09-h1`; its extension is rebuilt on the current engine
(your five backlash failures were its old build: 26 passed there now). Call cap 45. No push, no trailer line.

1. **`validate` agrees with `load_registry` on a folder** (`check_catalog_file`, `mechsim/library/registry.py`; audit 2, review M2).
   - Two files that each state a part `my_nema17`, or each a type `wire`: both validate, the folder does not load.
   - A sibling that cannot be read is passed over in silence, and a part of a type it states is then refused with "neither this
     file nor another of the catalog states". Name the sibling and its error.
   - Tests: each case for both files, and that a folder whose every file validates loads.
2. **The guard finds the table form the code uses** (`tests/invariant/test_known_by_built_in.py`, `strings`; M1). `RAIL_INPUTS` is a dict
   comprehension, for which `strings` returns nothing, so `RAIL_INPUTS[instance.type]`, the line this brief took out, would pass
   again. Resolve comprehensions (their iterables' strings; `BUILT_INS` is keyed by built-in names, which are also type names),
   tables and tuples local to a function, a loop variable over a named table, methods on a named table (`keys`, `count`, `index`,
   `pop`, `get`), and flag a call given both a `.type` and a type-name constant. One row of the finder's parametrized test each,
   and one that puts the old line back in the real module's text and sees it caught. `startswith`, set intersection and `getattr`
   may stay unfound: say so in the test's docstring.
3. **No bare `KeyError`** (`registry.py:332`, `:345`; audit 3, M3): a duplicate against a `Registry` built without `files`, also through
   `validate_file` with such a registry. Say the name and that its file is not known; a test through each path.
4. **`sig.md` line 97** (audit 1): state the derived rule in place of `UNEVALUATED_TIERS`: a tier above the first none of whose
   parameters the type's built-in reads. It holds for a user's type on a built-in. Marked proposed.
5. **One loader of `integrity.yaml`** (L7): a `registry` argument on `load_config` and `parse_config` in `mechsim/integrity/config.py`
   (yours for this), and `tier1.run_config` gone or one line. The facade's call is joined at the landing: V1 has that file.
6. **What still reads the shipped catalog** (M4): the open-parameter row of lib.md names them all: `validate` of a case, design and
   `integrity.yaml`, the viewer's geometry, the facade's design checks, FEA import, STEP import, the command line. Text only.
7. **Small:** drop `rating`'s unused `grades` (L6). In LIB-008's row, that a built-in's output pins are refused when wired and not at
   load (L2), and that a parameter the C++ starts reading and `BUILT_INS` lacks is noticed by no test (L3).

Not in this round: `types` left out of a parts-only file (L1) and the wording for a copied shipped file (L5) go to the owner at the
gate.

While iterating: `uv run --no-sync pytest tests/invariant/test_known_by_built_in.py tests/unit/test_library_user_parts.py
tests/unit/test_library_user_types.py tests/unit/test_catalog_registry.py -n 2 -q`. At the end, once: `uv run --no-sync pytest -n 2 -m
"not long_run"`; every test shall pass. Then `python3 tools/traceability.py --write`, ruff, `ruff format`, mypy,
`tools/check_imports.py`.

Report per item: what changed, the test that shows it, and what the deliberate break did; commits; anything left.

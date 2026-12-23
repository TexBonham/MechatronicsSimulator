# M8-U1 fix round

DRAFT until the Fable review (`review-m8-u1.md`) is in: its findings are added here and the whole is sent once.

Branch `wip/11-u1` from e7279dd. Its extension is rebuilt on the current engine.

## From the audit (Sonnet, 96K), reproduced by the coordinator

1. `docs/spec/sig.md` line 97 (SIG-031, "Tiers accepted, not evaluated") names the table `UNEVALUATED_TIERS`, which is gone. State the
   derived rule: a tier above the first none of whose parameters the type's built-in reads (`BUILT_INS`, `unevaluated_tiers`); it
   holds for a user's type on a built-in as well. Marked proposed.
2. `validate` of a catalog file against its folder (`check_catalog_file`, `mechsim/library/registry.py`) shall agree with
   `load_registry` on that folder:
   - two files that each state a part `my_nema17`: both validate, the folder does not load (`duplicate catalog part`). The same
     for a type stated twice;
   - a sibling that cannot be read is passed over in silence, and a part of a type it states is then refused with "neither this
     file nor another of the catalog states". Name the sibling and its error.
   Tests: each case both ways round, and one that a folder where every file validates loads.
3. `Registry.joined`: a duplicate against a registry built without `files` raises a bare `KeyError`; say the name instead.

## From the review

To be added.

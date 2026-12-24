# M8-U2 fix round (draft: the stage review's findings are added when it reports)

On resume, same worktree and branch. From the audit (Sonnet, at a52e72f):

1. `_built_on` (`mechsim/library/registry.py:241`): a type with `transmission` is checked by its form alone, so one that also names a
   signal-layer built-in in `plugin.cpp` loads (tried by the coordinator: a gearbox on `step_dir_driver` and one on `brake`; both were
   refused before this brief), and `validate` then asks for that built-in's pins. Check both; the case goes into
   `test_library_declarations.py`.
2. Stale: `docs/spec/lib.md:91` ("Joint a brake acts on ... not in the catalog type"); BLD-045 (`bld.md:77`: a type that declares the form
   `gear_pair`, not a `gear_pair` instance); the contracts `mechsim/library/CLAUDE.md:14`, `design/CLAUDE.md:25`, `builder/CLAUDE.md:34` and `67`. Only the
   rows this brief changed; section line numbers are set at the landing.

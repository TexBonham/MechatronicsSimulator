# M9-V3, fix round (collected; the review's findings to come)

Left by D1 in V3's files, to be done on a branch that holds both (D1's head merged into `wip/12-v3`):

1. `mechsim/facade/service.py`: `DiffEntry`, `_diff_entries` and `_diff_text` carry and print `Change.files`, so that `mechsim suite` says which file beside the design changed, as `--report` does.
2. **Condition of D1's landing** (audit of D1, major): a run ended because a file changed or was saved again (`runner.FILE_CHANGED`; `runner.py:1101`, `:1110`) is written as `not_run` over a `pass` or `fail`, `_design_refusal` knowing nothing of it. Nothing is written and the reason is told; a test for both places, before the start and after the integrity results.

From the invariant audit (no invariant broken):

3. **The list of what no run reads** (`likely_mistakes.py:343`, by `reads()` in `library/registry.py:106`) can fall behind: a run that starts to read a value would make the warning untrue and no test would fail. A test that finds it out from the runs, not from the table: for every value the warning can name, a changed value gives the same run, and a value the table calls read gives another one (or say which cannot be shown so). DES-061 names the exemption for a type with a `plugin.python`.
4. `pressed > 0.5` (`likely_mistakes.py:310`): a named constant, its reason in DES-061's row (T4).
5. The guide lost two tested rows of its first table (`no C file`, `firmware.path ... is no folder`) for room: name in the report what else could go in their place; the coordinator decides.
6. `docs/human-test.md:12`: `validate` warns as well, and the gantry's command shows three warnings (yours for this round).

The section index of the root `CLAUDE.md` (`web/app.js` at 61, 135, 368, 399) is the coordinator's, at the landing.

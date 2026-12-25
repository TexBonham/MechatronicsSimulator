# M9-V3, fix round (collected; the review's findings to come)

Left by D1 in V3's files, to be done on a branch that holds both (D1's head merged into `wip/12-v3`):

1. `mechsim/facade/service.py`: `DiffEntry`, `_diff_entries` and `_diff_text` carry and print `Change.files`, so that `mechsim suite` says which file beside the design changed, as `--report` does.
2. **Condition of D1's landing** (audit of D1, major): a run ended because a file changed or was saved again (`runner.FILE_CHANGED`; `runner.py:1101`, `:1110`) is written as `not_run` over a `pass` or `fail`, `_design_refusal` knowing nothing of it. Nothing is written and the reason is told; a test for both places, before the start and after the integrity results.

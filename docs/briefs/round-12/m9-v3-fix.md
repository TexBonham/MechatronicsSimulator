# M9-V3, fix round (collected; the review's findings to come)

Left by D1 in V3's files, to be done on a branch that holds both (D1's head merged into `wip/12-v3`):

1. `mechsim/facade/service.py`: `DiffEntry`, `_diff_entries` and `_diff_text` carry and print `Change.files`, so that `mechsim suite` says which file beside the design changed, as `--report` does.
2. `_design_refusal` and `runner.FILE_CHANGED`: a case ended because a file changed while it ran never replaces a `pass` or `fail` of the baseline; V3's own rule may cover it already: a test.

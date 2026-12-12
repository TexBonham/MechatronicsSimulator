"""The emulated runs' mode check (brief M4-R3): CTL-015 compares a native and an emulated run and CTL-022 two emulated
runs, so a run whose archive records another controller mode than the one asked for must fail the helper, or both
would pass on a regression that ignored the mode."""

from __future__ import annotations

from pathlib import Path

import pytest

from mechsim.record import Recorder
from tests.acceptance.emulated_support import check_archive_mode
from tests.unit.test_record_support import BASE_RATE, finished, identity, synthetic_rows


def _archive(path: Path, mode: str) -> Path:
    recorder = Recorder(BASE_RATE)
    rows = synthetic_rows(3, 4)
    for row in rows:
        recorder.write_row(row)
    recorder.flush(path, identity(controller_mode=mode), finished(len(rows)))
    return path


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
@pytest.mark.parametrize("mode", ["native", "emulated"])
def test_the_archive_records_the_mode_the_run_asked_for(mode: str, tmp_path: Path) -> None:
    check_archive_mode(_archive(tmp_path / "run.h5", mode), mode)


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
@pytest.mark.parametrize(("recorded", "asked"), [("native", "emulated"), ("emulated", "native"), ("none", "emulated")])
def test_another_recorded_mode_fails_the_run(recorded: str, asked: str, tmp_path: Path) -> None:
    archive = _archive(tmp_path / "run.h5", recorded)
    with pytest.raises(AssertionError, match=f"records controller_mode '{recorded}', the run asked for '{asked}'"):
        check_archive_mode(archive, asked)

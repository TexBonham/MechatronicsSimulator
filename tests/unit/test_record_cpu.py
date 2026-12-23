"""The CPU features the C library's math uses, recorded with each run (REC-029, Decisions row 55)."""

from __future__ import annotations

import json
import os
import platform
import subprocess
import sys
from fractions import Fraction
from pathlib import Path

import h5py
import pytest

from mechsim.record.archive import RecordError, RunArchive, write_archive
from mechsim.record.cpu import FEATURES, at_level, cpu_math_features, level_line
from mechsim.record.export import export_json
from mechsim.record.stream import Recorder
from mechsim.testing.schema import ROOT
from tests.unit.test_record_support import finished, identity, synthetic_rows

X86_64 = platform.machine().lower() in ("x86_64", "amd64")
TUNABLES = "GLIBC_TUNABLES"
REQUIRE = "MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST"

# Turns the fused variants off for the process: glibc reads its tunables at start-up, the UCRT has a call.
CHILD = """
import json, os, platform, sys
from pathlib import Path
if platform.system() == "Windows":
    import ctypes
    ctypes.CDLL("ucrtbase")["_set_FMA3_enable"](0)
import pytest
from mechsim.record.archive import RunArchive
from mechsim.record.cpu import cpu_math_features
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT
result = run_case(ROOT / "test_cases" / "pendulum" / "P1_period.yaml", core_services(), None, Path(sys.argv[1]))
with RunArchive(result.archive) as archive:
    recorded = archive.identity.cpu_math_features
    notes = json.loads(archive.extra.get("notes", "[]"))
digest = [str(ROOT / "tests/invariant/test_default_tier_digest.py"), "-k", "is_stored and P1", "-n", "0", "-q",
          "-p", "no:cacheprovider"]
exits = {}
for require in ("0", "1"):
    os.environ["MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST"] = require
    exits[require] = int(pytest.main(digest))
print("\\n" + json.dumps({"here": cpu_math_features(), "recorded": recorded, "notes": notes, "digest": exits}))
"""


def archive_file(path: Path, features: tuple[str, ...] | None) -> Path:
    recorder = Recorder(Fraction(1000))
    for row in synthetic_rows(7, 5):
        recorder.write_row(row)
    write_archive(path, identity(cpu_math_features=features), finished(5), recorder.recording())
    return path


@pytest.mark.req("REC-029")
@pytest.mark.parametrize("features", [None, (), ("fma",), ("avx2", "fma"), FEATURES])
def test_rec_029_the_archive_and_its_export_carry_the_features(
    features: tuple[str, ...] | None, tmp_path: Path
) -> None:
    path = archive_file(tmp_path / "run.h5", features)
    with h5py.File(path, "r") as h5:
        assert ("cpu_math_features" in h5.attrs) is (features is not None)
    with RunArchive(path) as archive:
        assert archive.identity.cpu_math_features == features
        export_json(archive, tmp_path / "run.json", [])
    exported = json.loads((tmp_path / "run.json").read_text(encoding="utf-8"))["identity"]["cpu_math_features"]
    if features is None:
        assert exported is None
    else:
        assert tuple(exported) == features


@pytest.mark.req("REC-029")
def test_rec_029_an_unknown_feature_name_is_refused() -> None:
    with pytest.raises(RecordError, match="avx512"):
        identity(cpu_math_features=("avx2", "avx512"))


@pytest.mark.req("REC-029")
@pytest.mark.parametrize(
    ("features", "level", "words"),
    [
        (("avx2", "fma"), True, ()),
        (("avx2", "fma", "fma4"), True, ()),
        (("fma",), False, ("without both FMA and AVX2", "in use: fma")),
        (("avx2",), False, ("in use: avx2",)),
        (("fma4",), False, ("in use: fma4",)),
        ((), False, ("in use: none",)),
        (None, False, ("could not be read",)),
    ],
)
def test_rec_029_a_run_below_the_level_carries_a_note(
    features: tuple[str, ...] | None, level: bool, words: tuple[str, ...]
) -> None:
    assert at_level(features) is level
    line = level_line(features, "x86_64")
    assert level_line(features, "AMD64") == line
    assert level_line(features, "aarch64") is None
    if level:
        assert line is None
    else:
        assert line is not None
        for word in (*words, "warning", "last digits", "no stored digest"):
            assert word in line


@pytest.mark.req("REC-029")
@pytest.mark.skipif(not X86_64, reason="FMA and AVX2 are x86-64 features")
def test_rec_029_the_features_here_are_read() -> None:
    """A supported platform (INV-020: Linux with glibc, Windows) says which it uses; on Linux with no tunable set,
    glibc uses what the kernel lists for the CPU."""
    features = cpu_math_features()
    assert features is not None
    print(f"C library math features here: {features}")
    if platform.system() == "Linux" and TUNABLES not in os.environ:
        (flags, *_rest) = [
            line.split(":", 1)[1].split()
            for line in Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines()
            if line.startswith("flags")
        ]
        assert features == tuple(name for name in FEATURES if name in flags)


@pytest.mark.req("REC-029")
@pytest.mark.req("INV-022")
@pytest.mark.skipif(not X86_64, reason="FMA and AVX2 are x86-64 features")
def test_rec_029_a_run_without_the_fused_variants_says_so_and_is_not_compared(tmp_path: Path) -> None:
    """A run in a process whose C library is told not to use FMA (and AVX2 on Linux): the archive says so, the report
    carries the note, and the stored digest's test skips, or fails where a digest is required."""
    environment = {name: value for name, value in os.environ.items() if name not in (TUNABLES, REQUIRE)}
    environment[TUNABLES] = "glibc.cpu.hwcaps=-AVX2,-FMA,-FMA4"
    child = subprocess.run(
        [sys.executable, "-c", CHILD, str(tmp_path)],
        cwd=ROOT,
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert child.returncode == 0, child.stderr
    found = json.loads(child.stdout.strip().splitlines()[-1])
    assert "fma" not in found["here"]
    assert found["recorded"] == found["here"]
    assert [note for note in found["notes"] if "without both FMA and AVX2" in note] == found["notes"][-1:]
    assert len(found["notes"]) >= 1
    assert found["digest"] == {"0": int(pytest.ExitCode.OK), "1": int(pytest.ExitCode.TESTS_FAILED)}
    assert "1 skipped" in child.stdout

"""The default tier's stored bit identity (INV-022; invariant 6, ENG-055, ADR 0017 reference oracle 8).

G1 and P1 run end to end on the default tier (backward Euler) and the SHA-256 of their archives' numeric datasets is
compared with the value stored here for the platform and the compiler that built the extension (invariant 4 holds per
platform, build and x86-64 feature level, Decisions row 55: on a CPU without FMA and AVX2, REC-029, nothing is
compared). A change to the default tier's arithmetic moves a digest and fails the test.
A job with `MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1` (`python`, Linux-gcc, and `python-windows`, Windows-msvc) fails on a
configuration with no stored value; elsewhere a missing value skips, and the digest is printed and raised as a warning
so a CI log's warnings summary carries it. A test ties the variable on `python-windows` to the stored Windows-msvc
values (round 8 ruling 16). No job pins OpenBLAS's kernels: the build's chain solves left numpy's dispatched BLAS and
LAPACK (brief M6-D1, INV-023), superseding round 8 ruling 17.
"""

from __future__ import annotations

import hashlib
import os
import platform
import warnings
from pathlib import Path

import h5py
import numpy as np
import pytest

from mechsim import _core as core
from mechsim.record.cpu import at_level, cpu_math_features
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

REQUIRE = "MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST"
CORETYPE = "OPENBLAS_CORETYPE"
# The archive holds these two files as bytes, so their dataset is numeric by type and text by content (ruled out of the
# digest by the owner 2026-12-23, milestone 7 gate decision 8): a comment in a design file moves no arithmetic. So for
# the design's own files beside it, each under the third name (REC-030, brief M9-D1): no stored value moved with it,
# since G1's archive had none before it gained the gantry's `integrity.yaml`, and P1's has none.
FILE_TEXTS = ("inputs/design_file", "inputs/test_case_file")
FOLDER_TEXTS = "inputs/design_folder/"
CASES = {
    "G1": ROOT / "test_cases" / "gantry" / "G1.yaml",
    "P1": ROOT / "test_cases" / "pendulum" / "P1_period.yaml",
}
# Linux-gcc, the same on every CPU (INV-023). G1 moved once with brief M6-D1 (round 9): its build's chain solves (the
# lumped members' calibration and damping frequency, BLD-019, BLD-040) moved from scipy and numpy, whose OpenBLAS
# picks kernels by CPU at run time, into the core (core/structure/, Eigen at the baseline instruction set), and the
# first frequency became 1 / the largest eigenvalue of the inverted problem, which puts a calibrated member's first
# mode on its target to 2e-16 where LAPACK's Cholesky of the mass left 7e-13. Before it, round 8 ruling 17
# (superseded) pinned OPENBLAS_CORETYPE=Haswell; on one build G1 gave
#   SkylakeX     479efcc7874cefca9759e119e800aaf43e47fbc77de685918a4536707c9c87d5 (first recorded at 47a77a6),
#   Haswell, Zen 92730140026befe619b688e14decbc56be3fdacec6d95ebbe33f1d5625ef1a30 (stored until M6-D1),
#   Sandybridge  7c497d075243e1610a05467edb3f0d05a609d7e96913f9fc712070690dc7d610,
#   Prescott     72408f825bbb2550924e3f19bdde9d22d99106b2d469de080104434eaeaa9c0b;
# P1 has no member and never moved. Windows-msvc (round 8 ruling 16): the python-windows job gave G1
#   44a70510ba10e9877d879389e184ff5e1fb88e3444f68acecdadd62a35df4199 on 3cf0546 and on landings 3, 4 and 5
#   (P1 854b0047bf63810d56c8c5f87bda1794e03e62baa5c8752f433d61b20f17242c), then
#   6e8f891abc019941f6ff57433c3839e9eec103c05e29b4261b504558acf90c08 on landing 7 (035c6a4), whose re-run on the
# same commit gave 44a70510... again. Both predate the pin, so OpenBLAS's kernel choice, as on Linux, may explain them
# as well as the MSVC runtime's math functions. Stored once the job had printed the same values after M6-D1 on two CPU
# types: Intel64 family 6 model 207 and AMD64 family 25 model 17 (16c7adc). G1 equals the Linux-gcc value; P1 does not
# (two compilers and two math runtimes: a platform and build of its own, Decisions row 55). G1 moved a second time with
# brief M7-V5 (round 10), on both platforms alike, from
#   3443ae4636cae31fe65696274b0eff1b97288bc7392b71a9a058df390bb0f7f4:
# units written into the gantry's design file, whose bytes the archive holds; no other dataset changed.
# Every value moved with brief M8-S1 (round 11), which takes the two input files' texts out of the digest. The
# arithmetic is the same: the values before it (Linux-gcc G1 24a5e538...0cf7, P1 cc4562d1...44d5; Windows-msvc G1 the
# same, P1 854b0047...242c) held on the build the new ones were read from.
DIGESTS: dict[str, dict[str, str]] = {
    "Linux-gcc": {
        "G1": "497f12aac1aef5181565e54aa432fdeeddab721754bd6982a423e7326e80e780",
        "P1": "7be56dcd8b3024bc17721f47b83fa25764e18afe73ac4c4b49b7b5327c3538c5",
    },
    "Windows-msvc": {
        "G1": "497f12aac1aef5181565e54aa432fdeeddab721754bd6982a423e7326e80e780",
        "P1": "41bcb73dd4febb6f6771da03d3ff5c3f3a8e94005964d919def23f933db38050",
    },
}


def configuration() -> str:
    return f"{platform.system()}-{core.build_compiler}"


def dataset_names(archive: h5py.File) -> list[str]:
    names: list[str] = []

    def visit(name: str, item: object) -> None:
        if isinstance(item, h5py.Dataset):
            names.append(name)

    archive.visititems(visit)
    return sorted(names)


def numeric_digest(path: Path) -> str:
    """SHA-256 over every numeric dataset (integer, unsigned, float, boolean) in name order: its name, little-endian
    dtype and shape, then its bytes; text datasets (approximation lines, identities) are left out, and so are the
    design and case files' texts (`FILE_TEXTS`) and those of the design's own files (`FOLDER_TEXTS`)."""
    digest = hashlib.sha256()
    with h5py.File(path, "r") as archive:
        for name in dataset_names(archive):
            dataset = archive[name]
            if dataset.dtype.kind not in "fiub" or name in FILE_TEXTS or name.startswith(FOLDER_TEXTS):
                continue
            values = np.ascontiguousarray(dataset[()]).astype(dataset.dtype.newbyteorder("<"))
            digest.update(f"{name}|{values.dtype.str}|{values.shape}\n".encode())
            digest.update(values.tobytes())
    return digest.hexdigest()


@pytest.mark.req("INV-022")
@pytest.mark.parametrize("case", sorted(CASES))
def test_inv_022_default_tier_digest_is_stored(case: str, tmp_path: Path) -> None:
    features = cpu_math_features()
    if not at_level(features):
        message = (
            f"the stored digests hold where the C library's math functions use FMA and AVX2; here they use {features} "
            "(REC-029, Decisions row 55)"
        )
        if os.environ.get(REQUIRE) == "1":
            pytest.fail(message)
        pytest.skip(message)
    result = run_case(CASES[case], core_services(), None, tmp_path / case)
    assert result.archive is not None
    digest = numeric_digest(result.archive)
    key = configuration()
    print(f"default tier digest {key} {case}: {digest}")
    stored = DIGESTS.get(key, {}).get(case)
    if stored is None:
        message = (
            f"no stored default-tier digest for {key} {case}: record DIGESTS['{key}']['{case}'] = '{digest}' in "
            "tests/invariant/test_default_tier_digest.py from a build of the commit the change lands on"
        )
        warnings.warn(
            f"INV-022 default tier digest {key} {case}: {digest} on {platform.processor()}", UserWarning, stacklevel=1
        )
        if os.environ.get(REQUIRE) == "1":
            pytest.fail(message)
        pytest.skip(message)
    assert digest == stored


@pytest.mark.req("INV-022")
def test_inv_022_one_ulp_in_a_numeric_dataset_moves_the_digest(tmp_path: Path) -> None:
    """The digest sees a one-ulp change of one value in one numeric dataset, and not a change of a text dataset."""
    result = run_case(CASES["P1"], core_services(), None, tmp_path / "P1")
    assert result.archive is not None
    before = numeric_digest(result.archive)
    with h5py.File(result.archive, "r+") as archive:
        floats = [
            name
            for name in dataset_names(archive)
            if archive[name].dtype == np.float64 and archive[name].ndim >= 1 and archive[name].size > 1
        ]
        target = archive[max(floats, key=lambda name: (archive[name].size, name))]
        values = np.array(target[()])
        flat = values.reshape(-1)
        index = flat.size // 2
        flat[index] = np.nextafter(flat[index], np.inf)
        target[...] = values
        assert np.array(target[()]).reshape(-1)[index] == flat[index]
    assert numeric_digest(result.archive) != before


@pytest.mark.req("INV-022")
@pytest.mark.parametrize("name", FILE_TEXTS)
def test_inv_022_the_text_of_an_input_file_moves_no_digest(name: str, tmp_path: Path) -> None:
    result = run_case(CASES["P1"], core_services(), None, tmp_path / "P1")
    assert result.archive is not None
    before = numeric_digest(result.archive)
    with h5py.File(result.archive, "r+") as archive:
        text = archive[name][()].tobytes()
        assert len(text) > 0
        del archive[name]
        archive.create_dataset(name, data=np.frombuffer(text + b"# a comment\n", dtype=np.uint8))
    assert numeric_digest(result.archive) == before


@pytest.mark.req("INV-022", "REC-030")
def test_inv_022_a_file_of_the_designs_own_moves_no_digest(tmp_path: Path) -> None:
    """One that is there or not, whatever is in it: P1's design has none."""
    result = run_case(CASES["P1"], core_services(), None, tmp_path / "P1")
    assert result.archive is not None
    before = numeric_digest(result.archive)
    with h5py.File(result.archive, "r+") as archive:
        assert FOLDER_TEXTS.rstrip("/") not in archive
        archive.create_dataset(f"{FOLDER_TEXTS}parts/mine.yaml", data=np.frombuffer(b"parts: []\n", dtype=np.uint8))
        archive.create_dataset(f"{FOLDER_TEXTS}integrity.yaml", data=np.frombuffer(b"checks: []\n", dtype=np.uint8))
    assert numeric_digest(result.archive) == before
    with h5py.File(result.archive, "r+") as archive:
        archive.create_dataset("inputs/design_folders", data=np.zeros(1, dtype=np.uint8))
    assert numeric_digest(result.archive) != before


@pytest.mark.req("INV-022")
def test_inv_022_the_digest_is_required_where_stored_and_no_job_pins_openblas() -> None:
    """Round 8 ruling 16: the `python` job (Linux gcc) requires a stored digest; `python-windows` requires one exactly
    when a Windows-msvc value is stored. Round 8 ruling 17's OPENBLAS_CORETYPE pin is gone from both jobs (superseded
    by brief M6-D1: the recording no longer follows OpenBLAS's kernels, INV-023)."""
    from tests.invariant.test_inv_stubs import _workflow_jobs

    jobs = _workflow_jobs("python")
    linux = dict(jobs["python"]["env"])
    windows = dict(jobs["python-windows"].get("env") or {})
    assert linux.get(REQUIRE) == "1"
    assert (windows.get(REQUIRE) == "1") == ("Windows-msvc" in DIGESTS)
    if "Windows-msvc" not in DIGESTS:
        assert REQUIRE not in windows
    assert CORETYPE not in linux
    assert CORETYPE not in windows
    assert "Linux-gcc" in DIGESTS
    assert set(DIGESTS) <= {"Linux-gcc", "Windows-msvc"}

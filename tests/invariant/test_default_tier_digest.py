"""The default tier's stored bit identity (INV-022; invariant 6, ENG-055, ADR 0017 reference oracle 8).

G1 and P1 run end to end on the default tier (backward Euler) and the SHA-256 of their archives' numeric datasets is
compared with the value stored here for the platform and the compiler that built the extension (invariant 4 holds per
platform and build, Decisions row 55). A change to the default tier's arithmetic moves a digest and fails the test.
A job with `MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1` (the `python` job, Linux-gcc) fails on a configuration with no stored
value; elsewhere a missing value skips, and the digest is printed and raised as a warning so a CI log's warnings summary
carries it. Windows-msvc stores none and requires nothing (round 8 ruling 16): its G1 digest varies across Windows
runners on one commit, so the `python-windows` job prints it for information only.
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
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

REQUIRE = "MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST"
CORETYPE = "OPENBLAS_CORETYPE"
PINNED_CORE = "Haswell"
CASES = {
    "G1": ROOT / "test_cases" / "gantry" / "G1.yaml",
    "P1": ROOT / "test_cases" / "pendulum" / "P1_period.yaml",
}
# Linux-gcc under OpenBLAS's Haswell kernels (round 8 ruling 17): G1's build calibrates its lumped members with numpy,
# whose OpenBLAS picks kernels by CPU at run time, and G1's digest follows them (on one build: SkylakeX
# 479efcc7874cefca9759e119e800aaf43e47fbc77de685918a4536707c9c87d5, the value first recorded at 47a77a6; Haswell and Zen
# 92730140026befe619b688e14decbc56be3fdacec6d95ebbe33f1d5625ef1a30, a landing 8 runner's; Sandybridge and Prescott two
# others); P1 has no member and does not move. The CI jobs set OPENBLAS_CORETYPE=Haswell, and a job that requires the
# digest fails unless it does. Windows-msvc is not stored (round 8
# ruling 16): the python-windows job gave G1 44a70510ba10e9877d879389e184ff5e1fb88e3444f68acecdadd62a35df4199 (P1
# 854b0047bf63810d56c8c5f87bda1794e03e62baa5c8752f433d61b20f17242c) on 3cf0546 and on landings 3, 4 and 5, then
# 6e8f891abc019941f6ff57433c3839e9eec103c05e29b4261b504558acf90c08 on landing 7 (035c6a4), whose re-run on the same
# commit gave 44a70510... again: the recording varies across Windows runners (most likely the MSVC runtime's math
# functions dispatching on CPU features), so a stored value cannot pin it there.
DIGESTS: dict[str, dict[str, str]] = {
    "Linux-gcc": {
        "G1": "92730140026befe619b688e14decbc56be3fdacec6d95ebbe33f1d5625ef1a30",
        "P1": "cc4562d1764e49c1daef008d987ea707b80a3bc808117b5cca30dc4409bc44d5",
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
    dtype and shape, then its bytes; text datasets (approximation lines, identities) are left out."""
    digest = hashlib.sha256()
    with h5py.File(path, "r") as archive:
        for name in dataset_names(archive):
            dataset = archive[name]
            if dataset.dtype.kind not in "fiub":
                continue
            values = np.ascontiguousarray(dataset[()]).astype(dataset.dtype.newbyteorder("<"))
            digest.update(f"{name}|{values.dtype.str}|{values.shape}\n".encode())
            digest.update(values.tobytes())
    return digest.hexdigest()


@pytest.mark.req("INV-022")
@pytest.mark.parametrize("case", sorted(CASES))
def test_inv_022_default_tier_digest_is_stored(case: str, tmp_path: Path) -> None:
    if os.environ.get(REQUIRE) == "1" and os.environ.get(CORETYPE) != PINNED_CORE:
        pytest.fail(
            f"{REQUIRE}=1 needs {CORETYPE}={PINNED_CORE}: the stored digests are its kernels' (round 8 ruling 17)"
        )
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
        warnings.warn(f"INV-022 default tier digest {key} {case}: {digest}", UserWarning, stacklevel=1)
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
def test_inv_022_the_digest_is_required_on_linux_gcc_only() -> None:
    """Round 8 rulings 16 and 17: the `python` job (Linux gcc) requires a stored digest; `python-windows` requires
    none; both pin OpenBLAS's kernels."""
    from tests.invariant.test_inv_stubs import _workflow_jobs

    jobs = _workflow_jobs("python")
    assert dict(jobs["python"]["env"]).get(REQUIRE) == "1"
    assert REQUIRE not in dict(jobs["python-windows"].get("env") or {})
    assert dict(jobs["python"]["env"]).get(CORETYPE) == PINNED_CORE
    assert dict(jobs["python-windows"]["env"]).get(CORETYPE) == PINNED_CORE
    assert set(DIGESTS) == {"Linux-gcc"}

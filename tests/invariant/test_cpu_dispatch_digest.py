"""A run's recording does not follow the CPU features numpy and OpenBLAS dispatch on (INV-023; invariant 4, Decisions
row 55: identical on one platform and build, so identical on every machine of that platform and build).

G1 (the gantry, whose build calibrates and damps its lumped members, BLD-019, BLD-040) and P1 (no member) run end to
end in a fresh interpreter per setting, because OpenBLAS reads `OPENBLAS_CORETYPE` and numpy reads
`NPY_DISABLE_CPU_FEATURES` once, at import: with neither variable, under OpenBLAS's Haswell, Sandybridge and Prescott
kernels (and SkylakeX where the CPU has AVX-512: a forced kernel the CPU cannot run would fault), and with every
target numpy dispatches on turned off (the child reports each as off, so the setting cannot silently not apply). Each
case gives one numeric digest (INV-022's) under all of them. Measured on the code before brief M6-D1 (the chain's
solves on scipy and numpy): G1 gave four digests under the five kernels Haswell, SkylakeX, Zen, Sandybridge and
Prescott (Zen equal to Haswell), P1 one; numpy's own dispatched loops moved neither.
"""

from __future__ import annotations

import json
import os
import platform
import subprocess
import sys
from pathlib import Path

import pytest
from numpy._core._multiarray_umath import __cpu_dispatch__, __cpu_features__  # type: ignore[import-not-found]

from mechsim.testing.schema import ROOT

CORETYPE = "OPENBLAS_CORETYPE"
DISABLE = "NPY_DISABLE_CPU_FEATURES"
CASES = ("G1", "P1")
# The features each forced OpenBLAS kernel executes (its instruction set), read from numpy's CPU detection.
KERNELS = {
    "Prescott": ("SSE3",),
    "Sandybridge": ("AVX",),
    "Haswell": ("AVX2", "FMA3"),
    "SkylakeX": ("AVX512_SKX",),
}
CHILD = """
import json, sys
from pathlib import Path
from numpy._core._multiarray_umath import __cpu_dispatch__, __cpu_features__  # type: ignore[import-not-found]
from tests.invariant.test_default_tier_digest import CASES, numeric_digest
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
out = Path(sys.argv[1])
digests = {}
for case in sys.argv[2:]:
    result = run_case(CASES[case], core_services(), None, out / case)
    digests[case] = numeric_digest(result.archive)
print(json.dumps({"digests": digests, "dispatch": {name: bool(__cpu_features__[name]) for name in __cpu_dispatch__}}))
"""


def settings() -> dict[str, dict[str, str]]:
    chosen: dict[str, dict[str, str]] = {"neither": {}}
    for kernel, features in KERNELS.items():
        if all(__cpu_features__.get(feature, False) for feature in features):
            chosen[f"{CORETYPE}={kernel}"] = {CORETYPE: kernel}
    chosen[f"{DISABLE}=all dispatched"] = {DISABLE: " ".join(__cpu_dispatch__)}
    return chosen


def run_child(variables: dict[str, str], out: Path) -> dict[str, dict[str, object]]:
    env = {name: value for name, value in os.environ.items() if name not in (CORETYPE, DISABLE)}
    env.update(variables)
    completed = subprocess.run(
        [sys.executable, "-c", CHILD, str(out), *CASES],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr[-4000:]
    lines = [line for line in completed.stdout.splitlines() if line.startswith("{")]
    assert lines, completed.stdout[-4000:]
    parsed: dict[str, dict[str, object]] = json.loads(lines[-1])
    return parsed


@pytest.mark.req("INV-023")
@pytest.mark.skipif(
    platform.machine().lower() not in ("x86_64", "amd64"),
    reason="OPENBLAS_CORETYPE names x86-64 kernels; the shipped platforms are x86-64 (INV-020)",
)
def test_inv_023_one_digest_per_case_across_dispatched_cpu_features(tmp_path: Path) -> None:
    chosen = settings()
    kernels = [name for name in chosen if name.startswith(CORETYPE)]
    assert len(kernels) >= 3, f"a CPU with SSE3, AVX, AVX2 and FMA3 runs three forced kernels; this one: {kernels}"
    digests: dict[str, dict[str, str]] = {}
    for index, (name, variables) in enumerate(chosen.items()):
        result = run_child(variables, tmp_path / str(index))
        if DISABLE in variables:
            assert not any(dict(result["dispatch"]).values()), f"{name} left a target on: {result['dispatch']}"
        digests[name] = {case: str(value) for case, value in dict(result["digests"]).items()}
        print(f"INV-023 {name}: {digests[name]}")
    for case in CASES:
        seen = {name: digests[name][case] for name in digests}
        assert len(set(seen.values())) == 1, f"{case} digests differ across dispatched CPU features: {seen}"

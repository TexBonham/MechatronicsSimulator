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
from typing import Any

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
# The child's probe that a forced kernel applied: numpy's 3 x 3 products and 3-element dots on a fixed seeded set go to
# OpenBLAS, and its kernels round them differently (FMA or not, each kernel's summation order), so the forced kernels
# give at least two probe hashes; an ignored OPENBLAS_CORETYPE would give one.
PROBE = """
import hashlib
import numpy as np
def kernel_probe():
    generator = np.random.default_rng(23)
    digest = hashlib.sha256()
    for _ in range(20000):
        a = generator.standard_normal((3, 3))
        b = generator.standard_normal((3, 3))
        v = generator.standard_normal(3)
        digest.update((a @ b @ a.T).tobytes())
        digest.update((a @ v).tobytes())
        digest.update(np.float64(v @ v).tobytes())
    return digest.hexdigest()
"""
CHILD = (
    PROBE
    + """
import json, sys
from pathlib import Path
from numpy._core._multiarray_umath import __cpu_dispatch__, __cpu_features__
from tests.invariant.test_default_tier_digest import CASES, numeric_digest
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
out = Path(sys.argv[1])
digests = {}
for case in sys.argv[2:]:
    result = run_case(CASES[case], core_services(), None, out / case)
    digests[case] = numeric_digest(result.archive)
dispatch = {name: bool(__cpu_features__[name]) for name in __cpu_dispatch__}
print(json.dumps({"digests": digests, "dispatch": dispatch, "probe": kernel_probe()}))
"""
)
# The weld of a breakable fastening (INT-030, `builder.breakable.weld_gains`) on 2000 masses of a bolted block holding
# a rotated child: its 3 x 3 products and dots are elementwise, so every kernel gives one hash. Measured with numpy's
# `@` there (before brief M6-D1's fix round): Haswell and SkylakeX gave one hash, Sandybridge and Prescott another.
WELD = (
    PROBE
    + """
import hashlib, json, math
from mechsim.builder.breakable import breakable_fastenings, weld_gains
from mechsim.physics.neutral import PhysicsModel
from tests.unit.test_integrity_tier2 import bolted_model, with_child
data = with_child(bolted_model(), "load", "block", 7.0, (0.2, 0.1, -0.3))
norm = math.sqrt(0.9**2 + 0.1**2 + 0.3**2 + 0.2**2)
data["bodies"][-1]["joint"]["orientation"] = [0.9 / norm, 0.1 / norm, 0.3 / norm, 0.2 / norm]
broken, welds = breakable_fastenings(PhysicsModel.model_validate(data), ["block_bolts"])
digest = hashlib.sha256()
for index in range(2000):
    gains = weld_gains(broken, "block", welds, {"load": 7.0 + index / 997.0, "block": 2.0 + index / 1009.0})
    digest.update(json.dumps(gains, sort_keys=True).encode())
print(json.dumps({"weld": digest.hexdigest(), "probe": kernel_probe()}))
"""
)
X86 = pytest.mark.skipif(
    platform.machine().lower() not in ("x86_64", "amd64"),
    reason="OPENBLAS_CORETYPE names x86-64 kernels; the shipped platforms are x86-64 (INV-020)",
)


def settings() -> dict[str, dict[str, str]]:
    chosen: dict[str, dict[str, str]] = {"neither": {}}
    for kernel, features in KERNELS.items():
        if all(__cpu_features__.get(feature, False) for feature in features):
            chosen[f"{CORETYPE}={kernel}"] = {CORETYPE: kernel}
    chosen[f"{DISABLE}=all dispatched"] = {DISABLE: " ".join(__cpu_dispatch__)}
    return chosen


def forced_kernels() -> list[str]:
    """The forced settings of `settings()`; skips on a CPU without AVX2 and FMA3, which runs fewer than three."""
    kernels = [name for name in settings() if name.startswith(CORETYPE)]
    if len(kernels) < 3:
        pytest.skip(f"this CPU runs fewer than three forced OpenBLAS kernels ({kernels}); INV-023 needs AVX2 and FMA3")
    return kernels


def run_child(variables: dict[str, str], out: Path, code: str = CHILD) -> dict[str, Any]:
    env = {name: value for name, value in os.environ.items() if name not in (CORETYPE, DISABLE)}
    env.update(variables)
    arguments = [str(out), *CASES]
    if code != CHILD:
        arguments = []
    completed = subprocess.run(
        [sys.executable, "-c", code, *arguments],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr[-4000:]
    lines = [line for line in completed.stdout.splitlines() if line.startswith("{")]
    assert lines, completed.stdout[-4000:]
    parsed: dict[str, Any] = json.loads(lines[-1])
    return parsed


@pytest.mark.req("INV-023")
@X86
def test_inv_023_one_digest_per_case_across_dispatched_cpu_features(tmp_path: Path) -> None:
    kernels = forced_kernels()
    chosen = settings()
    digests: dict[str, dict[str, str]] = {}
    probes: dict[str, str] = {}
    for index, (name, variables) in enumerate(chosen.items()):
        result = run_child(variables, tmp_path / str(index))
        if DISABLE in variables:
            assert not any(dict(result["dispatch"]).values()), f"{name} left a target on: {result['dispatch']}"
        digests[name] = {case: str(value) for case, value in dict(result["digests"]).items()}
        probes[name] = str(result["probe"])
        print(f"INV-023 {name}: {digests[name]}, kernel probe {probes[name][:12]}")
    forced = {probes[name] for name in kernels}
    assert len(forced) >= 2, f"the forced kernels gave one probe hash, so OPENBLAS_CORETYPE did not apply: {probes}"
    for case in CASES:
        seen = {name: digests[name][case] for name in digests}
        assert len(set(seen.values())) == 1, f"{case} digests differ across dispatched CPU features: {seen}"


@pytest.mark.req("INV-023", "INT-030")
@X86
def test_inv_023_weld_gains_give_one_hash_across_forced_kernels(tmp_path: Path) -> None:
    kernels = forced_kernels()
    chosen = settings()
    welds: dict[str, str] = {}
    probes: dict[str, str] = {}
    for index, name in enumerate(kernels):
        result = run_child(chosen[name], tmp_path / str(index), WELD)
        welds[name] = str(result["weld"])
        probes[name] = str(result["probe"])
        print(f"INV-023 {name}: weld gains {welds[name]}, kernel probe {probes[name][:12]}")
    assert len(set(probes.values())) >= 2, f"the forced kernels gave one probe hash: {probes}"
    assert len(set(welds.values())) == 1, f"weld gains differ across forced kernels: {welds}"

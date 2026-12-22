"""A run's recording does not follow the CPU features numpy and OpenBLAS dispatch on (INV-023; invariant 4, Decisions
row 55: identical on one platform and build, so identical on every machine of that platform and build).

G1 (the gantry, whose build calibrates and damps its lumped members, BLD-019, BLD-040) and P1 (no member) run end to
end in a fresh interpreter per setting, because OpenBLAS reads `OPENBLAS_CORETYPE` and numpy reads
`NPY_DISABLE_CPU_FEATURES` once, at import: with neither variable, under OpenBLAS's Haswell, Sandybridge and Prescott
kernels (and SkylakeX where the CPU has AVX-512: a forced kernel the CPU cannot run would fault), and with every
target numpy dispatches on turned off (the child reports each as off, so the setting cannot silently not apply). Each
case gives one SHA-256 of its archive's whole file under all of them, text included, one numeric digest (INV-022's),
which says of a difference whether a number or a text moved, and one SHA-256 of each file the run writes beside the
archive. The archive holds the integrity table (members, mounts and ropes), the notes and the approximation lines; the
checks' rows, bearings among them, are only in `<run>.integrity.json` beside it, with the load case in two more files.
G1's design has an `integrity.yaml` and writes all three; the pendulum has none, so P1 must write none. Measured on the
code before brief M6-D1 (the chain's solves on scipy and numpy): G1 gave four digests under the five kernels Haswell,
SkylakeX, Zen, Sandybridge and Prescott (Zen equal to Haswell), P1 one; numpy's own dispatched loops moved neither. With
the bearing check of before brief M6-D2, `G1-seed1.integrity.json` differs between Haswell and Prescott.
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

from mechsim.testing.schema import DESIGNS_ROOT, ROOT

CORETYPE = "OPENBLAS_CORETYPE"
DISABLE = "NPY_DISABLE_CPU_FEATURES"
CASES = ("G1", "P1")
DESIGN_OF = {"G1": "gantry", "P1": "pendulum"}
BESIDE = {
    "G1": ("G1-seed1.integrity.json", "G1-seed1.load_case.csv", "G1-seed1.load_case.json"),
    "P1": (),
}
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
import hashlib, json, sys
from pathlib import Path
from numpy._core._multiarray_umath import __cpu_dispatch__, __cpu_features__
from tests.invariant.test_default_tier_digest import CASES, numeric_digest
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
out = Path(sys.argv[1])
digests = {}
archives = {}
beside = {}
for case in sys.argv[2:]:
    result = run_case(CASES[case], core_services(), None, out / case)
    digests[case] = numeric_digest(result.archive)
    archives[case] = hashlib.sha256(result.archive.read_bytes()).hexdigest()
    others = [path for path in result.archive.parent.iterdir() if path != result.archive]
    beside[case] = {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in others}
dispatch = {name: bool(__cpu_features__[name]) for name in __cpu_dispatch__}
found = {"digests": digests, "archives": archives, "beside": beside}
print(json.dumps({**found, "dispatch": dispatch, "probe": kernel_probe()}))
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
# The numbers behind the texts, on inputs the cases do not reach: the bearing check's rows (written beside the archive)
# and notes (in it; INT-013) on 400 seeded layouts of one to six bearings, spread or on one line, ball and roller parts,
# some with a factor table; the node springs' angles (INT-005), the magnitude of an oblique gravity (INT-019), the
# second-order tier's mode line (PHY-039) and tier 2's shear stress (INT-005; numpy's `hypot`, which no case here runs).
# Measured on the code before brief M6-D2, over the six settings on a CPU with AVX-512 (neither, SkylakeX, Haswell,
# Sandybridge, Prescott, numpy's targets off): the bearings gave five hashes, the angles two (numpy's targets off apart
# from the rest), the magnitudes three, the mode's numbers three; the mode's line at six digits one and the shears one.
TEXT = (
    PROBE
    + """
import hashlib, json, math
from types import SimpleNamespace
from mechsim.integrity.beam import _bending_angle, shear_stress
from mechsim.integrity.checks.bearing import Bearing, BearingParameters
from mechsim.integrity.plugin import BearingPart, BearingSet, RunInputs, magnitude
from mechsim.physics.native.translate import tier_mode, tier_mode_text
generator = np.random.default_rng(31)
table = ((0.17, 0.19, 0.56, 2.3), (0.7, 0.26, 0.56, 1.71), (6.9, 0.44, 0.56, 1.0))
parts = (
    BearingPart("ball", 1000.0, 600.0, axial_factor=1.5, rolling_diameter=0.02),
    BearingPart("roller", 1000.0, 600.0, roller=True, rolling_diameter=0.02),
    BearingPart("table", 1000.0, 600.0, rolling_diameter=0.02, static_factor=12.0, load_factors=table),
)
bearings = hashlib.sha256()
for index in range(400):
    count = int(generator.integers(1, 7))
    axis = generator.standard_normal(3)
    axis = axis / math.sqrt(axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2)
    positions = generator.uniform(-0.1, 0.1, (count, 3))
    if index % 4 == 0:
        positions = np.outer(generator.uniform(-0.1, 0.1, count), positions[0])
    found = BearingSet(
        joint="j",
        joint_type=("revolute", "prismatic")[index % 2],
        axis=tuple(float(value) for value in axis),
        names=tuple(f"b{place}" for place in range(count)),
        parts=tuple(parts[place % 3] for place in range(count)),
        positions=positions,
        axes=np.tile(axis, (count, 1)),
        turns=(1.0,) * count,
        force=generator.uniform(-100.0, 100.0, (20, 3)),
        moment=generator.uniform(-10.0, 10.0, (20, 3)),
        coordinate=np.cumsum(generator.uniform(-0.1, 0.1, 20)),
    )
    times = np.arange(20) * 0.01
    inputs = RunInputs(times=times, members=(), materials={}, temperature=298.15, load_factor=1.15, bearings=(found,))
    result = Bearing().evaluate(inputs, BearingParameters(), 1)
    bearings.update(json.dumps([row.to_dict() for row in result.rows] + list(result.notes), sort_keys=True).encode())
turns = generator.standard_normal((2, 20000, 4))
turns = turns / np.sqrt(np.sum(turns * turns, axis=2))[:, :, None]
sizes = [magnitude(vector) for vector in generator.standard_normal((20000, 3))]
modes = [math.pow(10.0, x) for x in generator.uniform(-4.0, 1.0, 5000).tolist()]
ends = generator.uniform(-100.0, 100.0, (2, 20000, 3))
shears = shear_stress(SimpleNamespace(start_force=ends[0], end_force=ends[1]), SimpleNamespace(area=2.853e-4))
hashes = {
    "bearings": bearings.hexdigest(),
    "shears": hashlib.sha256(shears.tobytes()).hexdigest(),
    "node angles": hashlib.sha256(_bending_angle(turns[0], turns[1]).tobytes()).hexdigest(),
    "magnitudes": hashlib.sha256(np.array(sizes).tobytes()).hexdigest(),
    "tier modes": hashlib.sha256(np.array([tier_mode(x, 0.5) for x in modes]).tobytes()).hexdigest(),
    "tier lines": hashlib.sha256("".join(tier_mode_text(x, 0.5) for x in modes).encode()).hexdigest(),
}
print(json.dumps({"hashes": hashes, "probe": kernel_probe()}))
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
    archives: dict[str, dict[str, str]] = {}
    beside: dict[str, dict[str, dict[str, str]]] = {}
    probes: dict[str, str] = {}
    for index, (name, variables) in enumerate(chosen.items()):
        result = run_child(variables, tmp_path / str(index))
        if DISABLE in variables:
            assert not any(dict(result["dispatch"]).values()), f"{name} left a target on: {result['dispatch']}"
        digests[name] = {case: str(value) for case, value in dict(result["digests"]).items()}
        archives[name] = {case: str(value) for case, value in dict(result["archives"]).items()}
        beside[name] = {case: dict(files) for case, files in dict(result["beside"]).items()}
        probes[name] = str(result["probe"])
        print(f"INV-023 {name}: {digests[name]}, whole archives {archives[name]}, kernel probe {probes[name][:12]}")
    forced = {probes[name] for name in kernels}
    assert len(forced) >= 2, f"the forced kernels gave one probe hash, so OPENBLAS_CORETYPE did not apply: {probes}"
    for case in CASES:
        seen = {name: digests[name][case] for name in digests}
        assert len(set(seen.values())) == 1, f"{case} digests differ across dispatched CPU features: {seen}"
        whole = {name: archives[name][case] for name in archives}
        assert len(set(whole.values())) == 1, f"{case}: only its archive's text differs across CPU features: {whole}"
        configured = (DESIGNS_ROOT / DESIGN_OF[case] / "integrity.yaml").is_file()
        assert configured == (len(BESIDE[case]) > 0), f"{case}: a design has integrity files exactly with the config"
        for name in beside:
            assert sorted(beside[name][case]) == sorted(BESIDE[case]), f"{case} under {name}: files beside its archive"
        if len(BESIDE[case]) == 0:
            print(f"INV-023 {case}: no integrity.yaml beside its design, so no file beside its archive")
        for file in BESIDE[case]:
            hashes = {name: beside[name][case][file] for name in beside}
            print(f"INV-023 {file}: {sorted(set(hashes.values()))}")
            assert len(set(hashes.values())) == 1, f"{file} differs across CPU features: {hashes} (under {tmp_path})"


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


@pytest.mark.req("INV-023", "INT-013", "INT-005", "PHY-039")
@X86
def test_inv_023_the_reported_numbers_give_one_hash_across_dispatched_cpu_features(tmp_path: Path) -> None:
    kernels = forced_kernels()
    hashes: dict[str, dict[str, str]] = {}
    probes: dict[str, str] = {}
    for index, (name, variables) in enumerate(settings().items()):
        result = run_child(variables, tmp_path / str(index), TEXT)
        hashes[name] = {what: str(value) for what, value in dict(result["hashes"]).items()}
        probes[name] = str(result["probe"])
        shown = {what: value[:12] for what, value in hashes[name].items()}
        print(f"INV-023 {name}: {shown}, kernel probe {probes[name][:12]}")
    assert len({probes[name] for name in kernels}) >= 2, f"the forced kernels gave one probe hash: {probes}"
    for what in ("bearings", "node angles", "magnitudes", "tier modes", "tier lines", "shears"):
        seen = {name: hashes[name][what] for name in hashes}
        assert len(set(seen.values())) == 1, f"{what} differ across dispatched CPU features: {seen}"

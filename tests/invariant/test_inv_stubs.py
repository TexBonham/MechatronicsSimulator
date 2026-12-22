"""Strict-xfail stubs for the INV spec (invariant tier)."""

import ast
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.testing.schema import ROOT

RENODE_MARKED = (
    (
        ROOT / "tests" / "acceptance" / "test_ctl_stubs.py",
        "test_ctl_015_g1_to_g4_pass_in_both_modes_and_every_difference_is_recorded",
    ),
    (
        ROOT / "tests" / "acceptance" / "test_ctl_stubs.py",
        "test_g12_emulated_keeps_the_tick_budget_and_prints_its_swing_criteria",
    ),
    (ROOT / "tests" / "invariant" / "test_ctl_stubs.py", "test_ctl_022_emulated_twice_gives_identical_archives"),
    (
        ROOT / "tests" / "acceptance" / "test_arm_stubs.py",
        "test_fw_070_arm_tick_budget_on_the_h7_with_a3_passing_in_both_modes",
    ),
    (
        ROOT / "tests" / "acceptance" / "test_arm_stubs.py",
        "test_fw_070_counted_worst_path_on_the_h7_within_the_budget",
    ),
)


def pytest_marks(path: Path, name: str) -> list[str]:
    """The `pytest.mark.<mark>` decorators of the module-level test `name` in `path`, read from its source (a
    `pytest.mark.<mark>(...)` call or a bare `pytest.mark.<mark>`); a missing test fails."""
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.FunctionDef) and node.name == name:
            marks: list[str] = []
            for decorator in node.decorator_list:
                target = decorator
                if isinstance(target, ast.Call):
                    target = target.func
                if (
                    isinstance(target, ast.Attribute)
                    and isinstance(target.value, ast.Attribute)
                    and target.value.attr == "mark"
                    and isinstance(target.value.value, ast.Name)
                    and target.value.value.id == "pytest"
                ):
                    marks.append(target.attr)
            return marks
    raise AssertionError(f"{path.name}: no test {name}")


@pytest.mark.req("INV-001")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_001() -> None:
    """The controller never sees true state. Everything between physics and controller crosses the signal
    layer as electrical signals through the pin-binding table. No convenience path from controller code
    to physics state, in either mode.
    """
    raise NotImplementedError


@pytest.mark.req("INV-002")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_002() -> None:
    """Nothing design-specific in code. The gantry exists only under designs/, test_cases/ and firmware/. A
    requirement that can only be met by special-casing a design is a gap in the library and is flagged,
    not patched.
    """
    raise NotImplementedError


@pytest.mark.req("INV-003")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_003() -> None:
    """Data files are the source of truth. Every YAML file validates against its schema; SI units
    internally, units explicit in files; the GUI editor, when it exists, writes the same files.
    """
    raise NotImplementedError


@pytest.mark.req("INV-004")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_004() -> None:
    """Determinism. The same design, test case, seed and controller mode give an identical recording. Any
    source of nondeterminism is seeded or removed.
    """
    raise NotImplementedError


@pytest.mark.req("INV-006")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_006() -> None:
    """Fidelity tiers are additive. Adding a higher tier to a component never changes the lower tier's
    results.
    """
    raise NotImplementedError


@pytest.mark.req("INV-007")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_007() -> None:
    """Failures are errors. Solver drift, solver failure and emulator faults end the run with a report;
    they never produce silent numbers.
    """
    raise NotImplementedError


@pytest.mark.req("INV-008")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_008() -> None:
    """The board interface is the only coupling to firmware. Firmware application code includes the
    interface header and nothing else from the simulator or any vendor HAL.
    """
    raise NotImplementedError


@pytest.mark.req("INV-010")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_010() -> None:
    """Every behavior change shall cite the requirement IDs it implements or changes and carry its spec
    edit in the same commit.
    """
    raise NotImplementedError


@pytest.mark.req("INV-011")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_011() -> None:
    """The traceability check shall pass: every non-withdrawn requirement has a citing test, every citation
    names a defined requirement, and the committed matrix equals the regenerated one.
    """
    raise NotImplementedError


@pytest.mark.req("INV-012")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_012() -> None:
    """Every shipped YAML file shall validate against its schema in `schemas/`."""
    raise NotImplementedError


@pytest.mark.req("INV-013")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_013() -> None:
    """Every schema in `schemas/` shall equal the schema generated from its pydantic model."""
    raise NotImplementedError


@pytest.mark.req("INV-014")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_014() -> None:
    """Running each shipped design and test case twice with the same seed and controller mode shall give
    identical recordings.
    """
    raise NotImplementedError


@pytest.mark.req("INV-015")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_015() -> None:
    """An executable import-boundary check over the whole repository shall fail on any engine or emulator
    type outside its adapter and on any Qt or display dependency outside viewer code.
    """
    raise NotImplementedError


@pytest.mark.req("INV-016")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_016() -> None:
    """Every requirement shall have a test stub committed as a strict expected failure before any code is
    written for it.
    """
    raise NotImplementedError


@pytest.mark.req("INV-017")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_017() -> None:
    """A stub that passes without being converted shall fail the test run."""
    raise NotImplementedError


@pytest.mark.req("INV-018")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_018() -> None:
    """Every test tolerance shall be stated in a spec, and a tolerance shall change only by a reviewed spec
    edit.
    """
    raise NotImplementedError


@pytest.mark.req("INV-019")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_019() -> None:
    """CI shall run lint, type checks and every test tier headless on Ubuntu."""
    raise NotImplementedError


def _workflow_jobs(name: str) -> dict[str, Any]:
    document = YAML(typ="safe", pure=True).load((ROOT / ".github" / "workflows" / f"{name}.yml").read_text("utf-8"))
    jobs: dict[str, Any] = document["jobs"]
    return jobs


REFERENCE_PRINTS = 'uv run pytest tests/reference tests/unit/test_native_tier.py -m "not long_run" -n 4 -rP'


def _run_steps(job: dict[str, Any]) -> list[str]:
    return [str(step["run"]) for step in job["steps"] if "run" in step and "Install" not in str(step.get("name", ""))]


def _workflow(name: str) -> dict[str, Any]:
    document: dict[str, Any] = YAML(typ="safe", pure=True).load(
        (ROOT / ".github" / "workflows" / f"{name}.yml").read_text("utf-8")
    )
    return document


@pytest.mark.req("INV-020")
def test_inv_020_the_workflows_are_the_four_it_names() -> None:
    names = {path.stem for path in (ROOT / ".github" / "workflows").glob("*.yml")}
    assert names == {"cpp", "python", "firmware", "emulated"}


@pytest.mark.req("INV-020")
@pytest.mark.parametrize("workflow", ["cpp", "python", "firmware"])
def test_inv_020_every_workflow_runs_on_linux_and_windows(workflow: str) -> None:
    runners = {str(job["runs-on"]) for job in _workflow_jobs(workflow).values()}
    assert {"ubuntu-24.04", "windows-2022"} <= runners


@pytest.mark.req("INV-020")
def test_inv_020_python_steps_match_across_runners() -> None:
    jobs = _workflow_jobs("python")
    assert set(jobs) == {"python", "python-windows", "python-long", "python-browser", "python-cad"}
    linux = _run_steps(jobs["python"])
    windows = _run_steps(jobs["python-windows"])
    assert str(jobs["python"]["runs-on"]) == "ubuntu-24.04"
    assert str(jobs["python-windows"]["runs-on"]) == "windows-2022"
    # The Linux job adds one last step, the reference tier's prints (-rP, brief M5-E17b); every other step is the same.
    assert linux[-1] == REFERENCE_PRINTS
    assert windows == linux[:-1]
    assert 'uv run pytest -m "not long_run" -n 4' in windows
    # The long-run tier is one Linux job; together with the two jobs above every test runs.
    assert _run_steps(jobs["python-long"]) == ["uv sync --locked", "uv run pytest -m long_run -n 4"]
    # The browser job runs the one browser file in one process (no -n: one served process for the module).
    browser = jobs["python-browser"]
    assert str(browser["runs-on"]) == "ubuntu-24.04"
    assert _run_steps(browser) == [
        "uv sync --locked",
        "uv run playwright install --with-deps chromium",
        "MECHSIM_REQUIRE_BROWSER=1 uv run pytest tests/acceptance/test_web_client_browser.py -q",
    ]
    # The STEP extra is installed in one Linux job only, which runs the cad tests and fails on their skips (M5-C1).
    cad = jobs["python-cad"]
    assert str(cad["runs-on"]) == "ubuntu-24.04"
    # -rsP lists skips and prints the STEP tests' measured values against their bounds (brief M6-S1).
    assert _run_steps(cad) == ["uv sync --locked --extra cad", "MECHSIM_REQUIRE_CAD=1 uv run pytest -m cad -n 4 -rsP"]
    for name in ("python", "python-windows", "python-long", "python-browser"):
        assert not any("--extra" in step for step in _run_steps(jobs[name])), name


@pytest.mark.req("INV-020")
def test_inv_020_the_emulated_workflow_runs_on_integration_heads_and_landings_only() -> None:
    """Round 7 ruling 27: main, round/**, claude/**, the landing heads wip/**-land* and every pull request; no other
    wip/** push starts it. The bookkeeping paths start no run, as in the other three."""
    triggers = _workflow("emulated")["on"]
    assert triggers["push"]["branches"] == ["main", "round/**", "claude/**", "wip/**-land*"]
    assert triggers["push"]["paths-ignore"] == _workflow("cpp")["on"]["push"]["paths-ignore"]
    assert "pull_request" in triggers
    assert set(triggers) == {"push", "pull_request"}


@pytest.mark.req("INV-020")
def test_inv_020_the_renode_job_fetches_only_the_pinned_release_and_fails_on_skips() -> None:
    """ADR 0019 decision 7: the pinned release from the lock's URL, its SHA-256 checked on every run, the archive
    cached by version and checksum, a cached archive failing the check deleted and fetched once more (the step failing
    only if the fresh one fails too, brief M4-R3b); the C++ tests by label and the Python ones by marker with
    MECHSIM_REQUIRE_RENODE=1, a skip in ctest's output failing the step; 60 minutes (decision 6)."""
    jobs = _workflow("emulated")["jobs"]
    assert set(jobs) == {"renode"}
    job = jobs["renode"]
    assert str(job["runs-on"]) == "ubuntu-24.04"
    assert job["timeout-minutes"] == 60
    assert job["env"] == {"MECHSIM_REQUIRE_RENODE": "1"}
    steps = {str(step.get("name", step.get("uses", ""))): step for step in job["steps"]}
    cache = steps["Cached archive"]
    assert cache["uses"] == "actions/cache@v4"
    assert cache["with"]["key"] == "renode-${{ steps.lock.outputs.version }}-${{ steps.lock.outputs.sha256 }}"
    assert "Download the pinned release" not in steps
    fetch = steps["Fetch, check the SHA-256 and unpack"]
    assert "if" not in fetch
    script = fetch["run"]
    assert (
        'fetch() {\n  rm -f "$archive"\n  mkdir -p ~/renode-archive\n'
        "  curl --fail --location --silent --show-error --proto '=https' --output \"$archive\" \\\n"
        '    "${{ steps.lock.outputs.url }}"\n}\n'
    ) in script
    assert (
        'check() {\n  echo "${{ steps.lock.outputs.sha256 }}  $archive" | sha256sum --check --strict -\n}\n'
    ) in script
    assert (
        'if [ "${{ steps.cache.outputs.cache-hit }}" != "true" ]; then\n  fetch\n  check\n'
        'elif ! check; then\n  echo "the cached archive fails the lock\'s SHA-256: deleted, fetched once more"\n'
        "  fetch\n  check\nfi\n"
    ) in script
    assert script.index("\nfi\n") < script.index('tar -xzf "$archive"')
    runs = "\n".join(str(step.get("run", "")) for step in job["steps"])
    assert runs.count("curl ") == 1
    assert "wget" not in runs
    assert "://" not in runs
    assert "sed -n" in steps["Pinned release (tools/renode.lock)"]["run"]
    assert "tools/renode.lock" in steps["Pinned release (tools/renode.lock)"]["run"]
    ctest = steps["C++ Renode tests (label renode)"]["run"]
    assert "ctest --preset debug -L renode --no-tests=error" in ctest
    assert 'grep -q "Skipped"' in ctest
    assert "set -o pipefail" in ctest
    assert steps["Python Renode tests (marker renode)"]["run"] == "uv run pytest -m renode -n 2 -rsP --durations=0"
    # The step selects by marker, so the cases it names run only while they carry it: CTL-015's G1 to G4, G12
    # emulated with its tick budget (FW-035, brief M5-K5), CTL-022's run-twice and the arm's A3 in both modes with its
    # tick budget (FW-070, ACC-048, brief M5-K5c) and its counted worst path (FW-070, brief M6-F1); read from the
    # sources, so the invariant tier imports no acceptance module.
    for path, name in RENODE_MARKED:
        assert "renode" in pytest_marks(path, name), f"{path.name}::{name}"
    assert steps["Build the Renode runtime's tests"]["run"] == (
        "cmake --build --preset debug --target mechsim_controller_renode_tests"
    )
    assert steps["Build stm32h7 (the reference stub, the probe, the gantry and the arm images)"]["run"] == (
        "cmake --build --preset stm32h7"
    )
    packages = steps["Install toolchain"]["run"]
    for package in ("gcc-arm-none-eabi", "libnewlib-arm-none-eabi", "ninja-build"):
        assert package in packages


@pytest.mark.req("INV-020")
def test_inv_020_the_marker_read_finds_a_mark_its_absence_and_a_missing_test(tmp_path: Path) -> None:
    source = tmp_path / "test_marks.py"
    source.write_text(
        "import pytest\n\n\n@pytest.mark.req('CTL-022')\n@pytest.mark.renode\n"
        "@pytest.mark.parametrize('name', ['G1'])\ndef test_marked(name):\n    pass\n\n\n"
        "@pytest.mark.req('CTL-015')\ndef test_unmarked():\n    pass\n",
        encoding="utf-8",
    )
    assert pytest_marks(source, "test_marked") == ["req", "renode", "parametrize"]
    assert "renode" not in pytest_marks(source, "test_unmarked")
    with pytest.raises(AssertionError, match="no test test_absent"):
        pytest_marks(source, "test_absent")


@pytest.mark.req("INV-020")
def test_inv_020_the_lock_names_one_https_release_with_a_checksum() -> None:
    """The fields the Renode job reads with sed: one line each, the URL on the release host, a 64-digit SHA-256."""
    text = (ROOT / "tools" / "renode.lock").read_text(encoding="utf-8")
    fields: dict[str, list[str]] = {}
    for line in text.splitlines():
        if line.startswith("#") or " = " not in line:
            continue
        key, value = line.split(" = ", 1)
        fields.setdefault(key, []).append(value)
    for key in ("version", "build", "url", "sha256"):
        assert len(fields[key]) == 1, key
        assert fields[key][0].startswith('"'), key
        assert fields[key][0].endswith('"'), key
    url = fields["url"][0].strip('"')
    version = fields["version"][0].strip('"')
    assert url == f"https://builds.renode.io/renode-{version}.linux-portable.tar.gz"
    sha256 = fields["sha256"][0].strip('"')
    assert len(sha256) == 64
    assert all(digit in "0123456789abcdef" for digit in sha256)

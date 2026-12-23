"""The workflow tests (INV-019, INV-020) and the strict-xfail stubs left in the INV spec: INV-010 and INV-016, rules
of the process that a review decides and no run can, and INV-018, of which `test_spec_tolerances.py` holds the rows it
names (brief M7-V2)."""

import ast
import copy
import json
import re
import tomllib
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.testing.schema import ROOT

RENODE_MARKED = (
    (
        ROOT / "tests" / "acceptance" / "test_ctl_stubs.py",
        "test_ctl_015_g1_to_g4_pass_in_both_modes_with_every_recorded_pin_equal",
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


@pytest.mark.req("INV-010")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_010() -> None:
    """Every behavior change shall cite the requirement IDs it implements or changes and carry its spec
    edit in the same commit.
    """
    raise NotImplementedError


@pytest.mark.req("INV-016")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_016() -> None:
    """Every requirement shall have a test stub committed as a strict expected failure before any code is
    written for it.
    """
    raise NotImplementedError


@pytest.mark.req("INV-018")
@pytest.mark.xfail(strict=True, reason="stub")
def test_inv_018() -> None:
    """Every test tolerance shall be stated in a spec, and a tolerance shall change only by a reviewed spec
    edit.
    """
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


# What INV-019 asks of the Ubuntu jobs, as the workflows' command lines: workflow -> the check and its command.
LINUX_CHECKS = {
    "python": {
        "lint": "uv run ruff check .",
        "format": "uv run ruff format --check .",
        "type check": "uv run mypy",
        "the four tiers but their long runs": 'uv run pytest -m "not long_run" -n 4',
        "the tiers' long runs": "uv run pytest -m long_run -n 4",
        "the browser tests": "MECHSIM_REQUIRE_BROWSER=1 uv run pytest tests/acceptance/test_web_client_browser.py -q",
        "the STEP tests": "MECHSIM_REQUIRE_CAD=1 uv run pytest -m cad -n 4 -rsP",
    },
    "cpp": {
        "clang-tidy, warnings as errors and the sanitizers": "cmake --preset debug-sanitize",
        "the C++ tests": "ctest --preset debug-sanitize --parallel 4",
        "the C++ tests, release build": "ctest --preset release --parallel 4",
    },
    "firmware": {"the firmware host tests": "ctest --preset host --parallel 4"},
    "emulated": {"the emulated tests": "uv run pytest -m renode -n 2 -rsP --durations=0"},
}
TIERS = ("unit", "reference", "acceptance", "invariant")


# The one path filter allowed: the coordinator's bookkeeping, a push of which alone starts no run (W-09).
BOOKKEEPING = {"docs/briefs/**", "docs/queue.md", "docs/cost-log.md", "docs/cost-log-archive.md"}
# Integration heads whose every push must be tested.
HEADS = ("main", "round/10-milestone-7")


def admits(patterns: list[str], branch: str) -> bool:
    """Whether a workflow's `branches` list lets the branch through: `*` stops at a slash, `**` does not, and of the
    patterns that match, the last decides, a leading `!` taking the branch out."""
    admitted = False
    for pattern in patterns:
        plain = pattern.removeprefix("!")
        parts = [re.escape(part).replace(r"\*", "[^/]*") for part in plain.split("**")]
        if re.fullmatch(".*".join(parts), branch) is not None:
            admitted = not pattern.startswith("!")
    return admitted


def trigger_problems(triggers: Any) -> list[str]:
    """What keeps pushes to HEADS, or pull requests, from starting a workflow with these `on` triggers."""
    problems = []
    for event in ("push", "pull_request"):
        if event not in triggers:
            problems.append(f"not started by {event}")
            continue
        filters: dict[str, Any] = {}
        if isinstance(triggers, dict):
            filters = triggers[event] or {}
        kept_out = [head for head in HEADS if not admits(filters.get("branches", ["**"]), head)]
        kept_out += [head for head in HEADS if admits(filters.get("branches-ignore", []), head)]
        if {"tags", "tags-ignore"} & set(filters) and not {"branches", "branches-ignore"} & set(filters):
            kept_out += HEADS
        problems += [f"{event} to {head} filtered out" for head in dict.fromkeys(kept_out)]
        if "paths" in filters or not set(filters.get("paths-ignore", [])) <= BOOKKEEPING:
            problems.append(f"{event} filtered by path")
        if "types" in filters and not {"opened", "synchronize"} <= set(filters["types"]):
            problems.append(f"{event} filtered by type")
    return problems


def runs(name: str, jobs: dict[str, Any], waiting: tuple[str, ...] = ()) -> bool:
    """Whether a job is sure to start: no condition, and every job it needs is there and sure to start too."""
    if name not in jobs or name in waiting or "if" in jobs[name]:
        return False
    needs = jobs[name].get("needs", [])
    if isinstance(needs, str):
        needs = [needs]
    return all(runs(needed, jobs, (*waiting, name)) for needed in needs)


def missing_on_linux(workflows: dict[str, dict[str, Any]]) -> list[str]:
    """What INV-019 asks for and no Ubuntu job of the workflow is sure to run: a job or step with a condition, or whose
    failure is let through, does not count, nor does a job that needs one that may not start. A trigger that keeps
    pushes to an integration head or pull requests out is reported too, and so are a display and pytest options from
    the environment, set for an Ubuntu job or for the whole workflow."""
    problems = []
    for name, checks in LINUX_CHECKS.items():
        document = workflows[name]
        problems += [f"{name}: {problem}" for problem in trigger_problems(document["on"])]
        steps: set[str] = set()
        settings = str(document.get("env", ""))
        for title, job in document["jobs"].items():
            if not str(job["runs-on"]).startswith("ubuntu-"):
                continue
            settings += str(job)
            if "continue-on-error" in job or not runs(title, document["jobs"]):
                continue
            steps |= {
                str(s["run"]) for s in job["steps"] if "run" in s and "if" not in s and "continue-on-error" not in s
            }
        if re.search(r"\bDISPLAY\b|xvfb|headless[=:] *false", settings, re.IGNORECASE) is not None:
            problems.append(f"{name}: a display")
        if "PYTEST_ADDOPTS" in settings:
            problems.append(f"{name}: PYTEST_ADDOPTS")
        problems += [f"{name}: {what}" for what, command in checks.items() if command not in steps]
    return problems


@pytest.mark.req("INV-019")
def test_ubuntu_runs_lint_type_checks_and_every_test_tier_headless() -> None:
    assert missing_on_linux({name: _workflow(name) for name in LINUX_CHECKS}) == []
    settings = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["tool"]["pytest"]["ini_options"]
    assert settings["testpaths"] == ["tests"]
    folders = {path.parent.name for path in (ROOT / "tests").glob("*/test_*.py")}
    assert folders == set(TIERS), "a tier without tests, or tests in a folder that is no tier"
    presets = {
        item["name"]: item for item in json.loads((ROOT / "CMakePresets.json").read_text("utf-8"))["configurePresets"]
    }
    assert "clang-tidy" in json.dumps(presets["debug-sanitize"])


@pytest.mark.req("INV-019")
def test_a_check_dropped_from_ubuntu_is_reported() -> None:
    shipped = {name: _workflow(name) for name in LINUX_CHECKS}
    checks = [(name, what, command) for name, found in LINUX_CHECKS.items() for what, command in found.items()]
    for name, what, command in checks:
        for change in ("drop", "condition", "let through"):
            broken = copy.deepcopy(shipped)
            jobs = [job for job in broken[name]["jobs"].values() if str(job["runs-on"]).startswith("ubuntu-")]
            (step,) = [step for job in jobs for step in job["steps"] if step.get("run") == command]
            if change == "drop":
                del step["run"]
            elif change == "condition":
                step["if"] = "github.event_name == 'push'"
            else:
                step["continue-on-error"] = True
            assert missing_on_linux(broken) == [f"{name}: {what}"], change


@pytest.mark.req("INV-019")
def test_a_job_moved_from_ubuntu_a_lost_trigger_and_a_display_are_reported() -> None:
    moved = {name: _workflow(name) for name in LINUX_CHECKS}
    moved["firmware"]["jobs"]["firmware"]["runs-on"] = "windows-2022"
    del moved["python"]["on"]["pull_request"]
    moved["emulated"]["jobs"]["renode"]["env"]["DISPLAY"] = ":99"
    assert missing_on_linux(moved) == [
        "python: not started by pull_request",
        "firmware: the firmware host tests",
        "emulated: a display",
    ]


@pytest.mark.req("INV-019")
@pytest.mark.parametrize(
    ("event", "filters", "expected"),
    [
        ("push", {"paths": ["docs/**"]}, ["push filtered by path"]),
        ("push", {"paths-ignore": ["docs/queue.md", "core/**"]}, ["push filtered by path"]),
        ("push", {"paths-ignore": ["docs/queue.md"]}, []),
        ("push", {"branches": ["main"]}, ["push to round/10-milestone-7 filtered out"]),
        ("push", {"branches": ["main", "round/*"]}, []),
        ("push", {"branches": ["**", "!main"]}, ["push to main filtered out"]),
        ("push", {"branches-ignore": ["round/**"]}, ["push to round/10-milestone-7 filtered out"]),
        ("push", {"branches-ignore": ["wip/**"]}, []),
        ("push", {"tags": ["v*"]}, ["push to main filtered out", "push to round/10-milestone-7 filtered out"]),
        (
            "pull_request",
            {"branches": ["never"]},
            ["pull_request to main filtered out", "pull_request to round/10-milestone-7 filtered out"],
        ),
        ("pull_request", {"types": ["labeled"]}, ["pull_request filtered by type"]),
        ("push", None, []),
    ],
)
def test_a_trigger_that_keeps_an_integration_head_out_is_reported(
    event: str, filters: dict[str, Any] | None, expected: list[str]
) -> None:
    workflows = {name: _workflow(name) for name in LINUX_CHECKS}
    workflows["python"]["on"][event] = filters
    assert missing_on_linux(workflows) == [f"python: {problem}" for problem in expected]
    assert trigger_problems(["push", "pull_request"]) == []
    assert trigger_problems(["push"]) == ["not started by pull_request"]


@pytest.mark.req("INV-019")
def test_a_job_that_needs_one_that_never_starts_is_reported() -> None:
    every = [f"firmware: {what}" for what in LINUX_CHECKS["firmware"]]
    idle = {"runs-on": "ubuntu-24.04", "steps": []}
    for needs, others, expected in (
        ("never", {}, every),
        ("gate", {"gate": idle | {"if": "false"}}, every),
        (["gate"], {"gate": idle | {"needs": "first"}, "first": idle | {"if": "false"}}, every),
        ("gate", {"gate": idle | {"needs": "firmware"}}, every),
        (["gate", "first"], {"gate": idle | {"needs": "first"}, "first": idle}, []),
    ):
        workflows = {name: _workflow(name) for name in LINUX_CHECKS}
        workflows["firmware"]["jobs"]["firmware"]["needs"] = needs
        workflows["firmware"]["jobs"] |= others
        assert missing_on_linux(workflows) == expected, needs


@pytest.mark.req("INV-019")
@pytest.mark.parametrize(("name", "value"), [("DISPLAY", ":0"), ("PYTEST_ADDOPTS", "--collect-only")])
def test_a_display_or_pytest_options_from_the_environment_are_reported(name: str, value: str) -> None:
    expected = {"DISPLAY": "python: a display", "PYTEST_ADDOPTS": "python: PYTEST_ADDOPTS"}[name]
    for place in ("workflow", "job", "step"):
        workflows = {title: _workflow(title) for title in LINUX_CHECKS}
        python = workflows["python"]
        holder = {"workflow": python, "job": python["jobs"]["python"], "step": python["jobs"]["python"]["steps"][-1]}
        holder[place]["env"] = {name: value}
        assert missing_on_linux(workflows) == [expected], place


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
    # The Linux job adds two last steps, the reference tier's prints (-rP, brief M5-E17b) and ENG-029's timing, alone on
    # the machine (brief M7-P1); every other step is the same.
    assert linux[-2:] == [
        REFERENCE_PRINTS,
        "MECHSIM_REQUIRE_REALTIME=1 uv run pytest tests/unit/test_eng_stubs.py -k eng_029 -s -v",
    ]
    assert windows == linux[:-2]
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

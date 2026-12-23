"""`designs/GUIDE.md` taken at its word (DES-058, FAC-010, TST-027): its files put together from the page's own code
blocks in a copy of the firmware tree, its commands run in order, and each line of its table of mistakes printed."""

from __future__ import annotations

import io
import re
import shlex
import tempfile
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path

import pytest

from mechsim.builder import preflight
from mechsim.builder.preflight import design_problems
from mechsim.cli import EXIT_PASS, main
from mechsim.design.schema import load_design
from mechsim.facade.service import FacadeServices, default_services
from mechsim.library.registry import default_registry
from mechsim.testing import core_wiring
from tests.unit.firmware_support import copy_tree

ROOT = Path(__file__).resolve().parents[2]
GUIDE = (ROOT / "designs" / "GUIDE.md").read_text(encoding="utf-8")
FENCED = re.compile(r"^```(\w+)\n(.*?)^```$", re.MULTILINE | re.DOTALL)
NAMED = re.compile(r"^`([^`\n]+)`:\n\n```\w+\n(.*?)^```$", re.MULTILINE | re.DOTALL)
ROW = re.compile(r"^\| `([^`]+)` \| [^|]+ \| [^|]+ \|$", re.MULTILINE)
FILES: dict[str, str] = dict(NAMED.findall(GUIDE))
DESIGN = "designs/lever/design.yaml"


def _blocks(language: str) -> list[str]:
    return [text for kind, text in FENCED.findall(GUIDE) if kind == language]


@pytest.fixture(scope="module")
def machine(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Path]:
    """The guide's files in a folder laid out as the repository, its firmware a copy of the shipped tree with the
    guide's application and line added, and the simulator reading and building there."""
    root = tmp_path_factory.mktemp("guide")
    tree = copy_tree(root)
    for path, text in FILES.items():
        (root / path).parent.mkdir(parents=True, exist_ok=True)
        (root / path).write_text(text, encoding="utf-8")
    lists = tree / "CMakeLists.txt"
    after = "mechsim_fw_add_app(mechsim_fw_arm ${MECHSIM_FW_APP_ROOT}/arm/arm.c)\n"
    text = lists.read_text(encoding="utf-8")
    assert text.count(after) == 1
    (line,) = _blocks("cmake")
    lists.write_text(text.replace(after, after + line), encoding="utf-8")
    builds = tmp_path_factory.mktemp("builds")
    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(root)
        patch.setattr(core_wiring, "ROOT", root)
        patch.setattr(preflight, "ROOT", root)
        patch.setattr(tempfile, "tempdir", str(builds))
        (script,) = _blocks("python")
        exec(compile(script, "channels.py", "exec"), {})
        yield root


def _services(root: Path) -> FacadeServices:
    services = default_services()
    assert services.runner is not None
    designs = root / "designs"
    return replace(services, runner=replace(services.runner, designs_root=designs), designs_root=designs)


def _call(argv: list[str], root: Path) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main(argv, _services(root), out, err)
    return code, out.getvalue(), err.getvalue()


@pytest.mark.req("DES-058", "TST-031")
def test_the_guides_files_and_commands_take_an_empty_folder_to_a_pass(machine: Path) -> None:
    assert sorted(FILES) == [DESIGN, "firmware/app/lever/lever.c", "test_cases/lever/L1.yaml"]
    commands = [line for block in _blocks("sh") for line in block.splitlines()]
    assert [shlex.split(line)[3] for line in commands] == ["validate", "run", "suite", "suite"]
    said = ""
    for line in commands:
        words = shlex.split(line)
        assert words[:3] == ["uv", "run", "mechsim"]
        code, out, err = _call(words[3:], machine)
        assert (code, err) == (EXIT_PASS, ""), f"{line}\n{out}{err}"
        said += out
    assert "Case L1: PASS" in said
    assert (machine / "runs" / "L1-seed1.h5").is_file()
    assert "status: pass" in (machine / "test_cases" / "lever" / "baseline.yaml").read_text(encoding="utf-8")


@pytest.mark.req("DES-058")
def test_the_guides_example_leaves_the_repository_as_it_is(machine: Path) -> None:
    for path in (*FILES, "firmware/app/lever/channels.h"):
        assert (machine / path).is_file()
        assert not (ROOT / path).exists()


def _dropped(*lines: str) -> Callable[[str], str]:
    def edit(text: str) -> str:
        for line in lines:
            assert text.count(line) == 1, line
            text = text.replace(line, "")
        return text

    return edit


def _changed(old: str, new: str) -> Callable[[str], str]:
    def edit(text: str) -> str:
        assert text.count(old) == 1, old
        return text.replace(old, new)

    return edit


def _no_power(text: str) -> str:
    return re.sub(r"^power:\n(?:  .*\n)+", "", text, flags=re.MULTILINE)


def _no_gear(text: str) -> str:
    return re.sub(r"^  - name: lever_gear\n(?:    .*\n)+", "", text, flags=re.MULTILINE)


VMOT = "  - {source: motor_supply.v_out, destination: lever_driver.vmot}\n"
COILS = tuple(
    f"  - {{source: lever_driver.{coil}, destination: lever_motor.{coil}}}\n" for coil in ("coil_a", "coil_b")
)
NO_CONSUMER = _changed("consumers: [lever_driver]", "consumers: []")
MISTAKES: dict[str, Callable[[str], str]] = {
    "power: missing": _no_power,
    "driver 'lever_driver': no supply": lambda text: NO_CONSUMER(_dropped(VMOT)(text)),
    "driver 'lever_driver': wired": NO_CONSUMER,
    "motor 'lever_motor': nothing": _dropped(*COILS),
    "motor 'lever_motor': no belt": _no_gear,
    "motor 'lever_motor': its shaft": _dropped("      - {mount: shaft, joint: motor_spin}\n"),
    "driver 'lever_driver': the controller": _dropped(
        "      - {name: lever_driver.enable, pin: enable, direction: consumes}\n",
        "  - {signal: lever_driver.enable, pin: PJ1, mode: digital_output}\n",
    ),
    "firmware.state_codes": _dropped("  state_codes: {1: turning, 2: done}\n"),
    "firmware.path": _changed("  path: firmware\n", "  path: myfw\n"),
}


@pytest.mark.req("DES-058")
def test_every_line_of_the_table_of_mistakes_is_what_validate_prints(machine: Path, tmp_path: Path) -> None:
    rows = ROW.findall(GUIDE)
    assert len(rows) == len(MISTAKES) + 1
    folder = tmp_path / "lever"
    folder.mkdir()
    unwritten = tmp_path / "root"
    copy_tree(unwritten)
    for row in rows:
        root, edit = machine, next((edit for opening, edit in MISTAKES.items() if row.startswith(opening)), None)
        if edit is None:
            assert row.startswith("firmware: 'firmware/CMakeLists.txt'")
            root, edit = unwritten, str
        path = folder / "design.yaml"
        path.write_text(edit(FILES[DESIGN]), encoding="utf-8")
        lines = design_problems(load_design(path, default_registry()), default_registry(), root)
        assert len(lines) == 1, lines
        assert lines[0].startswith(row)


@pytest.mark.req("DES-058")
def test_the_paths_the_guide_names_exist() -> None:
    """Every path in the page that is not of the example itself."""
    named = set(re.findall(r"`((?:mechsim|firmware|chips|board_interface|tests|test_cases)/[\w./]*)`", GUIDE))
    assert len(named) >= 7
    missing = {path for path in named if "lever" not in path and not (ROOT / path).exists()}
    assert missing == set()

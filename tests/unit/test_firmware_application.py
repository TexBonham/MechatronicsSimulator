"""A design's firmware in the design's own folder (DES-059, FW-072, CTL-007, FAC-024): the shipped arm records the same
from there, two folders of one design name never share a build, every edit is seen, what a build would refuse is refused
in words, and a `channels.h` of another state of the design is never run.

The builds go to a directory of the test's own (`own_builds`); the shipped tree is the one that builds."""

from __future__ import annotations

import io
import os
import re
import shutil
import subprocess
import sys
import tempfile
from collections.abc import Callable, Iterator
from fractions import Fraction
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest

from mechsim import _core as core
from mechsim.builder import application, build
from mechsim.builder.application import (
    application_digest,
    application_files,
    application_problems,
    design_channels_header,
)
from mechsim.builder.preflight import design_problems
from mechsim.cli import EXIT_ERROR, EXIT_FAIL, EXIT_PASS, main
from mechsim.design.schema import Design, DesignError, design_materials, load_design, yaml_loader
from mechsim.library.registry import default_registry
from mechsim.testing import core_wiring
from mechsim.testing.core_wiring import WiringError, firmware_source, host_build_dir, power_on_state, shared_build
from mechsim.testing.schema import ROOT
from mechsim.viewer.geometry import body_geometry
from tests.conftest import content_key
from tests.unit.firmware_support import FIRMWARE, require_cross_compiler
from tests.unit.firmware_support import _cmake as cmake
from tests.unit.firmware_support import build as cmake_build
from tests.unit.test_design_guide import APPLICATION, CASE, DESIGN, FILES, SOURCE
from tests.unit.test_preflight import own_builds

Edit = Callable[[str], str]


@pytest.fixture(autouse=True)
def builds() -> Iterator[Path]:
    with own_builds():
        yield core_wiring.NATIVE_BUILD_DIR


def _call(*argv: object) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main([str(word) for word in argv], None, out, err)
    return code, out.getvalue(), err.getvalue()


def lever(folder: Path, source: Edit = str, design: Edit = str) -> Path:
    """The guide's lever in `folder/lever`, its controller and its design edited, `channels.h` made: the design file."""
    path = folder / "lever" / "design.yaml"
    for name in (DESIGN, CASE, SOURCE):
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        (folder / name).write_text(FILES[name], encoding="utf-8", newline="\n")
    path.write_text(design(FILES[DESIGN]), encoding="utf-8", newline="\n")
    (folder / SOURCE).write_text(source(FILES[SOURCE]), encoding="utf-8", newline="\n")
    assert _call("channels", path)[0] == EXIT_PASS
    return path


def _changed(old: str, new: str) -> Edit:
    def edit(text: str) -> str:
        assert text.count(old) == 1, old
        return text.replace(old, new)

    return edit


# At power on the shipped lever reports `turning`; this one reports `done`, and turns the other way.
BACKWARDS = _changed(
    "    outputs->digital_out[MECHSIM_CH_LEVER_DRIVER_DIR] = MECHSIM_LEVEL_HIGH;\n",
    "    outputs->digital_out[MECHSIM_CH_LEVER_DRIVER_DIR] = MECHSIM_LEVEL_LOW;\n",
)
IDLE = _changed("if (g_pulses_sent < PULSES_PER_QUARTER_TURN)", "if (g_pulses_sent > PULSES_PER_QUARTER_TURN)")


def built(path: Path) -> Any:
    design = load_design(path, default_registry())
    return build(design, default_registry(), design_materials(design))


def state(path: Path) -> object:
    """What the controller built for the design reports at power on, through the native runtime a run uses."""
    return power_on_state(built(path), Fraction(1000), core_wiring.work_directory())["state"]


def refusal(path: Path) -> str:
    with pytest.raises(WiringError) as raised:
        state(path)
    return str(raised.value)


def problems(path: Path) -> list[str]:
    return design_problems(load_design(path, default_registry()), default_registry())


# ===== The shipped arm from a folder of its own =========================


def _snapshot() -> dict[str, tuple[int, int]]:
    found: dict[str, tuple[int, int]] = {}
    for name in ("firmware", "board_interface", "designs", "test_cases"):
        for path in sorted((ROOT / name).rglob("*")):
            if path.is_file() and not {"build", "__pycache__"} & set(path.parts):
                found[path.as_posix()] = (path.stat().st_mtime_ns, path.stat().st_size)
    return found


def _own_arm(folder: Path) -> Path:
    """The shipped arm with its firmware beside its design file, the integrity file it has none of left out."""
    path = folder / "arm" / "design.yaml"
    shutil.copytree(ROOT / "designs" / "arm", path.parent)
    shutil.copytree(FIRMWARE / "app" / "arm", path.parent / "firmware")
    text = path.read_text(encoding="utf-8")
    path.write_text(_changed("  path: firmware\n", f"  path: firmware\n{APPLICATION}")(text), encoding="utf-8")
    return path


def numbers(path: Path) -> dict[str, tuple[str, tuple[int, ...], bytes]]:
    """Every numeric dataset of an archive by name: its type, shape and bytes."""
    found: dict[str, tuple[str, tuple[int, ...], bytes]] = {}

    def visit(name: str, item: object) -> None:
        if isinstance(item, h5py.Dataset) and item.dtype.kind in "fiub" and not name.startswith("inputs/"):
            found[name] = (item.dtype.str, item.shape, np.ascontiguousarray(item[()]).tobytes())

    with h5py.File(path, "r") as archive:
        archive.visititems(visit)
    return found


def _run_both(case: Path, tmp_path: Path) -> None:
    before = _snapshot()
    own = _own_arm(tmp_path)
    archives = []
    for name, extra in (("shipped", []), ("own", ["--design", own])):
        code, out, err = _call("run", case, "--out", tmp_path / name, *extra)
        assert (code, err) == (EXIT_PASS, ""), out
        (archive,) = (tmp_path / name).glob("*.h5")
        archives.append(numbers(archive))
    shipped, ours = archives
    assert _snapshot() == before
    assert len(shipped) > 10
    assert ours.keys() == shipped.keys()
    assert [name for name in shipped if ours[name] != shipped[name]] == []
    # The recording is of a controller at work: some channel of the firmware's changed during it.
    assert any(len(np.unique(np.frombuffer(data[2], dtype=data[0]))) > 2 for data in shipped.values())


@pytest.mark.req("DES-059", "FW-072")
def test_the_arm_with_its_firmware_in_its_folder_records_the_same_bit_for_bit(tmp_path: Path) -> None:
    """A2 homes both joints, so every part of the controller but the moves is in the recording."""
    _run_both(ROOT / "test_cases" / "arm" / "A2.yaml", tmp_path)


@pytest.mark.renode
@pytest.mark.req("DES-059", "FW-072", "CTL-008")
def test_the_arm_with_its_firmware_in_its_folder_records_the_same_on_the_chip(tmp_path: Path) -> None:
    require_cross_compiler()
    text = (ROOT / "test_cases" / "arm" / "A2.yaml").read_text(encoding="utf-8")
    criteria = text.index("criteria:\n")
    text = _changed("controller_mode: native", "controller_mode: emulated")(text[:criteria])
    text = _changed("  at: 13 s\n  max_duration: 13 s\n", "  at: 0.3 s\n  max_duration: 0.3 s\n")(text)
    text += (
        "criteria:\n  - {name: homing, check: value, quantity: 'joint:shoulder.position', statistic: final, "
        "comparison: at_most, limit: 10 rad}\n"
    )
    case = tmp_path / "A2.yaml"
    case.write_text(text, encoding="utf-8")
    _run_both(case, tmp_path)


# ===== Two folders, one name ============================================


@pytest.mark.req("DES-059", "FW-072", "CTL-007")
def test_two_machines_of_one_name_each_run_their_own_controller_in_one_process(tmp_path: Path, builds: Path) -> None:
    """The first passes its case, the second turns the other way and fails it, each time it is asked."""
    first, second = lever(tmp_path / "one"), lever(tmp_path / "two", BACKWARDS)
    codes = []
    for path in (first, second, first, second):
        code, out, err = _call("run", path.parent / "cases" / "L1.yaml", "--design", path, "--out", tmp_path / "runs")
        assert err == ""
        codes.append(code)
        turned = re.search(r"a_quarter_turn: measured (\S+)", out)
        assert turned is not None
        assert abs(float(turned.group(1))) == pytest.approx(np.pi / 2, abs=np.deg2rad(0.5))
        assert (float(turned.group(1)) > 0.0) == (path is first)
    assert codes == [EXIT_PASS, EXIT_FAIL, EXIT_PASS, EXIT_FAIL]
    assert len([entry for entry in builds.iterdir() if entry.name.endswith(".done")]) == 2


@pytest.mark.req("DES-059", "FW-072", "CTL-007")
def test_two_machines_of_one_name_each_run_their_own_controller_in_two_processes(tmp_path: Path) -> None:
    first, second = lever(tmp_path / "one"), lever(tmp_path / "two", BACKWARDS)
    temporary = Path(tempfile.mkdtemp(prefix="fw-"))
    environment = {**os.environ, "TMPDIR": str(temporary), "TEMP": str(temporary), "TMP": str(temporary)}
    said = {}
    try:
        for path in (first, second, first):
            words = ["run", path.parent / "cases" / "L1.yaml", "--design", path, "--out", tmp_path / "runs"]
            done = subprocess.run(
                [sys.executable, "-m", "mechsim.cli", *map(str, words)],
                capture_output=True,
                text=True,
                encoding="utf-8",
                env=environment,
                cwd=ROOT,
                check=False,
            )
            assert done.stderr == ""
            said.setdefault(path, []).append(done.returncode)
        assert (temporary / "mechsim-native-build").is_dir()
    finally:
        shutil.rmtree(temporary, ignore_errors=True)
    assert said == {first: [EXIT_PASS, EXIT_PASS], second: [EXIT_FAIL]}


@pytest.mark.req("FW-072", "CTL-007")
def test_the_build_folders_are_keyed_by_the_applications_folder(tmp_path: Path) -> None:
    one, two = tmp_path / "one" / "firmware", tmp_path / "two" / "firmware"
    names = {
        host_build_dir(FIRMWARE, 1000, "mechsim_application", folder).name for folder in (one, two, tmp_path / "one")
    }
    assert len(names) == 3
    assert host_build_dir(FIRMWARE, 1000, "mechsim_application", one / ".." / "firmware").name in names
    sources = [core_wiring.FirmwareSource(FIRMWARE, "mechsim_application", folder) for folder in (one, two, None)]
    assert len({source.key(1000) for source in sources}) == 3
    # A design without a folder of its own keeps the build folder it had.
    assert (
        host_build_dir(FIRMWARE, 1000, "mechsim_fw_arm").name == f"mechsim_fw_arm-1000-{core_wiring.tree_key(FIRMWARE)}"
    )


@pytest.mark.req("FW-072", "CTL-008")
def test_the_chips_build_folder_is_keyed_by_the_applications_folder(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The tool calls recorded, the image made in their place: each machine once, in a folder of its own, its own
    sources handed over, and none without a folder of its own."""
    calls: list[list[str]] = []

    def record(command: list[str], **_: object) -> subprocess.CompletedProcess[str]:
        calls.append(command)
        if "--build" in command:
            folder = Path(command[command.index("--build") + 1])
            folder.mkdir(parents=True)
            (folder / f"{command[-1].removesuffix('_image')}.elf").write_bytes(b"")
        return subprocess.CompletedProcess(command, 0, "", "")

    monkeypatch.setattr(core_wiring.subprocess, "run", record)
    first, second = lever(tmp_path / "one"), lever(tmp_path / "two")
    images = [core_wiring._target_image(built(path), 1000) for path in (first, second, first)]
    assert images[0] == images[2] != images[1]
    given = [[word for word in call if word.startswith("-DMECHSIM_FW_APPLICATION=")] for call in calls[::2]]
    assert given == [[f"-DMECHSIM_FW_APPLICATION={(path.parent / 'firmware').as_posix()}"] for path in (first, second)]
    assert [call[-1] for call in calls[1::2]] == ["mechsim_application_image"] * 2
    calls.clear()
    core_wiring._target_image(built(ROOT / "designs" / "arm" / "design.yaml"), 1000)
    assert calls[1][-1] == "mechsim_fw_arm_image"
    assert "APPLICATION" not in " ".join(calls[0])
    # The build folder it had: its settings' digest is the last part, and no folder's key stands before it.
    folder = Path(calls[0][calls[0].index("-B") + 1]).name
    assert re.fullmatch(rf"stm32h7-mechsim_fw_arm-1000-{core_wiring.tree_key(FIRMWARE)}-[0-9a-f]{{8}}", folder)


@pytest.mark.req("FW-072", "DES-040")
def test_a_copy_of_a_shipped_design_shares_no_target_with_it(tmp_path: Path) -> None:
    """No name of a design makes the application's target, and a design without a folder keeps the target it had."""
    arm = built(_own_arm(tmp_path))
    assert core_wiring.app_target(arm) == "mechsim_application"
    assert core_wiring.app_target(built(ROOT / "designs" / "arm" / "design.yaml")) == "mechsim_fw_arm"
    assert not core_wiring.app_target(arm).startswith("mechsim_fw_")
    assert firmware_source(arm).application == (tmp_path / "arm" / "firmware").resolve()


# ===== Edits ============================================================


def _older(path: Path) -> None:
    """The file as an archive unpacks it: the time it was saved, long before the last build."""
    os.utime(path, (1.0e9, 1.0e9))


@pytest.mark.req("DES-059", "FW-072")
def test_an_edit_of_any_file_is_seen_by_the_next_run_of_the_same_process(tmp_path: Path) -> None:
    path = lever(tmp_path)
    source = path.parent / "firmware" / "lever.c"
    assert state(path) == "turning"
    source.write_text(IDLE(FILES[SOURCE]), encoding="utf-8")
    assert state(path) == "done"
    # Back to the text of the first build, with a time before the second's: Ninja alone would keep the second.
    source.write_text(FILES[SOURCE], encoding="utf-8")
    _older(source)
    assert state(path) == "turning"
    # A header of the machine's own.
    moved = _changed("#define STATE_TURNING 1u\n", '#include "first.h"\n')(FILES[SOURCE])
    source.write_text(moved, encoding="utf-8")
    header = source.with_name("first.h")
    header.write_text("#define STATE_TURNING 1u\n", encoding="utf-8")
    assert state(path) == "turning"
    header.write_text("#define STATE_TURNING 2u\n", encoding="utf-8")
    _older(header)
    assert state(path) == "done"
    header.write_text("#error not written yet\n", encoding="utf-8")
    _older(header)
    assert "first.h" in refusal(path)


@pytest.mark.req("DES-059", "FW-072")
def test_a_file_added_or_removed_is_noticed_in_subfolders_too(tmp_path: Path) -> None:
    path = lever(tmp_path)
    folder = path.parent / "firmware"
    assert state(path) == "turning"
    (folder / "more").mkdir()
    added = folder / "more" / "first_state.c"
    added.write_text(
        '#include "first_state.h"\nuint8_t lever_first_state(void)\n{\n    return 2u;\n}\n', encoding="utf-8"
    )
    (folder / "more" / "first_state.h").write_text(
        "#include <stdint.h>\nuint8_t lever_first_state(void);\n", encoding="utf-8"
    )
    text = _changed('#include "channels.h"\n', '#include "channels.h"\n#include "more/first_state.h"\n')(FILES[SOURCE])
    text = text.replace(
        "        outputs->state_code = STATE_TURNING;\n", "        outputs->state_code = lever_first_state();\n"
    )
    (folder / "lever.c").write_text(text, encoding="utf-8")
    assert state(path) == "done"
    added.unlink()
    assert "firmware" in refusal(path)
    added.write_text("#error not written yet\n", encoding="utf-8")
    assert "first_state.c" in refusal(path)
    shutil.rmtree(folder / "more")
    (folder / "lever.c").write_text(FILES[SOURCE], encoding="utf-8")
    assert state(path) == "turning"


@pytest.mark.req("FW-072")
@pytest.mark.parametrize("name", ["plain", "a~b (1) & 'c'"])
def test_the_tree_itself_rebuilds_after_an_edited_or_an_added_file(tmp_path: Path, name: str) -> None:
    """CMake and Ninja alone, without the run's digest: the second path is one the shell needs quoted, for which Ninja
    does not find the header list the compiler writes."""
    if os.name == "nt" and name != "plain":
        pytest.skip("cl.exe hands Ninja its headers without a file, and cmd.exe has other rules for these characters")
    folder = lever(tmp_path / name).parent / "firmware"
    out = Path(tempfile.mkdtemp(prefix="fw-"))
    try:
        tree = ["--preset", "host", "-S", str(FIRMWARE), "-B", str(out), "-DMECHSIM_FW_BUILD_TESTS=OFF"]
        done = cmake([*tree, f"-DMECHSIM_FW_APPLICATION={folder.resolve().as_posix()}"])
        assert done.returncode == 0, done.stdout
        assert cmake_build(out, "mechsim_application_native").returncode == 0
        header = folder / "channels.h"
        text = header.read_text(encoding="utf-8")
        header.write_text(f"{text}#error edited\n", encoding="utf-8")
        done = cmake_build(out, "mechsim_application_native")
        assert done.returncode != 0
        assert re.search(r"channels\.h.*edited", done.stdout) is not None, done.stdout
        header.write_text(text, encoding="utf-8")
        (folder / "more.c").write_text("#error added\n", encoding="utf-8")
        done = cmake_build(out, "mechsim_application_native")
        assert done.returncode != 0
        assert re.search(r"more\.c.*added", done.stdout) is not None, done.stdout
    finally:
        shutil.rmtree(out, ignore_errors=True)


@pytest.mark.req("FW-072", "TST-045")
def test_a_build_is_reused_only_while_it_holds_the_same_sources(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Processes of one session share a build (TST-045), and so must not one of the sources as they were."""
    monkeypatch.setattr(core_wiring, "_BUILD_SESSION", ["session"])
    directory, made = tmp_path / "out", []
    content = ["a"]

    def make() -> str:
        made.append(content[0])
        assert not (directory / "leftover").exists()
        directory.mkdir(exist_ok=True)
        (directory / "leftover").write_text(content[0], encoding="utf-8")
        return str(directory / "leftover")

    def ask() -> str:
        return shared_build(directory, make, lambda: content[0])

    assert ask() == ask() == str(directory / "leftover")
    content[0] = "b"
    ask()
    content[0] = "a"
    ask()
    ask()
    assert made == ["a", "b", "a"]

    def fail() -> str:
        raise WiringError("no compiler")

    content[0] = "c"
    with pytest.raises(WiringError, match="no compiler"):
        shared_build(directory, fail, lambda: content[0])
    content[0] = "a"
    directory.mkdir()
    (directory / "leftover").write_text("of the build that failed", encoding="utf-8")
    ask()
    assert made == ["a", "b", "a", "a"]


@pytest.mark.req("FW-072")
def test_sources_that_change_while_they_are_built_are_an_error_and_leave_no_build(tmp_path: Path) -> None:
    content = iter(["before", "after", "after", "after"])
    library = tmp_path / "library"
    library.write_bytes(b"")
    with pytest.raises(WiringError, match="its files changed while they were built: run again"):
        shared_build(tmp_path / "out", lambda: str(library), lambda: next(content))
    assert not (tmp_path / "out.done").exists()
    assert shared_build(tmp_path / "out", lambda: str(library), lambda: next(content)) == str(library)


@pytest.mark.req("DES-059", "FW-072")
@pytest.mark.parametrize("reading", [2, 3], ids=["before the build", "during the build"])
def test_a_file_that_goes_while_the_folder_is_read_is_named_and_leaves_no_build(
    tmp_path: Path, builds: Path, monkeypatch: pytest.MonkeyPatch, reading: int
) -> None:
    """The folder is read by the check, then for the digest before the build and after it: the file is listed and gone
    before it is opened."""
    path = lever(tmp_path)
    source = path.parent / "firmware" / "lever.c"
    reads = []

    def listed(folder: Path) -> list[Path]:
        found = application_files(folder)
        reads.append(folder)
        if len(reads) == reading:
            source.unlink()
        return found

    with monkeypatch.context() as patch:
        patch.setattr(application, "application_files", listed)
        said = refusal(path)
    folder = source.parent.resolve()
    assert said.startswith(f"firmware load failed: the C files in {folder}: {folder / 'lever.c'} cannot be read: ")
    assert list(builds.glob("*.done")) == []
    source.write_text(FILES[SOURCE], encoding="utf-8")
    assert state(path) == "turning"


@pytest.mark.req("DES-059")
def test_the_digest_of_a_folder_tells_names_from_contents(tmp_path: Path) -> None:
    def digest(files: dict[str, bytes]) -> str:
        folder = Path(tempfile.mkdtemp(dir=tmp_path))
        for name, data in files.items():
            (folder / name).parent.mkdir(parents=True, exist_ok=True)
            (folder / name).write_bytes(data)
        return application_digest(folder)

    seen = [
        {"a.c": b"xy"},
        {"a.c": b"x"},
        {"a.cx": b"y"},
        {"a.c": b"x", "b.c": b"y"},
        {"a.c": b"xb.cy"},
        {"b/a.c": b"xy"},
    ]
    assert len({digest(files) for files in seen}) == len(seen)
    assert digest(seen[3]) == digest(dict(reversed(list(seen[3].items()))))


@pytest.mark.req("TST-046")
def test_the_run_cache_of_the_tests_keys_a_run_by_the_machines_firmware(tmp_path: Path) -> None:
    """`content_key` reads every file beside the design, the firmware's folder with them."""
    path = lever(tmp_path)

    def key() -> str:
        return content_key(path.parent / "cases" / "L1.yaml", designs_root=tmp_path)

    keys = [key()]
    source = path.parent / "firmware" / "lever.c"
    source.write_text(IDLE(FILES[SOURCE]), encoding="utf-8")
    keys.append(key())
    (source.parent / "more").mkdir()
    (source.parent / "more" / "a.h").write_text("", encoding="utf-8")
    keys.append(key())
    assert len(set(keys)) == 3


# ===== What the build refuses ===========================================


def _with(line: str) -> Edit:
    return _changed('#include "channels.h"\n', f'#include "channels.h"\n{line}\n')


FOREIGN: dict[str, tuple[Edit, str]] = {
    "a C library": (_with("#include <stdio.h>"), "rejected include <stdio.h>"),
    "the shipped arm by a path": (_with('#include "../../../arm_config.h"'), "rejected include"),
    "the shipped arm by its folder": (_with('#include "arm/arm_config.h"'), 'rejected include "arm/arm_config.h"'),
    "the shipped arm by its place": (
        _with(f'#include "{(FIRMWARE / "app" / "arm" / "arm_config.h").as_posix()}"'),
        "rejected include",
    ),
}
REFUSED: dict[str, tuple[Edit, str]] = {
    **FOREIGN,
    "a warning": (_changed("    (void)inputs;\n", ""), "inputs"),
    "a syntax error": (_changed("    g_pulses_sent = 0u;\n", "    g_pulses_sent = ;\n"), "error"),
}


@pytest.mark.req("FW-005", "FW-006", "FW-008", "FW-072")
@pytest.mark.parametrize("name", list(REFUSED))
def test_the_host_build_refuses_the_folder_as_it_does_the_shipped_applications(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    """The build's own check, with the one a run asks before it (`include_problems`) taken away."""
    monkeypatch.setattr(application, "include_problems", lambda *_: [])
    edit, words = REFUSED[name]
    path = lever(tmp_path, edit)
    said = refusal(path)
    assert said.startswith(f"firmware host build failed: the C files in {(path.parent / 'firmware').resolve()}: ")
    flat = " ".join(said.split())
    assert "lever.c" in said
    assert words in flat
    code, out, _ = _call("run", path.parent / "cases" / "L1.yaml", "--design", path, "--out", tmp_path / "runs")
    assert code == EXIT_ERROR
    assert "firmware host build failed" in out


@pytest.mark.renode
@pytest.mark.req("FW-005", "FW-006", "FW-008", "FW-072")
@pytest.mark.parametrize("name", list(REFUSED))
def test_the_chips_build_refuses_the_folder_as_it_does_the_shipped_applications(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    require_cross_compiler()
    monkeypatch.setattr(application, "include_problems", lambda *_: [])
    edit, words = REFUSED[name]
    path = lever(tmp_path, edit)
    with pytest.raises(WiringError) as raised:
        core_wiring._target_image(built(path), 1000)
    said = str(raised.value)
    assert said.startswith(f"target firmware build failed: the C files in {(path.parent / 'firmware').resolve()}: ")
    assert "lever.c" in said
    assert words in " ".join(said.split())


@pytest.mark.req("FW-006", "DES-058", "DES-059")
@pytest.mark.parametrize("name", list(FOREIGN))
def test_a_foreign_include_is_told_by_validate_and_by_the_run_before_anything_is_built(
    tmp_path: Path, builds: Path, name: str
) -> None:
    edit, words = FOREIGN[name]
    path = lever(tmp_path, edit)
    source = (path.parent / "firmware" / "lever.c").resolve()
    written = enumerate(source.read_text(encoding="utf-8").splitlines(), 1)
    number = next(at for at, line in written if "stdio.h" in line or "arm_config" in line)
    (line,) = problems(path)
    assert line.startswith(f"firmware.application: 'firmware': {source.as_posix()}:{number}: {words}")
    assert "application code includes 'mechsim_board.h', float.h, " in line
    assert refusal(path) == line
    case = path.parent / "cases" / "L1.yaml"
    code, out, _ = _call("run", case, "--design", path, "--out", tmp_path / "runs")
    assert code == EXIT_ERROR
    assert line in out
    assert list(builds.glob("*.done")) == []


@pytest.mark.req("DES-058", "DES-059")
@pytest.mark.parametrize("target", ["nothing.h", "/no/such/place/far.h", "gone.h"], ids=["beside", "outside", "itself"])
def test_a_link_to_nothing_is_told_by_its_path(tmp_path: Path, target: str) -> None:
    """The build lists it and stops at reading it."""
    path = lever(tmp_path)
    _link(path.parent / "firmware" / "gone.h", Path(target))
    (line,) = problems(path)
    assert line.startswith("firmware.application: 'firmware': 'gone.h' is a link to nothing, ")
    assert line.endswith(": remove it, or put the file itself there")
    assert refusal(path) == line


@pytest.mark.req("FW-006", "DES-058")
def test_the_include_rule_is_asked_of_the_shipped_tree_alone(tmp_path: Path) -> None:
    """Whether another firmware tree holds a design's folder to the rule is not known."""
    path = lever(tmp_path, FOREIGN["a C library"][0])
    design = load_design(path, default_registry())
    assert application_problems(design, None) == []
    assert application_problems(design, None, tmp_path / "firmware") == []
    assert len(application_problems(design, None, FIRMWARE)) == 1


NO_INIT = _changed("void mechsim_app_init(void)", "void lever_init(void);\nvoid lever_init(void)")
OTHER = "uint8_t lever_other(void);\nuint8_t lever_other(void)\n{\n    return 1u;\n}\n"


@pytest.mark.req("DES-059", "FW-072")
def test_a_folder_without_the_entry_points_is_named_with_the_one_that_is_missing(tmp_path: Path) -> None:
    said = refusal(lever(tmp_path / "one", NO_INIT))
    folder = (tmp_path / "one" / "lever" / "firmware").resolve()
    assert said.startswith(
        f"firmware load failed: the C files in {folder} define no mechsim_app_init, which the simulator"
    )
    said = refusal(lever(tmp_path / "two", lambda _: f'#include "mechsim_board.h"\n{OTHER}'))
    folder = (tmp_path / "two" / "lever" / "firmware").resolve()
    assert said.startswith(f"firmware load failed: the C files in {folder} define no mechsim_app_")


@pytest.mark.renode
@pytest.mark.req("DES-059", "FW-072")
def test_the_chips_build_names_every_entry_point_that_is_missing(tmp_path: Path) -> None:
    require_cross_compiler()
    path = lever(tmp_path, lambda _: f'#include "mechsim_board.h"\n{OTHER}')
    with pytest.raises(WiringError) as raised:
        core_wiring._target_image(built(path), 1000)
    said = str(raised.value).split(", which the simulator calls")[0]
    assert said.startswith(
        f"target firmware build failed: the C files in {(path.parent / 'firmware').resolve()} define no "
    )
    assert set(re.findall(r"mechsim_app_\w+", said)) >= {"mechsim_app_init", "mechsim_app_tick"}


@pytest.mark.req("FW-072")
def test_an_empty_folder_is_never_built_as_the_reference_stub(tmp_path: Path) -> None:
    """The tree's own function takes the stub for an application without sources; handed over by hand here, since the
    run asks before it."""
    (tmp_path / "empty").mkdir()
    out = tmp_path / "out"
    done = cmake(
        ["--preset", "host", "-S", str(FIRMWARE), "-B", str(out), f"-DMECHSIM_FW_APPLICATION={tmp_path}/empty"]
    )
    assert done.returncode != 0
    assert "holds no C source file" in " ".join(done.stdout.split())


# ===== Paths ============================================================


@pytest.mark.req("DES-059", "FW-072", "CTL-007")
@pytest.mark.parametrize(
    "name",
    [
        "my machines",
        "Hebelübung",
        pytest.param("机器 a", marks=pytest.mark.skipif(os.name == "nt", reason="not every code page has these")),
        pytest.param(
            "/".join(["m" * 200] * 5),
            marks=pytest.mark.skipif(
                os.name == "nt", reason="Windows' compiler takes 259 characters, refused in words"
            ),
        ),
    ],
    ids=["space", "umlaut", "other script", "1000 characters"],
)
def test_a_machine_in_any_ordinary_folder_runs(tmp_path: Path, name: str) -> None:
    path = lever(tmp_path / name)
    assert problems(path) == []
    assert state(path) == "turning"


@pytest.mark.skipif(
    os.name == "nt", reason="Windows takes none of these characters in a name but ';', '[', ']' and '$'"
)
@pytest.mark.req("DES-059", "FW-072")
@pytest.mark.parametrize("character", list(';[]"\\|*?$\n'))
def test_a_path_cmake_does_not_take_is_refused_in_words_before_it_runs(
    tmp_path: Path, builds: Path, character: str
) -> None:
    path = lever(tmp_path / f"a{character}b")
    (line,) = problems(path)
    assert line.startswith(f"firmware.application: 'firmware': the build cannot take {character!a} in a path: rename")
    assert refusal(path) == line
    path = lever(tmp_path / "c")
    shutil.copy(path.parent / "firmware" / "lever.c", path.parent / "firmware" / f"a{character}b.h")
    (line,) = problems(path)
    assert f"cannot take {character!a} in a file name" in line
    assert refusal(path) == line
    assert list(builds.glob("mechsim_application*")) == []


@pytest.mark.skipif(os.name != "nt", reason="Windows' separators")
@pytest.mark.req("FW-072")
def test_windows_separators_reach_cmake_as_slashes(tmp_path: Path) -> None:
    path = lever(tmp_path)
    assert "\\" in str(path)
    assert "\\" not in core_wiring.firmware_source(built(path)).application.as_posix()  # type: ignore[union-attr]
    assert state(path) == "turning"


# ===== What validate and a run both refuse ==============================


def _agree(path: Path, words: str) -> None:
    """`validate` has one line about the firmware's folder, and a run ends with that line."""
    (line,) = problems(path)
    assert re.search(words, line) is not None, line
    assert refusal(path) == line
    code, _, err = _call("validate", path)
    assert code == EXIT_FAIL
    assert err == f"{path}: {line}\n"
    code, out, _ = _call("run", path.parent / "cases" / "L1.yaml", "--design", path, "--out", path.parent / "runs")
    assert code == EXIT_ERROR
    assert line in out


@pytest.mark.req("DES-058", "DES-059")
def test_a_folder_that_holds_no_firmware_is_named_by_validate_and_by_a_run(tmp_path: Path, builds: Path) -> None:
    path = lever(tmp_path)
    folder = path.parent / "firmware"
    (folder / "lever.c").rename(folder / "lever.txt")
    _agree(path, r"^firmware\.application: 'firmware': no C file \(\*\.c\) in .*firmware: put the firmware's there$")
    shutil.rmtree(folder)
    folder.mkdir()
    _agree(path, r"^firmware\.application: 'firmware': no C file \(\*\.c\) in ")
    folder.rmdir()
    _agree(path, r"^firmware\.application: 'firmware' is no folder in .*lever, the design's own: make it")
    folder.write_text("a file", encoding="utf-8")
    _agree(path, r"^firmware\.application: 'firmware' is no folder in ")
    assert list(builds.glob("mechsim_application*")) == []


def _link(link: Path, target: Path) -> None:
    try:
        link.symlink_to(target, target_is_directory=target.is_dir())
    except OSError as error:
        pytest.skip(f"no links for this user: {error}")


@pytest.mark.req("DES-059")
def test_a_link_out_of_the_designs_folder_is_refused_by_where_it_leads(tmp_path: Path) -> None:
    path = lever(tmp_path)
    folder = path.parent / "firmware"
    elsewhere = tmp_path / "elsewhere"
    folder.rename(elsewhere)
    _link(folder, elsewhere)
    words = f"firmware.application: 'firmware' leads out of the design's folder, to {elsewhere.resolve()}: put"
    with pytest.raises(DesignError, match=re.escape(words)):
        load_design(path, default_registry())
    code, _, err = _call("run", path.parent / "cases" / "L1.yaml", "--design", path, "--out", tmp_path / "runs")
    assert code == EXIT_ERROR
    assert words in err + _
    # A link within the design's folder is one of its folders.
    folder.unlink()
    elsewhere.rename(path.parent / "sources")
    _link(folder, path.parent / "sources")
    assert problems(path) == []
    assert state(path) == "turning"


@pytest.mark.req("DES-059")
def test_a_link_to_a_file_elsewhere_is_refused_by_where_it_leads(tmp_path: Path) -> None:
    path = lever(tmp_path)
    source = path.parent / "firmware" / "lever.c"
    source.rename(tmp_path / "lever.c")
    _link(source, tmp_path / "lever.c")
    _agree(path, f"'lever.c' leads out of the design's folder, to {re.escape(str((tmp_path / 'lever.c').resolve()))}")


@pytest.mark.req("DES-059")
@pytest.mark.parametrize("value", ["/abs/firmware", "../firmware", "firmware/../../x", "a b", "a\\b", "", ".", "./."])
def test_the_field_is_a_folder_of_the_designs_own(tmp_path: Path, value: str) -> None:
    path = lever(tmp_path)
    text = _changed(APPLICATION, f"  application: '{value}'\n")(FILES[DESIGN])
    path.write_text(text, encoding="utf-8")
    with pytest.raises(DesignError, match=r"firmware\.application"):
        load_design(path, default_registry())


@pytest.mark.req("DES-059", "REC-013")
def test_a_design_read_from_no_file_loads_and_is_refused_when_it_is_run(tmp_path: Path) -> None:
    data = yaml_loader().load(FILES[DESIGN])
    design = Design.model_validate(data)
    assert len(body_geometry(FILES[DESIGN].encode())) == 3
    (line,) = design_problems(design, default_registry())
    assert line.startswith(
        "firmware.application: 'firmware' is a folder beside the design file, and this design was not"
    )
    with pytest.raises(WiringError) as raised:
        firmware_source(build(design, default_registry(), design_materials(design)))
    assert str(raised.value) == line


@pytest.mark.req("DES-059", "FAC-008")
def test_an_archive_is_replayed_without_the_machines_folder(tmp_path: Path) -> None:
    path = lever(tmp_path)
    case = path.parent / "cases" / "L1.yaml"
    assert _call("run", case, "--design", path, "--out", tmp_path / "runs")[0] == EXIT_PASS
    shutil.rmtree(path.parent)
    code, out, err = _call("replay", tmp_path / "runs" / "L1-seed1.h5")
    assert (code, err) == (EXIT_PASS, "")
    assert "case L1, design lever 0.1.0" in out


# ===== channels.h =======================================================


@pytest.mark.req("DES-058", "DES-059", "FAC-024")
def test_a_header_from_before_the_designs_last_change_is_refused_until_it_is_written_again(tmp_path: Path) -> None:
    """The pins of enable and dir exchanged: with the old header the firmware would enable what it means to turn."""
    path = lever(tmp_path)
    text = FILES[DESIGN]
    lines = [line for line in text.splitlines(keepends=True) if "mode: digital_output" in line]
    assert len(lines) == 2
    path.write_text(text.replace("".join(lines), "".join(reversed(lines))), encoding="utf-8")
    _agree(
        path, r"channels\.h is not what the design makes now.*write it again with 'mechsim channels .*design\.yaml'$"
    )
    held = path.parent / "firmware" / "channels.h"
    before = held.read_text(encoding="utf-8")
    assert "MECHSIM_CH_LEVER_DRIVER_DIR 0 " in before
    code, out, err = _call("channels", path)
    assert (code, err) == (EXIT_PASS, "")
    assert out == f"{held.as_posix()}: written, changed\n"
    assert "MECHSIM_CH_LEVER_DRIVER_DIR 1 " in held.read_text(encoding="utf-8")
    case = path.parent / "cases" / "L1.yaml"
    code, out, err = _call("run", case, "--design", path, "--out", tmp_path / "runs")
    assert (code, err) == (EXIT_PASS, ""), out


@pytest.mark.req("DES-058", "DES-059", "FAC-024")
@pytest.mark.parametrize("name", ["inc/channels.h", "pins.h"])
def test_a_generated_header_is_compared_wherever_it_lies_in_the_folder(tmp_path: Path, name: str) -> None:
    path = lever(tmp_path, _changed('#include "channels.h"\n', f'#include "{name}"\n'))
    folder = path.parent / "firmware"
    (folder / "channels.h").unlink()
    assert _call("channels", path, "--out", folder / name)[0] == EXIT_PASS
    assert problems(path) == []
    assert state(path) == "turning"
    path.write_text(_changed("pin: PJ1", "pin: PJ2")(FILES[DESIGN]), encoding="utf-8")
    held = re.escape(str((folder / name).resolve()))
    _agree(path, rf"{held} is not what the design makes now.*'mechsim channels .*design\.yaml --out {held}'$")
    assert _call("channels", path, "--out", folder / name)[0] == EXIT_PASS
    assert state(path) == "turning"


@pytest.mark.req("DES-058", "DES-059")
@pytest.mark.parametrize("name", ["channels.h", "pins.h"])
def test_a_byte_order_mark_hides_no_stale_header_and_makes_a_fresh_one_no_other(tmp_path: Path, name: str) -> None:
    path = lever(tmp_path)
    held = path.parent / "firmware" / name
    made = (path.parent / "firmware" / "channels.h").read_bytes()
    held.write_bytes(b"\xef\xbb\xbf" + made)
    assert problems(path) == []
    for stale in (b"\xef\xbb\xbf", b"\xef\xbb\xbf\r\n", b"\n"):
        held.write_bytes(stale + made.replace(b"PJ0", b"PJ2"))
        assert len(problems(path)) == 1


@pytest.mark.req("DES-059")
def test_a_header_of_the_firmwares_own_is_not_compared(tmp_path: Path) -> None:
    path = lever(tmp_path)
    (path.parent / "firmware" / "inc").mkdir()
    for name in ("pins.h", "inc/channels.h"):
        (path.parent / "firmware" / name).write_text("/* mine */\n", encoding="utf-8")
    assert problems(path) == []


@pytest.mark.req("DES-058", "DES-059")
def test_line_endings_and_a_last_newline_are_no_change_and_a_folder_without_the_header_is_taken(tmp_path: Path) -> None:
    path = lever(tmp_path)
    held = path.parent / "firmware" / "channels.h"
    made = held.read_bytes()
    stale = "channels.h is not what the design makes now"
    design = load_design(path, default_registry())
    header = design_channels_header(design, default_registry())
    assert header is not None
    assert made == header.encode()
    for same in (made.replace(b"\n", b"\r\n"), made.rstrip(b"\n"), made + b"\n", made.replace(b"\n", b"\r\n")[:-2]):
        held.write_bytes(same)
        assert application_problems(design, header) == []
        assert problems(path) == []
    for other in (
        made.replace(b"PJ0", b"PJ2"),
        made.replace(b"0.1.0", b"0.1.1"),
        b"",
        b"\n" + made,
        made[:-10],
        b"\xff",
    ):
        held.write_bytes(other)
        assert len(application_problems(design, header)) == 1
        assert len([line for line in problems(path) if stale in line]) == 1
    held.unlink()
    (line,) = problems(path)
    assert 'rejected include "channels.h": write it with ' in line, "the source includes a header that is not there"
    assert f"mechsim channels {path}" in line
    assert refusal(path) == line
    source = path.parent / "firmware" / "lever.c"
    source.write_text('#include "mechsim_board.h"\n', encoding="utf-8")
    assert problems(path) == []


@pytest.mark.req("DES-058", "DES-059")
def test_a_design_the_builder_refuses_is_told_so_and_not_of_its_header(tmp_path: Path) -> None:
    path = lever(tmp_path)
    text = _changed("consumers: [lever_driver]", "consumers: []")(FILES[DESIGN])
    path.write_text(text, encoding="utf-8")
    lines = problems(path)
    assert len(lines) >= 1
    assert all("channels.h" not in line for line in lines)
    code, _, err = _call("channels", path)
    assert code == EXIT_ERROR
    assert err.startswith(f"error: {path}: rail 'motor_power': declared consumers do not match the wiring")


@pytest.mark.req("DES-058", "DES-059")
def test_every_fault_of_the_folder_is_named_at_once_with_the_designs_others(tmp_path: Path) -> None:
    path = lever(tmp_path)
    folder = path.parent / "firmware"
    (folder / "lever.c").unlink()
    (folder / "channels.h").write_text("/* old */\n", encoding="utf-8")
    path.write_text(_changed("  state_codes: {1: turning, 2: done}\n", "")(FILES[DESIGN]), encoding="utf-8")
    lines = problems(path)
    assert [line.split(":")[0] for line in lines] == ["firmware.state_codes"] + ["firmware.application"] * 2


@pytest.mark.req("FAC-024", "INV-021")
def test_the_command_writes_the_builders_header_with_lf_wherever_it_is_told(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    for name in ("arm", "gantry"):
        path = ROOT / "designs" / name / "design.yaml"
        out = tmp_path / "new folder" / f"{name}.h"
        for said in ("written, a new file", "up to date, not written"):
            assert _call("channels", path, "--out", out) == (EXIT_PASS, f"{out.as_posix()}: {said}\n", "")
        assert out.read_bytes() == (FIRMWARE / "app" / name / "channels.h").read_bytes().replace(b"\r\n", b"\n")
        chip = built(path).chip
        assert chip is not None
        assert out.read_bytes() == chip.channels_header.encode()
        out.write_bytes(out.read_bytes().replace(b"\n", b"\r\n"))
        assert _call("channels", path, "--out", out) == (EXIT_PASS, f"{out.as_posix()}: written, changed\n", "")
        assert b"\r" not in out.read_bytes()


@pytest.mark.req("FAC-024")
def test_the_command_makes_the_folder_and_writes_beside_the_design_and_nowhere_else(tmp_path: Path) -> None:
    path = tmp_path / "lever" / "design.yaml"
    path.parent.mkdir()
    path.write_text(FILES[DESIGN], encoding="utf-8")
    assert _call("channels", path)[0] == EXIT_PASS
    found = sorted(item.relative_to(tmp_path).as_posix() for item in tmp_path.rglob("*"))
    assert found == ["lever", "lever/design.yaml", "lever/firmware", "lever/firmware/channels.h"]


@pytest.mark.req("FAC-024")
def test_the_command_refuses_in_words_and_writes_nothing(tmp_path: Path) -> None:
    path = lever(tmp_path)
    source = path.parent / "firmware" / "lever.c"
    arm = ROOT / "designs" / "arm" / "design.yaml"
    pendulum = ROOT / "designs" / "pendulum" / "design.yaml"
    broken = tmp_path / "broken.yaml"
    broken.write_text("name: lever\n", encoding="utf-8")
    cases: list[tuple[tuple[object, ...], str]] = [
        ((tmp_path / "none.yaml",), "none.yaml: no such design file"),
        ((broken,), "broken.yaml: version"),
        ((arm,), "no 'firmware.application' to write channels.h to: add it, or give --out"),
        ((pendulum, "--out", tmp_path / "p.h"), "no channels without a 'firmware' block"),
        ((path, "--out", source), "exists and is not a generated channels.h; not overwritten"),
        ((path, "--out", path.parent), "lever: "),
    ]
    before = {item: item.read_bytes() for item in tmp_path.rglob("*") if item.is_file()}
    for words, expected in cases:
        code, out, err = _call("channels", *words)
        assert (code, out) == (EXIT_ERROR, ""), words
        assert err.startswith("error: ")
        assert expected in err
    assert {item: item.read_bytes() for item in tmp_path.rglob("*") if item.is_file()} == before


@pytest.mark.req("FAC-024", "DES-059")
def test_the_command_does_not_write_through_a_link_out_of_the_designs_folder(tmp_path: Path) -> None:
    path = lever(tmp_path)
    held = path.parent / "firmware" / "channels.h"
    held.unlink()
    outside = tmp_path / "notes.txt"
    outside.write_text("mine", encoding="utf-8")
    _link(held, outside)
    code, _, err = _call("channels", path)
    assert code == EXIT_ERROR
    assert f"leads out of the design's folder, to {outside.resolve()}" in err
    assert outside.read_text(encoding="utf-8") == "mine"


@pytest.mark.req("FAC-024")
def test_the_command_refuses_a_link_as_the_file_to_write(tmp_path: Path) -> None:
    """To no file, to a generated header and to another text: nothing is written behind any of them."""
    path = lever(tmp_path)
    header = path.parent / "firmware" / "channels.h"
    header.write_bytes(header.read_bytes() + b"\n")
    text = tmp_path / "notes.txt"
    text.write_text("mine", encoding="utf-8")
    before = {item: item.read_bytes() for item in tmp_path.rglob("*") if item.is_file()}
    for number, target in enumerate((tmp_path / "none.h", header, text)):
        link = tmp_path / f"link{number}.h"
        _link(link, target)
        code, out, err = _call("channels", path, "--out", link)
        assert (code, out) == (EXIT_ERROR, "")
        assert err.startswith(f"error: {link}: is a link, to {target.resolve()}: ")
        link.unlink()
    assert {item: item.read_bytes() for item in tmp_path.rglob("*") if item.is_file()} == before


@pytest.mark.req("CTL-007")
def test_the_request_names_no_folder_unless_it_is_given_one() -> None:
    request = core.HostBuildRequest()
    assert request.application == ""
    request.application = "/machines/Hebelübung"
    assert request.application == "/machines/Hebelübung"

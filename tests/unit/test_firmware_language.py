"""The language of the firmware tree: application code in C11 (FW-001), C++ only behind a C interface (FW-002)."""

from __future__ import annotations

import re
from collections.abc import Iterator
from pathlib import Path

import pytest

from tests.unit.firmware_support import (
    FIRMWARE,
    PROBE,
    SHIPPED_APPS,
    CompileLine,
    application_sources,
    build,
    compile_lines,
    configured,
    copy_tree,
    require_cross_compiler,
)

C11 = re.compile(r"-std=c11|[-/]std:c11")


# ===== FW-001 ===========================================================
def not_c11(lines: list[CompileLine]) -> list[str]:
    """Each application source a preset compiles as anything but plain C11: another suffix, no standard option, more
    than one, or one that is not C11 (`gnu11` turns the compiler's extensions on)."""
    problems: list[str] = []
    for line in lines:
        if not line.is_application():
            continue
        standards = line.standards()
        if not line.source.endswith(".c") or any(argument in ("-x", "/TP") for argument in line.arguments):
            problems.append(f"{line.target}: {line.source} is not compiled as C")
        if len(standards) != 1 or C11.fullmatch(standards[0]) is None:
            problems.append(f"{line.target}: {line.source} compiled with {standards}")
    return problems


@pytest.fixture(scope="module")
def host(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, Path]:
    """A copy of the firmware tree and its host preset's build directory, the reference stub built once."""
    directory = tmp_path_factory.mktemp("language")
    tree = copy_tree(directory)
    out = directory / "host"
    configured(tree, "host", out)
    result = build(out, "mechsim_fw_app")
    assert result.returncode == 0, result.stdout
    return tree, out


@pytest.mark.req("FW-001")
def test_fw_001_the_host_preset_compiles_every_application_source_as_c11(host: tuple[Path, Path]) -> None:
    tree, out = host
    lines = compile_lines(tree, out)
    for app in SHIPPED_APPS:
        assert application_sources(lines, app), app
        assert application_sources(lines, f"{app}_native") == application_sources(lines, app)
    compiled = {line.source for line in lines if line.is_application()}
    written = {path.relative_to(FIRMWARE).as_posix() for path in (FIRMWARE / "app").rglob("*.c")}
    assert compiled == written - {PROBE}
    assert not_c11(lines) == []


@pytest.mark.req("FW-001")
@pytest.mark.renode
@pytest.mark.parametrize("preset", ["arm-none-eabi", "stm32h7"])
def test_fw_001_the_target_presets_compile_every_application_source_as_c11(preset: str, tmp_path: Path) -> None:
    require_cross_compiler()
    lines = configured(FIRMWARE, preset, tmp_path / preset)
    for app in SHIPPED_APPS:
        assert application_sources(lines, app), app
    assert not_c11(lines) == []


@pytest.mark.req("FW-001")
@pytest.mark.parametrize(
    "arguments",
    [
        ("cc", "-c", "app/main_tick.c"),
        ("cc", "-std=gnu11", "-c", "app/main_tick.c"),
        ("cc", "-std=c2x", "-c", "app/main_tick.c"),
        ("cc", "-std=c99", "-c", "app/main_tick.c"),
        ("cc", "-std=c11", "-std=gnu17", "-c", "app/main_tick.c"),
        ("cc", "-std=c11", "-x", "c++", "-c", "app/main_tick.c"),
        ("cl", "/std:c17", "/c", "app/main_tick.c"),
    ],
)
def test_fw_001_another_standard_is_found(arguments: tuple[str, ...]) -> None:
    assert not_c11([CompileLine("mechsim_fw_app", "app/main_tick.c", arguments)]) != []


@pytest.mark.req("FW-001")
def test_fw_001_a_cxx_source_is_found() -> None:
    line = CompileLine("mechsim_fw_app", "app/main_tick.cpp", ("c++", "-std=c11", "-c", "app/main_tick.cpp"))
    assert not_c11([line]) == ["mechsim_fw_app: app/main_tick.cpp is not compiled as C"]


def _with_line(tree: Path, out: Path, line: str) -> tuple[int, str]:
    """The reference stub rebuilt with `line` at its end, then restored."""
    source = tree / "app" / "main_tick.c"
    original = source.read_bytes()
    source.write_bytes(original + f"\n{line}\n".encode())
    try:
        result = build(out, "mechsim_fw_app")
    finally:
        source.write_bytes(original)
    return result.returncode, result.stdout


@pytest.mark.req("FW-001")
def test_fw_001_the_host_build_takes_c11_and_refuses_later_or_extended_c(host: tuple[Path, Path]) -> None:
    """A C11 construct (a static assertion over a generic selection) builds; `constexpr` (C23) and `typeof` (C23, and
    an extension before it) do not."""
    tree, out = host
    code, output = _with_line(tree, out, '_Static_assert(_Generic((uint8_t)1, uint8_t: 1, default: 0) == 1, "C11");')
    assert code == 0, output
    for later in ("static constexpr uint32_t mechsim_c23 = 1u;", "extern typeof(uint32_t) mechsim_c23;"):
        code, output = _with_line(tree, out, later)
        assert code != 0, later
        assert "main_tick.c" in output, later
        assert "firmware_include_check failed" not in output


# ===== FW-002 ===========================================================
CXX_SUFFIXES = frozenset({".cpp", ".cc", ".cxx", ".c++", ".C", ".hpp", ".hh", ".hxx", ".h++", ".ipp", ".tpp", ".inl"})
COMMENTS = re.compile(r"/\*.*?\*/|//[^\n]*", re.DOTALL)
CXX_ONLY_BLOCK = re.compile(
    r"^[ \t]*#[ \t]*if(?:def[ \t]+|[ \t]+defined[ \t]*\(?[ \t]*)__cplusplus\b.*?^[ \t]*#[ \t]*endif\b",
    re.DOTALL | re.MULTILINE,
)
CXX_TEXT = re.compile(r'^[ \t]*(?:(?:class|namespace|template|using)\b|extern[ \t]*"C")', re.MULTILINE)
INCLUDED = re.compile(r'^[ \t]*#[ \t]*include[ \t]*[<"]([^>"]+)[>"]', re.MULTILINE)


def _sources(tree: Path) -> Iterator[Path]:
    """The firmware tree's files outside its host tests (Catch2) and build output."""
    for path in sorted(tree.rglob("*")):
        if path.is_file() and path.relative_to(tree).parts[0] not in ("tests", "build"):
            yield path


def _code(path: Path) -> str:
    return COMMENTS.sub(" ", path.read_text(encoding="utf-8", errors="replace"))


def _is_c_interface(header: Path) -> bool:
    """A header C and C++ both read: C linkage declared for C++ only, and nothing of C++ outside that block."""
    code = _code(header)
    if CXX_TEXT.search(CXX_ONLY_BLOCK.sub("", code)) is not None:
        return False
    return any('extern "C"' in block for block in CXX_ONLY_BLOCK.findall(code))


def cxx_outside_a_c_interface(tree: Path) -> list[str]:
    """Each C++ file whose directory (its module) offers no C interface header, each C or C++ file outside a module
    that includes one of its C++ headers, and each C source or header that carries C++ itself."""
    problems: list[str] = []
    cxx: list[Path] = []
    plain: list[Path] = []
    for path in _sources(tree):
        if path.suffix in CXX_SUFFIXES:
            cxx.append(path)
        elif path.suffix in (".c", ".h"):
            plain.append(path)
    for path in cxx:
        headers = [other for other in plain if other.suffix == ".h" and other.parent == path.parent]
        if not any(_is_c_interface(header) for header in headers):
            problems.append(f"{path.relative_to(tree).as_posix()}: C++ in a module with no C interface header")
    names = {path.name: path.parent for path in cxx}
    for path in [*plain, *cxx]:
        for included in INCLUDED.findall(_code(path)):
            module = names.get(included.rsplit("/", 1)[-1])
            if module is not None and (module != path.parent or path.suffix in (".c", ".h")):
                problems.append(f"{path.relative_to(tree).as_posix()}: includes the C++ header {included}")
    for path in plain:
        if CXX_TEXT.search(CXX_ONLY_BLOCK.sub("", _code(path))) is not None:
            problems.append(f"{path.relative_to(tree).as_posix()}: C++ in a C file")
    return problems


@pytest.mark.req("FW-002")
def test_fw_002_the_shipped_tree_holds_no_cxx_outside_a_c_interface() -> None:
    walked = {path.relative_to(FIRMWARE).as_posix() for path in _sources(FIRMWARE)}
    assert {"app/main_tick.c", "app/gantry/gantry.c", "app/arm/arm.c", "board/stm32h7/board.c"} <= walked
    assert cxx_outside_a_c_interface(FIRMWARE) == []


@pytest.mark.req("FW-002")
def test_fw_002_no_preset_compiles_a_cxx_source_in_an_application(host: tuple[Path, Path]) -> None:
    tree, out = host
    assert {Path(line.source).suffix for line in compile_lines(tree, out)} == {".c"}


C_INTERFACE = (
    '#pragma once\n#include <stdint.h>\n#ifdef __cplusplus\nextern "C" {\n#endif\n'
    "int32_t filter_step(int32_t sample);\n#ifdef __cplusplus\n}\n#endif\n"
)


@pytest.mark.req("FW-002")
@pytest.mark.parametrize(
    ("files", "problems"),
    [
        ({"filter.h": C_INTERFACE, "filter.cpp": '#include "filter.h"\n'}, []),
        (
            {
                "filter.h": C_INTERFACE,
                "filter.cpp": '#include "filter.h"\n#include "state.hpp"\n',
                "state.hpp": "class State {};\n",
                "../main_loop.c": '#include "filter/filter.h"\n',
            },
            [],
        ),
        ({"filter.cpp": "int step();\n"}, ["app/filter/filter.cpp: C++ in a module with no C interface header"]),
        (
            {"filter.cpp": "int step();\n", "filter.h": "int step(void);\n"},
            ["app/filter/filter.cpp: C++ in a module with no C interface header"],
        ),
        (
            {"filter.cpp": "int step();\n", "../filter.h": C_INTERFACE},
            ["app/filter/filter.cpp: C++ in a module with no C interface header"],
        ),
        (
            {"filter.cpp": "", "filter.h": C_INTERFACE + "class Filter;\n"},
            [
                "app/filter/filter.cpp: C++ in a module with no C interface header",
                "app/filter/filter.h: C++ in a C file",
            ],
        ),
        (
            {"filter.h": C_INTERFACE, "state.hpp": "class State {};\n", "../loop.c": '#include "filter/state.hpp"\n'},
            ["app/loop.c: includes the C++ header filter/state.hpp"],
        ),
        ({"filter.h": "namespace filter {}\n"}, ["app/filter/filter.h: C++ in a C file"]),
    ],
    ids=[
        "module behind a C header",
        "module with a private C++ header",
        "no header",
        "header without C linkage",
        "header in another directory",
        "C++ in the interface header",
        "C++ header used outside",
        "C++ in a C header",
    ],
)
def test_fw_002_a_cxx_file_needs_its_module_c_interface(
    files: dict[str, str], problems: list[str], tmp_path: Path
) -> None:
    tree = copy_tree(tmp_path)
    module = tree / "app" / "filter"
    module.mkdir()
    for name, text in files.items():
        (module / name).resolve().write_text(text, encoding="utf-8")
    assert cxx_outside_a_c_interface(tree) == problems

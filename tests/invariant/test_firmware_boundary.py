"""The board interface as the firmware's only coupling (invariant 8): what application code includes (FW-005), the host
build refusing anything else (FW-006), and vendor HAL code under `firmware/board/<chip>/` only (FW-012).

FW-005 is decided here from the sources by a reader of its own (`includes`: trigraphs replaced, splices joined, comments
dropped, digraphs read as C reads them), not by `firmware/cmake/include_check.cmake`, whose refusals FW-006 tests by
building. The check refuses unread what a compiler could read otherwise than it does; the reader here reads it."""

from __future__ import annotations

import re
import shutil
from collections.abc import Iterator
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT
from tests.unit.firmware_support import (
    FIRMWARE,
    SHIPPED_APPS,
    build,
    compile_lines,
    configure,
    configured,
    copy_tree,
)

APP = FIRMWARE / "app"
BOARD_HEADER = ROOT / "board_interface" / "mechsim_board.h"

# ===== FW-005: what application code includes ===========================
# C11 clause 4 paragraph 6: the headers a freestanding implementation provides, no library behind them.
FREESTANDING = frozenset(
    {
        "float.h",
        "iso646.h",
        "limits.h",
        "stdalign.h",
        "stdarg.h",
        "stdbool.h",
        "stddef.h",
        "stdint.h",
        "stdnoreturn.h",
    }
)
TRIGRAPHS = {"=": "#", "/": "\\", "'": "^", "(": "[", ")": "]", "!": "|", "<": "{", ">": "}", "-": "~"}
TRIGRAPH = re.compile(r"\?\?([=/'()!<>-])")
SPLICE = re.compile(r"\\[^\S\n]*\n")
# A quote left open ends with its line; a header name in a condition is no comment and knows no escape.
COMMENT_OR_LITERAL = re.compile(
    r"""\([ \t]*<[^>\n]*>|__has_\w+[ \t]*\([ \t]*"[^"\n]*"|"""
    r""""(?:\\[^\n]|[^"\\\n])*"?|'(?:\\[^\n]|[^'\\\n])*'?|/\*.*?\*/|//[^\n]*""",
    re.DOTALL,
)
DIRECTIVE = re.compile(r"^\s*(?:#|%:)[^\S\n]*(include|include_next|import|embed)\b[ \t]*(.*?)\s*$", re.MULTILINE)


def includes(text: str) -> list[str]:
    """Each directive that brings a file into C source, as `<name>` or `"name"`, or whole when it is neither (a macro,
    `#include_next`, `#import`): translation phases 1 to 3 first, so a trigraph, splice or comment hides none."""

    def drop(match: re.Match[str]) -> str:
        if match.group(0).startswith("/"):
            return " "
        return match.group(0)

    found: list[str] = []
    spliced = SPLICE.sub("", TRIGRAPH.sub(lambda match: TRIGRAPHS[match.group(1)], text.replace("\0", " ")))
    for word, operand in DIRECTIVE.findall(COMMENT_OR_LITERAL.sub(drop, spliced)):
        if word == "include" and re.fullmatch(r'<[^>]+>|"[^"]+"', operand) is not None:
            found.append(operand)
        else:
            found.append(f"#{word} {operand}")
    return found


def files_of(root: Path) -> list[Path]:
    return sorted(path for path in root.rglob("*") if path.is_file())


def foreign_includes(app_root: Path) -> list[str]:
    """Each include in a file under the application root, whatever its suffix, that is not the board interface header,
    a freestanding C11 header or a file of the application root itself; and each file there that takes the board
    interface header's name."""
    problems: list[str] = []
    for path in files_of(app_root):
        where = path.relative_to(app_root).as_posix()
        if path.name == BOARD_HEADER.name:
            problems.append(f"{where}: shadows the board interface header")
        for operand in includes(path.read_text(encoding="utf-8-sig")):
            name = operand[1:-1]
            if name == BOARD_HEADER.name or name in FREESTANDING:
                continue
            local = (path.parent / name).resolve()
            if operand.startswith('"') and local.is_relative_to(app_root.resolve()) and local.is_file():
                continue
            problems.append(f"{where}: {operand}")
    return problems


@pytest.fixture(scope="module")
def host(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, Path]:
    """A copy of the firmware tree with its host preset configured and every shipped application built."""
    directory = tmp_path_factory.mktemp("boundary")
    tree = copy_tree(directory)
    out = directory / "host"
    configured(tree, "host", out)
    result = build(out)
    assert result.returncode == 0, result.stdout
    return tree, out


@pytest.mark.req("FW-005")
def test_fw_005_application_code_includes_the_board_interface_and_nothing_else() -> None:
    sources = [path for path in files_of(APP) if path.suffix == ".c"]
    assert {"main_tick.c", "gantry.c", "imu.c", "arm.c"} <= {path.name for path in sources}
    for path in sources:
        assert f'"{BOARD_HEADER.name}"' in includes(path.read_text(encoding="utf-8")), path.name
    assert foreign_includes(APP) == []


@pytest.mark.req("FW-005")
def test_fw_005_the_build_offers_an_application_the_board_interface_directory_only(host: tuple[Path, Path]) -> None:
    """No other include directory and no forced include reaches an application source, so its `mechsim_board.h` is the
    board interface's."""
    tree, out = host
    lines = [line for line in compile_lines(tree, out) if line.is_application()]
    assert {line.target for line in lines} >= set(SHIPPED_APPS)
    for line in lines:
        assert line.include_directories() == {(tree.parent / "board_interface").resolve()}, line.source
        assert not [a for a in line.arguments if re.match(r"-include|-imacros|[-/]FI", a)], line.source


FOREIGN = {
    "vendor HAL": '#include "stm32h7xx_hal.h"',
    "vendor register header": "#include <stm32h753xx.h>",
    "simulator header": '#include "mechsim/kernel/physics_types.hpp"',
    "path out of the application tree": '#include "../board/stm32h7/board_blocks.h"',
    "hosted C library": "#include <stdio.h>",
    "absolute path": '#include "/usr/include/stdio.h"',
    "macro operand": "#define HEADER <stdio.h>\n#include HEADER",
}
# Forms C reads as an include and a match on the raw text of one line passes over.
HIDDEN = {
    "comment before the directive": "/* first */ #include <stdio.h>",
    "comment inside the directive": "#/**/include <stdio.h>",
    "comment over two lines inside the directive": "# /* first\n */ include <stdio.h>",
    "end of a comment over two lines before it": "/* first\n */ #include <stdio.h>",
    "digraph": "%:include <stdio.h>",
    "spliced line": "#inc\\\nlude <stdio.h>",
    "open bracket in a comment above it": "/* the half-open range [0, 5) */\n#include <stdio.h>",
    "comment opener in a string above it": 'static const char opener[] = "/*";\n#include <stdio.h>',
    "comment opener after a quote left open above it": "#if 0\ndon't /*\n#endif\n#include <stdio.h>",
    "byte order mark before it": "\ufeff#include <stdio.h>",
    "through an application file that is neither .c nor .h": '#include "table.inc"',
    "import": "#import <stdio.h>",
    "include_next": "#include_next <stdio.h>",
    "embed": "#embed <stdio.h>",
    "import in a header whose warnings are silenced": '#include "quiet.h"',
}
# What a compiler reads otherwise than the check could, each with the refusal that stands for the include behind it.
UNREAD = {
    "lone carriage return": ("static const int one = 1;\r#include <stdio.h>", "holds a carriage return without"),
    "carriage return before a line end": ("// x\r\r\n#include <stdio.h>", "holds a carriage return without"),
    "control byte in a string": (
        'static const char text[] = "\x05\\" /*";\n#include <stdio.h>\n/* */',
        "holds the control byte 0x05",
    ),
    "control byte that stands for a splice": ("/* \x01 */\n#include <stdio.h>", "holds the control byte 0x01"),
    "NUL byte in a line comment": ('// "\0 /*\n#include <stdio.h>\n/* */', "holds the control byte 0x00"),
    "NUL byte in a comment above it": ("/* \0 */\n#include <stdio.h>", "holds the control byte 0x00"),
    "trigraph for the hash": ("??=include <stdio.h>", "rejected trigraph in '??='"),
    "trigraph for the hash, warning off": (
        '#pragma GCC diagnostic ignored "-Wtrigraphs"\n??=include <stdio.h>',
        "rejected trigraph in '??='",
    ),
    "trigraph for a splice in the directive": ("#inc??/\nlude <stdio.h>", "ends a line with the trigraph ??/"),
    "trigraph for a splice that opens a comment": (
        "/??/ \n* */ #include <stdio.h>",
        "ends a line with the trigraph ??/",
    ),
    "trigraph for a splice that closes a comment": (
        "/* *??/\n/ #include <stdio.h>",
        "ends a line with the trigraph ??/",
    ),
    "trigraph for a backslash in a string": (
        'static const char text[] = "??/" /*";\n#include <stdio.h>\n/* */',
        "rejected trigraph in 'static const char text[] = \"??/\"'",
    ),
    "trigraph that takes a quote away": (
        "#define MARK ??' '\"' \"/*\"\n#include <stdio.h>\n/* */",
        "rejected trigraph in '#define MARK ??''",
    ),
    "trigraph for the hash in a header whose warnings are silenced": (
        '#include "quiet_trigraph.h"',
        "rejected trigraph",
    ),
    "comment opener in a header name asked for": (
        "#if __has_include(<none/*none>)\n#endif\n#include <stdio.h>\n/* */",
        "rejected header name in '#if __has_include(<none/*none>)'",
    ),
    "comment opener in a header name asked for by another name": (
        "#define ASK __has_include\n#if ASK(<none/*none>)\n#endif\n#include <stdio.h>\n/* */",
        "rejected header name in '#if ASK(<none/*none>)'",
    ),
    "backslash before the quote of a header name asked for": (
        '#if __has_include("a\\") && __has_include("/*")\n#endif\n#include <stdio.h>\n/* */',
        'rejected header name in \'#if __has_include("a\\") && __has_include("\'',
    ),
    "backslash before a quote behind a header name": (
        '#include <stdint.h> "a\\" "/*"\n#include <stdio.h>\n/* */',
        'rejected header name in \'#include <stdint.h> "a\\" "\'',
    ),
}
# The pragma that makes the compiler silent about the rest of a file, no include behind it.
SILENCED = {
    "directive": "#pragma GCC system_header",
    "directive, digraph and comment": "%:pragma/**/GCC system_header",
    "directive, spliced": "#pragma GCC system_\\\nheader",
    "operator": '_Pragma("GCC system_header")',
    "operator over two lines": '_Pragma(\n"GCC system_header")',
    "operator on a macro's argument": "#define DO(x) _Pragma(#x)\nDO(GCC system_header)",
    "operator on a macro": '#define TEXT "GCC system_header"\n_Pragma(TEXT)',
    "operator by another name": '#define DO _Pragma\nDO("GCC system_header")',
    "operator after a quote character": '#define TEXT \'"\' _Pragma("GCC system_header")',
    "operator on a wide string": '_Pragma(L"GCC system_header")',
}
# Text that holds an include for a match on the raw text and none for C.
LOOKALIKES = {
    "in a comment over two lines": "/* #include <stdio.h>\n#include <stdlib.h> */",
    "in a line comment": "// #include <stdio.h>",
    "in a comment after an allowed include": "#include <stdint.h> /*\n#include <stdio.h> */",
    "in a string": 'const char *const lookalike = "#include <stdio.h>";',
    "at the head of a spliced string line": 'const char *const lookalike = "\\\n#include <stdio.h>";',
    "in a comment that holds a quote": "/* a quote \" and don't\n#include <stdio.h>\n*/",
    "allowed include after a comment opener in a string": 'const char *const opener = "/*";\n#include <stdint.h> // */',
    "import, embed and include_next in comments": "/* #import <a.h>\n#embed <b.h> */\n// #include_next <c.h>",
    "import in a string": 'const char *const lookalike = "#import <stdio.h>";',
    "trigraph in a comment": "/* ??=include <stdio.h>, ??/ and ??' */ // ??=include <stdio.h> ??/ .",
    "question marks that make no trigraph": 'const char *const asked = "??";',
    "pragma in a comment and a string": (
        "/* #pragma GCC system_header */ // _Pragma(x)\n"
        'const char *const lookalike = "#pragma GCC system_header, _Pragma(\\"GCC system_header\\")";'
    ),
    "another pragma": '#pragma GCC diagnostic push\n_Pragma("GCC diagnostic pop")',
    "header names asked for": (
        '#if defined(__has_include) && __has_include(<stdint.h>) /* it is */ && __has_include("mechsim_board.h")\n'
        "#include <stdint.h>\n#endif"
    ),
    "a comparison and a quote in a condition": "#if (1 < 2) /* less */ && '\\\\' // so\n#endif",
}
# The local headers a form may name, written for its turn.
LOCAL = {
    "table.inc": "#include <stdio.h>\n",
    "quiet.h": "#pragma GCC system_header\n#import <stdio.h>\n",
    "quiet_trigraph.h": "#pragma GCC system_header\n??=include <stdio.h>\n",
}


def _break(tree: Path, text: str) -> Iterator[None]:
    """`text` at the head of the reference stub, with the local header it may name beside it; undone after the caller's
    turn."""
    source = tree / "app" / "main_tick.c"
    original = source.read_bytes()
    source.write_bytes(f"{text}\n".encode() + original)
    written = [tree / "app" / name for name in LOCAL if f'"{name}"' in text]
    for path in written:
        path.write_text(LOCAL[path.name], encoding="utf-8")
    yield
    source.write_bytes(original)
    for path in written:
        path.unlink()


@pytest.fixture
def broken(host: tuple[Path, Path], request: pytest.FixtureRequest) -> Iterator[tuple[Path, Path]]:
    for _ in _break(host[0], request.param):
        yield host


def _forms(*groups: dict[str, str]) -> list[object]:
    return [pytest.param(text, id=name) for group in groups for name, text in group.items()]


@pytest.mark.req("FW-005")
@pytest.mark.parametrize(
    "broken", _forms(FOREIGN, HIDDEN, {name: text for name, (text, _) in UNREAD.items()}), indirect=True
)
def test_fw_005_a_foreign_include_is_found_in_every_form(broken: tuple[Path, Path]) -> None:
    app = broken[0] / "app"
    where = next((name for name in LOCAL if (app / name).is_file()), "main_tick.c")
    assert [problem.split(": ", 1)[0] for problem in foreign_includes(app)] == [where]


@pytest.mark.req("FW-005")
@pytest.mark.parametrize("broken", _forms(LOOKALIKES), indirect=True)
def test_fw_005_text_that_is_no_include_is_not_found(broken: tuple[Path, Path]) -> None:
    assert foreign_includes(broken[0] / "app") == []


@pytest.mark.req("FW-005")
def test_fw_005_what_is_no_include_is_not_found(tmp_path: Path) -> None:
    app = tmp_path / "app"
    (app / "arm").mkdir(parents=True)
    (app / "arm" / "local.h").write_text("#include <stdint.h>\n", encoding="utf-8")
    (app / "main.c").write_text(
        '#include "mechsim_board.h" /* the board */\n#include <stddef.h> // sizes\n#include "arm/local.h"\n'
        "/* #include <stdio.h>\n#include <stdlib.h> */\n// #include <math.h>\n"
        'const char *text = "#include <stdio.h>";\n',
        encoding="utf-8",
    )
    assert foreign_includes(app) == []
    (app / "arm" / "mechsim_board.h").write_text("", encoding="utf-8")
    assert foreign_includes(app) == ["arm/mechsim_board.h: shadows the board interface header"]


# ===== FW-006: the host build refuses it ================================
CHECK_FAILED = "firmware_include_check failed (invariant 8)"


@pytest.mark.req("FW-006")
@pytest.mark.parametrize("broken", _forms(FOREIGN, HIDDEN), indirect=True)
def test_fw_006_the_host_build_fails_on_a_foreign_include(broken: tuple[Path, Path]) -> None:
    """In every form C reads, with the file and the include named."""
    tree, out = broken
    problems = foreign_includes(tree / "app")
    assert len(problems) == 1
    where, operand = problems[0].split(": ", 1)
    result = build(out)
    assert result.returncode != 0
    assert CHECK_FAILED in result.stdout, result.stdout
    named = rf"{re.escape(where)}:\d+: rejected include (?:form ')?{re.escape(operand)}"
    assert re.search(named, result.stdout) is not None, result.stdout


@pytest.mark.req("FW-006")
@pytest.mark.parametrize(
    ("broken", "refusal"), [pytest.param(*form, id=name) for name, form in UNREAD.items()], indirect=["broken"]
)
def test_fw_006_the_host_build_refuses_what_a_compiler_could_read_otherwise(
    broken: tuple[Path, Path], refusal: str
) -> None:
    result = build(broken[1])
    assert result.returncode != 0
    assert CHECK_FAILED in result.stdout, result.stdout
    where = next((name for name in LOCAL if (broken[0] / "app" / name).is_file()), "main_tick.c")
    assert re.search(rf"/{re.escape(where)}(?::\d+)?: {re.escape(refusal)}", result.stdout) is not None, result.stdout


@pytest.mark.req("FW-006")
@pytest.mark.parametrize("broken", _forms(SILENCED), indirect=True)
def test_fw_006_the_host_build_refuses_the_pragma_that_silences_a_file(broken: tuple[Path, Path]) -> None:
    result = build(broken[1], "firmware_include_check")
    assert result.returncode != 0
    assert re.search(r"/main_tick\.c:[12]: rejected pragma '", result.stdout) is not None, result.stdout


@pytest.mark.req("FW-006")
@pytest.mark.parametrize("broken", _forms(LOOKALIKES), indirect=True)
def test_fw_006_the_host_build_accepts_text_that_is_no_include(broken: tuple[Path, Path]) -> None:
    result = build(broken[1], "firmware_include_check")
    assert result.returncode == 0, result.stdout
    assert "files clean" in result.stdout


@pytest.mark.req("FW-006")
@pytest.mark.parametrize("broken", _forms({"hosted C library": FOREIGN["hosted C library"]}), indirect=True)
def test_fw_006_every_application_target_and_the_configure_step_refuse(
    broken: tuple[Path, Path], tmp_path: Path
) -> None:
    """The include stands in the reference stub: each application target, its shared library for native mode included,
    refuses the tree, as does configuring it anew."""
    tree, out = broken
    for app in SHIPPED_APPS:
        for target in (app, f"{app}_native"):
            result = build(out, target)
            assert result.returncode != 0, target
            assert CHECK_FAILED in result.stdout, target
    result = configure(tree, "host", tmp_path / "again")
    assert result.returncode != 0
    assert CHECK_FAILED in result.stdout
    assert not (tmp_path / "again" / "build.ninja").exists()


@pytest.mark.req("FW-006")
def test_fw_006_a_new_application_file_is_checked_without_configuring_again(host: tuple[Path, Path]) -> None:
    tree, out = host
    added = tree / "app" / "gantry" / "extra.h"
    added.write_text("#include <stdio.h>\n", encoding="utf-8")
    try:
        result = build(out, "mechsim_fw_gantry_native")
    finally:
        added.unlink()
    assert result.returncode != 0
    assert CHECK_FAILED in result.stdout
    assert "extra.h:1" in result.stdout


# ===== FW-012: vendor HAL code ==========================================
CODE = frozenset({".c", ".h", ".cpp", ".cc", ".hpp", ".inc", ".s", ".S", ".ld"})
VENDOR_NAME = re.compile(r"(?:system_)?stm32\w*xx\w*|core_c[am]\d+\w*|cmsis_\w+|mpu_armv\d\w*|cachel1_armv\d\w*", re.I)
VENDOR_TEXT = re.compile(
    r"Copyright[^\n]*(?:STMicroelectronics|A(?:rm|RM) Limited)|\bHAL_StatusTypeDef\b|\b__HAL_\w+|"
    r"\bvoid[ \t]+HAL_\w+[ \t]*\("
)
SKIPPED = frozenset({"build", "node_modules", "__pycache__"})


def vendor_code(root: Path) -> list[str]:
    """Every C, C++, assembly or linker file under `root` that is a chip vendor's: by its name (ST's device and HAL
    files, Arm's CMSIS headers) or its text (the vendor's copyright line, a HAL definition)."""
    found: list[str] = []
    pending = [root]
    while pending:
        for child in sorted(pending.pop().iterdir()):
            if child.is_dir():
                if not child.name.startswith(".") and child.name not in SKIPPED:
                    pending.append(child)
            elif child.suffix in CODE and (
                VENDOR_NAME.fullmatch(child.stem) is not None
                or VENDOR_TEXT.search(child.read_text(encoding="utf-8", errors="replace")) is not None
            ):
                found.append(child.relative_to(root).as_posix())
    return sorted(found)


def outside_a_chip(paths: list[str], chips: Path) -> list[str]:
    """The paths not under `firmware/board/<chip>/` for a chip the repository defines."""
    problems: list[str] = []
    for path in paths:
        parts = path.split("/")
        if len(parts) < 4 or parts[:2] != ["firmware", "board"] or not (chips / parts[2] / "chip.yaml").is_file():
            problems.append(path)
    return problems


@pytest.mark.req("FW-012")
def test_fw_012_vendor_code_stands_under_a_chip_board_directory_only() -> None:
    found = vendor_code(ROOT)
    vendored = {path.relative_to(ROOT).as_posix() for path in (FIRMWARE / "board").glob("*/vendor/**/*.h")}
    assert {"core_cm7.h", "stm32h753xx.h", "system_stm32h7xx.h"} <= {path.rsplit("/", 1)[-1] for path in vendored}
    assert vendored <= set(found)
    assert outside_a_chip(found, ROOT / "chips") == []


@pytest.mark.req("FW-012")
@pytest.mark.parametrize(
    ("place", "text", "allowed"),
    [
        ("firmware/board/stm32h7/vendor/hal/stm32h7xx_hal_gpio.c", "", True),
        ("firmware/board/stm32h7/stm32h7xx_hal_conf.h", "", True),
        ("firmware/app/gantry/stm32h7xx_hal_gpio.c", "", False),
        ("firmware/app/gantry/gpio.c", "void HAL_GPIO_WritePin(void) {}\n", False),
        ("firmware/board/stm32h7xx_hal.h", "", False),
        ("firmware/board/vendor/core_cm7.h", "", False),
        ("firmware/vendor/startup.s", "/* Copyright (c) 2017 STMicroelectronics. */\n", False),
        ("board_interface/cmsis_gcc.h", "", False),
        ("core/controller/src/port.cpp", "// Copyright (C) 2009-2023 Arm Limited\n", False),
    ],
)
def test_fw_012_vendor_code_elsewhere_is_found(place: str, text: str, allowed: bool, tmp_path: Path) -> None:
    (tmp_path / "firmware" / "app").mkdir(parents=True)
    (tmp_path / "firmware" / "app" / "own.c").write_text("/* no vendor */\n", encoding="utf-8")
    path = tmp_path / place
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    assert vendor_code(tmp_path) == [place]
    assert (outside_a_chip([place], ROOT / "chips") == []) == allowed


@pytest.mark.req("FW-012")
def test_fw_012_the_host_build_refuses_a_vendor_source_beside_the_chip_directories(host: tuple[Path, Path]) -> None:
    tree, out = host
    vendor = FIRMWARE / "board" / "stm32h7" / "vendor" / "cmsis_device_h7" / "system_stm32h7xx.h"
    loose = tree / "board" / vendor.name
    shutil.copyfile(vendor, loose)
    try:
        result = build(out)
    finally:
        loose.unlink()
    assert result.returncode != 0
    assert f"{vendor.name}: source outside firmware/board/<chip>/ (C5)" in result.stdout

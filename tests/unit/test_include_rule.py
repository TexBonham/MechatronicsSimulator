"""The include rule stands twice: `firmware/cmake/include_check.cmake`, which the firmware's build enforces, and
`mechsim/builder/include_rule.py`, which `mechsim validate` and a run ask of a design's own folder before there is a
build (FW-006, DES-058). One corpus for both, in one run of the script: the firmware tests' own files, every form the
invariant tier tries on the host build, the edges below, and texts drawn from the pieces the rule is made of. The two
must give the same lines, or none."""

from __future__ import annotations

import random
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from mechsim.builder.application import BOARD_HEADER, application_sources
from mechsim.builder.include_rule import DEEPEST, include_problems
from tests.invariant.test_firmware_boundary import FOREIGN, HIDDEN, LOCAL, LOOKALIKES, SILENCED, UNREAD
from tests.unit.firmware_support import FIRMWARE

CHECK = FIRMWARE / "cmake" / "include_check.cmake"
FIXTURES = FIRMWARE / "tests" / "fixtures"
Files = dict[str, bytes]
FAR = "#include <stdio.h>\n"

# A text, and whether the rule refuses it.
EDGES: dict[str, tuple[str | bytes, bool]] = {
    # Spliced lines.
    "a splice with blanks behind it": ("#inc\\ \t \nlude <stdio.h>", True),
    "a splice in the header's name": ("#include <std\\\nio.h>", True),
    "a splice in an allowed name": ("#include <std\\\nint.h>", False),
    "a splice that carries a line comment on": ("// a comment \\\n#include <stdio.h>", False),
    "a splice in a comment's opener": ("/\\\n* text */ #include <stdio.h>", True),
    "a splice in a comment's end": ("/* text *\\\n/ #include <stdio.h>", True),
    "three splices, then an include on a line of its own": ("int a\\\n\\\n\\\n;\n#include <stdio.h>", True),
    "a splice at the end of the file": ("#include <stdio.h>\\\n", True),
    "a splice before a line end of Windows": (b"#inc\\\r\nlude <stdio.h>\r\n", True),
    "a backslash that splices nothing": ("#define A \\ b\n#include <stdint.h>", False),
    # Comments.
    "a comment of stars": ("/***/ #include <stdio.h>", True),
    "a comment that looks closed": ("/*/ #include <stdio.h> */", False),
    "a comment that looks closed, and one behind its end": ("/*/ text */ #include <stdio.h>", True),
    "a comment in every gap": ("/**/#/**/include/**/<stdint.h>/**/", False),
    "a comment in every gap of a foreign one": ("/**/#/**/include/**/<stdio.h>/**/", True),
    "a comment over lines behind a foreign one": ("#include <stdio.h> /* on\nand on */", True),
    "a comment over lines, two directives behind it": ("/*\n\n*/ int a;\n#include <stdio.h>\n#include <math.h>", True),
    "a line comment that opens a block": ("// /*\n#include <stdio.h>", True),
    "a block comment that holds a line comment": ("/* // */ #include <stdio.h>", True),
    "a comment left open": ("int a; /* text\n#include <stdint.h>", True),
    "a slash and a star apart": ("int a = 4 / 2 * 1;\n#include <stdint.h>", False),
    # The digraph.
    "a digraph with blanks": ("  %: \t include <stdio.h>", True),
    "a digraph and an allowed header": ('%:include "mechsim_board.h"', False),
    "a digraph pragma of another kind": ("%:pragma once", False),
    "the digraph of two hashes": ("%:%:include <stdio.h>", False),
    "a percent sign that is none": ("int a = 4 % 2;", False),
    # Literals.
    "an escaped quote before an opener": ('static const char a[] = "\\"/*";\n#include <stdio.h>', True),
    "an escaped backslash before the quote": ('static const char a[] = "\\\\"; /* "\n#include <stdio.h> */', False),
    "a quote as a character": ("static const char a = '\"'; /*\n#include <stdio.h> */", False),
    "a string left open": ('#define A "text /*\n#include <stdio.h>', True),
    "a wide string": ('static const int *a = L"/*";\n#include <stdio.h>', True),
    "an apostrophe in an error": ("#if 0\n#error it isn't /* so\n#endif\n#include <stdint.h>", False),
    "an include behind other text": ("int a; #include <stdio.h>", False),
    # Conditions that name a header.
    "a header asked for that is foreign": ("#if __has_include(<stdio.h>)\n#endif", False),
    "a quoted header asked for, a comment opener in it": ('#if __has_include("a//b.h")\n#endif', False),
    "a header asked for, a line comment in it": ("#if __has_include(<a//b.h>)\n#endif", True),
    "a header asked for, a quote in it": ("#if __has_include(<a'b.h>)\n#endif", False),
    "a header asked for, a quote in it and a comment": ("#if __has_include(<a'b.h>) // text\n#endif", True),
    "a header asked for over a splice": ("#elif __has_\\\ninclude(<a/*b.h>)\n#include <stdio.h>\n/* */", True),
    "a comparison and a comment": ("#if (A <B) /* less */\n#endif", False),
    "a comparison in brackets that opens like a header's name": ("#if (<B) /* less */\n#endif", True),
    "a comparison left open before a comment": ("#if (<B /* less */ )\n#endif", True),
    "a comparison with nothing before it": ("#if A < B /* less */\n#endif", False),
    # The operand.
    "no blank before the header": ("#include<stdint.h>", False),
    "tabs in the directive": ('#\tinclude\t"x.h"', False),
    "a blank in the name": ("#include <stdint.h >", True),
    "a blank before the name": ("#include < stdint.h>", True),
    "a freestanding header in quotes": ('#include "stdint.h"', False),
    "a header of its own in angle brackets": ("#include <x.h>", True),
    "a semicolon behind it": ("#include <stdint.h>;", True),
    "a semicolon in the name": ("#include <a;b.h>", True),
    "brackets in the name": ('#include "a[1].h"', True),
    "one bracket in the name": ("#include <a].h>", True),
    "nothing behind it": ("#include", True),
    "a word that starts as one": ("#includes <stdint.h>", True),
    "one delimiter alone": ("#include <stdint.h", True),
    "an empty name": ('#include ""', True),
    # A header of the folder.
    "another suffix": ('#include "table.inc"', False),
    "no suffix": ('#include "data"', False),
    "a header below": ('#include "sub/y.hpp"', False),
    "a header below, by a backslash": ('#include "sub\\y.hpp"', False),
    "a header here, by a dot": ('#include "./x.h"', False),
    "a header here, by a way round": ('#include "sub/../x.h"', True),
    "two dots in a name": ('#include "x..h"', True),
    "a folder": ('#include "sub"', False),
    "a header that is not there": ('#include "z.h"', True),
    "a header of a user's home": ('#include "~/x.h"', True),
    "a header with an umlaut": ('#include "\u00fc.h"', False),
    "a foreign header with an umlaut": ('#include "\u00e4.h"', True),
    # Bytes.
    "an empty file": ("", False),
    "one byte order mark": ("\ufeff#include <stdint.h>", False),
    "two byte order marks": ("\ufeff\ufeff#include <stdio.h>", True),
    "a byte order mark further on": ("int a;\n\ufeff#include <stdio.h>", False),
    "a vertical tab in the directive": ("#\vinclude <stdio.h>", True),
    "a form feed before it": ("\f#include <stdio.h>", True),
    "lines of Windows": (b"int a;\r\n#include <stdio.h>\r\n", True),
    "a byte that is no UTF-8 in a comment": (b"/* \xe9 */ #include <stdio.h>", True),
    "a byte that is no UTF-8 in the name": (b"#include <\xe9.h>", True),
    "a blank of Latin-1 before it": (b"\xa0#include <stdio.h>", False),
    "a carriage return at the end": (b"int a;\r", True),
    "the last control byte refused": (b"int a; /* \x05 */", True),
    "the first control byte taken": (b"int a; /* \x06 */", False),
    # Pragmas and trigraphs.
    "a pragma of the name alone": ("#pragma system_header_of_mine", True),
    "the name in an identifier": ("int system_header;", False),
    "an operator over a line": ('_Pragma\n("once")', True),
    # Long lines: what the script's stack holds, and what costs it none.
    "as many escapes as a literal may have": ('char a[] = "' + "\\a" * DEEPEST + '"; /* x */', False),
    "as many escapes in a character": ("int a = '" + "\\a" * DEEPEST + "'; // x", False),
    "as many stars as a comment may have": ("/*" + "* " * (DEEPEST - 1) + "*/\n#include <stdio.h>", True),
    "a table on one line": ("int a[] = {" + "1, " * 100_000 + "}; // x\n#include <stdio.h>", True),
    "a trigraph of no harm": ("int a??(1??);", False),
    "a trigraph in a line comment": ("// ??=include <stdio.h>", False),
    "the trigraph of a splice, blanks behind it": ("// text ??/  \n#include <stdio.h>", True),
}
BESIDE: Files = {
    "x.h": b"",
    "x..h": b"",
    "table.inc": b"",
    "data": b"",
    "\u00fc.h": b"",
    "sub/y.hpp": b"",
}
PIECES = (
    *("#", "%:", "include", "import", "embed", "pragma", "if", "__has_include", "_Pragma", "system_header", "once"),
    *(" ", "\t", "\v", "\n", "\n", "\n", "\r\n", "\\\n", "\\ \n", "\\", '"', "'", "/*", "*/", "//", "/", "*"),
    *("<", ">", "(", ")", ";", "[", "]", "?", "??=", "??'", "??(", "a", "\u00e9"),
    *("<stdint.h>", "<stdio.h>", '"x.h"', '"z.h"', '"mechsim_board.h"', "#include ", "#include <stdio.h>\n"),
)


def _drawn(count: int, seed: int) -> dict[str, Files]:
    draw = random.Random(seed)
    texts = {f"drawn {index}": "".join(draw.choices(PIECES, k=draw.randint(3, 40))) for index in range(count)}
    return {name: {"main.c": text.encode(), "x.h": b""} for name, text in texts.items()}


def _corpus() -> dict[str, Files]:
    held: dict[str, Files] = {}
    for path in sorted(FIXTURES.glob("*.c")):
        held[f"fixture {path.stem}"] = {path.name: path.read_bytes(), "good_local.h": b""}
    for folder in ("any_suffix", "shadow", "board_loose"):
        held[f"fixture {folder}"] = dict(application_sources(FIXTURES / folder))
    texts = {**FOREIGN, **HIDDEN, **SILENCED, **LOOKALIKES, **{name: text for name, (text, _) in UNREAD.items()}}
    for name, text in texts.items():
        beside = {local: held_text.encode() for local, held_text in LOCAL.items() if f'"{local}"' in text}
        held[f"form {name}"] = {"main.c": f"{text}\n".encode(), **beside}
    for name, (text, _) in EDGES.items():
        data = text
        if isinstance(data, str):
            data = data.encode()
        held[f"edge {name}"] = {"main.c": data, **BESIDE}
    held["a header hidden by its name"] = {".late.h": FAR.encode(), "main.c": b"int a;\n"}
    held["the board header beside the source"] = {
        "mechsim_board.h": b"",
        "main.c": b'#include "mechsim_board.h"\n#include <mechsim_board.h>\n',
    }
    held["the board header below the source"] = {
        "sub/mechsim_board.h": b"",
        "main.c": b'#include "mechsim_board.h"\n#include "sub/mechsim_board.h"\n',
    }
    held.update(_drawn(600, 6))
    return held


CORPUS = _corpus()
LINKS = ("a link out of the folder", "a link to the board header", "a link to a folder")


@pytest.fixture(scope="module")
def told(tmp_path_factory: pytest.TempPathFactory) -> tuple[dict[str, list[str]], dict[str, list[str]]]:
    """The lines of each case by its name: the script's and the module's."""
    cmake = shutil.which("cmake")
    assert cmake is not None, "cmake is needed to run the include check"
    outside = tmp_path_factory.mktemp("outside") / "far.h"
    outside.write_bytes(b"")
    scripts: dict[str, list[str]] = {}
    modules: dict[str, list[str]] = {}
    root = tmp_path_factory.mktemp("includes") / "app"
    places: dict[str, str] = {}
    for index, (name, files) in enumerate(CORPUS.items()):
        places[f"c{index:04}"] = name
        for file, data in files.items():
            path = root / f"c{index:04}" / file
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
    if sys.platform != "win32":
        for index, name in enumerate(LINKS):
            folder = root / f"l{index:04}"
            places[folder.name] = name
            folder.mkdir()
        (root / "l0000" / "near.h").symlink_to(outside)
        (root / "l0000" / "main.c").write_text('#include "near.h"\n', encoding="utf-8")
        (root / "l0001" / "mechsim_board.h").symlink_to(BOARD_HEADER)
        (root / "l0001" / "main.c").write_text('#include "mechsim_board.h"\n', encoding="utf-8")
        (root / "l0002" / "linked").symlink_to(root / "c0000")
        (root / "l0002" / "main.c").write_text("int a;\n", encoding="utf-8")
    real = root.resolve()
    arguments = [f"-DAPP_ROOT={root.as_posix()}", f"-DBOARD_HEADER={BOARD_HEADER.as_posix()}", "-P", str(CHECK)]
    done = subprocess.run([cmake, *arguments], capture_output=True, check=False)
    assert done.returncode != 0
    head = f"{real.as_posix()}/"

    def sort(lines: list[str], into: dict[str, list[str]]) -> None:
        for name in places.values():
            into[name] = []
        for line in lines:
            if line.strip().startswith(head):
                place, _, said = line.strip().removeprefix(head).partition("/")
                into[places[place]].append(said)

    sort(done.stderr.decode("utf-8", "replace").splitlines(), scripts)
    problems = include_problems(real, application_sources(real), BOARD_HEADER)
    assert all(advice != "" for _, advice in problems)
    sort([line for line, _ in problems], modules)
    return scripts, modules


@pytest.mark.req("FW-006", "DES-058")
def test_the_two_statements_of_the_rule_say_the_same_of_every_file(
    told: tuple[dict[str, list[str]], dict[str, list[str]]],
) -> None:
    scripts, modules = told
    assert {name: lines for name, lines in modules.items() if lines != scripts[name]} == {}
    assert set(modules) == set(scripts)
    drawn = [lines for name, lines in scripts.items() if name.startswith("drawn")]
    assert min(sum(len(lines) == 0 for lines in drawn), sum(len(lines) > 0 for lines in drawn)) >= 50


@pytest.mark.req("FW-006", "DES-058")
@pytest.mark.parametrize(
    ("line", "said"),
    [
        ('char a[] = "' + "\\a" * (DEEPEST + 1) + '";', f"a literal with more than {DEEPEST} escapes on one line"),
        ("/*" + "* " * DEEPEST + "*/", f"a comment with more than {DEEPEST} runs of '*' on one line"),
        ("/*" + "* " * (DEEPEST + 1), f"a comment with more than {DEEPEST} runs of '*' on one line"),
    ],
    ids=["escapes", "stars", "stars, the comment left open"],
)
def test_a_line_the_script_dies_on_is_refused_with_its_place(tmp_path: Path, line: str, said: str) -> None:
    """Not put to the script: whether it ends without a word there is the stack's size."""
    text = f"int b;\n{line}\n*/\n".encode()
    ((first, advice), *_) = include_problems(tmp_path, [("main.c", text)], BOARD_HEADER)
    assert first == f"{(tmp_path / 'main.c').as_posix()}:2: {said}"
    assert advice.startswith("break the line, ")


@pytest.mark.req("FW-006", "DES-058")
def test_a_file_that_is_no_source_is_told_to_go_elsewhere(tmp_path: Path) -> None:
    """The rule reads every file of the folder, and the advice for a source fits none of these."""
    files = {
        ".DS_Store": b"\0\0\0\1Bud1",
        "lift.o": b"\x7fELF\2\1\1\0",
        "README.md": b"#include <math.h> is refused\n",
        "table.inc": b"#include <math.h>\n",
        "main.c": b"#include <math.h>\n",
        "a.h": b"\0",
        "B.H": b"#include <math.h>\n",
    }
    told = include_problems(tmp_path, files.items(), BOARD_HEADER)
    assert len(told) == len(files)
    elsewhere = (
        "every file of the folder is read, whatever its suffix: put this one elsewhere, or, if a source includes it"
    )
    for name, (line, advice) in zip(files, told, strict=True):
        assert line.startswith(f"{(tmp_path / name).as_posix()}:")
        assert advice.startswith(f"{elsewhere}: ") is (name in (".DS_Store", "lift.o", "README.md", "table.inc")), name


@pytest.mark.req("FW-006")
def test_each_edge_is_refused_or_taken_as_written_here(
    told: tuple[dict[str, list[str]], dict[str, list[str]]],
) -> None:
    """Both could be wrong together."""
    _, modules = told
    refused = {name: len(modules[f"edge {name}"]) > 0 for name in EDGES}
    assert {name: said for name, said in refused.items() if said is not EDGES[name][1]} == {}
    assert modules["edge a comment over lines, two directives behind it"] == [
        "main.c:4: rejected include <stdio.h>",
        "main.c:5: rejected include <math.h>",
    ]
    assert modules["edge three splices, then an include on a line of its own"] == [
        "main.c:5: rejected include <stdio.h>"
    ]
    assert modules["a header hidden by its name"] == [".late.h:1: rejected include <stdio.h>"]
    for name in ("bad_include", "bad_hidden", "bad_unread", "bad_nul", "bad_open_comment"):
        assert len(modules[f"fixture {name}"]) > 0, name
    for name in ("good_include", "good_lookalikes"):
        assert modules[f"fixture {name}"] == [], name

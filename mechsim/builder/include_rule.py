"""The include rule of a firmware application (FW-006), told without CMake or a compiler: `include_problems`.

`firmware/cmake/include_check.cmake` is the rule: the firmware's build enforces it. This is the same reading of the same
bytes, step for step and in the same words, so that `mechsim validate` and the run tell a foreign include before a build
does; its comments there say why each step is taken. `tests/unit/test_include_rule.py` holds the two equal on one
corpus: a change to either is made to both. One line is refused here alone: past `DEEPEST` the script's regular
expressions run out of stack, and CMake ends without a word.

Text is read as Latin-1, one character a byte, as CMake reads it."""

from __future__ import annotations

import os
import re
import sys
from collections.abc import Iterable, Iterator
from pathlib import Path

BOARD_HEADER = "mechsim_board.h"
FREESTANDING = (
    "float.h",
    "iso646.h",
    "limits.h",
    "stdalign.h",
    "stdarg.h",
    "stdbool.h",
    "stddef.h",
    "stdint.h",
    "stdnoreturn.h",
)
ALLOWED = f"application code includes '{BOARD_HEADER}', {', '.join(FREESTANDING)} and files of its own folder (FW-006)"
# Escapes in one literal, or runs of `*` in one comment, on one line, for a stack of 8 MB, the usual one: there the
# script reads this many and dies between 20,000 and 30,000. On a stack of 1 MB it dies at 15,000, which this rule
# passes. The line's length alone is no bound: a table of numbers is read at any.
DEEPEST = 20_000
# What a reader takes for source; the rule reads every file.
SOURCES = (".c", ".h")
ELSEWHERE = "every file of the folder is read, whatever its suffix: put this one elsewhere, or, if a source includes it"
READABLE = "the check of the includes reads no such text, behind which a compiler may find one: write it out (FW-006)"

# CMake strips and matches these alone; Python's `strip` and `\s` take more.
_SPACE = " \t\n\v\f\r"
BREAK = "break the line, which the build's own check of the includes cannot read (FW-006)"

_CONTROL = re.compile(rb"[\x00-\x05]")
_LONE_RETURN = re.compile(rb"\r(?!\n)")
_TRIGRAPH_SPLICE = re.compile(rb"\?\?/[ \t\v\f]*\r?\n")
# CMake's `^` matches again after what it has replaced.
_BYTE_ORDER_MARKS = re.compile(rb"\A(?:\xef\xbb\xbf)+")
_SPLICE = re.compile(r"\\[ \t]*\n")

_STRING = r'"[^"\\]*(?:\\.[^"\\]*)*"?'
_CHARACTER = r"'[^'\\]*(?:\\.[^'\\]*)*'?"
_CLOSED_COMMENT = r"/\*[^*]*\*+(?:[^/*][^*]*\*+)*/"
_TRIGRAPH = re.compile(r"\?\?[=/']")
_TOKEN = re.compile(
    rf"{_TRIGRAPH.pattern}|{_STRING}|{_CHARACTER}|{_CLOSED_COMMENT}|/\*.*|//.*|[^\"'/?]+|[/?]", re.DOTALL
)
_LITERAL = re.compile(f"{_STRING}|{_CHARACTER}", re.DOTALL)
_NAMES_HEADER = re.compile(r"[ \t]*(?:#|%:)[ \t]*(?:(?:el)?if|include|import|embed)")
_OPEN_HEADER_NAME = re.compile(r"(?:\(|include(?:_next)?|import|embed)[ \t]*<[^>]*\Z")
_INCLUDES = re.compile(r"(?:#|%:)[ \t]*(?:include|import|embed)")
_INCLUDE = re.compile(r"(?:#|%:)[ \t]*include[ \t]*(?:<([^<>\"]+)>|\"([^<>\"]+)\")\Z")
_PRAGMA_TEXT = re.compile(r'_Pragma[ \t]*\([ \t]*""[ \t]*\)')
_SYSTEM_HEADER = re.compile(r"[ \t]*(?:#|%:)[ \t]*pragma[ \t].*system_header", re.DOTALL)


def include_problems(folder: Path, files: Iterable[tuple[str, bytes]], board_header: Path) -> list[tuple[str, str]]:
    """What the firmware's build refuses in `files`, those below `folder` by their path there and what they hold: each
    line in the words of `include_check.cmake`, `<file>:<line>: rejected include <header>`, and what is allowed
    instead."""
    root = os.path.realpath(folder)
    board = os.path.realpath(board_header)
    found: list[tuple[str, str]] = []
    for name, data in files:
        path = folder / name
        source = path.as_posix()
        if path.name == BOARD_HEADER:
            found.append((f"{source}: shadows board_interface/{BOARD_HEADER}", "give the file another name"))
        other = path.suffix.lower() not in SOURCES
        reason = _unreadable(data)
        if reason is not None:
            found.append((f"{source}: {reason}", _advice(READABLE, other)))
            continue
        for place, said, advice in _refused(data, path.parent, root, board):
            found.append((f"{source}{place}: {_shown(said)}", _advice(advice, other)))
    return found


def _advice(advice: str, other: bool) -> str:
    if other:
        return f"{ELSEWHERE}: {advice}"
    return advice


def _shown(text: str) -> str:
    return text.encode("latin-1", "replace").decode("utf-8", "replace")


def _unreadable(data: bytes) -> str | None:
    held = _CONTROL.search(data)
    if held is not None:
        return f"holds the control byte 0x{held.group()[0]:02x}"
    if _LONE_RETURN.search(data) is not None:
        return "holds a carriage return without a line feed"
    if _TRIGRAPH_SPLICE.search(data) is not None:
        return "ends a line with the trigraph ??/"
    return None


def _source_lines(data: bytes) -> list[tuple[int, str]]:
    """The lines with the number of their first, a spliced line joined."""
    text = _BYTE_ORDER_MARKS.sub(b"", data).decode("latin-1").replace("\r\n", "\n")
    text = re.sub(r"[\r\v\f]", " ", text)
    lines: list[tuple[int, str]] = []
    # A stand-in for a joined splice, a byte `_unreadable` refuses.
    number = 1
    for line in _SPLICE.sub("\x01", text).split("\n"):
        lines.append((number, line.replace("\x01", "")))
        number += 1 + line.count("\x01")
    return lines


def _tokens(line: str) -> list[str]:
    if line == "":
        return []
    if "/" in line or "??" in line:
        return _TOKEN.findall(line)
    return [line]


def _refused(data: bytes, folder: Path, root: str, board: str) -> Iterator[tuple[str, str, str]]:
    in_comment = False
    directive = ""
    number = 1
    for here, line in _source_lines(data):
        if in_comment:
            end = line.find("*/")
            if end == -1:
                continue
            line = line[end + 2 :]
            in_comment = False
        if directive.strip(" \t") == "":
            number = here
        for part in _tokens(line):
            shown = f"{directive}{part}".strip(_SPACE)
            if not part.startswith("/") and _TRIGRAPH.search(part) is not None:
                yield f":{number}", f"rejected trigraph in '{shown}'", READABLE
            if _NAMES_HEADER.match(directive) is not None and _hides(part, directive):
                yield f":{number}", f"rejected header name in '{shown}'", READABLE
            if part.startswith("//"):
                directive += " "
            elif part.startswith("/*"):
                directive += " "
                if part.count("*") > DEEPEST and len(re.findall(r"\*+", part)) > DEEPEST:
                    yield f":{number}", f"a comment with more than {DEEPEST} runs of '*' on one line", BREAK
                in_comment = not part.endswith("*/") or len(part) < 4
            else:
                directive += part
        if in_comment:
            continue
        said, directive = directive, ""
        yield from _refused_line(said, number, folder, root, board)
    if in_comment:
        yield "", "ends inside a comment", "close it with */"


def _hides(part: str, directive: str) -> bool:
    if part.startswith('"') and "\\" in part:
        return True
    return part.startswith(('"', "'", "//", "/*")) and _OPEN_HEADER_NAME.search(directive) is not None


def _refused_line(said: str, number: int, folder: Path, root: str, board: str) -> Iterator[tuple[str, str, str]]:
    line = said.strip(_SPACE)
    if any(literal.count("\\") > DEEPEST and _escapes(literal) > DEEPEST for literal in _LITERAL.findall(said)):
        yield f":{number}", f"a literal with more than {DEEPEST} escapes on one line", BREAK
        return
    if "_Pragma" in line or "system_header" in line:
        code = _LITERAL.sub('""', said)
        operator = "_Pragma" in code
        if (
            _SYSTEM_HEADER.match(code) is not None
            or "_Pragma" in _PRAGMA_TEXT.sub("", code)
            or (operator and "system_header" in line)
        ):
            yield f":{number}", f"rejected pragma '{line}'", READABLE
    if _INCLUDES.match(line) is None:
        return
    named = _INCLUDE.match(line)
    if named is None:
        yield f":{number}", f"rejected include form '{line}'", ALLOWED
        return
    system, own = named.groups()
    if (system or own) == BOARD_HEADER:
        beside = folder / BOARD_HEADER
        if own is not None and beside.exists() and os.path.realpath(beside) != board:
            local = Path(os.path.realpath(beside)).as_posix()
            yield f":{number}", f"{BOARD_HEADER} resolves to {local}, not {Path(board).as_posix()}", ALLOWED
        return
    if (system or own) in FREESTANDING:
        return
    if own is None:
        yield f":{number}", f"rejected include <{system}>", ALLOWED
    elif not _own_file(own, folder, root):
        yield f":{number}", f'rejected include "{own}"', ALLOWED


def _escapes(literal: str) -> int:
    return len(re.findall(r"\\.", literal, re.DOTALL))


def _own_file(header: str, folder: Path, root: str) -> bool:
    """Whether the quoted name is a file below the application's folder, no link leading out and nothing of the path
    named that another computer does not have."""
    name = os.fsdecode(header.encode("latin-1")).replace("\\", "/")
    if ".." in name or name.startswith("/"):
        return False
    if sys.platform == "win32" and re.match("[A-Za-z]:", name) is not None:
        return False
    if sys.platform != "win32" and name.startswith("~"):
        return False
    resolved = os.path.realpath(folder / name)
    return resolved.startswith(root.rstrip(os.sep) + os.sep) and os.path.exists(resolved)

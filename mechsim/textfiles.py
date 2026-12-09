"""Text files the tool writes (round 6 ruling 18): a file written fresh uses LF line endings on every platform; a
write-back preserves the existing file's line endings byte for byte. Every text write in `mechsim/` goes through
these two functions or passes an explicit `newline` (the invariant tier's scan, INV-021)."""

from __future__ import annotations

from pathlib import Path


def lf_text(text: str) -> str:
    """`text` with every CRLF and lone CR turned into LF."""
    return text.replace("\r\n", "\n").replace("\r", "\n")


def newline_style(content: bytes) -> str:
    """A file's line ending, kept on write-back: CRLF when its first line ends so, else LF; a file with mixed
    endings is written back in its first line's style."""
    first = content.find(b"\n")
    if first > 0 and content[first - 1 : first] == b"\r":
        return "\r\n"
    return "\n"


def write_fresh(path: Path, text: str) -> None:
    """Write `text` to `path` as UTF-8 with LF line endings, whatever endings `text` carries."""
    path.write_bytes(lf_text(text).encode("utf-8"))


def write_back(path: Path, text: str) -> None:
    """Write `text` to `path` in the line endings of the file already there (`newline_style`); a fresh LF file
    when there is none. Only the endings are kept: a byte order mark on the existing file is dropped (as the FEA
    write-back and the baseline writer always did)."""
    newline = "\n"
    if path.is_file():
        newline = newline_style(path.read_bytes())
    path.write_bytes(lf_text(text).replace("\n", newline).encode("utf-8"))

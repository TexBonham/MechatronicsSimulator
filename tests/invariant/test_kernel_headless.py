"""KER-026: the kernel carries no Qt or display dependency. Read three ways: what the core's sources include, what its
CMake files find, fetch and link, and which libraries the built extension names. `core/viewer_debug/` is the one place
for a debug window, and no other core target may use it."""

from __future__ import annotations

import re
from collections.abc import Iterator
from pathlib import Path

import pytest

from mechsim import _core
from mechsim.testing.schema import ROOT

CORE = ROOT / "core"
VIEWER = "viewer_debug"
SOURCES = frozenset({".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl"})
INCLUDE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*[<"]([^>"]+)[>"]', re.MULTILINE)
# Qt's headers (<QWidget>, <QtCore>, <QtGui/...>, <qt6/QtGui/...>, qobject.h) and the display and window libraries' own.
DISPLAY_HEADER = re.compile(
    r"^(?:(?:.*/)?(?:Qt\w*|qt-?\d*)(?:/.*)?|Q[A-Z]\w*|q(?:object|widget|window|application|global)\.h|"
    r"(?:GL|GLES\d?|EGL|GLFW|SDL\d?|X11|xcb|wayland\w*|vulkan|imgui|gtk|gdk|Cocoa|OpenGL|OpenGLES|AppKit|MetalKit)/.*|"
    r"(?:glad|glew|glfw\d?|glut|freeglut|SDL\d?|imgui\w*|raylib|raygui|vulkan|wingdi|gdiplus|d3d\w+|dxgi\w*|"
    r"xcb|wayland-client)\.h)$"
)
DISPLAY_PACKAGE = re.compile(
    r"\b(?:Qt\d?|Qt\d?::\w+|Qt\d\w+|OpenGL|OpenGL::\w+|GL|EGL|GLU|GLUT|GLEW|glad|glfw\d?|SDL\d?|SDL\d?::\w+|X11|"
    r"X11::\w+|xcb|Wayland|Vulkan|Vulkan::\w+|imgui|raylib|gtk\w*|opengl32|gdi32|d3d\d+|dxgi)\b"
)
COMMAND = re.compile(
    r"\b(find_package|find_library|pkg_check_modules|pkg_search_module|FetchContent_Declare|target_link_libraries|"
    r"link_libraries|add_subdirectory|include)\s*\(([^()]*)\)",
    re.IGNORECASE,
)
DISPLAY_LIBRARY = re.compile(
    rb"(?i)(?:libQt\d?\w*\.so|Qt\d\w+\.dll|Qt\w+\.framework|lib(?:GL|GLX|OpenGL|EGL|GLU|GLEW|glfw|glut|X11|xcb|Xext|"
    rb"wayland-\w+|vulkan|SDL\d?|gtk-\d|gdk-\d)(?:[-.\w]*)?\.(?:so|dylib)|(?:opengl32|glfw3|vulkan-1|SDL2|gdi32|"
    rb"dxgi|d3d\d+)\.dll|(?:OpenGL|AppKit|Cocoa)\.framework)"
)


def _files(root: Path) -> Iterator[Path]:
    for path in sorted(root.rglob("*")):
        parts = path.relative_to(root).parts
        if path.is_file() and parts[0] != VIEWER and "build" not in parts:
            yield path


def display_includes(root: Path) -> list[str]:
    """Each include of a Qt, display or window header in the core's sources, the debug viewer's own apart."""
    problems: list[str] = []
    for path in _files(root):
        if path.suffix not in SOURCES:
            continue
        for header in INCLUDE.findall(path.read_text(encoding="utf-8", errors="replace")):
            if DISPLAY_HEADER.match(header) is not None or VIEWER in header:
                problems.append(f"{path.relative_to(root).as_posix()}: {header}")
    return problems


def display_packages(root: Path) -> list[str]:
    """Each CMake command of the core that finds, fetches, includes or links a display package, or that uses the debug
    viewer; the top-level `add_subdirectory(viewer_debug)` alone is allowed."""
    problems: list[str] = []
    for path in _files(root):
        if path.name != "CMakeLists.txt" and path.suffix != ".cmake":
            continue
        code = re.sub(r"#[^\n]*", "", path.read_text(encoding="utf-8"))
        for command, arguments in COMMAND.findall(code):
            words = " ".join(arguments.split())
            top = path == root / "CMakeLists.txt" and command == "add_subdirectory" and words == VIEWER
            if not top and (DISPLAY_PACKAGE.search(words) is not None or VIEWER in words):
                problems.append(f"{path.relative_to(root).as_posix()}: {command}({words})")
    return problems


@pytest.mark.req("KER-026")
def test_ker_026_the_core_sources_include_no_display_header() -> None:
    walked = {path.relative_to(CORE).as_posix() for path in _files(CORE)}
    assert {"kernel/src/cosim_kernel.cpp", "kernel/include/mechsim/kernel/kernel.hpp"} <= walked
    assert display_includes(CORE) == []


@pytest.mark.req("KER-026")
def test_ker_026_the_core_build_links_no_display_library_and_not_its_debug_viewer() -> None:
    text = (CORE / "kernel" / "CMakeLists.txt").read_text(encoding="utf-8")
    links = [arguments.split()[0] for command, arguments in COMMAND.findall(text) if command == "target_link_libraries"]
    assert "mechsim_kernel" in links
    assert display_packages(CORE) == []


@pytest.mark.req("KER-026")
def test_ker_026_the_built_extension_names_no_display_library() -> None:
    """The dynamic library names stand as plain text in an ELF, Mach-O or PE file; the C++ runtime's or Python's own
    is among them, so the read is not of an empty table."""
    binary = Path(str(_core.extension.__file__)).read_bytes()
    assert re.search(rb"libstdc\+\+\.so|libc\+\+|python3\w*\.dll", binary) is not None
    assert DISPLAY_LIBRARY.findall(binary) == []


@pytest.mark.req("KER-026")
@pytest.mark.parametrize(
    "header",
    [
        "QObject",
        "QtCore",
        "QtGlobal",
        "QtWidgets",
        "QtWidgets/QWidget",
        "qt6/QtCore/QObject",
        "qt6/QtGlobal",
        "qt5/QtGui/qpainter.h",
        "x86_64-linux-gnu/qt6/QtCore/QObject",
        "qwidget.h",
        "GL/gl.h",
        "GLFW/glfw3.h",
        "X11/Xlib.h",
        "SDL.h",
        "imgui.h",
    ],
)
def test_ker_026_a_display_header_is_found_outside_the_debug_viewer_only(header: str, tmp_path: Path) -> None:
    for directory in ("kernel", VIEWER):
        (tmp_path / directory).mkdir()
        (tmp_path / directory / "window.cpp").write_text(f"#include <vector>\n#include <{header}>\n", encoding="utf-8")
    assert display_includes(tmp_path) == [f"kernel/window.cpp: {header}"]


@pytest.mark.req("KER-026")
@pytest.mark.parametrize("header", ["Eigen/QR", "Eigen/src/QR/HouseholderQR.h", "queue", "mechsim/kernel/qty.hpp"])
def test_ker_026_a_header_that_only_looks_like_qts_is_not_found(header: str, tmp_path: Path) -> None:
    (tmp_path / "kernel").mkdir()
    (tmp_path / "kernel" / "solve.cpp").write_text(f"#include <{header}>\n", encoding="utf-8")
    assert display_includes(tmp_path) == []


@pytest.mark.req("KER-026")
@pytest.mark.parametrize(
    "command",
    [
        "find_package(Qt6 REQUIRED COMPONENTS Widgets)",
        "target_link_libraries(mechsim_kernel PRIVATE Qt6::Core)",
        "target_link_libraries(mechsim_kernel PRIVATE glfw)",
        "target_link_libraries(mechsim_kernel\n    PRIVATE mechsim_warnings OpenGL::GL)",
        "target_link_libraries(mechsim_kernel PRIVATE mechsim_viewer_debug)",
        "FetchContent_Declare(imgui GIT_TAG v1.90)",
        "add_subdirectory(../viewer_debug viewer)",
    ],
)
def test_ker_026_a_display_dependency_in_the_build_is_found(command: str, tmp_path: Path) -> None:
    (tmp_path / "kernel").mkdir()
    (tmp_path / "CMakeLists.txt").write_text("add_subdirectory(kernel)\nadd_subdirectory(viewer_debug)\n", "utf-8")
    (tmp_path / "kernel" / "CMakeLists.txt").write_text(f"# Qt6 is not used\n{command}\n", encoding="utf-8")
    found = display_packages(tmp_path)
    assert len(found) == 1, found
    assert found[0].startswith("kernel/CMakeLists.txt: ")


@pytest.mark.req("KER-026")
@pytest.mark.parametrize(
    "name", [b"libQt6Core.so.6", b"libGL.so.1", b"libX11.so.6", b"Qt6Gui.dll", b"OPENGL32.dll", b"libglfw.so.3"]
)
def test_ker_026_a_display_library_name_is_found_in_a_binary(name: bytes) -> None:
    assert DISPLAY_LIBRARY.search(b"\x00libm.so.6\x00" + name + b"\x00") is not None
    assert DISPLAY_LIBRARY.search(b"\x00libm.so.6\x00libstdc++.so.6\x00KERNEL32.dll\x00") is None

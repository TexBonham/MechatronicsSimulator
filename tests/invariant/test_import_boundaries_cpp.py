"""INV-015's part that `tools/check_imports.py` does not cover (it checks every Python import and the Renode client's
C header): C++ includes of the engine outside its adapter, includes, CMake packages and Python requirements of Qt, a
display library or another engine."""

from __future__ import annotations

import re
import tomllib
from collections.abc import Mapping
from pathlib import Path

import pytest

from check_imports import C_SUFFIXES, INCLUDE_DIRECTIVE, default_root, iter_files, location_matches, relative_location

# Header pattern -> where an include of it may stand, and the rule.
HEADERS: dict[str, tuple[tuple[str, ...], str]] = {
    r"mechsim/engine/.+": (
        # The bindings' engine module is what the Python rule keeps behind `mechsim/physics/native/`.
        ("core/engine/", "core/physics/native/", "core/bindings/src/"),
        "the engine stays behind its adapter",
    ),
    r"(?:mujoco|chrono|bullet|dart)/.+|mujoco\.h|btBullet\w*\.h": ((), "no other engine is linked (ADR 0004)"),
    r"(?:Q[A-Z]\w*|Qt\w*/.+|(?:GLFW|GL|GLES\d*|glad|X11|SDL\d*|imgui|vtk)\b.*|vtk\w+\.h)": (
        ("core/viewer_debug/",),
        "the core is headless",
    ),
}
PACKAGE = re.compile(
    r"(?:find_package|pkg_check_modules|FetchContent_Declare|find_library)\s*\(\s*"
    r"((?:Qt|glfw|OpenGL|glad|SDL|VTK|X11|imgui|mujoco|chrono|bullet)\w*)",
    re.IGNORECASE,
)
REQUIREMENT = re.compile(
    r"^(?:pyside|pyqt|qtpy|vtk|pyvista|glfw|pyopengl|pygame|pyglet|mujoco|pychrono|pybullet)", re.I
)


def include_violations(text: str, location: str) -> list[str]:
    found = []
    for header in INCLUDE_DIRECTIVE.findall(text):
        for pattern, (allowed, reason) in HEADERS.items():
            if re.fullmatch(pattern, header.strip()) is not None and not location_matches(location, allowed):
                found.append(f"{location}: {header.strip()}: {reason}")
    return found


def package_violations(text: str, location: str) -> list[str]:
    if location.startswith("core/viewer_debug/"):
        return []
    plain = re.sub(r"#.*", "", text)
    return [f"{location}: {name}" for name in PACKAGE.findall(plain)]


def requirement_violations(project: Mapping[str, object]) -> list[str]:
    """The display and engine packages a `[project]` table requires, its extras included."""
    listed = list(project.get("dependencies", []))  # type: ignore[call-overload]
    for extra in project.get("optional-dependencies", {}).values():  # type: ignore[attr-defined]
        listed += extra
    assert len(listed) > 0
    return [item for item in listed if REQUIREMENT.match(item) is not None]


@pytest.mark.req("INV-015")
def test_no_cpp_file_includes_the_engine_outside_its_adapter_or_a_display_library() -> None:
    root = default_root()
    files = [(path, relative_location(path, root)) for path in iter_files(root, C_SUFFIXES)]
    tops = {location.split("/")[0] for _, location in files}
    assert tops >= {"board_interface", "chips", "core", "firmware"}
    texts = {location: path.read_text(encoding="utf-8", errors="replace") for path, location in files}
    including = {name for name, text in texts.items() if '#include "mechsim/engine/' in text}
    assert any(name.startswith("core/physics/native/") for name in including)
    assert [item for location, text in texts.items() for item in include_violations(text, location)] == []


@pytest.mark.req("INV-015")
def test_no_build_file_or_requirement_names_a_display_library_or_another_engine() -> None:
    root = default_root()
    files = [path for path in iter_files(root, frozenset({".txt", ".cmake"})) if "third_party" not in path.parts]
    locations = [(path, relative_location(path, root)) for path in files]
    builds = [(path, name) for path, name in locations if path.suffix == ".cmake" or path.name == "CMakeLists.txt"]
    assert {"CMakeLists.txt", "core/kernel/CMakeLists.txt", "core/engine/CMakeLists.txt"} <= {n for _, n in builds}
    assert [item for path, name in builds for item in package_violations(path.read_text("utf-8"), name)] == []
    project = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    assert requirement_violations(project) == []


@pytest.mark.req("INV-015")
@pytest.mark.parametrize(
    ("header", "location", "count"),
    [
        ("mechsim/engine/multibody_model.hpp", "core/kernel/src/physics_party.cpp", 1),
        ("mechsim/engine/multibody_model.hpp", "core/controller/src/native_controller_runtime.cpp", 1),
        ("mechsim/engine/multibody_model.hpp", "core/physics/native/src/native_adapter.cpp", 0),
        ("mujoco/mujoco.h", "core/physics/native/src/native_adapter.cpp", 1),
        ("QWidget", "core/kernel/src/kernel.cpp", 1),
        ("QtWidgets/QApplication", "core/signals/src/signal_layer.cpp", 1),
        ("GLFW/glfw3.h", "core/engine/src/world.cpp", 1),
        ("vtkRenderer.h", "core/engine/src/world.cpp", 1),
        ("GLFW/glfw3.h", "core/viewer_debug/src/window.cpp", 0),
        ("mechsim/kernel/party.hpp", "core/controller/src/controller_party.cpp", 0),
    ],
)
def test_a_crossing_include_is_found(header: str, location: str, count: int) -> None:
    for text in (f'#include "{header}"\n', f"#  include <{header}>\n"):
        assert len(include_violations("#include <vector>\n" + text, location)) == count


@pytest.mark.req("INV-015")
def test_a_display_package_or_requirement_is_found() -> None:
    text = "find_package(Eigen3)\nfind_package(Qt6 REQUIRED COMPONENTS Widgets)\n# find_package(glfw3)\n"
    assert package_violations(text, "core/kernel/CMakeLists.txt") == ["core/kernel/CMakeLists.txt: Qt6"]
    assert package_violations(text, "core/viewer_debug/CMakeLists.txt") == []
    project = {"dependencies": ["numpy", "PySide6>=6"], "optional-dependencies": {"view": ["vtk==9", "coacd"]}}
    assert requirement_violations(project) == ["PySide6>=6", "vtk==9"]


@pytest.mark.req("INV-015")
def test_a_crossing_file_in_a_repository_is_found(tmp_path: Path) -> None:
    """The walk itself: a source added to a folder of the tree is read and reported by its place."""
    source = tmp_path / "core" / "kernel" / "src" / "deep" / "shortcut.hpp"
    source.parent.mkdir(parents=True)
    source.write_text('#include "mechsim/engine/world.hpp"\n', encoding="utf-8")
    (path,) = iter_files(tmp_path, C_SUFFIXES)
    assert len(include_violations(path.read_text(encoding="utf-8"), relative_location(path, tmp_path))) == 1

"""INV-015's part that `tools/check_imports.py` does not cover (it checks every Python import and the Renode client's
C header): C++ includes of the engine outside its adapter, however the path is spelled, and includes, CMake packages,
link targets and Python requirements of Qt, a display library or another engine."""

from __future__ import annotations

import re
import tomllib
from collections.abc import Mapping
from functools import cache
from pathlib import Path

import pytest

from check_imports import C_SUFFIXES, INCLUDE_DIRECTIVE, default_root, iter_files, location_matches, relative_location

# The bindings' engine module is what the Python rule keeps behind `mechsim/physics/native/`.
ENGINE_USERS = ("core/engine/", "core/physics/native/", "core/bindings/")
VIEWER = ("core/viewer_debug/",)
ENGINE_RULE = "the engine stays behind its adapter"
ENGINE_HEADER = r"(?:.*/)?mechsim/engine/.+"
# Header pattern -> where an include of it may stand, and the rule. The engine's headers are found by file as well.
HEADERS: dict[str, tuple[tuple[str, ...], str]] = {
    ENGINE_HEADER: (ENGINE_USERS, ENGINE_RULE),
    r"(?:mujoco|chrono|bullet|dart)/.+|mujoco\.h|btBullet\w*\.h": ((), "no other engine is linked (ADR 0004)"),
    # Qt: a class or module header (`QWidget`, `QtCore`, `QtGui/QWindow`), with or without its `qt6/` folder, and the
    # lower-case ones. `Eigen/QR` is no Qt header, so no other folder may stand before the name.
    r"(?:[Qq]t\d*/)?Q(?:t\w*|[A-Z]\w*)(?:/.+|\.h)?|[Qq]t\d*/.+"
    r"|q(?:t\w+|global|object|widget|window|string|\w*application)\.h"
    r"|(?:GLFW|GL|GLES\d*|EGL|glad|X11|SDL\d*|imgui|vtk|vulkan|gtk|wayland)\b.*|vtk\w+\.h": (
        VIEWER,
        "the core is headless",
    ),
}
PACKAGE = re.compile(
    r"(?:find_package|pkg_check_modules|FetchContent_Declare|find_library)\s*\(\s*"
    r"((?:Qt|glfw|OpenGL|glad|SDL|VTK|X11|imgui|mujoco|chrono|bullet)\w*)",
    re.IGNORECASE,
)
LINKS = re.compile(r"\b(?:target_)?link_libraries\s*\(([^)]*)\)")
# A link target of a display library or another engine: `Qt6::Core`, `glfw`, `-lGL`.
FOREIGN_TARGET = re.compile(
    r"(?:-l)?(?:Qt\d*|glfw\d*|OpenGL|GL|glad|SDL\d*|VTK|X11|imgui|mujoco|chrono|bullet)(?:::\w+|_\w+)?", re.IGNORECASE
)
REQUIREMENT = re.compile(
    r"^(?:pyside|pyqt|qtpy|vtk|pyvista|glfw|pyopengl|pygame|pyglet|mujoco|pychrono|pybullet)", re.I
)


@cache
def include_directories(core: Path) -> tuple[Path, ...]:
    """Every `include/` folder under `core/`, vendored code aside: a superset of any one target's."""
    return tuple(sorted(path for path in core.rglob("include") if path.is_dir() and "third_party" not in path.parts))


def included_files(name: str, source: Path, core: Path) -> list[Path]:
    """The files of the repository an include of `name` in `source` can mean, quoted or angled, with `..` and links
    resolved."""
    folders = (source.parent, *include_directories(core))
    return sorted({(folder / name).resolve() for folder in folders if (folder / name).is_file()})


def include_violations(text: str, location: str, root: Path) -> list[str]:
    """The includes of `text`, the file at `location` of the repository at `root`, that cross a boundary: by the
    spelled name, and for the engine also by the file it resolves to."""
    found = []
    for spelled in INCLUDE_DIRECTIVE.findall(text):
        header = spelled.strip()
        rules = [rule for pattern, rule in HEADERS.items() if re.fullmatch(pattern, header) is not None]
        engine = (root / "core" / "engine").resolve()
        files = included_files(header, root / location, root / "core")
        if any(path.is_relative_to(engine) for path in files) and HEADERS[ENGINE_HEADER] not in rules:
            rules.append(HEADERS[ENGINE_HEADER])
        found += [f"{location}: {header}: {why}" for allowed, why in rules if not location_matches(location, allowed)]
    return found


def package_violations(text: str, location: str) -> list[str]:
    """The packages found and the targets linked by a build file outside the place the library belongs."""
    plain = re.sub(r"#.*", "", text)
    linked = [item for items in LINKS.findall(plain) for item in items.replace('"', " ").split()]
    found = []
    if not location_matches(location, VIEWER):
        found += [f"{location}: {name}" for name in PACKAGE.findall(plain)]
        found += [f"{location}: links {item}" for item in linked if FOREIGN_TARGET.fullmatch(item) is not None]
    if not location_matches(location, ENGINE_USERS):
        found += [f"{location}: links {item}" for item in linked if item == "mechsim_engine"]
    return found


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
    assert included_files("mechsim/kernel/party.hpp", root / "core/controller/src/x.cpp", root / "core") != []
    assert [item for location, text in texts.items() for item in include_violations(text, location, root)] == []


@pytest.mark.req("INV-015")
def test_no_build_file_or_requirement_names_a_display_library_or_another_engine() -> None:
    root = default_root()
    files = [path for path in iter_files(root, frozenset({".txt", ".cmake"})) if "third_party" not in path.parts]
    locations = [(path, relative_location(path, root)) for path in files]
    builds = [(path, name) for path, name in locations if path.suffix == ".cmake" or path.name == "CMakeLists.txt"]
    assert {"CMakeLists.txt", "core/kernel/CMakeLists.txt", "core/engine/CMakeLists.txt"} <= {n for _, n in builds}
    linking = {name for path, name in builds if "mechsim_engine" in str(LINKS.findall(path.read_text("utf-8")))}
    assert "core/physics/native/CMakeLists.txt" in linking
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
        ("QtCore", "core/kernel/src/kernel.cpp", 1),
        ("QtGlobal", "core/kernel/src/kernel.cpp", 1),
        ("QtWidgets", "core/kernel/src/kernel.cpp", 1),
        ("qt6/QtCore/QObject", "core/kernel/src/kernel.cpp", 1),
        ("qt/QtCore", "core/kernel/src/kernel.cpp", 1),
        ("qglobal.h", "core/kernel/src/kernel.cpp", 1),
        ("QtCore", "core/viewer_debug/src/window.cpp", 0),
        ("EGL/egl.h", "core/kernel/src/kernel.cpp", 1),
        ("vulkan/vulkan.h", "core/kernel/src/kernel.cpp", 1),
        ("wayland-client.h", "core/kernel/src/kernel.cpp", 1),
        ("gtk/gtk.h", "core/kernel/src/kernel.cpp", 1),
        # No such header today: the spelled path decides where no file does.
        ("../../engine/include/mechsim/engine/world.hpp", "core/kernel/src/kernel.cpp", 1),
        ("Eigen/QR", "core/kernel/src/kernel.cpp", 0),
        ("chrono", "core/kernel/src/kernel.cpp", 0),
        ("../../engine/include/mechsim/engine/multibody_model.hpp", "core/kernel/src/kernel.cpp", 1),
        ("../../../engine/include/mechsim/engine/multibody_model.hpp", "core/physics/native/src/native_adapter.cpp", 0),
        ("../../kernel/include/mechsim/kernel/party.hpp", "core/controller/src/controller_party.cpp", 0),
        ("GLFW/glfw3.h", "core/engine/src/world.cpp", 1),
        ("vtkRenderer.h", "core/engine/src/world.cpp", 1),
        ("GLFW/glfw3.h", "core/viewer_debug/src/window.cpp", 0),
        ("mechsim/kernel/party.hpp", "core/controller/src/controller_party.cpp", 0),
    ],
)
def test_a_crossing_include_is_found(header: str, location: str, count: int) -> None:
    for text in (f'#include "{header}"\n', f"#  include <{header}>\n"):
        assert len(include_violations("#include <vector>\n" + text, location, default_root())) == count


@pytest.mark.req("INV-015")
def test_a_display_package_or_requirement_is_found() -> None:
    text = "find_package(Eigen3)\nfind_package(Qt6 REQUIRED COMPONENTS Widgets)\n# find_package(glfw3)\n"
    assert package_violations(text, "core/kernel/CMakeLists.txt") == ["core/kernel/CMakeLists.txt: Qt6"]
    assert package_violations(text, "core/viewer_debug/CMakeLists.txt") == []
    links = "target_link_libraries(mechsim_kernel PRIVATE Qt6::Core\n    mechsim_pins glfw) # Qt6::Gui\n"
    assert package_violations(links, "firmware/CMakeLists.txt") == [
        "firmware/CMakeLists.txt: links Qt6::Core",
        "firmware/CMakeLists.txt: links glfw",
    ]
    assert package_violations(links, "core/viewer_debug/CMakeLists.txt") == []
    engine = "target_link_libraries(mechsim_kernel PUBLIC mechsim_engine mechsim_warnings)\n"
    assert package_violations(engine, "core/kernel/CMakeLists.txt") == [
        "core/kernel/CMakeLists.txt: links mechsim_engine"
    ]
    assert package_violations(engine, "core/physics/native/CMakeLists.txt") == []
    project = {"dependencies": ["numpy", "PySide6>=6"], "optional-dependencies": {"view": ["vtk==9", "coacd"]}}
    assert requirement_violations(project) == ["PySide6>=6", "vtk==9"]


@pytest.mark.req("INV-015")
def test_a_crossing_file_in_a_repository_is_found(tmp_path: Path) -> None:
    """The walk itself: a source added to a folder of the tree is read and reported by its place."""
    header = tmp_path / "core" / "engine" / "include" / "world.hpp"
    source = tmp_path / "core" / "kernel" / "src" / "deep" / "shortcut.hpp"
    for path in (header, source):
        path.parent.mkdir(parents=True)
    header.write_text("#pragma once\n", encoding="utf-8")
    # The engine's file by its bare name, as an include folder of the target would let it be spelled.
    for spelled in ('"mechsim/engine/world.hpp"', "<world.hpp>", '"../../../engine/include/world.hpp"'):
        source.write_text(f"#include {spelled}\n", encoding="utf-8")
        texts = {
            relative_location(path, tmp_path): path.read_text("utf-8") for path in iter_files(tmp_path, C_SUFFIXES)
        }
        found = [item for name, text in texts.items() for item in include_violations(text, name, tmp_path)]
        assert found == [f"core/kernel/src/deep/shortcut.hpp: {spelled[1:-1]}: {ENGINE_RULE}"]

"""INV-004's second sentence, any source of nondeterminism is seeded or removed: the sources a scan can see in the code
a run executes (`mechsim/`, `core/` and `firmware/` without tests and vendored code). The first sentence is the
run-twice tests' (`test_run_twice_shipped_cases.py`, INV-014), and INV-023's fresh interpreters, each with its own
string hash seed, cover the order of a Python set."""

from __future__ import annotations

import ast
import re
import subprocess
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT
from tests.invariant.test_design_names import braced_code

PYTHON = re.compile(
    r"^(?:random|secrets|uuid|datetime\.datetime\.(?:now|today|utcnow)|datetime\.date\.today|os\.(?:urandom|getrandom)"
    r"|time\.(?:time|time_ns|monotonic|monotonic_ns|perf_counter|perf_counter_ns|localtime|gmtime)"
    r"|(?:numpy|np)\.random\.(?!SeedSequence\b|default_rng\b|Generator\b)\w+)(?:\.|$)"
)
UNSEEDED = ("numpy.random.default_rng", "np.random.default_rng", "numpy.random.SeedSequence", "np.random.SeedSequence")
CPP = re.compile(
    r"\brandom_device\b|\bs?rand\s*\(|\b(?:mt19937|minstd_rand0?|ranlux\w+|default_random_engine)\b"
    r"|\b\w+_distribution\s*<|\b(?:system|steady|high_resolution)_clock\b|\btime\s*\(\s*(?:nullptr|NULL|0|&)"
    r"|\bstd::(?:jthread|thread|async)\b|\bpthread_create\b|#\s*pragma\s+omp|\bunordered_(?:multi)?(?:map|set)\b"
)
# (file, source) -> why no recorded value follows it.
ALLOWED = {
    ("mechsim/cli.py", "secrets.token_urlsafe"): "the served process's access token",
    ("mechsim/facade/server.py", "uuid.uuid4"): "a protocol message's id",
    ("mechsim/testing/core_wiring.py", "time.monotonic"): "how long to wait for the firmware build's lock",
    ("core/controller/renode/src/renode_controller_runtime.cpp", "steady_clock"): "time limits on Renode's replies, "
    "whose expiry ends the run as an error; virtual time comes from the kernel",
}


def python_sources(text: str) -> set[str]:
    """The nondeterministic calls and names of a Python source, by dotted name; a generator made without a seed."""
    found: set[str] = set()
    for node in ast.walk(ast.parse(text)):
        if isinstance(node, ast.Attribute):
            name = ast.unparse(node)
            if "(" not in name and PYTHON.match(name) is not None:
                found.add(name)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            found |= {f"{node.module}.{a.name}" for a in node.names if PYTHON.match(f"{node.module}.{a.name}")}
        elif isinstance(node, ast.Call) and ast.unparse(node.func) in UNSEEDED:
            if len(node.args) + len(node.keywords) == 0 or "None" in [ast.unparse(item) for item in node.args]:
                found.add(f"{ast.unparse(node.func)}()")
    return found


def cpp_sources(text: str) -> set[str]:
    return {match.group(0) for match in CPP.finditer(braced_code(text))}


def run_code() -> list[str]:
    listing = subprocess.run(
        [
            "git",
            "-C",
            str(ROOT),
            "ls-files",
            "--cached",
            "--others",
            "--exclude-standard",
            "mechsim",
            "core",
            "firmware",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    skipped = {"tests", "third_party", "vendor"}
    suffixes = (".py", ".c", ".cpp", ".h", ".hpp")
    names = sorted(set(listing.stdout.splitlines()))
    return [name for name in names if name.endswith(suffixes) and not skipped & set(Path(name).parts)]


@pytest.mark.req("INV-004")
def test_the_code_a_run_executes_names_no_unseeded_source() -> None:
    files = [name for name in run_code() if (ROOT / name).is_file()]
    assert {name.split("/")[0] for name in files} == {"mechsim", "core", "firmware"}
    found: set[tuple[str, str]] = set()
    for name in files:
        text = (ROOT / name).read_text(encoding="utf-8")
        read = cpp_sources
        if name.endswith(".py"):
            read = python_sources
        found |= {(name, source) for source in read(text)}
    assert sorted(found - set(ALLOWED)) == []
    assert sorted(set(ALLOWED) - found) == [], "an allowance without its source"


@pytest.mark.req("INV-004")
@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ("import random\nx = random.random()\n", {"random.random"}),
        ("from random import gauss\n", {"random.gauss"}),
        ("import numpy as np\nx = np.random.normal()\n", {"np.random.normal"}),
        ("import numpy as np\nx = np.random.default_rng()\n", {"np.random.default_rng()"}),
        ("import numpy as np\nx = np.random.default_rng(None)\n", {"np.random.default_rng()"}),
        ("import numpy as np\nx = np.random.default_rng(7).normal()\n", set()),
        ("import time\nstamp = time.time()\n", {"time.time"}),
        ("import datetime\nstamp = datetime.datetime.now()\n", {"datetime.datetime.now"}),
        ("import os\nkey = os.urandom(4)\n", {"os.urandom"}),
        ("time = 3.0\nresult = event.time\n", set()),
    ],
)
def test_a_python_source_of_nondeterminism_is_found(text: str, expected: set[str]) -> None:
    assert python_sources(text) == expected


@pytest.mark.req("INV-004")
@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ("std::random_device seed;", {"random_device"}),
        ("int x = rand();", {"rand("}),
        ("std::mt19937 engine;", {"mt19937"}),
        ("std::normal_distribution<double> noise;", {"normal_distribution<"}),
        ("auto now = std::chrono::system_clock::now();", {"system_clock"}),
        ("seed = time(nullptr);", {"time(nullptr"}),
        ("std::thread worker(run);", {"std::thread"}),
        ("std::unordered_map<int, int> table;", {"unordered_map"}),
        ("// std::random_device\ndouble operand(double x); auto t = error.time();", set()),
    ],
)
def test_a_cpp_source_of_nondeterminism_is_found(text: str, expected: set[str]) -> None:
    assert cpp_sources(text) == expected

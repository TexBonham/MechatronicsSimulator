"""INV-004's second sentence, any source of nondeterminism is seeded or removed: the sources a scan can see in the code
a run executes (`mechsim/`, `core/` and `firmware/` without tests and vendored code). The first sentence is the
run-twice tests' (`test_run_twice_shipped_cases.py`, INV-014), and INV-023's fresh interpreters, each with its own
string hash seed, cover the order of a Python set.

Python names are resolved through the file's imports, so an alias or a `from` import is read as what it stands for.
What review still holds: a directory's order in Python (every listing here is sorted), `hash` and `id` of an object,
and in C++ a container keyed by a pointer behind an alias (`map<BodyPtr, int>`); one written as a pointer is found."""

from __future__ import annotations

import ast
import re
import subprocess
from collections.abc import Mapping
from pathlib import Path

import pytest

from check_imports import dynamic_import_target
from mechsim.testing.schema import ROOT
from tests.invariant.test_design_names import braced_code

# Dotted names after `imports` has resolved them.
PYTHON = re.compile(
    r"^(?:random|secrets|uuid|datetime\.datetime\.(?:now|today|utcnow)|datetime\.date\.today|os\.(?:urandom|getrandom)"
    r"|time\.(?:time|monotonic|perf_counter|process_time|thread_time|clock_gettime)(?:_ns)?"
    r"|time\.(?:localtime|gmtime|ctime|asctime|strftime)"
    r"|numpy\.random\.(?!SeedSequence\b|default_rng\b|Generator\b)\w+"
    r"|threading\.(?:Thread|Timer)|_thread\.\w+|asyncio\.to_thread|concurrent\.futures\.\w+|multiprocessing\.\w+"
    r")(?:\.|$)"
)
# `from x import *` of one of these hides which of its names is used.
MODULES = (
    "random",
    "secrets",
    "uuid",
    "datetime",
    "time",
    "numpy.random",
    "threading",
    "_thread",
    "concurrent.futures",
)
UNSEEDED = ("numpy.random.default_rng", "numpy.random.SeedSequence")
CPP = re.compile(
    r"\brandom_device\b|\bs?rand\s*\(|\b(?:mt19937|minstd_rand0?|ranlux\w+|default_random_engine)\b"
    r"|\b\w+_distribution\s*<|\b(?:arc4random\w*|getrandom|getentropy|__rdtscp?)\s*\("
    r"|\b(?:system|steady|high_resolution|utc|tai|gps|file)_clock\b|\btime\s*\(\s*(?:nullptr|NULL|0|&)"
    r"|\b(?:clock_gettime|gettimeofday|timespec_get)\s*\("
    # C's `clock()` gives a number: a member read from the call, or a `const` function, is another function's name (the
    # signal components' accessor of the kernel's clock data).
    r"|\bclock\s*\(\s*\)(?!\s*(?:const\b|\.|->))"
    r"|\bstd::(?:jthread|thread|async)\b|\bthis_thread::get_id\b|\bpthread_create\b|#\s*pragma\s+omp"
    r"|\bexecution::(?:par|par_unseq|unseq)\b|\bunordered_(?:multi)?(?:map|set)\b"
    # Ordered by an address, plain or held by a smart pointer.
    r"|\b(?:multi)?(?:map|set)\s*<\s*(?:const\s+)?(?:[\w:]+(?:\s*<[^<>]*>)?(?:\s+const)?\s*\*|(?:std::)?(?:shared|unique)_ptr\b)"
)
# (file, source) -> why no recorded value follows it.
ALLOWED = {
    ("mechsim/cli.py", "secrets.token_urlsafe"): "the served process's access token",
    ("mechsim/facade/server.py", "uuid.uuid4"): "a protocol message's id",
    ("mechsim/facade/server.py", "asyncio.to_thread"): "a run on a worker thread beside the socket loop, one run at a "
    "time (`_run_lock`); a request, one at a time too (`_facade_lock`), may be answered beside it, and no other thread "
    "is started by the code scanned here",
    ("mechsim/testing/core_wiring.py", "time.monotonic"): "how long to wait for the firmware build's lock",
    ("core/controller/renode/src/renode_controller_runtime.cpp", "steady_clock"): "time limits on Renode's replies, "
    "whose expiry ends the run as an error; virtual time comes from the kernel",
}


def imports(tree: ast.AST) -> dict[str, str]:
    """Each name an import of the file binds, in any scope, with the dotted name it stands for."""
    names: dict[str, str] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.asname is None:
                    top = alias.name.split(".")[0]
                    names[top] = top
                else:
                    names[alias.asname] = alias.name
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            for alias in node.names:
                names[alias.asname or alias.name] = f"{node.module}.{alias.name}"
    return names


def dotted(node: ast.AST, names: Mapping[str, str]) -> str:
    """The dotted name an expression stands for, an `import_module` call of a literal name included; "" for any other
    expression."""
    if isinstance(node, ast.Name):
        return names.get(node.id, "")
    if isinstance(node, ast.Call):
        return dynamic_import_target(node) or ""
    if isinstance(node, ast.Attribute):
        base = dotted(node.value, names)
        if base != "":
            return f"{base}.{node.attr}"
    return ""


def unseeded(call: ast.Call) -> bool:
    """Whether a generator's call gives no seed, or `None` for it, by position or by name."""
    seeds = [*call.args[:1], *[item.value for item in call.keywords if item.arg in ("seed", "entropy")]]
    return len(seeds) == 0 or any(ast.unparse(seed) == "None" for seed in seeds)


def python_sources(text: str) -> set[str]:
    """The nondeterministic calls and names of a Python source, by dotted name; a generator made without a seed."""
    tree = ast.parse(text)
    names = imports(tree)
    found: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute | ast.Name):
            name = dotted(node, names)
            if "." in name and PYTHON.match(name) is not None:
                found.add(name)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            found |= {f"{node.module}.{a.name}" for a in node.names if PYTHON.match(f"{node.module}.{a.name}")}
            if node.module in MODULES and "*" in [alias.name for alias in node.names]:
                found.add(f"{node.module}.*")
        elif isinstance(node, ast.Call) and dotted(node.func, names) in UNSEEDED and unseeded(node):
            found.add(f"{dotted(node.func, names)}()")
    return found


def cpp_sources(text: str) -> set[str]:
    return {re.sub(r"\s+", " ", match.group(0)) for match in CPP.finditer(braced_code(text))}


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
        ("import numpy as np\nx = np.random.normal()\n", {"numpy.random.normal"}),
        ("import numpy as np\nx = np.random.default_rng()\n", {"numpy.random.default_rng()"}),
        ("import numpy as np\nx = np.random.default_rng(None)\n", {"numpy.random.default_rng()"}),
        ("import numpy as np\nx = np.random.default_rng(7).normal()\n", set()),
        ("import time\nstamp = time.time()\n", {"time.time"}),
        ("import datetime\nstamp = datetime.datetime.now()\n", {"datetime.datetime.now"}),
        ("import os\nkey = os.urandom(4)\n", {"os.urandom"}),
        ("from datetime import datetime\nx = datetime.now()\n", {"datetime.datetime.now"}),
        ("import datetime as dt\nx = dt.datetime.now()\n", {"datetime.datetime.now"}),
        ("from datetime import date as day\nx = day.today()\n", {"datetime.date.today"}),
        ("import random as rnd\nx = rnd.random()\n", {"random.random"}),
        ("from random import *\n", {"random.*"}),
        ("import importlib\nx = importlib.import_module('random').random()\n", {"random.random"}),
        ("from numpy.random import default_rng\nr = default_rng()\n", {"numpy.random.default_rng()"}),
        ("from numpy import random as npr\nr = npr.default_rng(None)\n", {"numpy.random.default_rng()"}),
        ("import numpy\nx = numpy.random.default_rng(seed=None)\n", {"numpy.random.default_rng()"}),
        ("import numpy as np\nx = np.random.SeedSequence(spawn_key=(1,))\n", {"numpy.random.SeedSequence()"}),
        ("import numpy as np\nx = np.random.SeedSequence(entropy=7, spawn_key=(1,))\n", set()),
        ("import numpy as np\nnp.random.seed()\n", {"numpy.random.seed"}),
        ("import threading\nt = threading.Thread(target=f)\n", {"threading.Thread"}),
        ("import threading\nlock = threading.Lock()\n", set()),
        ("from concurrent.futures import ThreadPoolExecutor\n", {"concurrent.futures.ThreadPoolExecutor"}),
        ("import multiprocessing as mp\npool = mp.Pool(4)\n", {"multiprocessing.Pool"}),
        ("import asyncio\nx = asyncio.to_thread(f)\n", {"asyncio.to_thread"}),
        ("import time\nt = time.process_time()\n", {"time.process_time"}),
        ("from time import thread_time_ns as cpu\nt = cpu()\n", {"time.thread_time_ns"}),
        ("from time import perf_counter\n", {"time.perf_counter"}),
        ("import time\ntime.sleep(0.1)\n", set()),
        ("time = 3.0\nresult = event.time\n", set()),
        ("def f(random, time):\n    return random.random() + time.time()\n", set()),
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
        ("clock_gettime(CLOCK_MONOTONIC, &ts);", {"clock_gettime("}),
        ("gettimeofday(&tv, nullptr);", {"gettimeofday("}),
        ("auto t = clock();", {"clock()"}),
        ("const double s = double(std::clock()) / CLOCKS_PER_SEC;", {"clock()"}),
        ("const auto now = std::chrono::utc_clock::now();", {"utc_clock"}),
        ("time_t now; time(&now);", {"time(&"}),
        ("getrandom(buf, 8, 0);", {"getrandom("}),
        ("arc4random();", {"arc4random("}),
        ("auto n = __rdtsc();", {"__rdtsc("}),
        ("std::for_each(std::execution::par, a, b, f);", {"execution::par"}),
        ("auto id = std::this_thread::get_id();", {"this_thread::get_id"}),
        ("std::map<Body*, int> order;", {"map<Body*"}),
        ("std::set<const kernel::Body *> seen;", {"set<const kernel::Body *"}),
        ("std::multimap<std::shared_ptr<Body>, int> table;", {"multimap<std::shared_ptr"}),
        ("std::map<int, Body*> by_index; std::map<std::string, std::vector<Body*>> by_name;", set()),
        ("const ComponentClock& clock() const noexcept; auto n = clock().period.count();", set()),
        ("// std::random_device\ndouble operand(double x); auto t = error.time();", set()),
    ],
)
def test_a_cpp_source_of_nondeterminism_is_found(text: str, expected: set[str]) -> None:
    assert cpp_sources(text) == expected

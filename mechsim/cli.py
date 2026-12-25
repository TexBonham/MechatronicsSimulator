"""The command-line client (ADR 0006 first client, ADR 0012 L9): validate, run, suite, replay, import-urdf,
import-step, fea-import and channels, every one through the facade and nothing else (TST-034, FAC-001). Headless
(TST-035).
`serve` runs the facade service and the browser client (VIE-012).

Exit status: 0 passed (or every file valid), 1 failed (a criterion failed, or a file is invalid), 2 error (a run error
or a case that could not run, an unknown file kind, a missing path, a usage error, or no simulation driver wired).
"""

from __future__ import annotations

import argparse
import asyncio
import dataclasses
import secrets
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TextIO

from mechsim.facade.files import file_kind
from mechsim.facade.server import serve
from mechsim.facade.service import (
    STEP_INSTALL_HINT,
    URDF_PROCESSES,
    Facade,
    FacadeError,
    FacadeServices,
    add_step_arguments,
    catalog_errors_once,
    default_services,
)

EXIT_PASS = 0
EXIT_FAIL = 1
EXIT_ERROR = 2
SET_HELP = "bind an open parameter, or override instance:<name>.<parameter> or instance:<name>.part"
_STATUS_EXIT = {"pass": EXIT_PASS, "fail": EXIT_FAIL, "error": EXIT_ERROR}
FILES_ROOT_HELP = "root the paths must lie under (default: the current folder)"

CliServices = FacadeServices

__all__ = ["CliError", "CliServices", "default_services", "file_kind", "main", "main_exit"]


class CliError(RuntimeError):
    """A command-line input the CLI cannot use (for example a malformed --set)."""


# ===== validate ========================================================


def _validate(paths: Sequence[Path], design: Path | None, facade: Facade, out: TextIO, err: TextIO) -> int:
    status = EXIT_PASS
    results = []
    for path in paths:
        try:
            results.append(facade.validate(path, design))
        except FacadeError as error:
            if error.field == "design":
                raise
            err.write(f"{error.message}\n")
            status = EXIT_ERROR
    for result in catalog_errors_once(results, design):
        for file in result.files:
            if file.kind is None:
                err.write("\n".join(file.errors) + "\n")
                status = EXIT_ERROR
            elif len(file.errors) > 0:
                err.write("\n".join(file.errors) + "\n")
                status = max(status, EXIT_FAIL)
            else:
                out.write("".join(f"{line}\n" for line in file.warnings))
                out.write(f"{file.path}: valid {file.kind}\n")
    return status


# ===== run, suite, replay ==============================================


def _bindings(pairs: Sequence[str]) -> dict[str, str]:
    bindings: dict[str, str] = {}
    for pair in pairs:
        name, separator, value = pair.partition("=")
        if separator == "" or name.strip() == "":
            raise CliError(f"--set takes name=value, got {pair!r}")
        bindings[name.strip()] = value.strip()
    return bindings


def _run(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    bindings = _bindings(arguments.set)
    result = facade.run_case(arguments.case, arguments.design, bindings, arguments.out, arguments.dry)
    if result.dry is not None:
        out.write(
            f"dry run {result.case_id}: base rate {result.dry.base_rate} Hz, "
            f"{result.dry.commands} commands, {result.dry.faults} faults scheduled\n"
        )
        return EXIT_PASS
    out.write(result.report_text)
    if result.archive is not None:
        out.write(f"archive: {result.archive}\n")
    return _STATUS_EXIT[result.status]


def _suite(arguments: argparse.Namespace, facade: Facade, out: TextIO, err: TextIO) -> int:
    bindings = _bindings(arguments.set)
    run = facade.run_suite(
        arguments.suite, arguments.design, bindings, arguments.out, arguments.report, arguments.write_baseline
    )
    out.write(run.report_text)
    if run.diff_text is not None:
        out.write(run.diff_text)
    if run.report_path is not None:
        out.write(f"report: {run.report_path}\n")
    if run.markdown_path is not None:
        out.write(f"shareable report: {run.markdown_path}\n")
    if run.baseline_path is not None:
        out.write(f"baseline: {run.baseline_path}\n")
    for message in run.errors:
        err.write(message + "\n")
    if len(run.errors) > 0:
        return EXIT_ERROR
    return _STATUS_EXIT[run.status]


def _replay(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    """The event timeline from the archive alone (TST-033), through the facade's replay (FAC-008)."""
    handle = facade.replay_open(arguments.archive)
    out.write(
        f"Run {handle.run_id}: case {handle.case_id}, design {handle.design_name} {handle.design_version}, "
        f"seed {handle.seed}, controller mode {handle.controller_mode}\n"
    )
    for event in facade.events(handle.run_id).events:
        out.write(f"{event.t:12.6f} s  {event.source}  {event.kind}  {event.detail}\n")
    out.write(f"ended: {handle.end_reason} at {handle.end_time:.12g} s\n")
    if handle.error is not None:
        out.write(f"error: {handle.error}\n")
    return EXIT_PASS


# ===== imports =========================================================


def _import_urdf(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    """FAC-021: prints what `python -m mechsim.design.urdf` prints."""
    facade.import_urdf(arguments.urdf, arguments.out, arguments.material, arguments.process)
    out.write(f"wrote {arguments.out}\n")
    return EXIT_PASS


def _import_step(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    """FAC-023: prints what `python -m mechsim.design.step` prints."""
    summary = facade.import_step(
        arguments.step,
        arguments.out,
        arguments.body,
        arguments.material,
        arguments.process,
        arguments.seed,
        arguments.declared,
        arguments.part,
    )
    for path in summary.files:
        out.write(f"wrote {path}\n")
    for note in summary.notes:
        out.write(note + "\n")
    return EXIT_PASS


def _fea_import(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    """FAC-022: prints what `python -m mechsim.integrity.fea_import` prints."""
    result = facade.fea_import(arguments.result, arguments.design)
    for note in result.notes:
        out.write(note + "\n")
    return EXIT_PASS


def _channels(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    """FAC-024: says what was written, and whether that changed the file."""
    result = facade.write_channels(arguments.design, arguments.out)
    said = {"new": "written, a new file", "changed": "written, changed", "unchanged": "up to date, not written"}
    out.write(f"{result.path}: {said[result.status]}\n")
    return EXIT_PASS


def _files_facade(arguments: argparse.Namespace, services: CliServices | None) -> Facade:
    """The imports' paths are confined to `--files-root`, the current folder unless given (FAC-021, FAC-022)."""
    chosen = services or default_services()
    root = Path.cwd()
    if arguments.files_root is not None:
        root = arguments.files_root
    return Facade(dataclasses.replace(chosen, files_root=root.resolve()))


# ===== serve ===========================================================


async def _serve(arguments: argparse.Namespace, facade: Facade, out: TextIO) -> int:
    """The facade service with the browser client on one port (VIE-012); `--check` starts and stops it."""
    token = secrets.token_urlsafe(24)
    server = await serve(facade, "127.0.0.1", arguments.port, token=token)
    try:
        out.write(server.page_url() + "\n")
        out.flush()
        if arguments.check:
            return EXIT_PASS
        await asyncio.Event().wait()
    finally:
        await server.close()
    return EXIT_PASS


def _serve_command(arguments: argparse.Namespace, services: CliServices | None, out: TextIO) -> int:
    chosen = services or default_services()
    if arguments.files_root is not None:
        chosen = dataclasses.replace(chosen, files_root=arguments.files_root.resolve())
    facade = Facade(chosen, arguments.runs)
    try:
        return asyncio.run(_serve(arguments, facade, out))
    except KeyboardInterrupt:
        return EXIT_PASS


def _error_text(error: FacadeError) -> str:
    if error.field == "design":
        return f"--design {error.message}"
    return error.message


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="mechsim", description="Mechatronic simulator command line")
    commands = parser.add_subparsers(dest="command", required=True)
    validate = commands.add_parser(
        "validate", help="validate design, case, catalog, chip, baseline, material and physics model files"
    )
    validate.add_argument("paths", type=Path, nargs="+")
    validate.add_argument(
        "--design", type=Path, default=None, help="the design file of the cases, <designs>/<name>/design.yaml"
    )
    run = commands.add_parser("run", help="run one test case and write its archive")
    run.add_argument("case", type=Path)
    run.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help=SET_HELP)
    run.add_argument("--out", type=Path, default=Path("runs"), help="archive folder (default ./runs)")
    run.add_argument("--dry", action="store_true", help="configure and schedule without running")
    run.add_argument("--design", type=Path, default=None, help="the case's design file, <designs>/<name>/design.yaml")
    suite = commands.add_parser("suite", help="run every case of a suite file or folder and write its report")
    suite.add_argument("suite", type=Path, help="a suite.yaml, or a suite folder")
    suite.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help=SET_HELP)
    suite.add_argument("--out", type=Path, default=Path("runs"), help="archive and report folder (default ./runs)")
    suite.add_argument("--write-baseline", type=Path, default=None, help="write the summary as a baseline file")
    suite.add_argument("--report", type=Path, default=None, help="write the shareable Markdown report here")
    suite.add_argument("--design", type=Path, default=None, help="the cases' design file, <designs>/<name>/design.yaml")
    replay = commands.add_parser("replay", help="print a run's event timeline from its archive")
    replay.add_argument("archive", type=Path)
    imported = commands.add_parser("import-urdf", help="import a URDF file as a design file (DES-021)")
    imported.add_argument("urdf", type=Path)
    imported.add_argument("--out", type=Path, required=True, help="the design file to write")
    imported.add_argument("--material", default=None, help="every body's material (URDF supplies none, DES-037)")
    imported.add_argument("--process", default=None, choices=URDF_PROCESSES, help="every body's process (DES-037)")
    imported.add_argument("--files-root", type=Path, default=None, help=FILES_ROOT_HELP)
    stepped = commands.add_parser(
        "import-step",
        help="import one body from a STEP file: design entry, STEP copy, convex hulls (DES-017, FAC-023; needs the "
        "optional extra mechsim[cad])",
        description="Import one body from a STEP file into a folder: the body's design entry <body>.yaml (mass "
        "properties from the material's density, or the declared ones, with the mass check), the STEP file copied as "
        "<body>.step and the convex hulls <body>_hull_<n>.obj (CoACD, the seed kept). Needs the optional extra "
        f"mechsim[cad] ({STEP_INSTALL_HINT}).",
    )
    add_step_arguments(stepped)
    stepped.add_argument("--files-root", type=Path, default=None, help=FILES_ROOT_HELP)
    fea = commands.add_parser("fea-import", help="write FEA results into a design's calibrations (INT-034)")
    fea.add_argument("result", type=Path, help="an FEA result file (schemas/fea_result.json)")
    fea.add_argument("--design", type=Path, required=True, help="the design file to calibrate")
    fea.add_argument("--files-root", type=Path, default=None, help=FILES_ROOT_HELP)
    channels = commands.add_parser(
        "channels", help="write a design's channels.h, the pin numbers its firmware includes (FAC-024)"
    )
    channels.add_argument("design", type=Path, help="the design file, <designs>/<name>/design.yaml")
    channels.add_argument(
        "--out",
        type=Path,
        default=None,
        help="the file to write (default: channels.h in the design's firmware.application)",
    )
    served = commands.add_parser("serve", help="serve the facade and the browser client on 127.0.0.1")
    served.add_argument("--files-root", type=Path, default=None, help="root that request paths are relative to")
    served.add_argument("--runs", type=Path, default=Path("runs"), help="archive folder for runs (default ./runs)")
    served.add_argument("--port", type=int, default=0, help="port (default: a free one)")
    served.add_argument("--check", action="store_true", help="start, print the URL and stop without serving")
    return parser


def main(
    argv: Sequence[str] | None = None,
    services: CliServices | None = None,
    out: TextIO | None = None,
    err: TextIO | None = None,
) -> int:
    stdout = out or sys.stdout
    stderr = err or sys.stderr
    try:
        arguments = build_parser().parse_args(argv)
    except SystemExit as error:
        if error.code == 0:
            return EXIT_PASS
        return EXIT_ERROR
    if arguments.command == "serve":
        try:
            return _serve_command(arguments, services, stdout)
        except OSError as error:
            stderr.write(f"error: {error}\n")
            return EXIT_ERROR
    if arguments.command in ("import-urdf", "import-step", "fea-import"):
        facade = _files_facade(arguments, services)
    else:
        facade = Facade(services or default_services())
    handlers: dict[str, Callable[[], int]] = {
        "validate": lambda: _validate(arguments.paths, arguments.design, facade, stdout, stderr),
        "run": lambda: _run(arguments, facade, stdout),
        "suite": lambda: _suite(arguments, facade, stdout, stderr),
        "replay": lambda: _replay(arguments, facade, stdout),
        "import-urdf": lambda: _import_urdf(arguments, facade, stdout),
        "import-step": lambda: _import_step(arguments, facade, stdout),
        "fea-import": lambda: _fea_import(arguments, facade, stdout),
        "channels": lambda: _channels(arguments, facade, stdout),
    }
    try:
        return handlers[arguments.command]()
    except CliError as error:
        stderr.write(f"error: {error}\n")
        return EXIT_ERROR
    except FacadeError as error:
        stderr.write(f"error: {_error_text(error)}\n")
        return EXIT_ERROR


def main_exit() -> None:
    """Console-script entry `mechsim` (pyproject `[project.scripts]`): the exit status is `main`'s."""
    sys.exit(main())


if __name__ == "__main__":
    main_exit()

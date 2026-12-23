"""Load-case export for FEA (FAC-013, INT-032, INT-033): per test case run, the peak force and the peak torque at each
joint and mount of the design, each with its time, its location (a world point at the instant of the peak and the
bodies the load passes between) and its unit direction, plus for a mount that holds a structural member the instant
the strength check's mount stress peaks; and per member end the peak force and moment in the member frame (the
FAC-013 member table). The design name, version and file blob hash (D3) and the run id ride in every file. Peaks
count from the case's evaluation start (TST-044), as the integrity table does. Also writes the integrity report and
the load case beside a run archive (INT-022)."""

from __future__ import annotations

import csv
import io
import json
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import h5py  # type: ignore[import-untyped]
import numpy as np
from ruamel.yaml import YAML

from mechsim.integrity.plugin import LOADS_NOT_EVALUATED, FloatArray, IntegrityError
from mechsim.integrity.table import IntegrityReport
from mechsim.record.archive import RunArchive
from mechsim.record.tick import RecordError
from mechsim.testing.driver import IntegrityResults, MemberSection, RecordView
from mechsim.textfiles import write_fresh

_SERIES = (
    ("start", "force", "physics/members/start_force", "N"),
    ("start", "moment", "physics/members/start_moment", "N m"),
    ("end", "force", "physics/members/end_force", "N"),
    ("end", "moment", "physics/members/end_moment", "N m"),
)
REACTION_FORCE = "physics/joints/reaction_force"
REACTION_MOMENT = "physics/joints/reaction_moment"
BODY_POSITION = "physics/bodies/position"
CSV_HEADER = ("member", "end", "x", "quantity", "unit", "time", "magnitude", "dx", "dy", "dz")
JOINT_CSV_HEADER = (
    "joint",
    "kind",
    "body",
    "child",
    "peak",
    "quantity",
    "unit",
    "time",
    "magnitude",
    "dx",
    "dy",
    "dz",
    "px",
    "py",
    "pz",
)
FRAME = "member frame: x from the start to the end node, y and z the section's principal axes"
JOINT_FRAME = (
    "world frame at the instant of the peak: the force and the torque the child body applies to `body` (the joint's "
    "parent) through the joint, the torque about the location, which is the child body's origin (the joint point)"
)
NO_JOINTS_NOTE = (
    "joints and mounts not exported: the recording carries no model kinematics to place the joint reactions"
)
CLOSURES_NOTE = (
    "loop closures not exported: this file lists the joints of the tree, so the load set of a body a closure holds "
    "lacks the closure's force (recorded in physics/constraints/force, on the closure's parent body)"
)
ALL_JOINTS_NOTE = (
    "joints: every recorded joint, run-time payload joints included (no design file named the design's joints)"
)
CONSTRAINT_FORCE = "physics/constraints/force"
UNITS = {"force": "N", "torque": "N m", "location": "m", "time": "s"}
MOUNT = "fixed"


@dataclass(frozen=True)
class LoadEntry:
    member: str
    end: str
    x: float
    quantity: str
    unit: str
    time: float
    magnitude: float
    direction: tuple[float, float, float]


@dataclass(frozen=True)
class JointPeak:
    """One quantity (`force` or `torque`) of a joint at one instant: SI magnitude, unit direction (the zero vector
    when the magnitude is zero), and the world location of the joint point then."""

    quantity: str
    unit: str
    time: float
    magnitude: float
    direction: tuple[float, float, float]
    location: tuple[float, float, float]

    def to_dict(self) -> dict[str, Any]:
        return {
            "direction": list(self.direction),
            "location": list(self.location),
            "magnitude": self.magnitude,
            "time": self.time,
            "unit": self.unit,
        }


@dataclass(frozen=True)
class JointEntry:
    """A design joint (`kind` joint) or mount (`kind` mount, a fixed joint, BLD-031): the peak force and the peak
    torque taken separately, and for a mount holding a member (`member`) both at the instant its mount stress
    |F| / A + |M| c / I_min peaks (`combined`, the strength check's rule)."""

    joint: str
    kind: str
    body: str
    child: str
    force: JointPeak
    torque: JointPeak
    member: str | None = None
    combined: tuple[JointPeak, JointPeak] | None = None

    def to_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "body": self.body,
            "child": self.child,
            "force": self.force.to_dict(),
            "joint": self.joint,
            "kind": self.kind,
            "torque": self.torque.to_dict(),
        }
        if self.combined is not None:
            data["combined"] = {
                "force": self.combined[0].to_dict(),
                "member": self.member,
                "time": self.combined[0].time,
                "torque": self.combined[1].to_dict(),
            }
        return data

    def peaks(self) -> tuple[tuple[str, JointPeak], ...]:
        out = [("peak", self.force), ("peak", self.torque)]
        if self.combined is not None:
            out.extend((("combined", self.combined[0]), ("combined", self.combined[1])))
        return tuple(out)


@dataclass(frozen=True)
class LoadCase:
    design_name: str
    design_version: str
    run_id: str
    entries: tuple[LoadEntry, ...]
    joints: tuple[JointEntry, ...] = ()
    design_blob: str | None = None
    evaluate_from: float | None = None
    notes: tuple[str, ...] = ()

    def to_json(self) -> str:
        data: dict[str, Any] = {
            "design": {"name": self.design_name, "version": self.design_version},
            "design_blob": self.design_blob,
            "evaluate_from": self.evaluate_from,
            "frame": FRAME,
            "joint_frame": JOINT_FRAME,
            "joints": [entry.to_dict() for entry in self.joints],
            "loads": [
                {
                    "direction": list(entry.direction),
                    "end": entry.end,
                    "magnitude": entry.magnitude,
                    "member": entry.member,
                    "quantity": entry.quantity,
                    "time": entry.time,
                    "unit": entry.unit,
                    "x": entry.x,
                }
                for entry in self.entries
            ],
            "run_id": self.run_id,
            "notes": list(self.notes),
            "units": UNITS,
        }
        return json.dumps(data, sort_keys=True, indent=1)

    def to_csv(self) -> str:
        buffer = io.StringIO()
        buffer.write(
            f"# design {self.design_name} {self.design_version}; run {self.run_id}; blob {self.design_blob}; "
            f"evaluate_from {self.evaluate_from}; {''.join(f'note: {note}; ' for note in self.notes)}{FRAME}\n"
        )
        writer = csv.writer(buffer, lineterminator="\n")
        writer.writerow(CSV_HEADER)
        for entry in self.entries:
            writer.writerow(
                (
                    entry.member,
                    entry.end,
                    repr(entry.x),
                    entry.quantity,
                    entry.unit,
                    repr(entry.time),
                    repr(entry.magnitude),
                    *(repr(value) for value in entry.direction),
                )
            )
        if len(self.joints) > 0:
            buffer.write(f"# joints and mounts; {JOINT_FRAME}; location in m\n")
            writer.writerow(JOINT_CSV_HEADER)
            for joint in self.joints:
                for peak_kind, peak in joint.peaks():
                    writer.writerow(
                        (
                            joint.joint,
                            joint.kind,
                            joint.body,
                            joint.child,
                            peak_kind,
                            peak.quantity,
                            peak.unit,
                            repr(peak.time),
                            repr(peak.magnitude),
                            *(repr(value) for value in peak.direction),
                            *(repr(value) for value in peak.location),
                        )
                    )
        return buffer.getvalue()


@dataclass(frozen=True)
class DesignJoints:
    """What the archived design file says of the joints: the names of its joints and of its loop closures (DES-056),
    each in file order."""

    names: tuple[str, ...]
    closures: tuple[str, ...] = ()


def _first_row(times: FloatArray, start: float | None) -> int:
    if times.size == 0:
        raise IntegrityError("the recording is empty: no samples to take load peaks from (INT-032)")
    if start is None or start <= float(times[0]):
        return 0
    first = int(np.searchsorted(times, start, side="left"))
    if first >= times.size:
        raise IntegrityError(
            f"load case from {start!r} s (evaluate_from): the run's last sample is at {float(times[-1])!r} s"
        )
    return first


def _finite(values: FloatArray, what: str) -> None:
    bad = np.argwhere(~np.isfinite(values))
    if bad.size:
        raise IntegrityError(f"{what}: non-finite value at sample {int(bad[0][0])} (invariant 7)")


def _unit(vector: FloatArray, magnitude: float) -> tuple[float, float, float]:
    if magnitude <= 0.0:
        return (0.0, 0.0, 0.0)
    unit = vector / magnitude
    return (float(unit[0]), float(unit[1]), float(unit[2]))


def _member_entries(raw: Any, times: FloatArray, first: int, members: Sequence[MemberSection]) -> tuple[LoadEntry, ...]:
    entries: list[LoadEntry] = []
    for member in members:
        for end, quantity, path, unit in _SERIES:
            if path not in raw.series:
                raise IntegrityError(f"the recording has no {path}")
            stored = raw.series[path]
            names = tuple(stored.names)
            if member.name not in names:
                raise IntegrityError(f"member {member.name!r}: no recorded end-loads in {path}")
            values = np.asarray(stored.values, dtype=np.float64)[first:, names.index(member.name), :]
            _finite(values, f"member {member.name!r} {path}")
            magnitude = np.linalg.norm(values, axis=1)
            index = int(np.argmax(magnitude))
            peak = float(magnitude[index])
            x = 0.0
            if end == "end":
                x = float(member.length)
            direction = _unit(values[index], peak)
            entries.append(LoadEntry(member.name, end, x, quantity, unit, float(times[first + index]), peak, direction))
    return tuple(entries)


def _section(member: MemberSection) -> tuple[float, float, float]:
    """Area, I_min and the larger fibre of the held member, with the single-axis fallbacks of
    `inputs.section_properties` (c = sqrt(3 I / A) when no fibre is stated)."""
    second_y = member.second_moment_y
    if second_y is None:
        second_y = member.second_moment_z
    fibres = [value for value in (member.fibre_y, member.fibre_z) if value is not None]
    fibre = float(np.sqrt(3.0 * member.second_moment_z / member.area))
    if len(fibres) > 0:
        fibre = max(fibres)
    return member.area, min(member.second_moment_z, second_y), fibre


def _peak(
    times: FloatArray, first: int, place: FloatArray, row: int, quantity: str, values: FloatArray, sizes: FloatArray
) -> JointPeak:
    location = place[row]
    return JointPeak(
        quantity,
        UNITS[quantity],
        float(times[first + row]),
        float(sizes[row]),
        _unit(values[row], float(sizes[row])),
        (float(location[0]), float(location[1]), float(location[2])),
    )


def _joint_entries(
    recording: RecordView,
    raw: Any,
    times: FloatArray,
    first: int,
    members: Sequence[MemberSection],
    wanted: Sequence[str] | None,
) -> tuple[JointEntry, ...]:
    kinematics = getattr(recording, "kinematics", None)
    known: tuple[Any, ...] = ()
    if kinematics is not None:
        known = tuple(kinematics.joints)
    order = [str(joint.name) for joint in known]
    if wanted is None:
        wanted = order
    for name in wanted:
        if name not in order:
            raise IntegrityError(f"joint {name!r} of the design: no recorded reaction (INT-032)")
    if len(wanted) == 0 or kinematics is None:
        return ()
    rows = times.size
    for path in (REACTION_FORCE, REACTION_MOMENT, BODY_POSITION):
        if path not in raw.series:
            raise IntegrityError(f"the recording has no {path}: the joints' loads cannot be exported (INT-032)")
    reactions = np.asarray(raw.series[REACTION_FORCE].values, dtype=np.float64).reshape(rows, -1, 3)
    moments = np.asarray(raw.series[REACTION_MOMENT].values, dtype=np.float64).reshape(rows, -1, 3)
    positions = np.asarray(raw.series[BODY_POSITION].values, dtype=np.float64).reshape(rows, -1, 3)
    names = tuple(str(name) for name in getattr(raw.series[BODY_POSITION], "names", ()))
    if len(names) == 0:
        names = tuple(kinematics.bodies)
    held = {member.name: member for member in members}
    out: list[JointEntry] = []
    for name in wanted:
        index = order.index(name)
        joint = known[index]
        if index >= reactions.shape[1] or index >= moments.shape[1]:
            raise IntegrityError(f"joint {joint.name!r}: no recorded reaction (INT-032)")
        child = str(kinematics.bodies[joint.child])
        parent = "world"
        if joint.parent is not None:
            parent = str(kinematics.bodies[joint.parent])
        if child not in names:
            raise IntegrityError(f"joint {joint.name!r}: no recorded pose of its child body {child!r} (INT-032)")
        force = -reactions[first:, index, :]
        torque = -moments[first:, index, :]
        place = positions[first:, names.index(child), :]
        _finite(force, f"joint {joint.name!r} {REACTION_FORCE}")
        _finite(torque, f"joint {joint.name!r} {REACTION_MOMENT}")
        _finite(place, f"joint {joint.name!r} child {child!r} {BODY_POSITION}")
        force_size = np.linalg.norm(force, axis=1)
        torque_size = np.linalg.norm(torque, axis=1)

        kind = "joint"
        member: str | None = None
        combined: tuple[JointPeak, JointPeak] | None = None
        if joint.kind == MOUNT:
            kind = "mount"
            for candidate in (child, parent):
                if candidate in held:
                    member = candidate
                    break
        if member is not None:
            area, i_min, fibre = _section(held[member])
            stress = force_size / area + torque_size * fibre / i_min
            row = int(np.argmax(stress))
            combined = (
                _peak(times, first, place, row, "force", force, force_size),
                _peak(times, first, place, row, "torque", torque, torque_size),
            )
        out.append(
            JointEntry(
                str(joint.name),
                kind,
                parent,
                child,
                _peak(times, first, place, int(np.argmax(force_size)), "force", force, force_size),
                _peak(times, first, place, int(np.argmax(torque_size)), "torque", torque, torque_size),
                member,
                combined,
            )
        )
    return tuple(out)


def load_case(
    recording: RecordView,
    members: Sequence[MemberSection],
    design_name: str,
    design_version: str,
    run_id: str,
    *,
    design_blob: str | None = None,
    evaluate_from: float | None = None,
    joints: DesignJoints | Sequence[str] | None = None,
) -> LoadCase:
    """The run's load case: every member end of `members`, and each joint named in `joints` (the design file's
    joints, in its order; None: every joint of the recording's kinematics, the model's joints in reaction order, run-
    time payload joints included). Loop closures have no entry: a note names each one `joints` brings from the design
    file, or counts the recorded ones when it brings none. An empty recording, a missing series, a joint
    without a reaction or a non-finite value is an `IntegrityError` naming it (invariant 7)."""
    raw = getattr(recording, "recording", None)
    if raw is None:
        raise IntegrityError("the recording carries no member end-loads")
    times = np.asarray(recording.times(), dtype=np.float64)
    first = _first_row(times, evaluate_from)
    entries = _member_entries(raw, times, first, members)
    closures: tuple[str, ...] = ()
    if isinstance(joints, DesignJoints):
        closures = joints.closures
        joints = joints.names
    found = _joint_entries(recording, raw, times, first, members, joints)
    notes: tuple[str, ...] = ()
    kinematics = getattr(recording, "kinematics", None)
    if joints is None and (kinematics is None or len(kinematics.joints) == 0):
        notes = (NO_JOINTS_NOTE,)
    elif joints is None:
        notes = (ALL_JOINTS_NOTE,)
    notes += _closure_notes(raw, closures)
    return LoadCase(design_name, design_version, run_id, entries, found, design_blob, evaluate_from, notes)


def _closure_notes(raw: Any, closures: tuple[str, ...]) -> tuple[str, ...]:
    """The note on the loop closures' forces (DES-056), which the file does not hold: by name, or by their number when
    no design file names them."""
    named = ", ".join(f"'{name}'" for name in closures)
    if len(closures) == 0:
        count = 0
        if CONSTRAINT_FORCE in raw.series:
            count = len(getattr(raw.series[CONSTRAINT_FORCE], "counts", ()))
        if count == 0:
            return ()
        named = f"{count}, not named (no design file names them)"
    return (f"{CLOSURES_NOTE}: {named}",)


def design_joints(archive: Path) -> DesignJoints | None:
    """The joints and loop closures of the design file the archive records (D3); None when there is no archive, it
    is not an HDF5 file (the `Archiver` protocol does not fix the format: another archiver's file records no design for
    the export to read), or it records no design file. An HDF5 file that is not a readable run archive is an error."""
    if not archive.is_file() or not h5py.is_hdf5(archive):
        return None
    try:
        with RunArchive(archive) as stored:
            text = stored.identity.design_file
    except (OSError, ValueError, KeyError, RecordError) as error:
        raise IntegrityError(f"{archive}: cannot read the design file the archive records: {error}") from error
    if len(text) == 0:
        return None
    data = YAML(typ="safe", pure=True).load(text.decode("utf-8"))
    return DesignJoints(
        tuple(str(joint["name"]) for joint in data.get("joints", ())),
        tuple(str(closure["name"]) for closure in data.get("closures", ())),
    )


def beside(archive: Path, suffix: str) -> Path:
    return archive.with_name(f"{archive.stem}{suffix}")


def write_beside(archive: Path, results: IntegrityResults, recording: RecordView, metadata: Any) -> tuple[Path, ...]:
    """`<run>.integrity.json` (the report when `results` is one, else the table) and `<run>.load_case.json/.csv` next
    to the archive (members built rigid, flagged not evaluated, are left out of the member ends; the joints are all
    there: the design file's joints the archive records, else every recorded joint); the load case counts from the
    report's first sample (the case's evaluation start, TST-044); LF line endings on every platform; returns the paths
    written."""
    text = results.to_json()
    start: float | None = None
    if isinstance(results, IntegrityReport):
        text = results.report_json()
        if len(results.times) > 0:
            start = float(results.times[0])
    table = beside(archive, ".integrity.json")
    write_fresh(table, text + "\n")
    written = [table]
    rigid = {row.member for row in results.members if LOADS_NOT_EVALUATED in row.flags}
    members = tuple(member for member in metadata.members if member.name not in rigid)
    joints = design_joints(archive)
    kinematics = getattr(recording, "kinematics", None)
    has_joints = kinematics is not None and len(kinematics.joints) > 0
    if joints is not None:
        has_joints = len(joints.names) > 0
    if members or has_joints:
        case = load_case(
            recording,
            members,
            metadata.design_name,
            metadata.design_version,
            metadata.run_id,
            design_blob=getattr(metadata, "design_hash", None),
            evaluate_from=start,
            joints=joints,
        )
        for suffix, body in ((".load_case.json", case.to_json()), (".load_case.csv", case.to_csv())):
            path = beside(archive, suffix)
            if not body.endswith("\n"):
                body += "\n"
            write_fresh(path, body)
            written.append(path)
    return tuple(written)

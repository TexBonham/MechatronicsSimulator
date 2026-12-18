"""Unit tier: the catalog registry merges every shipped catalog file and rejects duplicate names (DES-039)."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from mechsim.library.registry import RegistryError, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR, load_catalog_file

SHIPPED_TYPES = [
    "bearing",
    "belt_pulley",
    "brake",
    "end_effector",
    "estop_relay",
    "fastener_grade",
    "flexible_beam",
    "gear_pair",
    "hook",
    "incremental_encoder",
    "lead_screw",
    "limit_switch",
    "linear_encoder",
    "load_cell",
    "load_cell_amplifier",
    "payload",
    "power_supply",
    "rope",
    "rotary_limit_switch",
    "serial_imu",
    "step_dir_driver",
    "stepper_behavioral",
    "uart_link",
    "watchdog",
]


def copy_catalog(directory: Path, names: list[str]) -> None:
    for name in names:
        shutil.copy(CATALOG_DIR / f"{name}.yaml", directory / f"{name}.yaml")


@pytest.mark.req("DES-039")
def test_registry_loads_every_shipped_type_and_part() -> None:
    registry = load_registry()
    assert registry.type_names() == SHIPPED_TYPES
    assert "nema17_class_generic" in registry.part_names()
    # Every part entry of every shipped catalog file is registered, once: the generic parts beside the sourced parts
    # of brief M3-GV (counted from the files, ruling 99 (a)); every type ships at least one part.
    assert "nema23_class_generic" in registry.part_names()
    assert "extrusion_2020_500mm_generic" in registry.part_names()
    entries = [
        part.name for path in sorted(CATALOG_DIR.glob("*.yaml")) for part in load_catalog_file(path).resolved_parts()
    ]
    assert sorted(registry.part_names()) == sorted(entries)
    assert len(set(entries)) == len(entries)
    assert {registry.part(name).type for name in entries} == set(SHIPPED_TYPES)
    assert registry.part("nema17_class_generic").type == "stepper_behavioral"
    assert registry.component_type("limit_switch").category == "sensor"


@pytest.mark.req("DES-039")
def test_default_registry_is_loaded_once() -> None:
    assert default_registry() is default_registry()
    assert default_registry().type_names() == SHIPPED_TYPES


@pytest.mark.req("DES-039")
@pytest.mark.req("LIB-019")
@pytest.mark.req("LIB-027")
@pytest.mark.parametrize(
    ("type_name", "part_name", "category"),
    [
        ("load_cell", "load_cell_5kg_generic", "sensor"),
        ("load_cell_amplifier", "load_cell_amplifier_generic", "front_end"),
        ("serial_imu", "st_lsm6dso", "sensor"),
        ("brake", "brake_24v_generic", "safety"),
    ],
)
def test_milestone_2_types_resolve_from_the_default_registry(type_name: str, part_name: str, category: str) -> None:
    registry = default_registry()
    assert registry.has_type(type_name)
    assert registry.component_type(type_name).category == category
    assert registry.part(part_name).type == type_name
    assert registry.resolve_part(part_name).type == type_name


@pytest.mark.req("DES-039")
def test_duplicate_type_across_files_rejected(tmp_path: Path) -> None:
    copy_catalog(tmp_path, ["limit_switch"])
    text = (CATALOG_DIR / "limit_switch.yaml").read_text(encoding="utf-8")
    renamed = text.replace("microswitch_generic", "microswitch_other")
    (tmp_path / "limit_switch_copy.yaml").write_text(renamed, encoding="utf-8")
    with pytest.raises(RegistryError, match=r"duplicate component type 'limit_switch' in .*limit_switch\.yaml and"):
        load_registry(tmp_path)


@pytest.mark.req("DES-039")
def test_duplicate_part_across_files_rejected(tmp_path: Path) -> None:
    copy_catalog(tmp_path, ["limit_switch"])
    text = (CATALOG_DIR / "limit_switch.yaml").read_text(encoding="utf-8")
    renamed = text.replace("name: limit_switch", "name: limit_switch_other").replace(
        "type: limit_switch", "type: limit_switch_other"
    )
    assert renamed != text
    (tmp_path / "other.yaml").write_text(renamed, encoding="utf-8")
    with pytest.raises(RegistryError, match="duplicate catalog part 'microswitch_generic'"):
        load_registry(tmp_path)


@pytest.mark.req("DES-039")
def test_empty_catalog_directory_rejected(tmp_path: Path) -> None:
    with pytest.raises(RegistryError, match="no catalog files"):
        load_registry(tmp_path)


@pytest.mark.req("DES-039")
def test_subset_directory_loads_only_its_files(tmp_path: Path) -> None:
    copy_catalog(tmp_path, ["belt_pulley", "lead_screw"])
    registry = load_registry(tmp_path)
    assert registry.type_names() == ["belt_pulley", "lead_screw"]
    assert not registry.has_type("limit_switch")
    assert registry.has_part("tr8x8_generic")


@pytest.mark.req("DES-030")
@pytest.mark.req("DES-039")
def test_resolve_part_with_override() -> None:
    registry = load_registry()
    base = registry.part("gt2_20t_6mm_generic").values["efficiency"]
    resolved = registry.resolve_part("gt2_20t_6mm_generic", {"efficiency": "0.5"})
    assert resolved.values["efficiency"] == pytest.approx(0.5)
    assert registry.part("gt2_20t_6mm_generic").values["efficiency"] == base
    assert registry.resolve_part("gt2_20t_6mm_generic").values["efficiency"] == base


@pytest.mark.req("DES-030")
@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"efficiency": "1.5"}, "above maximum"),
        ({"efficiency": "0.001"}, "below minimum"),
        ({"efficiency": "0.5 m"}, "expects dimension"),
        ({"colour": "1 m"}, "unknown parameter 'colour'"),
        ({"self_locking": "1 m"}, "needs true or false"),
    ],
)
def test_resolve_part_with_bad_override_rejected(overrides: dict[str, str | bool], message: str) -> None:
    with pytest.raises(RegistryError, match=message):
        load_registry().resolve_part("gt2_20t_6mm_generic", overrides)


@pytest.mark.req("DES-039")
@pytest.mark.parametrize("lookup", ["component_type", "part", "resolve_part"])
def test_unknown_lookup_rejected(lookup: str) -> None:
    registry = load_registry()
    with pytest.raises(RegistryError, match="no "):
        getattr(registry, lookup)("ghost")


@pytest.mark.req("LIB-016")
def test_a_parameter_override_is_dimension_checked_against_its_type() -> None:
    registry = default_registry()
    assert registry.parameter_override("stepper_behavioral", "rotor_inertia", "60 g*cm**2") == "60 g*cm**2"
    assert registry.parameter_override("estop_relay", "manual_reset", "true") is True
    assert registry.parameter_override("estop_relay", "manual_reset", "false") is False
    with pytest.raises(RegistryError, match=r"stepper_behavioral\.rotor_inertia \(\[mass\] \* \[length\] \*\* 2\)"):
        registry.parameter_override("stepper_behavioral", "rotor_inertia", "60 g")
    with pytest.raises(RegistryError, match="must start with a number"):
        registry.parameter_override("stepper_behavioral", "rotor_inertia", "heavy")
    with pytest.raises(RegistryError, match="is a flag: give true or false, got 'True'"):
        registry.parameter_override("estop_relay", "manual_reset", "True")
    with pytest.raises(RegistryError, match="component type 'stepper_behavioral' has no parameter 'colour'"):
        registry.parameter_override("stepper_behavioral", "colour", "red")
    with pytest.raises(RegistryError, match="no component type 'warp_drive'"):
        registry.parameter_override("warp_drive", "mass", "1 kg")


@pytest.mark.req("LIB-017")
def test_a_part_substitutes_only_for_its_own_type() -> None:
    registry = default_registry()
    assert registry.substitute_part("stepper_behavioral", "nema17_class_generic").type == "stepper_behavioral"
    with pytest.raises(RegistryError, match="part 'tr8x8_generic' is a 'lead_screw', not a 'stepper_behavioral'"):
        registry.substitute_part("stepper_behavioral", "tr8x8_generic")
    with pytest.raises(
        RegistryError, match="no catalog part 'nema99' in the catalog \\(instance type 'stepper_behavioral'\\)"
    ):
        registry.substitute_part("stepper_behavioral", "nema99")

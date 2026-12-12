"""Unit tier: the serial device facet and the LSM6DSO part (LIB-036), the HX711 frame facet (LIB-037), ADR 0018
"Serial device interface" and "HX711 representation". Datasheet values are restated here from the documents the parts
cite, not from the catalog."""

from __future__ import annotations

import copy
import functools
import itertools
import math
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim.library.registry import default_registry
from mechsim.library.schema import CATALOG_DIR, CatalogFile, DataRegister

G0 = 9.80665
MILLIDEGREE = math.pi / 180.0 / 1000.0
LSM6DSO_URL = "https://www.st.com/resource/en/datasheet/lsm6dso.pdf"
HX711_URL = "https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/73/HX711.pdf"
# DS12140 Rev 3, Table 2 and Tables 45 and 47: full-scale code to (range, sensitivity per LSB).
ACCEL = {0: (2.0, 0.061), 1: (16.0, 0.488), 2: (4.0, 0.122), 3: (8.0, 0.244)}
GYRO = {0: (250.0, 8.75), 2: (500.0, 17.5), 4: (1000.0, 35.0), 6: (2000.0, 70.0)}
GYRO.update(dict.fromkeys((1, 3, 5, 7), (125.0, 4.375)))
# Table 44 and Table 48, high-performance column (the reset state), with Table 2's 1666, 3332 and 6664 Hz.
RATES = {1: 12.5, 2: 26.0, 3: 52.0, 4: 104.0, 5: 208.0, 6: 416.0, 7: 833.0, 8: 1666.0, 9: 3332.0, 10: 6664.0}


@functools.cache
def _raw(name: str) -> Any:
    return YAML(typ="safe").load((CATALOG_DIR / name).read_text(encoding="utf-8"))


def imu_file() -> dict[str, Any]:
    return copy.deepcopy(_raw("serial_imu.yaml"))


def amplifier_file() -> dict[str, Any]:
    return copy.deepcopy(_raw("load_cell_amplifier.yaml"))


def device(data: dict[str, Any]) -> dict[str, Any]:
    result: dict[str, Any] = data["parts"][0]["serial_device"]
    return result


def register(data: dict[str, Any], name: str) -> dict[str, Any]:
    for item in device(data)["registers"]:
        if item["name"] == name:
            result: dict[str, Any] = item
            return result
    raise KeyError(name)


def frame(data: dict[str, Any]) -> dict[str, Any]:
    result: dict[str, Any] = data["parts"][-1]["frame_device"]
    return result


def refused(data: Any, *fragments: str) -> None:
    with pytest.raises(ValidationError) as caught:
        CatalogFile.model_validate(data)
    text = str(caught.value)
    for fragment in fragments:
        assert fragment in text, text


def i2c_clocks(write: int, read: int) -> int:
    """ADR 0018 "Capacity rule": 9 (1 + w) + 1, plus 9 (1 + r) + 1 when r > 0, plus 1."""
    clocks = 9 * (1 + write) + 1 + 1
    if read > 0:
        clocks += 9 * (1 + read) + 1
    return clocks


# ===== LIB-036: the LSM6DSO part ===========================================


@pytest.mark.req("LIB-036")
def test_the_lsm6dso_register_map_is_the_datasheets() -> None:
    part = default_registry().part("st_lsm6dso")
    assert part.type == "serial_imu"
    assert part.source is not None
    assert LSM6DSO_URL in part.source
    serial = part.serial_device
    assert serial is not None
    assert serial.interfaces == ["i2c", "spi"]
    assert serial.write_policy == "acknowledge"
    expected = {"who_am_i": 0x0F, "ctrl1_xl": 0x10, "ctrl2_g": 0x11, "ctrl3_c": 0x12, "status_reg": 0x1E}
    expected.update({"outx_g": 0x22, "outy_g": 0x24, "outz_g": 0x26, "outx_a": 0x28, "outy_a": 0x2A, "outz_a": 0x2C})
    assert {item.name: item.address for item in serial.registers} == expected
    who = serial.register("who_am_i")
    assert who.kind == "constant"
    assert who.value == 0x6C
    for name in ("ctrl1_xl", "ctrl2_g", "status_reg"):
        assert serial.register(name).width == 1
        assert serial.register(name).reset == 0
    outputs = {"outx_g": "gyro_x", "outy_g": "gyro_y", "outz_g": "gyro_z"}
    outputs.update({"outx_a": "accel_x", "outy_a": "accel_y", "outz_a": "accel_z"})
    for name, output in outputs.items():
        data = serial.register(name)
        assert isinstance(data, DataRegister)
        assert (data.width, data.byte_order, data.signed, data.output) == (2, "little", True, output)
        assert data.reset == 0
        assert name in serial.placeholders
    status = serial.register("status_reg")
    assert [(item.bit, item.rate) for item in status.ready_bits] == [(0, "accel_rate"), (1, "gyro_rate")]


@pytest.mark.req("LIB-036")
def test_ctrl3_c_resets_to_0x04_with_the_datasheets_writable_fields() -> None:
    # DS12140 Rev 3, Table 20 (CTRL3_C, 12h, default 00000100) and Tables 49 and 50: BOOT 7, BDU 6, H_LACTIVE 5,
    # PP_OD 4, SIM 3, IF_INC 2 (default 1), bit 1 fixed 0, SW_RESET 0. BOOT and SW_RESET clear themselves on the part,
    # so they are no stored field and read 0, as the part's do once done; the reset value 0x04 is IF_INC set, which a
    # driver reading CTRL3_C sees in both modes (Renode's model holds the same default).
    part = default_registry().part("st_lsm6dso")
    serial = part.serial_device
    assert serial is not None
    assert part.source is not None
    assert "9.14 CTRL3_C" in part.source
    ctrl3 = serial.register("ctrl3_c")
    assert (ctrl3.kind, ctrl3.address, ctrl3.width, ctrl3.reset) == ("control", 0x12, 1, 0x04)
    fields = {(field.name, field.low_bit, field.bits) for field in ctrl3.fields}
    assert fields == {("bdu", 6, 1), ("h_lactive", 5, 1), ("pp_od", 4, 1), ("sim", 3, 1), ("if_inc", 2, 1)}
    writable = 0
    for _name, low_bit, bits in fields:
        writable |= ((1 << bits) - 1) << low_bit
    assert writable == 0b0111_1100
    assert ctrl3.reset & ~writable == 0
    assert "ctrl3_c" not in serial.placeholders


@pytest.mark.req("LIB-036")
def test_the_part_powers_up_powered_down_with_its_data_ready_bits_clear() -> None:
    serial = default_registry().part("st_lsm6dso").serial_device
    assert serial is not None
    for table in serial.rates:
        owner, field_name = table.field.split(".")
        control = serial.register(owner)
        field = next(item for item in control.fields if item.name == field_name)
        code = (control.reset >> field.low_bit) & ((1 << field.bits) - 1)
        assert code == table.power_down == 0
    assert serial.register("status_reg").reset & 0b11 == 0


@pytest.mark.req("LIB-036")
def test_the_rate_tables_are_the_datasheets() -> None:
    serial = default_registry().part("st_lsm6dso").serial_device
    assert serial is not None
    tables = {table.name: {item.code: item.rate for item in table.codes} for table in serial.rates}
    assert tables["gyro_rate"] == RATES
    assert tables["accel_rate"] == {**RATES, 11: 12.5}
    assert [table.field for table in serial.rates] == ["ctrl1_xl.odr_xl", "ctrl2_g.odr_g"]


@pytest.mark.req("LIB-036")
def test_the_full_scale_tables_are_the_datasheets_in_si() -> None:
    part = default_registry().part("st_lsm6dso")
    accel = part.serial_scales["accel_scale"]
    gyro = part.serial_scales["gyro_scale"]
    assert sorted(accel) == [0, 1, 2, 3]
    assert sorted(gyro) == list(range(8))
    for code, (_, milli_g) in ACCEL.items():
        assert accel[code] == pytest.approx(milli_g * 1e-3 * G0, rel=1e-12)
    for code, (_, millidegrees) in GYRO.items():
        assert gyro[code] == pytest.approx(millidegrees * MILLIDEGREE, rel=1e-12)


@pytest.mark.req("LIB-036")
def test_the_full_scale_times_the_lsb_spans_the_range() -> None:
    """32768 LSB of the accelerometer span its range to the rounding of the printed sensitivity (0.061 mg is
    2 g / 32768 = 0.06104 mg rounded, 19 LSB short of 2 g, so "within one LSB" does not hold for the printed value);
    the gyroscope's printed sensitivities span more than the nominal range (4.375 mdps x 32768 = 143.4 dps at 125)."""
    part = default_registry().part("st_lsm6dso")
    for code, (range_g, milli_g) in ACCEL.items():
        span = 32768 * part.serial_scales["accel_scale"][code]
        rounding = 32768 * 0.0005e-3 * G0
        assert abs(span - range_g * G0) <= rounding, (code, span)
        assert abs(range_g * 1e3 / 32768 - milli_g) <= 0.0005
    for code, (range_dps, _) in GYRO.items():
        span = 32768 * part.serial_scales["gyro_scale"][code]
        assert span >= math.radians(range_dps), (code, span)
        assert span <= math.radians(range_dps) * 1.15, (code, span)


@pytest.mark.req("LIB-036")
def test_one_burst_reads_the_status_and_the_six_outputs() -> None:
    """The six outputs are contiguous (22h to 2Dh, 12 bytes); one burst from STATUS_REG (1Eh) covers them in 16 bytes
    through 1Fh (reserved) and OUT_TEMP (20h, 21h), which the map leaves unmapped. The brief's 14-byte burst (156
    clocks) is 20h to 2Dh, without the status register: 16 bytes are 174 clocks, 12 bytes 138."""
    serial = default_registry().part("st_lsm6dso").serial_device
    assert serial is not None
    data = [item for item in serial.registers if isinstance(item, DataRegister)]
    data.sort(key=lambda item: item.address)
    for earlier, later in itertools.pairwise(data):
        assert later.address == earlier.last_address() + 1
    assert (data[0].address, data[-1].last_address()) == (0x22, 0x2D)
    status = serial.register("status_reg")
    burst = data[-1].last_address() - status.address + 1
    assert burst == 16
    mapped = {address for item in serial.registers for address in range(item.address, item.last_address() + 1)}
    assert mapped.isdisjoint({0x1F, 0x20, 0x21})
    assert i2c_clocks(1, 14) == 156
    assert i2c_clocks(1, burst) == 174
    assert i2c_clocks(1, 12) == 138


@pytest.mark.req("LIB-036")
def test_the_sensor_parameters_are_sourced_or_marked() -> None:
    part = default_registry().part("st_lsm6dso")
    values = part.values
    assert values["resolution"] == pytest.approx(part.serial_scales["accel_scale"][0])
    assert values["gyro_resolution"] == pytest.approx(part.serial_scales["gyro_scale"][0])
    assert values["noise"] == pytest.approx(70e-6 * G0)
    assert values["gyro_noise"] == pytest.approx(3.8 * MILLIDEGREE)
    assert values["sample_rate"] == pytest.approx(max(RATES.values()))
    assert values["supply_voltage"] == pytest.approx(3.6)
    assert values["supply_current"] == pytest.approx(0.55e-3)
    assert part.placeholders == ["mass", "delay"]
    kind = default_registry().component_type("serial_imu")
    assert kind.category == "sensor"
    assert kind.serial is not None
    assert [output.name for output in kind.serial.outputs] == [
        "accel_x",
        "accel_y",
        "accel_z",
        "gyro_x",
        "gyro_y",
        "gyro_z",
    ]


# ===== LIB-036: the serial device facet ====================================


@pytest.mark.req("LIB-036")
@pytest.mark.parametrize(
    ("change", "fragment"),
    [
        (("outy_g", "address", 0x23), "registers 'outx_g' (0x22 to 0x23) and 'outy_g' (0x23) overlap"),
        (("who_am_i", "address", 0x10), "registers 'who_am_i' (0x10 to 0x10) and 'ctrl1_xl' (0x10) overlap"),
        (("outx_g", "output", "temperature"), "names output 'temperature', which type 'serial_imu' does not have"),
        (("ctrl1_xl", "reset", 0x100), "register 'ctrl1_xl' reset 0x100 is wider than its 1 byte(s)"),
        (("status_reg", "reset", 0x100), "register 'status_reg' reset 0x100 is wider than its 1 byte(s)"),
        (("outx_g", "reset", 0x10000), "register 'outx_g' reset 0x10000 is wider than its 2 byte(s)"),
        (("who_am_i", "value", 0x100), "register 'who_am_i' value 0x100 is wider than its 1 byte(s)"),
        (("outx_g", "rate", "temp_rate"), "register 'outx_g' names unknown rate table 'temp_rate'"),
        (("outx_g", "scale", "temp_scale"), "register 'outx_g' names unknown scale table 'temp_scale'"),
        (("outz_a", "address", 0xFF), "register 'outz_a' runs past address 0xff"),
        (("ctrl1_xl", "kind", "fifo"), "registers.1"),
        (("who_am_i", "address", "0x0F"), "valid integer"),
        (("outx_g", "byte_order", "middle"), "byte_order"),
        (("outx_g", "signed", "yes"), "valid boolean"),
    ],
)
def test_bad_registers_are_refused(change: tuple[str, str, Any], fragment: str) -> None:
    data = imu_file()
    name, key, value = change
    register(data, name)[key] = value
    refused(data, fragment)


@pytest.mark.req("LIB-036")
@pytest.mark.parametrize(
    ("width", "reset", "good"),
    [
        (0, 0, False),
        (1, 0xFF, True),
        (1, 0x100, False),
        (2, 0xFFFF, True),
        (3, 0xFFFFFF, True),
        (4, 0xFFFFFFFF, True),
        (4, 0x100000000, False),
        (5, 0, False),
        (1, -1, False),
    ],
)
def test_register_width_and_reset_bounds(width: int, reset: int, good: bool) -> None:
    data = imu_file()
    register(data, "status_reg")["width"] = width
    register(data, "status_reg")["reset"] = reset
    if good:
        CatalogFile.model_validate(data)
        return
    refused(data, "serial_device")


@pytest.mark.req("LIB-036")
@pytest.mark.parametrize(("address", "good"), [(-1, False), (0, True), (0x80, True), (0xFF, True), (0x100, False)])
def test_register_address_bounds(address: int, good: bool) -> None:
    data = imu_file()
    register(data, "who_am_i")["address"] = address
    if good:
        CatalogFile.model_validate(data)
        return
    refused(data, "address")


@pytest.mark.req("LIB-036")
def test_fields_and_tables_are_consistent() -> None:
    cases: list[tuple[str, Any, str]] = [
        ("field_low_bit", 7, "field 'odr_xl' (bits 7 to 10) is wider than its 1 byte(s)"),
        ("field_overlap", 3, "register 'ctrl1_xl' field 'fs_xl' overlaps another field"),
        ("table_field", "ctrl1_xl.odr", "table 'accel_rate' field 'ctrl1_xl.odr' is no control register's field"),
        ("table_field_status", "status_reg.xlda", "field 'status_reg.xlda' is no control register's field"),
        ("rate_code_wide", 16, "table 'accel_rate' code 16 is wider than field 'ctrl1_xl.odr_xl'"),
        ("scale_code_wide", 4, "table 'accel_scale' code 4 is wider than field 'ctrl1_xl.fs_xl'"),
        ("duplicate_code", 2, "table 'accel_rate' lists a code more than once"),
        ("power_down_listed", 1, "table 'gyro_rate' lists a code more than once (power-down included)"),
        ("power_down_wide", 16, "table 'gyro_rate' code 16 is wider than field 'ctrl2_g.odr_g'"),
        ("ready_bit", 8, "register 'status_reg' ready bit 8 is outside its 8 bits"),
        ("ready_rate", "temp_rate", "ready bit 0 names unknown rate 'temp_rate'"),
        ("unused_scale", None, "scale table 'spare_scale' is named by no data register"),
        ("duplicate_register", None, "duplicate register 'who_am_i'"),
        ("duplicate_table", None, "duplicate rate or scale table 'accel_rate'"),
        ("duplicate_field", None, "duplicate register 'ctrl1_xl' field 'odr_xl'"),
        ("duplicate_interface", None, "duplicate serial interface 'i2c'"),
        ("placeholder_unknown", None, "placeholders: 'outw_g' is not a register"),
    ]
    for case, value, fragment in cases:
        data = imu_file()
        serial = device(data)
        control = register(data, "ctrl1_xl")
        if case == "field_low_bit":
            control["fields"][0]["low_bit"] = value
        elif case == "field_overlap":
            control["fields"][1]["low_bit"] = value
        elif case in ("table_field", "table_field_status"):
            serial["rates"][0]["field"] = value
        elif case == "rate_code_wide":
            serial["rates"][0]["codes"][0]["code"] = value
        elif case == "scale_code_wide":
            serial["scales"][0]["codes"][0]["code"] = value
        elif case == "duplicate_code":
            serial["rates"][0]["codes"][0]["code"] = value
        elif case in ("power_down_listed", "power_down_wide"):
            serial["rates"][1]["power_down"] = value
        elif case == "ready_bit":
            register(data, "status_reg")["ready_bits"][0]["bit"] = value
        elif case == "ready_rate":
            register(data, "status_reg")["ready_bits"][0]["rate"] = value
        elif case == "unused_scale":
            spare = copy.deepcopy(serial["scales"][0])
            spare["name"] = "spare_scale"
            serial["scales"].append(spare)
        elif case == "duplicate_register":
            serial["registers"].append(dict(register(data, "who_am_i"), address=0x70))
        elif case == "duplicate_table":
            serial["scales"][0]["name"] = "accel_rate"
        elif case == "duplicate_field":
            control["fields"].append({"name": "odr_xl", "low_bit": 0, "bits": 1})
        elif case == "duplicate_interface":
            serial["interfaces"] = ["i2c", "i2c"]
        elif case == "placeholder_unknown":
            serial["placeholders"]["outw_g"] = "no such register"
        refused(data, fragment)


@pytest.mark.req("LIB-036")
@pytest.mark.parametrize(
    ("low_bit", "bits", "good"),
    [(-1, 1, False), (0, 0, False), (0, 1, True), (31, 1, False), (32, 1, False), (0, 33, False)],
)
def test_field_bounds(low_bit: int, bits: int, good: bool) -> None:
    data = imu_file()
    register(data, "ctrl1_xl")["fields"][2] = {"name": "lpf2_xl_en", "low_bit": low_bit, "bits": bits}
    register(data, "ctrl1_xl")["fields"][2]["low_bit"] = low_bit
    if good:
        CatalogFile.model_validate(data)
        return
    refused(data, "serial_device")


@pytest.mark.req("LIB-036")
@pytest.mark.parametrize(
    ("lsb", "fragment"),
    [
        ("0.061", "code 0: lsb '0.061' has no unit"),
        ("1e-3", "lsb '1e-3' has no unit"),
        ("0.061 m", "lsb '0.061 m' is not of dimension [length] / [time] ** 2"),
        ("0.061e-3 deg/s", "is not of dimension [length] / [time] ** 2"),
        ("0 m/s^2", "lsb '0 m/s^2' must be positive"),
        ("-0.061e-3 standard_gravity", "must be positive"),
        ("", "should match pattern"),
        ("standard_gravity", "should match pattern"),
    ],
)
def test_a_scale_entry_needs_a_positive_quantity_of_its_outputs_dimension(lsb: str, fragment: str) -> None:
    data = imu_file()
    device(data)["scales"][0]["codes"][0]["lsb"] = lsb
    refused(data, fragment)


@pytest.mark.req("LIB-036")
@pytest.mark.parametrize("rate", ["0 Hz", "-1 Hz", "12.5", "12.5 m", 12.5, ""])
def test_a_rate_entry_is_a_positive_frequency_with_its_unit(rate: Any) -> None:
    data = imu_file()
    device(data)["rates"][0]["codes"][0]["rate"] = rate
    refused(data, "rate")


@pytest.mark.req("LIB-036")
def test_required_fields_unknown_keys_and_empty_collections() -> None:
    required = {
        "who_am_i": ["name", "address", "kind", "value"],
        "ctrl1_xl": ["reset", "fields"],
        "status_reg": ["reset", "ready_bits"],
        "outx_g": ["reset", "output", "rate", "scale"],
    }
    for name, fields in required.items():
        for field in fields:
            data = imu_file()
            del register(data, name)[field]
            if field == "kind":
                refused(data, "Unable to extract tag using discriminator 'kind'")
            else:
                refused(data, "Field required")
    for key in ("interfaces", "registers"):
        data = imu_file()
        del device(data)[key]
        refused(data, "Field required")
    for path in (("rates", "name"), ("rates", "field"), ("rates", "power_down"), ("rates", "codes")):
        data = imu_file()
        del device(data)[path[0]][0][path[1]]
        refused(data, "Field required")
    for path in (("scales", "name"), ("scales", "field"), ("scales", "codes")):
        data = imu_file()
        del device(data)[path[0]][0][path[1]]
        refused(data, "Field required")
    data = imu_file()
    del device(data)["write_policy"]
    del device(data)["placeholders"]
    del register(data, "outx_g")["byte_order"]
    del register(data, "outx_g")["signed"]
    parts = CatalogFile.model_validate(data).resolved_parts()
    serial = parts[0].serial_device
    assert serial is not None
    assert serial.write_policy == "acknowledge"
    assert serial.placeholders == {}
    assert (serial.register("outx_g").byte_order, serial.register("outx_g").signed) == ("little", False)
    assert serial.register("who_am_i").width == 1
    data = imu_file()
    device(data)["write_policy"] = "nack"
    assert CatalogFile.model_validate(data).resolved_parts()[0].serial_device.write_policy == "nack"
    device(data)["write_policy"] = "ignore"
    refused(data, "write_policy")
    for target in ("device", "register", "rate_code", "scale_code", "ready_bit", "field"):
        data = imu_file()
        holder = {
            "device": device(data),
            "register": register(data, "who_am_i"),
            "rate_code": device(data)["rates"][0]["codes"][0],
            "scale_code": device(data)["scales"][0]["codes"][0],
            "ready_bit": register(data, "status_reg")["ready_bits"][0],
            "field": register(data, "ctrl1_xl")["fields"][0],
        }[target]
        holder["note"] = "x"
        refused(data, "Extra inputs are not permitted")
    for path in (("interfaces",), ("registers",), ("rates", 0, "codes"), ("scales", 0, "codes")):
        data = imu_file()
        holder: Any = device(data)
        for step in path[:-1]:
            holder = holder[step]
        holder[path[-1]] = []
        refused(data, "at least 1 item")
    for name, key in (("ctrl1_xl", "fields"), ("status_reg", "ready_bits")):
        data = imu_file()
        register(data, name)[key] = []
        refused(data, "at least 1 item")
    data = imu_file()
    device(data)["placeholders"]["outx_g"] = ""
    refused(data, "at least 1 character")
    data = imu_file()
    device(data)["interfaces"] = ["i2c", "uart"]
    refused(data, "interfaces")


@pytest.mark.req("LIB-036")
def test_the_serial_facet_belongs_to_serial_types_only() -> None:
    data = imu_file()
    del data["parts"][0]["serial_device"]
    refused(data, "part 'st_lsm6dso' of serial type 'serial_imu' needs a serial_device")
    data = imu_file()
    del data["types"][0]["serial"]
    refused(data, "type 'serial_imu' has no serial facet, so no serial_device")
    data = imu_file()
    data["types"][0]["serial"]["outputs"].append({"name": "accel_x", "dimension": "[length]"})
    refused(data, "duplicate serial output 'accel_x'")
    data = imu_file()
    data["types"][0]["serial"]["outputs"][0]["dimension"] = "[furlong]"
    refused(data, "is not a pint dimension")
    data = imu_file()
    data["types"][0]["serial"]["outputs"] = []
    refused(data, "at least 1 item")
    data = imu_file()
    data["types"][0]["serial"]["outputs"][0]["unit"] = "m/s^2"
    refused(data, "Extra inputs are not permitted")
    data = imu_file()
    del data["types"][0]["serial"]["outputs"][0]["dimension"]
    refused(data, "Field required")


# ===== LIB-037: the HX711 frame facet ======================================


@pytest.mark.req("LIB-037")
def test_the_hx711_declares_its_frame_output() -> None:
    registry = default_registry()
    part = registry.part("avia_hx711_class")
    assert part.source is not None
    assert HX711_URL in part.source
    facet = part.frame_device
    assert facet is not None
    assert (facet.word_bits, facet.signed) == (24, True)
    assert -(1 << (facet.word_bits - 1)) == -0x800000
    assert (1 << (facet.word_bits - 1)) - 1 == 0x7FFFFF
    assert facet.data_rates == [10.0, 80.0]
    assert [(item.pulses, item.channel, item.gain) for item in facet.selections] == [
        (25, "A", 128.0),
        (26, "B", 32.0),
        (27, "A", 64.0),
    ]
    # "Reset and Power-Down": "After a reset or power-down event, input selection is default to Channel A with a gain
    # of 128", so the power-up selection 25 is sourced, no placeholder.
    assert facet.power_up_selection == 25
    assert facet.placeholders == {}
    assert part.source is not None
    assert "input selection is default to Channel A" in part.source
    assert facet.power_down_time == pytest.approx(60e-6)
    settling = {10.0: 0.400, 80.0: 0.050}
    for rate in facet.data_rates:
        assert facet.settling_conversions / rate == pytest.approx(settling[rate])
    assert registry.part("load_cell_amplifier_generic").frame_device is None


@pytest.mark.req("LIB-037")
@pytest.mark.parametrize(
    ("key", "value", "good"),
    [
        ("word_bits", 0, False),
        ("word_bits", 1, True),
        ("word_bits", 24, True),
        ("word_bits", 26, False),
        ("word_bits", 32, False),
        ("word_bits", 33, False),
        ("word_bits", "24", False),
        ("settling_conversions", -1, False),
        ("settling_conversions", 0, True),
        ("settling_conversions", 4.0, False),
        ("power_down_time", "0 s", False),
        ("power_down_time", "-60 us", False),
        ("power_down_time", "60", False),
        ("power_down_time", "60 m", False),
        ("power_down_time", "1 ns", True),
        ("data_rates", [], False),
        ("data_rates", ["10 Hz", "10 Hz"], False),
        ("data_rates", ["0 Hz"], False),
        ("data_rates", ["10"], False),
        ("data_rates", ["10 m"], False),
        ("data_rates", ["10 Hz"], True),
        ("selections", [], False),
        ("power_up_selection", 28, False),
        ("power_up_selection", 27, True),
        ("signed", "true", False),
        ("signed", False, True),
    ],
)
def test_frame_fields_and_bounds(key: str, value: Any, good: bool) -> None:
    data = amplifier_file()
    frame(data)[key] = value
    if good:
        CatalogFile.model_validate(data)
        return
    refused(data, key)


@pytest.mark.req("LIB-037")
@pytest.mark.parametrize(
    ("change", "fragment"),
    [
        (("pulses", 24), "selection of 24 pulses does not clock out the 24-bit word"),
        (("pulses", 26), "selections list a pulse count more than once"),
        (("pulses", 0), "pulses"),
        (("pulses", 256), "pulses"),
        (("gain", 0), "gain"),
        (("gain", -128), "gain"),
        (("channel", "a"), "channel"),
        (("channel", "AB"), "channel"),
        (("note", "x"), "Extra inputs are not permitted"),
    ],
)
def test_bad_selections_are_refused(change: tuple[str, Any], fragment: str) -> None:
    data = amplifier_file()
    frame(data)["selections"][0][change[0]] = change[1]
    refused(data, fragment)


@pytest.mark.req("LIB-037")
def test_frame_required_fields_unknown_keys_placeholders_and_category() -> None:
    for key in ("word_bits", "signed", "data_rates", "selections", "power_up_selection"):
        data = amplifier_file()
        del frame(data)[key]
        refused(data, "Field required")
    for key in ("settling_conversions", "power_down_time"):
        data = amplifier_file()
        del frame(data)[key]
        refused(data, "Field required")
    for key in ("pulses", "channel", "gain"):
        data = amplifier_file()
        del frame(data)["selections"][0][key]
        refused(data, "Field required")
    data = amplifier_file()
    frame(data)["bandwidth"] = "2 Hz"
    refused(data, "Extra inputs are not permitted")
    data = amplifier_file()
    frame(data)["placeholders"] = {"gain": "not a frame field"}
    refused(data, "placeholders: 'gain' is not a frame field")
    frame(data)["placeholders"] = {"power_up_selection": ""}
    refused(data, "at least 1 character")
    del frame(data)["placeholders"]
    assert CatalogFile.model_validate(data).resolved_parts()[-1].frame_device.placeholders == {}
    data = imu_file()
    data["parts"][0]["frame_device"] = frame(amplifier_file())
    refused(data, "a frame_device belongs to a front_end part, type 'serial_imu' is sensor")
    data = amplifier_file()
    data["parts"][0]["frame_device"] = frame(amplifier_file())
    assert CatalogFile.model_validate(data).resolved_parts()[0].frame_device is not None


@pytest.mark.req("LIB-036", "LIB-037")
def test_the_shipped_catalog_files_validate_against_the_generated_schema() -> None:
    import json

    import jsonschema

    schema = json.loads((Path(__file__).resolve().parents[2] / "schemas" / "component.json").read_text("utf-8"))
    for name in ("serial_imu.yaml", "load_cell_amplifier.yaml"):
        jsonschema.validate(_raw(name), schema)

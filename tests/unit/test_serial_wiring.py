"""Unit tier: the design's buses and frame devices carried by the builder into the signal layer's pin table, with each
device's register map and part data (SIG-040, SIG-043, ruling 8), and the test case's bus faults routed to the layer
(SIG-041). The transactions themselves are the C++ tier's (`core/signals/tests/test_serial_layer.cpp`)."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any

import pytest
from pydantic import ValidationError

from mechsim import _core as core
from mechsim.builder.physics import Collector
from mechsim.builder.result import WiringTable
from mechsim.builder.wiring import build_wiring
from mechsim.design.chip import Chip
from mechsim.design.schema import Design
from mechsim.library.registry import BUILT_INS, SERIAL_IMU, default_registry
from mechsim.testing import core_wiring
from mechsim.testing.driver import ScheduledFault
from mechsim.testing.schema import BusCorrupt, BusNack, BusStuck
from tests.unit.test_serial_bus import CHIP_NAME, GANTRY, bus_chip, bus_design, context


def _wiring() -> WiringTable:
    design = Design.model_validate(bus_design(), context={**context(), "base": GANTRY.parent})
    collector = Collector()
    wiring, _ = build_wiring(design, default_registry(), {CHIP_NAME: Chip.model_validate(bus_chip())}, collector)
    assert collector.failures == []
    return wiring


def _layer(table: Any, serial: list[Any]) -> Any:
    """A layer of the two serial IMUs on the table's buses (the frame device is left out: its amplifier needs an
    input source)."""
    buses = core.PinBindingTable()
    for bus in table.buses():
        buses.add_bus(bus)
    config = core.SignalLayerConfig()
    config.rate = core.Rate(1000)
    config.bindings = buses
    config.serial_devices = serial
    layer = core.SignalLayer(config)
    params = {"body": 0, "accel_rate": "accel_rate", "gyro_rate": "gyro_rate"}
    for name in ("imu", "imu_spi"):
        layer.add_component(core.make_signal_component("serial_imu", name, params), core.Stage.sensor)
    return layer


@pytest.mark.req("SIG-040")
@pytest.mark.req("SIG-043")
def test_the_builder_carries_buses_and_frame_devices_into_the_pin_table() -> None:
    """The I2C bus at 400 kHz with the IMU at 0x6A, the SPI bus at 1 MHz with its chip select PC9 as device 0, and the
    HX711 at 80 SPS on channel 0 reach the table; each device's register map and the HX711's part data reach the
    layer, which builds and attaches them at start (an SPI device needs its part's read bit, ruling 8)."""
    wiring = _wiring()
    assert [(bus.name, bus.kind, bus.index, bus.clock) for bus in wiring.buses] == [
        ("imu_bus", "i2c", 0, 400_000.0),
        ("spi_bus", "spi", 1, 1_000_000.0),
    ]
    assert [(pin.pin, pin.mode) for pin in wiring.buses[1].pins] == [
        ("PC6", "spi_sck"),
        ("PC7", "spi_mosi"),
        ("PC8", "spi_miso"),
        ("PC9", "spi_cs"),
    ]
    instances = {instance.name: instance for instance in wiring.instances}
    table = core.PinBindingTable()
    serial, frames = core_wiring.bus_bindings(wiring, instances, default_registry(), table)
    buses = table.buses()
    assert [(bus.name, bus.index, bus.clock_hz) for bus in buses] == [
        ("imu_bus", 0, 400_000),
        ("spi_bus", 1, 1_000_000),
    ]
    assert [(device.component, device.address) for device in buses[0].devices] == [("imu", 0x6A)]
    assert [(device.component, device.address) for device in buses[1].devices] == [("imu_spi", 0)]
    assert [spec.component for spec in serial] == ["imu", "imu_spi"]
    (frame,) = table.frames()
    assert (frame.component, frame.channel, frame.rate_num, frame.rate_den) == ("load_amp", 0, 80, 1)
    (spec,) = frames
    assert spec.avdd == pytest.approx(5.0)
    assert list(spec.gains) == [128.0, 32.0, 64.0]
    assert list(spec.channel_a) == [True, False, True]
    assert (spec.power_up_selection, spec.settling_conversions) == (25, 4)
    _layer(table, serial).start(core.Rate(1000))


@pytest.mark.req("SIG-040")
@pytest.mark.req("SIG-044")
def test_a_part_register_map_reaches_the_core_in_si_and_integer_rates() -> None:
    """The LSM6DSO's rates in millihertz (12.5 Hz is 12500), its scales in SI per LSB (0.061e-3 g = 5.982e-4 m/s^2),
    its read bit 7 at level 1 (ruling 8), its write policy; a part without a serial_device cannot sit on a bus."""
    registry = default_registry()
    data = core_wiring.serial_device_data(registry.part("st_lsm6dso"))
    assert data["spi"] == {"read_bit": 7, "read_level": 1}
    assert data["write_policy"] == "acknowledge"
    rates = {table["name"]: dict(table["codes"]) for table in data["rates"]}
    assert rates["accel_rate"][1] == 12_500
    assert rates["accel_rate"][10] == 6_664_000
    scales = {table["name"]: dict(table["codes"]) for table in data["scales"]}
    assert scales["accel_scale"][0] == pytest.approx(0.061e-3 * 9.80665, rel=1e-12)
    registers = {entry["name"]: entry for entry in data["registers"]}
    assert registers["who_am_i"]["value"] == 0x6C
    assert registers["outx_a"]["signed"] is True
    assert registers["ctrl1_xl"]["fields"][0] == ("odr_xl", 4, 4)
    core.serial_device_map(data)
    with pytest.raises(core_wiring.WiringError, match="no serial_device"):
        core_wiring.serial_device_data(registry.part("load_cell_5kg_generic"))


@pytest.mark.req("SIG-045")
def test_the_gyroscope_zero_rate_offset_reaches_the_core_as_one_vector() -> None:
    """The catalog's `gyro_offset_x`, `_y` and `_z` (rad/s, default 0) go to the core as `gyro_offset` only when one
    is set, so the shipped part (all 0) wires as before (brief M4-K4b, ruling 23); the binding takes the vector."""
    params = {"body": 0, "accel_rate": "accel_rate", "gyro_rate": "gyro_rate", "gyro_offset": (0.0, 0.01745, 0.0)}
    core.make_signal_component("serial_imu", "imu", params)
    defaults = default_registry().part("st_lsm6dso")
    assert all(defaults.parameter_values()[f"gyro_offset_{axis}"] == 0.0 for axis in ("x", "y", "z"))


def _imu_parameters(values: dict[str, float]) -> dict[str, Any]:
    """`component_parameters` of a serial IMU on the second of two bodies with the part values `values` beside those
    the C++ built-in needs, these and the rate tables from the shipped LSM6DSO."""
    shipped = default_registry().part("st_lsm6dso").values
    instance: Any = SimpleNamespace(
        type="serial_imu",
        core_type=SERIAL_IMU,
        category="sensor",
        name="imu",
        part="st_lsm6dso",
        parameters={**{name: shipped[name] for name in BUILT_INS[SERIAL_IMU].needs}, **values},
        senses=SimpleNamespace(body="hook"),
    )
    model: Any = SimpleNamespace(
        bodies=[SimpleNamespace(name="frame"), SimpleNamespace(name="hook")], gravity=(0.0, 0.0, -9.81)
    )
    return core_wiring.component_parameters(instance, {}, model, registry=default_registry())


@pytest.mark.req("SIG-045")
def test_the_gyroscope_zero_rate_offsets_map_to_the_vector_by_axis() -> None:
    """`component_parameters` (brief M4-K4c): `gyro_offset_x`, `_y` and `_z` become `gyro_offset` in x, y, z order,
    each alone and all three distinct; unset or all 0 leaves `gyro_offset` out (the shipped part wires as before); the
    mapped parameters bind in the core."""
    assert "gyro_offset" not in _imu_parameters({})
    assert "gyro_offset" not in _imu_parameters({"gyro_offset_x": 0.0, "gyro_offset_y": 0.0, "gyro_offset_z": 0.0})
    for index, axis in enumerate(("x", "y", "z")):
        expected = [0.0, 0.0, 0.0]
        expected[index] = 0.01745 * (index + 1)
        assert _imu_parameters({f"gyro_offset_{axis}": 0.01745 * (index + 1)})["gyro_offset"] == tuple(expected)
    params = _imu_parameters({"gyro_offset_x": 0.01, "gyro_offset_y": -0.02, "gyro_offset_z": 0.03})
    assert params["gyro_offset"] == (0.01, -0.02, 0.03)
    assert params["body"] == 1
    assert params["gravity"] == (0.0, 0.0, -9.81)
    core.make_signal_component("serial_imu", "imu", params)


@pytest.mark.req("SIG-041")
def test_bus_faults_validate_and_reach_the_layer() -> None:
    """bus_nack and bus_corrupt name a bus-bound component, bus_stuck a bus; bus_corrupt's fraction lies in (0, 1]; the
    runner's fault becomes a FailureInjection in base ticks, injected into the layer and checked at its start."""
    window = {"start": "0.1 s", "duration": "0.05 s"}
    BusNack.model_validate({"kind": "bus_nack", "target": "imu", **window})
    BusStuck.model_validate({"kind": "bus_stuck", "target": "imu_bus", **window})
    BusCorrupt.model_validate({"kind": "bus_corrupt", "target": "imu", "fraction": "0.25", **window})
    for fraction in ("0", "1.5"):
        with pytest.raises(ValidationError, match="bus_corrupt fraction"):
            BusCorrupt.model_validate({"kind": "bus_corrupt", "target": "imu", "fraction": fraction, **window})
    corrupt = ScheduledFault("signals", "bus_corrupt", "imu", 100, 150, (("fraction", 0.25),))
    injection = core_wiring._injection(corrupt, core_wiring.Fraction(1000))
    assert injection.mode == core.FailureMode.bus_corrupt
    assert (injection.start.count(), injection.end.count(), injection.fraction) == (100, 150, 0.25)
    wiring = _wiring()
    instances = {instance.name: instance for instance in wiring.instances}
    table = core.PinBindingTable()
    serial, _ = core_wiring.bus_bindings(wiring, instances, default_registry(), table)
    good = _layer(table, serial)
    good.inject_bus_fault("imu", injection)
    stuck = ScheduledFault("signals", "bus_stuck", "imu_bus", 100, 150, ())
    good.inject_bus_fault("imu_bus", core_wiring._injection(stuck, core_wiring.Fraction(1000)))
    good.start(core.Rate(1000))
    bad = _layer(table, serial)
    bad.inject_bus_fault("nobody", injection)
    with pytest.raises(Exception, match="not a bus-bound component"):
        bad.start(core.Rate(1000))

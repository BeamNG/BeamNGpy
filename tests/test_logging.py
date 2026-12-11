"""Vehicle Signal Logger tests: a signal list, a config that attaches its own sensors, and a config's sensor instances."""

from __future__ import annotations

from pathlib import Path
from typing import Iterator
import csv
import math

import pytest

from beamngpy import BeamNGpy, Vehicle, angle_to_quat
from beamngpy.api.vehicle.logging import parse_vsl_config_csv
from beamngpy.sensors import AdvancedIMU, GPS, IdealRadar, RoadsSensor
from beamngpy.tools.tech_ground_util import add_simple_road_network

from tests.helpers import loaded_scenario, restart_vehicles

_VSL_SIGNALS = [
    "throttle",
    "brake",
    "steering",
    "vehiclePositionX",
    "vehiclePositionY",
    "vehiclePositionZ",
    "vehicleVelocityX",
    "vehicleVelocityY",
    "vehicleVelocityZ",
    "vehicleRoll",
    "wheelSpeedFL",
    "gearIndex",
    "mainEngine outputTorque1",
]

# Same format as World Editor > Vehicle Signal Logger > Save configuration.
_VSL_CONFIG = (
    Path(__file__).resolve().parent.parent
    / "examples"
    / "data"
    / "vsl_signal_config_sensors_example.csv"
)

# tech_ground's simple road network, added by tech_core's handler: a loop whose east straight runs
# north-south at x = 330, and the ego spawns facing north on it. The roads sensor then reads real
# metadata and the ideal RADAR gets the etki parked 8 m ahead as a target.
_FACE_NORTH = angle_to_quat((0, 0, 180))
_EGO_POS = (330.0, 130.0, 0)
_TARGET_POS = (330.0, 138.0, 0)

# A config's sensor rows route to their family by signal name; offset families (IMU, GPS) get
# fallback instances placed apart along the vehicle's X axis.
# (signal prefix, sensor class, attach height, spacing between instances)
_SENSOR_FAMILIES = [
    ("imu", AdvancedIMU, 1.2, 1.5),
    ("gps", GPS, 1.5, 0.8),
    ("idealRADAR", IdealRadar, None, None),
    ("roads", RoadsSensor, None, None),
]


def _config_sensor_groups() -> dict[str, list[tuple]]:
    """groupName -> [(signal family entry, signal name)] for the config's sensor rows."""
    groups: dict[str, list[tuple]] = {}
    with _VSL_CONFIG.open(newline="", encoding="utf-8-sig") as f:
        for row in csv.reader(f):
            if len(row) < 3 or row[0].strip() != "signal" or not row[1].strip():
                continue
            family = next((e for e in _SENSOR_FAMILIES if row[2].strip().startswith(e[0])), None)
            if family is not None:
                groups.setdefault(row[1].strip(), []).append((family, row[2].strip()))
    assert groups, f"{_VSL_CONFIG.name} names no sensor instance"
    return groups


@pytest.fixture(scope="module")
def logging_scene(beamng: BeamNGpy) -> Iterator[tuple[BeamNGpy, Vehicle]]:
    vehicle = Vehicle("ego", model="etk800")
    # The network lands in the user folder, so it must be in place before the level loads; the
    # util talks to tech_core itself, so open the connection the conftest leaves closed here.
    with beamng:
        add_simple_road_network(beamng)
    with loaded_scenario(
        beamng, level="tech_ground", name="vsl_logging_test",
        vehicles=[
            (vehicle, {"pos": _EGO_POS, "rot_quat": _FACE_NORTH, "safe_spawn": True}),
            (Vehicle("radar_target", model="etki"),
             {"pos": _TARGET_POS, "rot_quat": _FACE_NORTH, "safe_spawn": True}),
        ],
        precompile_shaders=False,
    ) as (bng, _scenario):
        vehicle.connect(bng)
        yield bng, vehicle


@pytest.fixture(autouse=True)
def _reset_shared_scene(logging_scene):
    bng, vehicle = logging_scene
    restart_vehicles(bng, vehicle)
    vehicle.connect(bng)
    bng.control.step(1, wait=True)


def _log_to_csv(bng: BeamNGpy, vehicle: Vehicle, output_file: str, **start_kwargs) -> list[dict]:
    """Logs one full-throttle drive and reads the log back; each session recreates the file itself."""
    try:
        vehicle.logging.start(output_file, **start_kwargs)
        vehicle.control(throttle=1.0)
        bng.control.step(300, wait=True)
    finally:
        vehicle.logging.stop()
    with (Path(bng.user_with_version) / output_file).open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def _assert_log_fundamentals(rows: list[dict]) -> None:
    """VSL basics every log must have: rows at a constant cadence and the commanded throttle in them."""
    assert len(rows) >= 10, f"only {len(rows)} rows were logged"
    timestamps = [float(row["timestamp"]) for row in rows]
    spacing = [current - previous for previous, current in zip(timestamps, timestamps[1:])]
    assert spacing and min(spacing) > 0, "timestamps are not increasing"
    assert max(spacing) - min(spacing) < 2e-6, "rows are not logged at a constant cadence"
    throttles = [float(row["throttle"]) for row in rows]
    assert all(-1e-6 <= t <= 1 + 1e-6 for t in throttles), "a throttle outside [0, 1] was logged"
    assert sum(abs(t - 1.0) <= 1e-6 for t in throttles) >= len(rows) / 2, (
        "the commanded full throttle is missing from most rows"
    )


def _assert_instances_in_log(rows: list[dict], groups: dict[str, list[tuple]]) -> None:
    """Every instance the config names appears in the header under its own name, and gets written."""
    for group, entries in groups.items():
        for _family, signal in entries:
            column = f"{group}/{signal}"
            assert column in rows[0], f"{column} is missing from the header"
            assert any(row.get(column) for row in rows), f"{column} was never written"


def test_signal_list_logging(logging_scene):
    """A plain signal list logs into the header every signal asked for."""
    bng, vehicle = logging_scene
    rows = _log_to_csv(bng, vehicle, "log/vsl_logging_test.csv", steps=50, signals=_VSL_SIGNALS)
    _assert_log_fundamentals(rows)


def test_vehicle_signal_logging_from_config(logging_scene):
    """The config alone is enough: start(config_path=...) runs the setups the CSV saves.

    Nothing is attached beforehand - executing the config's saved sensor setups is the
    only thing backing its sensor rows, and a written value in every instance-named
    column is exactly what the sensor-less start of the same config could not produce.
    """
    bng, vehicle = logging_scene

    rows = _log_to_csv(
        bng, vehicle, "log/vsl_logging_from_config_test.csv", steps=50, config_path=_VSL_CONFIG,
    )
    _assert_log_fundamentals(rows)
    _assert_instances_in_log(rows, _config_sensor_groups())


def test_config_sensor_instances(logging_scene):
    """A config's sensor instances log under their exact names, with their own values.

    start(config_path=...) also executes the config's sensor setups itself, attaching every instance
    the file names; the synthetic placement below only serves older configs without setups.
    """
    bng, vehicle = logging_scene

    groups = _config_sensor_groups()

    sensor_configs = parse_vsl_config_csv(_VSL_CONFIG).get("sensorConfigs", {})
    if not sensor_configs:
        placed: dict[str, int] = {}
        for group, entries in groups.items():
            _family, sensor_cls, height, spacing = entries[0][0]
            index = placed.get(sensor_cls.__name__, 0)
            placed[sensor_cls.__name__] = index + 1
            if height is None:
                sensor_cls(group, bng, vehicle, physics_update_time=0.005)
            else:
                sensor_cls(
                    group, bng, vehicle, pos=(spacing * index, 0, height),
                    physics_update_time=0.005, is_visualised=False,
                )

    rows = _log_to_csv(
        bng, vehicle, "log/vsl_sensor_instances_test.csv", steps=50, config_path=_VSL_CONFIG,
    )
    _assert_log_fundamentals(rows)

    def values(column: str) -> list[float]:
        """The column's real values; an empty cell never resolved, NaN is undefined right now."""
        vals = []
        for row in rows:
            cell = row.get(column)
            if cell and cell != "nil":
                try:
                    value = float(cell)
                except ValueError:
                    continue
                if not math.isnan(value):
                    vals.append(value)
        return vals

    _assert_instances_in_log(rows, groups)

    # Resolving is not measuring: the scene gives these families a road and a target to read.
    for prefix, signal in (("roads", "roadsSpeedLimit"), ("idealRADAR", "idealRADARVehicle1Distance")):
        group = next(
            (g for g, entries in groups.items()
             if any(family[0] == prefix and name == signal for family, name in entries)),
            None,
        )
        if group is not None:
            real_values = values(f"{group}/{signal}")
            assert real_values and max(real_values) > 0, f"{group}/{signal} carried no real reading"

    # Two instances of an offset family must log apart - equal columns would mean one sensor served
    # both. With a config-placed pair, the placement gap is their saved pos distance.
    compared = 0
    for prefix, _sensor_cls, _height, spacing in _SENSOR_FAMILIES:
        if spacing is None:
            continue  # senses the whole vehicle, nothing is placed or can be compared apart
        named = [g for g, entries in groups.items() if entries[0][0][0] == prefix]
        if len(named) < 2:
            continue  # the config names this family once, no distinctness to check
        signal = next(name for family, name in groups[named[0]] if family[0] == prefix)
        columns = (f"{named[0]}/{signal}", f"{named[1]}/{signal}")
        config_a, config_b = (sensor_configs.get(g) for g in named[:2])
        if config_a and config_b and config_a.get("pos") and config_b.get("pos"):
            spacing = sum((a - b) ** 2 for a, b in zip(config_a["pos"], config_b["pos"])) ** 0.5
        gaps = [abs(a - b) for a, b in zip(values(columns[0]), values(columns[1]))]
        assert gaps and max(gaps) > spacing / 2, (
            f"{columns[0]} and {columns[1]} are one sensor logging twice"
        )
        compared += 1
    assert compared, f"{_VSL_CONFIG.name} names no offset family twice, so nothing could be compared"

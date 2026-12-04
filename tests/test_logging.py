"""Vehicle Signal Logger tests: CSV fundamentals plus sensor instances from a config.

`test_vehicle_signal_logging_sensor_instances` keeps a config's `groupName` - the sensor instance
identity, "GPS 2" - through to the log: every instance the CSV names logs under its exact name with
its own values. It also covers config-driven logging itself - it logs through `config_path=` of that
same file - so no sensor-less `from_config` variant is kept as its own test: with nothing attached
to back the config's sensor rows, its log would carry the instance-named headers with every cell
empty. A name-only signal request cannot address an instance (the simulator then logs the family
label, "GPS/", into that family's first sensor), so that mode is not asserted here: it stays valid
behaviour of the API, but it cannot tell two instances apart. The plain-list test keeps covering
the fundamentals of logging through `check_csv_file`.
"""
from __future__ import annotations

from pathlib import Path
from typing import Iterator
import csv
import math
from time import sleep

import pytest

from beamngpy import BeamNGpy, Vehicle, angle_to_quat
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

# Same format as World Editor > Vehicle Signal Logger > Save configuration. Its sensor rows name
# sensor instances by their group ("GPS 2"): the editor numbers instances as they are added and
# never reuses a number, so any name may appear there, alone or with others.
_VSL_CONFIG = (
    Path(__file__).resolve().parent.parent
    / "examples"
    / "data"
    / "vsl_signal_config_sensors_example.csv"
)


# The simple road network tech_ground ships through tech_core (handleAddTechGroundSimpleRoadNetwork ->
# tech_proceduralGenerators): a loop with X 260-330, Y 68-188 whose east straight runs N-S at x = 330;
# examples/traffic_participants.py spawns on the same straight. The spawn faces north (+Y, measured),
# so the radar target parks 8 m north of the ego, straight ahead within its reach. The network is
# written to the user folder, so it must be in place before the level loads to appear in it.
_FACE_NORTH = angle_to_quat((0, 0, 180))  # safe-spawn keeps the northbound lane orientation here
_EGO_POS = (330.0, 130.0, 0)
_TARGET_POS = (330.0, 138.0, 0)


@pytest.fixture(scope="module")
def logging_scene(beamng: BeamNGpy) -> Iterator[tuple[BeamNGpy, Vehicle]]:
    vehicle = Vehicle("ego", model="etk800")
    # The ego spawns on tech_ground's simple road network - enough road for a whole logged run - so
    # the roads sensor has real metadata to read; the ideal RADAR gets a second vehicle parked 8 m
    # in front of the ego as a target. Without them the sensors resolve but read an empty world: an
    # all-zero or all-NaN log would then pass as if the sensors worked.
    # tech_ground_util talks to tech_core itself, so open the connection the conftest leaves
    # closed; the level load below reconnects on its own, but this call happens before it.
    with beamng:
        add_simple_road_network(beamng)
    # precompile_shaders=False avoids long GPU work during load that can reset the TCP link on some setups.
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


_LOGGING_PHYSICS_STEPS = 300


def _record_logging(bng: BeamNGpy, vehicle: Vehicle) -> None:
    vehicle.control(throttle=1.0, steering=0.2)
    bng.control.step(_LOGGING_PHYSICS_STEPS, wait=True)


def _remove_previous_log(file_path: Path) -> None:
    """Deletes the previous run's output, waiting out a lock another process holds on it.

    On Windows an open file cannot be deleted, and the log folder is shared with any other
    simulator still writing to it, so an immediate unlink can abort a run with a bare WinError 32.
    """
    for _attempt in range(20):
        try:
            file_path.unlink()
            return
        except PermissionError:
            sleep(0.25)
    raise PermissionError(
        f"{file_path} stays locked by another process after 5s. Is a simulator still logging to "
        f"this file? Stop that logging or close that simulator, then rerun."
    )


def _run_logging(bng: BeamNGpy, vehicle: Vehicle, output_file: str, steps: int, **start_kwargs) -> None:
    file_path = Path(bng.user_with_version) / output_file
    if file_path.exists():
        _remove_previous_log(file_path)

    try:
        vehicle.logging.start(output_file, steps=steps, **start_kwargs)
        _record_logging(bng, vehicle)
    finally:
        vehicle.logging.stop()

    check_csv_file(file_path, steps / bng.settings.get_physics_frequency())


def test_vehicle_signal_logging(logging_scene):
    bng, vehicle = logging_scene
    _run_logging(bng, vehicle, "log/vsl_logging_test.csv", 50, signals=_VSL_SIGNALS)


# Which sensor class a config's group needs follows from its signal-name prefix - the same routing a
# name-only request gets - plus that family's attach geometry. Offset families (IMU, GPS) get their
# instances placed apart along the vehicle's X axis so identical signal names cannot be served by a
# single sensor; ideal RADAR and the roads sensor sense the whole vehicle, so there is nothing to offset.
# (signal-name prefix, sensor class, attach height, spacing between instances)
_SENSOR_FAMILIES = [
    ("imu", AdvancedIMU, 1.2, 1.5),
    ("gps", GPS, 1.5, 0.8),
    ("idealRADAR", IdealRadar, None, None),
    ("roads", RoadsSensor, None, None),
]


def test_vehicle_signal_logging_sensor_instances(logging_scene):
    """Sensor instances named by the config's groupName log under their exact names, with their values.

    A group in a VSL config names a sensor instance ("GPS 2") that must exist on the vehicle to
    produce anything, so one sensor per group is attached under the group's own name before logging
    through the config; the log must then carry that very name, and two instances of one family must
    not collapse onto a single sensor.
    """
    bng, vehicle = logging_scene
    output_file = "log/vsl_sensor_instances_test.csv"

    # groupName -> [(family, signal name)], from the config's signal rows. Other groups (Kinematics,
    # Driver, ...) are fixed by the catalog and carry no instance identity.
    groups: dict[str, list[tuple]] = {}
    with _VSL_CONFIG.open(newline="", encoding="utf-8-sig") as f:
        for row in csv.reader(f):
            if len(row) < 3 or row[0].strip() != "signal" or not row[1].strip():
                continue
            family = next((e for e in _SENSOR_FAMILIES if row[2].strip().startswith(e[0])), None)
            if family is not None:
                groups.setdefault(row[1].strip(), []).append((family, row[2].strip()))
    assert groups, f"{_VSL_CONFIG.name} names no sensor instance"

    placed: dict[str, int] = {}
    for group, entries in groups.items():
        _, sensor_cls, height, spacing = entries[0][0]
        index = placed.get(sensor_cls.__name__, 0)
        placed[sensor_cls.__name__] = index + 1
        if height is None:
            sensor_cls(group, bng, vehicle, physics_update_time=0.005)
        else:
            sensor_cls(
                group, bng, vehicle, pos=(spacing * index, 0, height),
                physics_update_time=0.005, is_visualised=False,
            )

    _run_logging(bng, vehicle, output_file, 50, config_path=_VSL_CONFIG)

    with (Path(bng.user_with_version) / output_file).open(newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))

    def values(column: str) -> list[float]:
        """The column's parsed values, skipping cells holding none.

        An empty cell is what an unresolved signal writes and None a row that has none; NaN is a
        reading that exists but is undefined right now (the radius of a straight road) - neither
        carries a value to compare or measure with.
        """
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

    for group, entries in groups.items():
        for _family, name in entries:
            column = f"{group}/{name}"
            # The exact instance name in the header is the groupName preserved; an unresolved signal
            # writes no cell at all, while NaN still counts as written ("undefined right now").
            assert column in rows[0], f"{column} missing from {list(rows[0])}"
            assert any(row.get(column) for row in rows), (
                f"{column} was never written, so it never resolved"
            )

    # Resolving is not the same as measuring: the scenario gives these two families a target and a
    # road, so their log must contain at least one real reading.
    for prefix, name, subject in (
        ("idealRADAR", "idealRADARVehicle1Distance", "the parked vehicle ahead of the ego"),
        ("roads", "roadsSpeedLimit", "the road it is on"),
    ):
        group = next(
            (g for g, entries in groups.items()
             if any(f[0] == prefix and n == name for f, n in entries)),
            None,
        )
        if group is None:
            continue  # the config does not log this one
        vals = values(f"{group}/{name}")
        assert vals and max(vals) > 0, (
            f"{group}/{name} carried no real reading, so it never measured {subject}"
        )

    # Two instances of an offset family must keep their own values: placed `spacing` apart, their
    # positions must stay more than half that apart - equal columns would mean one sensor served
    # every instance of the family. Reported positions are world coordinates, so the gap varies with
    # the vehicle's heading: take the largest gap seen over the run.
    compared = 0
    for prefix, _sensor_cls, _height, spacing in _SENSOR_FAMILIES:
        if spacing is None:
            continue  # senses the whole vehicle, nothing was placed or can be compared
        named = [g for g, entries in groups.items() if entries[0][0][0] == prefix]
        if len(named) < 2:
            continue  # the config names this family once, so there is no second instance
        name = next(n for f, n in groups[named[0]] if f[0] == prefix)
        column_a, column_b = f"{named[0]}/{name}", f"{named[1]}/{name}"
        deltas = [abs(a - b) for a, b in zip(values(column_a), values(column_b))]
        assert deltas, f"no comparable values for {column_a} / {column_b}"
        separated_by = max(deltas)
        assert separated_by > spacing / 2, (
            f"{column_a} and {column_b} are at most {separated_by:.3f} apart, expected more than "
            f"half of the {spacing:.3f} they were placed apart (equal columns mean one sensor "
            f"served both instances)"
        )
        compared += 1
    assert compared, f"{_VSL_CONFIG.name} names no offset family twice, so nothing could be compared"


def check_csv_file(file_path: Path, row_time_delta: float):
    assert file_path.exists(), f"File {file_path} does not exist"
    assert file_path.stat().st_size > 0, f"File {file_path} is empty"
    allowed_tolerance = 1e-6
    expected_columns = ["timestamp", "throttle"]
    commanded_throttle = 1.0
    min_commanded_row_ratio = 0.5
    min_expected_rows = 10

    with file_path.open(newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        assert reader.fieldnames is not None, f"File {file_path} has no header"
        for column in expected_columns:
            assert column in reader.fieldnames, (
                f"File {file_path} has no {column} column; found {reader.fieldnames}"
            )
        rows = list(reader)

    assert len(rows) >= min_expected_rows, (
        f"File {file_path} has {len(rows)} data rows, expected at least {min_expected_rows}"
    )

    previous_timestamp: float | None = None
    commanded_rows = 0
    for row_number, row in enumerate(rows, start=2):
        try:
            timestamp = float(row["timestamp"])
        except (TypeError, ValueError) as exc:
            raise AssertionError(
                f"Invalid timestamp value on CSV row {row_number}: "
                f"{row['timestamp']!r}"
            ) from exc

        try:
            throttle = float(row["throttle"])
        except (TypeError, ValueError) as exc:
            raise AssertionError(
                f"Invalid throttle value on CSV row {row_number}: {row['throttle']!r}"
            ) from exc

        assert -allowed_tolerance <= throttle <= commanded_throttle + allowed_tolerance, (
            f"Throttle on CSV row {row_number} is {throttle}, expected a value between 0 "
            f"and {commanded_throttle}"
        )
        if abs(throttle - commanded_throttle) <= allowed_tolerance:
            commanded_rows += 1

        if previous_timestamp is not None:
            actual_delta = timestamp - previous_timestamp
            assert abs(actual_delta - row_time_delta) <= allowed_tolerance, (
                f"Timestamp delta before CSV row {row_number} is {actual_delta}, "
                f"expected {row_time_delta}"
            )
        previous_timestamp = timestamp

    assert commanded_rows >= len(rows) * min_commanded_row_ratio, (
        f"File {file_path} has {commanded_rows} of {len(rows)} rows at the commanded throttle "
        f"of {commanded_throttle}, expected at least "
        f"{min_commanded_row_ratio:.0%} of the rows"
    )

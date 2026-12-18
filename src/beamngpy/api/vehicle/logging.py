from __future__ import annotations

import csv
import inspect
import weakref
from pathlib import Path

from .base import VehicleApi
from ...logging import BNGError
from ...sensors import AdvancedIMU, GPS, IdealRadar, RoadsSensor
from ...types import StrDict


class LoggingApi(VehicleApi):
    """
    Controls the **Vehicle Signal Logger** (``tech/vehicleSignalLogger``) in the simulator,
    same as the World Editor *Vehicle Signal Logger* window.

    The **output** CSV (timestamp + columns) is not the same as an editor **config** CSV.

    Sensor signals (IMU, GPS, roads sensor, ideal RADAR) can be logged as well, as long as those
    sensors exist on the vehicle. Address a specific sensor instance by its **group name**: it is read
    from a World Editor config CSV automatically, or given per entry as
    ``{"name": "imuPositionX", "groupName": "IMU 2"}``. A name-only entry can only name the sensor
    family, so it resolves to the first sensor of that family and cannot tell two IMUs apart.

    A config CSV from the World Editor also saves the configuration of every sensor instance it
    names (its sensor rows): ``start(config_path=...)`` executes those setups, attaching each named
    instance with its saved configuration. Instances this process already attached are skipped.
    """

    def start(
        self,
        output_file: str | None = None,
        *,
        signals: list[str | StrDict] | None = None,
        config_path: str | Path | None = None,
        steps: int | None = None,
    ) -> None:
        """
        Start logging to ``output_file`` (path as seen by the vehicle Lua VM in the
        simulator, typically under the user folder, e.g. ``log/vsl_test.csv``).

        ``config_path`` is a path on the **Python** host to a VSL **configuration** CSV
        (same format as the World Editor export). When set, its signal rows, output path,
        and frequency steps are used as defaults.

        Explicit kwargs always have priority over the config when not ``None``: ``output_file``,
        ``signals``, ``steps``.

        Args:
            output_file: The path to the output CSV file. Defaults to "vsl_signals_log.csv".
            signals: The signals to log: names, or ``{"name": ..., "groupName": ...}`` dicts to address
                     one sensor instance (``groupName="GPS 2"``). Defaults to vehicle positions only.
            config_path: The path to the VSL configuration CSV file. If provided, uses signals, frequency steps,
                         and output path from the config file unless overridden by explicit kwargs.
            steps: The steps N to log at (logs every N-th physics step, int >= 1). Defaults to 1.
        """
        data, sensor_configs = _resolve_vsl_start(
            config_path=config_path,
            output_file=output_file,
            signals=signals,
            steps=steps,
        )
        # Execute the config's sensor setups: every instance it names is attached with the
        # configuration it saves, so the logging request has live sensors to resolve onto.
        attached = _ensure_config_sensors(self._vehicle, sensor_configs)
        if sensor_configs:
            self._logger.info(
                "Attached %d of %d sensor instance(s) the config names, before logging.",
                attached, len(sensor_configs),
            )
        self._send(dict(type="StartVSLLogging", data=data)).ack("StartedVSLLogging")
        self._logger.info(
            "Started Vehicle Signal Logger on %s (%d channels, every %d physics steps).",
            data["filepath"],
            len(data["signals"]),
            data["steps"],
        )

    def stop(self) -> None:
        """Stop logging and unload Vehicle Signal Logger if it was loaded."""
        self._send(dict(type="StopVSLLogging")).ack("StoppedVSLLogging")
        self._logger.info("Stopped Vehicle Signal Logger.")


def _sensor_config_value(value: str, kind: str):
    """Parses one sensor configuration entry, by the kind its config CSV row states for it."""
    value = value.strip()
    if kind == "boolean":
        return value.lower() == "true"
    if kind == "number":
        try:
            return float(value)
        except ValueError:
            return value
    if kind == "vec3":
        parts = value.split()
        try:
            return (float(parts[0]), float(parts[1]), float(parts[2])) if len(parts) == 3 else value
        except ValueError:
            return value
    return value


def _parse_vsl_config_csv(path: str | Path) -> StrDict:
    """
    Read a VSL config CSV and return signals and settings, if available.

    Config layout matches ``lua/ge/extensions/editor/vehicleSignalEditor.lua``
    (header: ``type,groupName,name,description,dataType``):

    * ``signal`` rows: ``groupName``, ``name``, ``description``, ``dataType``
    * ``settings`` rows: key in column ``name``, value in ``description``:

      - ``filename``: output log path
      - ``steps``: log every N physics steps (int >= 1)

    * ``sensor`` rows: one row per configuration entry of one sensor instance (written by the
      World Editor; the ``groupName`` column carries the instance): key -> ``name``, value ->
      ``description``, kind -> ``dataType`` (``number``/``boolean``/``vec3``/``string``). They are
      collected per instance under ``"sensorConfigs"`` (absent when the file has none).
    * ``vehicle`` rows: ignored here (model/config hints for the editor only)

    Returns:
        data: StrDict containing keys "signals", "filepath", and "steps" (if available).
    """
    p = Path(path)
    if not p.is_file():
        raise BNGError(f"VSL config CSV not found: {p}")

    signals: list[StrDict] = []
    sensors: dict[str, StrDict] = {}
    data: StrDict = {}

    try:
        with p.open(newline="", encoding="utf-8-sig") as f:
            reader = csv.reader(f)
            for row in reader:
                if not row or not row[0]:
                    continue
                kind = row[0].strip()
                if kind == "signal":
                    if len(row) < 3:
                        continue
                    g, n = row[1].strip(), row[2].strip()
                    if not g or not n:
                        continue
                    signals.append(
                        {
                            "name": n,
                            "groupName": g,
                            "description": row[3].strip() if len(row) > 3 else "",
                            "type": row[4].strip() if len(row) > 4 else "",
                        }
                    )
                elif kind == "sensor":
                    # One row per configuration entry of one sensor instance: key -> name column,
                    # value -> description column, kind -> dataType column.
                    if len(row) > 3 and row[1].strip() and row[2].strip():
                        sensors.setdefault(row[1].strip(), {})[row[2].strip()] = _sensor_config_value(
                            row[3], row[4].strip() if len(row) > 4 else ""
                        )
                elif kind == "settings" and len(row) > 3:
                    key = row[2].strip() if len(row) > 2 else ""
                    val = row[3].strip() if len(row) > 3 else ""
                    if key == "filename" and isinstance(val, str) and val:
                        data["filepath"] = val
                    if key == "steps":
                        try:
                            data["steps"] = max(1, int(val))
                        except ValueError:
                            pass
    except OSError as e:
        raise BNGError(f"Failed to read VSL config CSV {p}: {e}") from e

    if not signals:
        raise BNGError(
            f"No signal rows found in {p}. Expected rows with first column 'signal'."
        )
    data["signals"] = signals
    if sensors:
        data["sensorConfigs"] = sensors

    return data


def _split_signal_groups(signals: list[str | StrDict]) -> tuple[list[str], list[str]]:
    """Splits a signal list into names and a parallel list of group names ("" = not given).

    Entries are either plain signal names or ``{"name": ..., "groupName": ...}`` dicts. The group name
    identifies a sensor instance ("IMU 2"), which a name alone cannot express; several instances of one
    family repeat the same signal names, so the groups have to travel as a positional list.
    ``signalGroups`` is only sent when at least one group is known: simulators that predate it ignore
    the field and log exactly what the names alone used to produce.
    """
    names: list[str] = []
    groups: list[str] = []
    for index, signal in enumerate(signals):
        if isinstance(signal, dict):
            name, group = signal.get("name"), signal.get("groupName")
        else:
            name, group = signal, None
        if not isinstance(name, str) or name == "":
            raise BNGError(
                f"signals[{index}] must be a non-empty name or a dict with a non-empty 'name'"
            )
        if group is not None and not isinstance(group, str):
            raise BNGError(f"signals[{index}]['groupName'] must be a string")
        names.append(name)
        groups.append(group or "")
    return names, groups


def _resolve_vsl_start(
    *,
    config_path: str | Path | None = None,
    output_file: str | None = None,
    signals: list[str | StrDict] | None = None,
    steps: int | None = None,
) -> tuple[StrDict, StrDict]:
    """Resolve VSL starting arguments and the config's saved sensor setups.

    Returns the StartVSLLogging request and the sensor configurations the config saved (empty when
    the file has none); those execute locally before the request, they are not sent with it.
    """
    # Default values
    data: StrDict = dict(
        filepath="vsl_signals_log.csv",
        signals=["vehiclePositionX", "vehiclePositionY", "vehiclePositionZ"],
        steps=1,
    )

    # Override with values from config file
    selected: list[str | StrDict] | None = None
    sensor_configs: StrDict = {}
    if config_path is not None:
        config_data = _parse_vsl_config_csv(config_path)
        selected = config_data.pop("signals")
        # Sensor configurations execute here (attaching the instances the file names, each with
        # its saved configuration); they are not part of the StartVSLLogging request itself.
        sensor_configs = config_data.pop("sensorConfigs", None) or {}
        data.update(config_data)

    # Override with explicit kwargs
    if steps is not None:
        if not isinstance(steps, int) or steps < 1:
            raise BNGError("steps must be an integer >= 1")
        data["steps"] = steps
    if output_file is not None:
        if not isinstance(output_file, str) or output_file == "":
            raise BNGError("output_file must be a non-empty string")
        data["filepath"] = output_file
    if signals is not None:
        if not isinstance(signals, list) or len(signals) == 0:
            raise BNGError("signals must be a non-empty list")
        selected = signals
    if selected is not None:
        names, groups = _split_signal_groups(selected)
        data["signals"] = names
        if any(groups):
            data["signalGroups"] = groups

    return data, sensor_configs


# 'sensor' config rows (one per configuration entry of one instance) -> the creation kwargs of the
# sensor classes: the World Editor names each field as the sensor-creation API takes it, so this is
# a plain rename, filtered by what the instance's own class accepts.
_SENSOR_CREATE_ARGS = {
    "GFXUpdateTime": "gfx_update_time", "physicsUpdateTime": "physics_update_time",
    "pos": "pos", "dir": "dir", "up": "up",
    "refLon": "ref_lon", "refLat": "ref_lat",
    "smootherStrength": "smoother_strength", "isSendImmediately": "is_send_immediately",
    "isUsingGravity": "is_using_gravity", "isAllowWheelNodes": "is_allow_wheel_nodes",
    "isVisualised": "is_visualised", "isSnappingDesired": "is_snapping_desired",
    "isForceInsideTriangle": "is_force_inside_triangle", "isDirWorldSpace": "is_dir_world_space",
}

# A sensor instance's own 'type' row -> the class that re-creates it.
_SENSOR_TYPE_CLASSES = {"IMU": AdvancedIMU, "GPS": GPS, "idealRADAR": IdealRadar, "roads": RoadsSensor}

# Sensor instances this API attached, per vehicle, so repeated starts stay idempotent.
_ATTACHED_INSTANCES: weakref.WeakKeyDictionary = weakref.WeakKeyDictionary()


def _ensure_config_sensors(vehicle, sensor_configs) -> int:
    """Attaches the sensor instances a config CSV describes, each with its saved configuration.

    Instances this process already attached to the vehicle are skipped, so executing the same
    config twice attaches each instance once. Returns how many instances this call attached.
    """
    if not sensor_configs:
        return 0
    known = _ATTACHED_INSTANCES.setdefault(vehicle, set())
    # Instances the caller attached and registered themselves stay untouched too.
    registered = getattr(getattr(vehicle, "sensors", None), "data", None) or {}
    attached = 0
    for name, config in sensor_configs.items():
        cls = _SENSOR_TYPE_CLASSES.get(config.get("type"))
        if not name or cls is None or name in known or name in registered:
            continue
        accepts = inspect.signature(cls).parameters
        cls(name, vehicle.bng, vehicle, **{
            arg: config[key] for key, arg in _SENSOR_CREATE_ARGS.items()
            if key in config and arg in accepts
        })
        known.add(name)
        attached += 1
    return attached


#: The parse behind ``LoggingApi.start(config_path=...)``, for callers that need the parsed
#: contents (signals, settings, sensor configurations) of a config file.
parse_vsl_config_csv = _parse_vsl_config_csv

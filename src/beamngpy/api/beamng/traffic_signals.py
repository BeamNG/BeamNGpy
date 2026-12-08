from __future__ import annotations

import math
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Tuple

from beamngpy.types import Quat, StrDict

from .base import Api

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy


DEFAULT_SIGNAL_CYCLE: List[Tuple[str, float]] = [
    ("greenTrafficLight", 14.0),
    ("yellowTrafficLight", 3.5),
    ("redTrafficLight", 2.0),
]


def _vec3_xyz(
    v: Any, default: Tuple[float, float, float] = (0.0, 0.0, 0.0)
) -> Tuple[float, float, float]:
    """``vec3`` from techCore: ``{x,y,z}`` (live) or ``[x,y,z]`` (editor / signals.json)."""
    if v is None:
        return default
    if isinstance(v, (list, tuple)):
        if len(v) < 3:
            raise ValueError(f"vec3 sequence too short: {v!r}")
        return float(v[0]), float(v[1]), float(v[2])
    if isinstance(v, dict):
        return float(v["x"]), float(v["y"]), float(v["z"])
    raise TypeError(f"expected vec3 dict or sequence, got {type(v)!r}")


class TrafficSignalsApi(Api):
    """
    Read and override traffic signals via BeamNG.tech ``techCore`` and ``core_trafficSignals``.

    Data matches the Traffic Signals Editor / ``levels/<map>/signals.json``. Requires a loaded
    level with traffic signal data.

    Manual overrides use ``SignalInstance:setStrictState`` (see in-game ``trafficSignals.lua``):
    the automatic sequence timer can overwrite manual states unless you adjust timing or
    disable sequence control as described there.

    Args:
        beamng: An instance of the simulator.
    """

    def get_map_node_signals(self) -> Dict[str, Any]:
        """
        Return the navgraph-oriented signal snapshot (same structure as ``core_trafficSignals.getMapNodeSignals``).

        Keys are road node ids; values nest by outgoing node, then list per-signal entries with
        ``instance``, ``pos``, ``state``, ``action``, etc.
        """
        resp = self._send(dict(type="GetTrafficSignalMapNodes")).recv(
            "TrafficSignalMapNodes"
        )
        return resp["data"]

    def list_instances(self) -> List[Dict[str, Any]]:
        """
        List active signal instances with name, current ``state``, optional ``action``, controller/sequence ids, and ``pos``.
        """
        resp = self._send(dict(type="ListTrafficSignalInstances")).recv(
            "TrafficSignalInstances"
        )
        return resp["data"]

    def get_instance_state(self, instance_name: str) -> Dict[str, Any]:
        """
        Read one signal instance's current logical state (and position / direction).

        Returns:
            Dict with ``name``, ``state``, optional ``action``, ``pos``, ``dir``.
        """
        data: StrDict = dict(
            type="GetTrafficSignalInstanceState", instance_name=instance_name
        )
        resp = self._send(data).recv("TrafficSignalInstanceState")
        return resp["data"]

    @staticmethod
    def _dir_xy_to_rot_quat(dx: float, dy: float) -> Quat:
        """Yaw quaternion (z-up) so vehicle +Y faces ``(dx, dy)``."""
        yaw = math.atan2(dx, dy)
        half = yaw * 0.5
        return (0.0, 0.0, math.sin(half), math.cos(half))

    def get_traffic_light(
        self, instance_name: str, distance_m: float = 12.0
    ) -> Dict[str, Any]:
        """
        Pose for a traffic signal instance (for :meth:`~beamngpy.Vehicle.teleport`).

        Args:
            instance_name: Instance name (e.g. ``trafficLight 1``, ``trafficLight1``).
            distance_m: Metres **before** the signal along its approach direction (0 = at anchor).

        Returns:
            ``name``, ``state``, optional ``action``, ``pos`` / ``rot`` (vehicle pose facing the light),
            ``signal_pos`` / ``signal_dir`` (pole anchor).
        """
        if distance_m < 0:
            raise ValueError("distance_m must be non-negative")
        inst = self.get_instance_state(instance_name)
        sx, sy, sz = _vec3_xyz(inst["pos"])
        dx, dy, dz = _vec3_xyz(inst.get("dir"), (0.0, 1.0, 0.0))
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-6:
            dx, dy, dz = 0.0, 1.0, 0.0
        else:
            dx, dy, dz = dx / length, dy / length, dz / length
        pos: Tuple[float, float, float] = (
            sx - dx * distance_m,
            sy - dy * distance_m,
            sz - dz * distance_m,
        )
        rot = self._dir_xy_to_rot_quat(dx, dy)
        return {
            "name": inst["name"],
            "state": inst.get("state"),
            "action": inst.get("action"),
            "pos": pos,
            "rot": rot,
            "signal_pos": (sx, sy, sz),
            "signal_dir": (dx, dy, dz),
        }

    def set_instance_strict_state(
        self, instance_name: str, state_index: Optional[int] = None
    ) -> Dict[str, Any]:
        """
        Force a signal instance to a controller state index, or reset automatic state.

        Args:
            instance_name: ``name`` field of the signal instance (as in the Traffic Signals editor / level data).
            state_index: 1-based controller state index, or ``None`` to clear manual override and refresh from the sequence.

        Returns:
            ``before`` and ``after`` snapshots from :meth:`get_instance_state` (logical state / action).
        """
        if state_index is not None:
            if not isinstance(state_index, int) or isinstance(state_index, bool):
                raise ValueError("state_index must be int or None")
            if state_index <= 0:
                raise ValueError("state_index must be positive, or None to reset")
        data: StrDict = dict(
            type="SetTrafficSignalStrictState",
            instance_name=instance_name,
            state_index=state_index,
        )
        resp = self._send(data).recv("TrafficSignalStrictState")
        return resp["data"]

    def get_editor_signals(self, instance_name: Optional[str] = None) -> Dict[str, Any]:
        """
        Traffic Signals Editor / ``levels/<map>/signals.json`` layout from GE ``onSerialize()``.

        Level data is loaded by ``core_trafficSignals.loadSignals``; the World Editor writes the
        same fields when saving ``signals.json``.

        Args:
            instance_name: If set, return ``instance``, ``controller``, and ``sequence`` for that
                lamp (same rows as in the editor's instance / controller / sequence panels).
                If omitted, return full ``instances``, ``controllers``, and ``sequences`` tables.

        Returns:
            Dict including ``timer`` (global signal clock, seconds). Per-instance results use
            ``controller["states"]`` for the **Duration** column (seconds; ``-1`` = infinite in editor).
            ``sequence["phases"]`` lists intersection phases and ``controllerIds`` like the editor.
        """
        if instance_name is not None and not isinstance(instance_name, str):
            raise TypeError("instance_name must be str or None")
        data: StrDict = dict(type="GetTrafficSignalEditorData")
        if instance_name:
            data["instance_name"] = instance_name
        resp = self._send(data).recv("TrafficSignalEditorData")
        return resp["data"]

    def get_timing_snapshot(self) -> Dict[str, Any]:
        """
        Legacy debug snapshot with runtime sequence step fields.

        Prefer :meth:`get_editor_signals` for controller **Duration** and sequence **phases**
        (same as Traffic Signals Editor / ``signals.json``).
        """
        resp = self._send(dict(type="GetTrafficSignalTimingSnapshot")).recv(
            "TrafficSignalTimingSnapshot"
        )
        return resp["data"]

    def set_controller_state_duration(
        self,
        controller_name: str,
        state_index: int,
        duration_sec: float,
        *,
        instance_name: Optional[str] = None,
    ) -> Dict[str, Any]:
        """
        Set the **Duration** field on one controller state (Traffic Signals Editor table row).

        Same live object as the editor's controller **States** list: 1-based ``state_index``,
        ``duration_sec`` in seconds (``-1`` = infinite, matching editor save to ``signals.json``).
        Calls ``calcDuration()`` and ``resetTimer()`` like editing timings in GE.

        Does not write ``signals.json``; use the editor **Save** for persistent level data.

        Args:
            controller_name: ``controller["name"]`` from :meth:`get_editor_signals`.
            state_index: 1-based row in ``controller["states"]``.
            duration_sec: New duration (``>= -1``).
            instance_name: If set, included in the returned dict for convenience.

        Returns:
            ``controller`` before/after via ``onSerialize()`` (editor-shaped).
        """
        if not isinstance(state_index, int) or isinstance(state_index, bool) or state_index < 1:
            raise ValueError("state_index must be a positive int (1-based)")
        if duration_sec < -1:
            raise ValueError("duration_sec must be >= -1 (-1 = infinite in editor)")
        data: StrDict = dict(
            type="SetTrafficSignalControllerDuration",
            controller_name=controller_name,
            state_index=state_index,
            duration_sec=float(duration_sec),
        )
        resp = self._send(data).recv("TrafficSignalControllerDuration")
        out = resp["data"]
        if instance_name is not None:
            out = dict(out)
            out["instance_name"] = instance_name
        return out

    def setup_custom_signals(
        self,
        signals: Dict[str, Any],
        *,
        auto_objects: bool = True,
        signal_objects: Optional[Dict[str, Dict[str, Any]]] = None,
    ) -> Dict[str, Any]:
        """
        Place user-defined traffic signals on the currently loaded level.

        Applies ``signals`` through ``core_trafficSignals.loadSignals`` right away
        (no level-file edits, no level reload). Call after a scenario with roads is
        loaded; each instance binds to the nearest drivable navgraph road, and
        instances with no road within reach are reported in ``missing``.

        The custom set replaces the level's live signals until
        :meth:`clear_custom_signals` or the next level reload.

        Args:
            signals: ``signals.json``-shaped dict with ``instances``,
                ``controllers`` and ``sequences`` lists; every entry needs a unique
                numeric ``id``. An instance binds via ``pos`` / ``dir`` (approach
                direction of the controlled traffic) to its ``controllerId`` /
                ``sequenceId``::

                    {
                        "controllers": [{
                            "id": 1, "name": "my_crossing", "type": "lightsBasic",
                            "isSimple": False, "defaultIndex": 3,
                            "states": [
                                {"state": "greenTrafficLight", "duration": 14},
                                {"state": "yellowTrafficLight", "duration": 3.5},
                                {"state": "redTrafficLight", "duration": 2},
                            ],
                        }],
                        "sequences": [{
                            "id": 10, "name": "my_sequence", "startTime": 0,
                            "startDisabled": False, "ignoreTimer": False,
                            "phases": [{"controllerIds": [1]}],
                        }],
                        "instances": [{
                            "id": 101, "name": "my_signal",
                            "pos": [600.0, 122.0, 0.0], "dir": [1.0, 0.0, 0.0],
                            "controllerId": 1, "sequenceId": 10,
                            "startDisabled": False,
                        }],
                    }
            auto_objects: Create a signal-head shape for instances that have none
                (default overhead light shape unless overridden).
            signal_objects: Per instance name, optional ``shape`` (dae path),
                ``position`` ``[x, y, z]`` (default instance ``pos``) and
                ``rotation`` ``[x, y, z, w]`` (default: head faces the oncoming
                ``dir`` of its instance).

        Returns:
            ``instances`` (live rows as in :meth:`list_instances`),
            ``createdObjects`` (count of signal-head shapes created), ``missing``
            (instance names dropped for lack of a nearby road).
        """
        for key in ("controllers", "sequences", "instances"):
            if not isinstance(signals.get(key), list):
                raise ValueError(f"signals[{key!r}] must be a list")
        if not signals["instances"]:
            raise ValueError("signals must contain at least one instance")
        data: StrDict = dict(
            type="SetupCustomTrafficSignals",
            signals=signals,
            autoObjects=auto_objects,
        )
        if signal_objects is not None:
            data["signalObjects"] = signal_objects
        resp = self._send(data).recv("CustomTrafficSignalsSetup")
        return resp["data"]

    def add_custom_signals(
        self,
        name: str,
        signals: List[Dict[str, Any]],
        *,
        cycle: List[Tuple[str, float]] = DEFAULT_SIGNAL_CYCLE,
    ) -> Dict[str, Any]:
        """
        Compact form of :meth:`setup_custom_signals`: place signals at your own
        positions without hand-writing the ``signals.json`` schema.

        Every signal entry needs ``pos`` and ``dir`` (travel direction of the
        controlled traffic) and optionally ``name``, ``phase`` (int, default 0),
        ``shape`` (signal-head ``.dae``), ``object_pos`` and ``rotation``
        ``[x, y, z, w]`` head-placement overrides. Each distinct ``phase`` value
        becomes one controller running the same ``cycle``; all controllers live
        in a single sequence, so signals on different phases conflict with each
        other (e.g. the two arms of a T junction). Ids and element names are
        generated from the ``name`` prefix.

        Args:
            name: Prefix for generated controller/sequence/instance names.
            signals: One dict per signal head (see above).
            cycle: ``(state, duration_s)`` steps every controller runs; last
                state is the initial/red-equivalent default.

        Returns:
            Same dict as :meth:`setup_custom_signals` (``instances``,
            ``createdObjects``, ``missing``).
        """
        if not signals:
            raise ValueError("signals must contain at least one entry")
        if not cycle:
            raise ValueError("cycle must not be empty")

        controllers: Dict[int, Dict[str, Any]] = {}
        instances: List[Dict[str, Any]] = []
        signal_objects: Dict[str, Dict[str, Any]] = {}
        for i, entry in enumerate(signals, start=1):
            for required in ("pos", "dir"):
                if required not in entry:
                    raise ValueError(f"signals[{i - 1}] missing {required!r}")
            phase = int(entry.get("phase", 0))
            if phase not in controllers:
                controllers[phase] = {
                    "id": len(controllers) + 1,
                    "name": f"{name}_phase{phase}",
                    "type": "lightsBasic",
                    "isSimple": False,
                    "defaultIndex": len(cycle),
                    "states": [
                        {"state": state, "duration": float(duration)}
                        for state, duration in cycle
                    ],
                }
            inst_name = entry.get("name", f"{name}_{i}")
            instances.append(
                {
                    "id": 100 + i,
                    "name": inst_name,
                    "pos": [float(c) for c in entry["pos"]],
                    "dir": [float(c) for c in entry["dir"]],
                    "controllerId": controllers[phase]["id"],
                    "sequenceId": 10,
                    "startDisabled": False,
                }
            )
            opts: Dict[str, Any] = {}
            if entry.get("shape") is not None:
                opts["shape"] = entry["shape"]
            if entry.get("object_pos") is not None:
                opts["position"] = [float(c) for c in entry["object_pos"]]
            if entry.get("rotation") is not None:
                opts["rotation"] = [float(c) for c in entry["rotation"]]
            if opts:
                signal_objects[inst_name] = opts

        signals_data = {
            "controllers": list(controllers.values()),
            "sequences": [
                {
                    "id": 10,
                    "name": f"{name}_seq",
                    "startTime": 0,
                    "startDisabled": False,
                    "ignoreTimer": False,
                    "phases": [{"controllerIds": [c["id"]]} for c in controllers.values()],
                }
            ],
            "instances": instances,
        }
        return self.setup_custom_signals(
            signals_data, signal_objects=signal_objects or None
        )

    def clear_custom_signals(self) -> None:
        """
        Remove custom signals placed by :meth:`setup_custom_signals` (and their
        auto-created signal heads); the level's own signals.json takes effect again.
        """
        self._send(dict(type="ClearCustomTrafficSignals")).ack(
            "CustomTrafficSignalsCleared"
        )

    def create(
        self,
        lights: List[Dict[str, Any]],
        sequences: Optional[List[Dict[str, Any]]] = None,
        id_base: int = 900,
    ) -> None:
        """
        Create custom signal instances, controllers and sequences in the loaded level.

        Objects merge into the level signals (``core_trafficSignals.setupSignals(data,
        merge=true, autoRun=true)``) and activate immediately — the same data a level
        ``signals.json`` holds, applied at runtime. For a light to show and be obeyed
        it needs a lamp mesh with the matching ``signalInstance`` field (see
        :func:`beamngpy.tools.procedural_roads.lamp_item`) and its position to sit on a
        navgraph road.

        Args:
            lights: One dict per signal: ``name``, ``pos`` (x, y, z on the road),
                ``direction`` (travel direction dx, dy of the controlled approach),
                plus either ``type`` (a controller definition from
                :mod:`beamngpy.tools.procedural_roads`, default ``lightsBasic``) with
                optional ``durations`` (state name -> seconds), or an explicit
                ``states`` list of ``{"state", "duration"}`` dicts for a custom cycle.
            sequences: Optional junction coordination:
                ``{"name", "phases": [[light, ...], ...]}``; every phase lists the
                lights that run green while all others hold their red state.
            id_base: First id for controllers/instances (sequences start at
                ``id_base + 1000``); choose a range free of the level signal ids.

        Raises:
            ValueError: If a controller type, state name or sequence reference
                is unknown, or if the simulator did not register any of the
                requested lights (an off-navgraph position marks instances
                invalid and drops them from ``list_instances()``).
            BNGError: If the simulator fails to execute the creation.
        """
        from beamngpy.tools.procedural_roads import build_signals_lua

        self._beamng.control.queue_lua_command(
            build_signals_lua(lights, sequences or (), id_base), response=True
        )
        wanted = {light["name"] for light in lights}
        missing = sorted(wanted - {inst["name"] for inst in self.list_instances()})
        if missing:
            raise ValueError(
                "Signals were created but the simulator did not register them (marked "
                "invalid, most likely because their pos is not on a navgraph road): "
                + ", ".join(missing)
            )

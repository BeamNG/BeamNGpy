from __future__ import annotations

import json
from dataclasses import fields, replace
from pathlib import Path
from typing import Any, get_args

from beamngpy.ai._loaders import _check_level_match
from beamngpy.ai.models import AIPath, AIState, DrivePath, RecordMode, RoamMode, ScriptRecording, SpeedMode, WaypointRoute
from beamngpy.logging import BNGError, BNGValueError, create_warning
from beamngpy.types import Float3, StrDict

from .base import VehicleApi

_RESET_MODE_MAP = {"always": "alwaysReset", "start_only": "startReset", "never": "noReset"}


class AIApi(VehicleApi):
    """
    An API class gathering vehicle AI planner and trajectory replay functionality.

    Args:
        vehicle: An instance of a vehicle object.
    """

    def __init__(self, vehicle):
        super().__init__(vehicle)
        self._rec_mode: str = "time"

    @staticmethod
    def _planner_opts(
        *, aggression: float | None = None, avoid_cars: bool | str | None = None,
        drive_in_lane: bool | None = None, speed: float | None = None, speed_mode: str | None = None,
        route_keys: bool = False,
    ) -> StrDict:
        if speed_mode is not None and speed_mode not in get_args(SpeedMode):
            raise BNGValueError(f"Invalid speed_mode '{speed_mode}'; expected one of {get_args(SpeedMode)}.")
        out: StrDict = {}
        if aggression is not None:
            out["aggression"] = float(aggression)
        if avoid_cars is not None:
            out["avoidCars"] = avoid_cars if isinstance(avoid_cars, str) else ("on" if avoid_cars else "off")
        if drive_in_lane is not None:
            out["driveInLane"] = "on" if drive_in_lane else "off"
        if speed is not None:
            out["routeSpeed" if route_keys else "speed"] = float(speed)
        if speed_mode is not None:
            out["routeSpeedMode" if route_keys else "speedMode"] = speed_mode
        return out

    def configure(
        self, *, aggression: float | None = None, avoid_cars: bool | str | None = None,
        drive_in_lane: bool | None = None, speed: float | None = None, speed_mode: str | None = None,
    ) -> None:
        """
        Updates persistent planner settings on ``ai.lua`` without changing the active
        driving mode. Omitted settings keep their current values across subsequent
        planner commands.

        Args:
            aggression: Planner aggression factor (typically ``0.3`` for everyday driving
                to ``1.0`` for driving at the traction limit).
            avoid_cars: Whether to avoid other vehicles (``True``/``False`` or ``"on"``/``"off"``).
            drive_in_lane: Whether to stay in legal lanes on two-way roads.
            speed: Target or limit speed in m/s, interpreted according to ``speed_mode``.
            speed_mode: One of ``"limit"``, ``"set"``, ``"legal"``, or ``"off"``.
        """
        data = self._planner_opts(
            aggression=aggression, avoid_cars=avoid_cars, drive_in_lane=drive_in_lane,
            speed=speed, speed_mode=speed_mode,
        )
        data["type"] = "ConfigureAi"
        self._send(data).ack("AiConfigured")

    def roam(self, mode: RoamMode = "traffic", *, cut_off_drivability: float = 0.0, **overrides: Any) -> None:
        """
        Starts autonomous map driving in ``"traffic"``, ``"span"``, or ``"random"`` mode.

        Args:
            mode: Autonomous driving mode:
                * ``"traffic"``: Act like a traffic vehicle (enforces legal speed and lane keeping).
                * ``"span"``: Drive along the entire road network of the map.
                * ``"random"``: Drive between random points on the map.
                Defaults to ``"traffic"``.
            cut_off_drivability: Minimum road drivability threshold in ``[0, 1]`` for routing. Defaults to ``0.0``.
            **overrides: Optional planner overrides (``aggression``, ``avoid_cars``, ``drive_in_lane``,
                ``speed``, ``speed_mode``) applied together with the roam mode.
        """
        valid_roam = get_args(RoamMode)
        if mode not in valid_roam:
            raise BNGValueError(
                f"Invalid roam mode '{mode}'; expected one of {valid_roam} "
                "(use `chase`/`flee`/`follow` for target vehicles, `drive` for paths, or `stop` to halt)."
            )
        data = self._planner_opts(**overrides)
        data.update(type="RoamAi", mode=mode, cutOffDrivability=float(cut_off_drivability))
        self._send(data).ack("AiRoamSet")

    def _set_target_mode(self, mode: str, target: Any, overrides: dict[str, Any]) -> None:
        if not self._vehicle.bng:
            raise BNGError("Not connected to the vehicle!")
        data = self._planner_opts(**overrides)
        target_name = target.vid if hasattr(target, "vid") else str(target)
        resolved = self._vehicle.bng._send({"type": "ResolveAiTarget", "targetName": target_name}).recv("AiTargetResolved")
        data.update(type="SetAiTargetMode", mode=mode, targetId=int(resolved["targetId"]), targetName=target_name)
        self._send(data).ack("AiTargetModeSet")

    def chase(self, target: Any, **overrides: Any) -> None:
        """
        Pursues ``target`` aggressively (contact allowed).

        Args:
            target: Target :class:`.Vehicle` instance or vehicle ID string in the scene.
            **overrides: Optional planner overrides (``aggression``, ``avoid_cars``,
                ``drive_in_lane``, ``speed``, ``speed_mode``).
        """
        self._set_target_mode("chase", target, overrides)

    def flee(self, target: Any, **overrides: Any) -> None:
        """
        Evades ``target`` along the road network.

        Args:
            target: Target :class:`.Vehicle` instance or vehicle ID string in the scene.
            **overrides: Optional planner overrides (``aggression``, ``avoid_cars``,
                ``drive_in_lane``, ``speed``, ``speed_mode``).
        """
        self._set_target_mode("flee", target, overrides)

    def follow(self, target: Any, **overrides: Any) -> None:
        """
        Follows ``target`` along the road network without ramming.

        Args:
            target: Target :class:`.Vehicle` instance or vehicle ID string in the scene.
            **overrides: Optional planner overrides (``aggression``, ``avoid_cars``,
                ``drive_in_lane``, ``speed``, ``speed_mode``).
        """
        self._set_target_mode("follow", target, overrides)

    def drive(self, path: AIPath | str | Path, *, ignore_map_mismatch: bool = False, **overrides: Any) -> None:
        """
        Executes a :class:`.WaypointRoute`, :class:`.DrivePath`, :class:`.ScriptRecording`,
        or loads and drives a single-path World Editor file directly.

        Args:
            path: An :class:`.AIPath` instance or a local/VFS path to a single-path World Editor file.
            ignore_map_mismatch: If True, skips validating ``path.map_name`` against the currently
                loaded level. Defaults to False.
            **overrides: Optional field overrides applied to a copy of ``path`` before execution
                (e.g. ``laps``, ``delay``, ``aggression``, ``speed``, ``speed_mode`` for planner paths;
                ``start_delay``, ``runs``, ``reset_mode``, ``cling`` for :class:`.ScriptRecording`).
        """
        bng = self._vehicle.bng
        if isinstance(path, (str, Path)):
            path = AIPath.load(path, bng)
        if not isinstance(path, AIPath):
            raise BNGValueError(
                f"Expected AIPath or file path, got {type(path).__name__}. "
                "Use WaypointRoute, DrivePath, ScriptRecording, or AIPath.load(...)."
            )

        if path.map_name and not ignore_map_mismatch and bng is not None:
            _check_level_match(bng, path.map_name, f"Path '{path.name or 'unnamed'}'", use_scenario_cache=True)

        if overrides:
            valid_fields = {f.name for f in fields(path) if not f.name.startswith("_")} - {
                "nodes", "waypoints", "samples", "name", "map_name", "vehicle_model",
            }
            for k in overrides:
                if k not in valid_fields:
                    if isinstance(path, ScriptRecording):
                        raise BNGValueError(
                            f"Override '{k}' is not supported by ScriptRecording "
                            "(time/trajectory replay uses `scriptai`, which does not run obstacle avoidance or planner speed rules; "
                            f"valid overrides: {sorted(valid_fields)})."
                        )
                    raise BNGValueError(f"Override '{k}' is not supported by {type(path).__name__}; valid overrides: {sorted(valid_fields)}.")
            path = replace(path, **overrides)  # type: ignore[arg-type]

        if isinstance(path, (WaypointRoute, DrivePath)):
            eff_speed_mode = path.speed_mode
            extra: StrDict = {}
            if isinstance(path, WaypointRoute):
                if not path.waypoints:
                    raise BNGValueError("WaypointRoute.waypoints must be non-empty.")
                extra["path" if path.exact_path else "wpTargetList"] = list(path.waypoints)
                if path.waypoint_speeds:
                    extra["wpSpeeds"] = dict(path.waypoint_speeds)
            else:
                script_nodes, has_vl = path._to_lua_script()
                if len(script_nodes) < 2:
                    raise BNGValueError("DrivePath requires at least 2 nodes.")
                if path.avoid_cars is True and any("v" in n for n in script_nodes):
                    create_warning(
                        "Per-node `target_speed` (`v`) forces node speeds in `ai.lua` and bypasses `avoid_cars` slowdown; "
                        "use `speed_limit` (`vl`) to keep obstacle avoidance active."
                    )
                eff_speed_mode = eff_speed_mode or ("legal" if has_vl else None)
                extra.update(script=script_nodes, cling=bool(path.cling))
            data = self._planner_opts(
                aggression=path.aggression, avoid_cars=path.avoid_cars, drive_in_lane=path.drive_in_lane,
                speed=path.speed, speed_mode=eff_speed_mode, route_keys=True,
            )
            data.update(type="DriveUsingPath", noOfLaps=max(int(path.laps), 1), **extra)
            if path.delay > 0.0:
                data["delay"] = float(path.delay)
            self._send(data).ack("DriveUsingPath")
            return

        if isinstance(path, ScriptRecording):
            if len(path.nodes) < 2:
                raise BNGValueError("ScriptRecording requires at least 2 nodes.")
            if path.reset_mode not in _RESET_MODE_MAP:
                raise BNGValueError(f"Invalid reset_mode '{path.reset_mode}'; expected 'always', 'start_only', or 'never'.")
            data = {
                "type": "ReplayScript", "script": path.nodes, "cling": bool(path.cling),
                "startDelay": float(path.start_delay), "timeOffset": float(path.time_offset),
                "runs": int(path.runs), "loopType": _RESET_MODE_MAP[path.reset_mode],
            }
            if path.samples:
                data["samples"] = path.samples
            if path.external_force is not None:
                data["externalForce"] = bool(path.external_force)
            self._send(data).ack("ScriptReplayStarted")

    def stop(self, *, brake: bool = True) -> None:
        """
        Stops active planner or script AI on the vehicle.

        Args:
            brake: If True (default), brakes the vehicle to a halt before disabling AI.
                If False, disables AI immediately without braking.
        """
        self._send({"type": "StopAi", "brake": bool(brake)}).ack("AiStopped")

    def get_state(self) -> AIState:
        """
        Queries the vehicle's live AI controller state from Lua.

        Returns:
            An :class:`.AIState` snapshot containing the active mode, driving status,
            planner parameters, target vehicle name, and ScriptAI playback state.
        """
        raw = self._send({"type": "GetAiState"}).recv("AiState")["data"]
        return AIState(
            mode=raw.get("mode", "disabled"), is_driving=bool(raw.get("isDriving", False)),
            speed=raw.get("speed"), speed_mode=raw.get("speedMode"), aggression=raw.get("aggression"),
            drive_in_lane=bool(raw.get("driveInLane", False)), avoid_cars=raw.get("avoidCars"),
            target_name=raw.get("targetName"), script_state=raw.get("scriptState"),
        )

    def start_recording(self, mode: RecordMode | bool = "time", *, record_speed: bool | None = None) -> None:
        """
        Starts recording the vehicle's driven path in ScriptAI format.

        Args:
            mode: Recording mode:
                * ``"time"``: Records timestamped nodes (``t`` in seconds).
                * ``"speed"``: Records velocity-based nodes (``v`` in m/s).
                * ``"trajectory"``: Records timestamped nodes plus 20 Hz physics/input samples.
                Passing a ``bool`` is deprecated and maps to ``record_speed``. Defaults to ``"time"``.
            record_speed: Deprecated boolean alias for ``mode="speed"`` (True) or ``mode="time"`` (False).
        """
        if isinstance(mode, bool):
            create_warning("start_recording(record_speed) is deprecated, use start_recording(mode='speed' | 'time').", FutureWarning)
            mode = "speed" if mode else "time"
        elif record_speed is not None:
            create_warning("start_recording(record_speed=...) is deprecated, use start_recording(mode='speed' | 'time').", FutureWarning)
            mode = "speed" if record_speed else "time"
        valid_rec = get_args(RecordMode)
        if mode not in valid_rec:
            raise BNGValueError(f"Invalid recording mode '{mode}'; expected one of {valid_rec}.")
        self._rec_mode = mode
        self._send({"type": "StartAiRecording", "mode": mode}).ack("AiRecordingStarted")

    def stop_recording(self, filename: str | Path | None = None) -> DrivePath | ScriptRecording:
        """
        Stops AI recording, optionally writes the recording to ``filename`` (either a local host
        filesystem path or a BeamNG userfolder VFS path), and returns the recorded path in memory.

        Args:
            filename: Optional output filename or path. Passing a ``.track.json`` host path saves
                the recording in Script AI Manager format; relative filenames without an existing
                host parent directory are saved inside the BeamNG userfolder VFS.

        Returns:
            A :class:`.DrivePath` when recorded in ``"speed"`` mode, otherwise a :class:`.ScriptRecording`.
        """
        req: StrDict = {"type": "StopAiRecording"}
        host_target: Path | None = None
        if filename is not None:
            p = Path(filename)
            if p.is_absolute() or (len(p.parts) > 1 and not str(filename).startswith("/") and p.parent.exists()):
                host_target = p
            else:
                req["filename"] = str(filename)
        rec = self._send(req).recv("AiRecordingStopped")["data"]
        nodes = rec.get("path") or []
        samples = rec.get("samples") or None
        if host_target is not None:
            payload = {"version": 3, "recording": rec} if str(host_target).endswith(".track.json") else rec
            host_target.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        if self._rec_mode == "speed" or (nodes and "v" in nodes[0]):
            return DrivePath(nodes=nodes, cling=False)
        return ScriptRecording(nodes=nodes, samples=samples)

    # --- Legacy methods (deprecated, will be removed in a future release) ---

    def set_mode(self, mode: str) -> None:
        """
        Deprecated in favor of :meth:`roam`, :meth:`chase`, :meth:`flee`, :meth:`follow`, and :meth:`stop`.

        Sets the desired mode of the simulator's built-in AI for this vehicle.
        Possible values are:

         * ``disabled``: Turn the AI off (default state)
         * ``random``: Drive from random points to random points on the map
         * ``traffic``: Act like a traffic vehicle
         * ``span``: Drive along the entire road network of the map
         * ``manual``: Drive to a specific waypoint, target set separately
         * ``chase``: Chase a target vehicle, target set separately
         * ``flee``: Flee from a vehicle, target set separately
         * ``stopping``: Make the vehicle come to a halt (AI disables itself once the vehicle stopped.)

        Note:
            Some AI methods automatically set appropriate modes, meaning a call
            to this method might be optional.

        Args:
            mode: The AI mode to set.
        """
        create_warning("AIApi.set_mode() is deprecated, use roam(), chase(), flee(), follow(), or stop().", FutureWarning)
        wire_mode = "stop" if mode == "stopping" else mode
        self._send({"type": "SetAiMode", "mode": wire_mode}).ack("AiModeSet")

    def set_speed(self, speed: float, mode: str = "limit") -> None:
        """
        Deprecated in favor of :meth:`configure` (``configure(speed=..., speed_mode=...)``).

        Sets the target speed for the AI in m/s. Speed can be maintained in two
        modes:

         * ``limit``: Drive speeds between 0 and the limit, as the AI
                        sees fit.
         * ``set``: Try to maintain the given speed at all times.

        Args:
            speed: The target speed in m/s.
            mode: The speed mode.
        """
        create_warning("AIApi.set_speed() is deprecated, use configure(speed=..., speed_mode=...).", FutureWarning)
        self._send({"type": "SetAiSpeed", "speed": speed, "mode": mode}).ack("AiSpeedSet")

    def set_target(self, target: str, mode: str = "chase") -> None:
        """
        Deprecated in favor of :meth:`chase`, :meth:`flee`, and :meth:`follow`.

        Sets the target to chase or flee. The target should be the ID of
        another vehicle in the simulation. The AI is automatically set to the
        given mode.

        Args:
            target: ID of the target vehicle as a string.
            mode: How the target should be treated. ``chase`` to chase the
                       target, ``flee`` to flee from it.
        """
        create_warning("AIApi.set_target() is deprecated, use chase(target), flee(target), or follow(target).", FutureWarning)
        self._send({"type": "SetAiMode", "mode": mode}).ack("AiModeSet")
        self._send({"type": "SetAiTarget", "target": target}).ack("AiTargetSet")

    def set_waypoint(self, waypoint: str) -> None:
        """
        Deprecated in favor of :meth:`drive` with a :class:`.WaypointRoute`.

        Sets the waypoint the AI should drive to in manual mode. The AI gets
        automatically set to manual mode when this method is called.

        Args:
            waypoint: ID of the target waypoint as a string.
        """
        create_warning("AIApi.set_waypoint() is deprecated, use drive(WaypointRoute([waypoint])).", FutureWarning)
        self._send({"type": "SetAiMode", "mode": "manual"}).ack("AiModeSet")
        self._send({"type": "SetAiWaypoint", "target": waypoint}).ack("AiWaypointSet")

    def set_avoid_cars(self, avoid_cars: bool) -> None:
        """
        Deprecated in favor of :meth:`configure` (``configure(avoid_cars=...)``).

        Sets whether the AI should avoid crashing into other vehicles.

        Args:
            avoid_cars: Whether the AI should avoid other vehicles.
        """
        create_warning("AIApi.set_avoid_cars() is deprecated, use configure(avoid_cars=...).", FutureWarning)
        self._send({"type": "SetAiAvoidCars", "avoidCars": avoid_cars}).ack("AiAvoidCarsSet")

    def drive_using_waypoints(
        self, wp_target_list: list[str], wp_speeds: dict[str, float] | None = None, no_of_laps: int | None = 1,
        route_speed: float | None = None, route_speed_mode: str | None = None, drive_in_lane: bool | None = False,
        aggression: float | None = 0.3, avoid_cars: bool | None = False,
    ) -> None:
        """
        Deprecated in favor of :meth:`drive` with a :class:`.WaypointRoute`.

        Sets a list of the waypoints the AI should drive to.

        Args:
            wp_target_list: A sequence of waypoint names to be used as succesive targets ex. wp_target_list = ['wp1', 'wp2']. Between any two consequitive waypoints a shortest path route will be followed.
            wp_speeds: Type: (key/value pairs, key: "node_name", value: speed, number in m/s)
                        Define target speeds for individual waypoints. The ai will try to meet this speed when at the given waypoint.
            no_of_laps: The number of laps if the path is a loop. If not specified, the ai will just follow the succesion of waypoints once.
            route_speed: A speed in m/s. To be used in tandem with ``route_speed_mode``.
            route_speed_mode: One of the following options.
                * ``limit``: the ai will not go above the ``route_speed``.
                * ``set``: the ai will try to always go at the speed defined by ``routeSpeed``.
            drive_in_lane: When True, the ai will keep on the correct side of the road on two way roads. This also affects path finding
                           in that when this option is active ai paths will traverse roads in the legal direction if possible.
            aggression: Value: 0.3-1. The aggression value with which the ai will drive the route.
                        At 1 the ai will drive at the limit of traction. A value of 0.3 would be considered normal every day driving, going shopping etc.
            avoid_cars: When True, the ai will be aware of (avoid crashing into) other vehicles on the map.
        """
        create_warning("AIApi.drive_using_waypoints() is deprecated, use drive(WaypointRoute(...)).", FutureWarning)
        if not wp_target_list:
            raise BNGValueError("wp_target_list must be non-empty.")
        opt = {
            "wpSpeeds": wp_speeds, "noOfLaps": no_of_laps, "routeSpeed": route_speed,
            "routeSpeedMode": route_speed_mode, "aggression": aggression,
        }
        data: StrDict = {
            "type": "DriveUsingPath", "wpTargetList": wp_target_list,
            "driveInLane": drive_in_lane, "avoidCars": avoid_cars,
            **{k: v for k, v in opt.items() if v is not None},
        }
        self._send(data).ack("DriveUsingPath")

    def drive_in_lane(self, lane: bool) -> None:
        """
        Deprecated in favor of :meth:`configure` (``configure(drive_in_lane=...)``).

        Sets the drive in lane flag of the AI. If True, the AI only drives
        within the lane it can legally drive in.

        Args:
            lane: Lane flag to set.
        """
        create_warning("AIApi.drive_in_lane() is deprecated, use configure(drive_in_lane=...).", FutureWarning)
        self._send({"type": "SetDriveInLane", "lane": "on" if lane else "off"}).ack("AiDriveInLaneSet")

    def set_line(self, line: list[dict[str, Float3 | float]], cling: bool = True) -> None:
        """
        Deprecated in favor of :meth:`drive` with a :class:`.DrivePath`.

        Makes the AI follow a given polyline. The line is specified as a list
        of dictionaries where each dictionary has a ``pos`` entry specifying the
        supposed position as an ``(x, y, z)`` triplet and a ``speed`` entry
        specifying the speed in m/s.

        Args:
            line: Polyline as list of dicts as described above.
            cling: Whether or not to align the ``z`` coordinate of the polyline to the ground.
        """
        create_warning("AIApi.set_line() is deprecated, use drive(DrivePath(...)).", FutureWarning)
        self._send({"type": "SetAiLine", "line": line, "cling": cling}).ack("AiLineSet")

    def set_script(self, script: list[dict[str, float]], cling: bool = True) -> None:
        """
        Deprecated in favor of :meth:`drive` with a :class:`.ScriptRecording`.

        Makes the vehicle follow a given "script" -- a script being a list of
        timestamped positions defining where a vehicle should be at what time.
        This can be used to make the vehicle drive a long a polyline with speed
        implicitly expressed in the time between points.

        Args:
            script: A list of nodes in the script. Each node is expected to be a
                    dict-like that has ``x``, ``y``, and ``z`` entries for the supposed
                    position of the vehicle, and a ``t`` entry for the time of the
                    node along the path. Time values are in seconds relative to the
                    time when script playback is started.
            cling: A flag that makes the simulator cling z-coordinates to the ground.
                   Since computing z-coordinates in advance without knowing the level
                   geometry can be cumbersome, this flag is used to automatically set
                   z-coordinates in the script to the ground height. Defaults to True.

        Notes:
            The AI follows the given script the best it can. It cannot drive
            along scripts that would be physically impossible, e.g. specifying
            a script with points A & B one kilometer apart and giving it a
            a second between those points will make the AI drive from A to B as
            fast as it can, but unlikely to reach it in the given time.
            Furthermore, if the AI falls behind schedule, it will start
            skipping points in the script in an effort to make up for
            lost time.

        Raises:
            BNGValueError: If the script has fewer than three nodes, the
                           minimum length of a script.
        """
        create_warning("AIApi.set_script() is deprecated, use drive(ScriptRecording(...)).", FutureWarning)
        if len(script) < 3:
            raise BNGValueError("Ai script must have at least 3 nodes.")
        self._send({"type": "SetAiScript", "script": script, "cling": cling}).ack("AiScriptSet")

    def import_script_ai_file(self, file_path: str | Path) -> list[dict[str, Any]]:
        """
        Deprecated in favor of :meth:`.AIPath.load`.

        Import a script AI file from BeamNG and return it in BeamNGpy script format.

        Automatically looks in the BeamNG user folder if only a filename is provided.

        Args:
            file_path: Path to the JSON file to import. If just a filename is provided,
                    it will automatically look in the BeamNG user folder first.

        Returns:
            Script data in the format of the file, either time-based
            ``[{"x": ..., "y": ..., "z": ..., "t": ...}, ...]`` or velocity-based
            ``[{"x": ..., "y": ..., "z": ..., "v": ...}, ...]``. The first node
            also keeps its ``dir`` and ``up`` orientation if the file has them.
            Both formats can be played with ``set_script`` / ``execute_script``.
        """
        create_warning("AIApi.import_script_ai_file() is deprecated, use AIPath.load(file_path, bng).", FutureWarning)
        loaded = AIPath.load(file_path, getattr(self._vehicle, "bng", None))
        if not isinstance(loaded, (ScriptRecording, DrivePath)):
            raise ValueError("Invalid ScriptAI JSON format: missing 'path' array")
        return [dict(n) for n in loaded.nodes]

    def set_aggression(self, aggr: float) -> None:
        """
        Deprecated in favor of :meth:`configure` (``configure(aggression=...)``).

        Sets the aggression value with which the AI drives.

        Args:
            aggr: Aggression value (typically between ``0.3`` and ``1.0``).
        """
        create_warning("AIApi.set_aggression() is deprecated, use configure(aggression=...).", FutureWarning)
        self._send({"type": "SetAiAggression", "aggression": aggr}).ack("AiAggressionSet")

    def get_initial_spawn_position_orientation(self, script):
        """
        Deprecated in favor of :attr:`.AIPath.spawn_pose`.

        Computes the initial vehicle spawn position and orientation for a ScriptAI script.

        Args:
            script: List of script nodes with ``x``, ``y``, ``z`` (and optional ``dir``/``up``).

        Returns:
            Dictionary containing the computed initial spawn position and orientation.
        """
        create_warning("AIApi.get_initial_spawn_position_orientation() is deprecated, use path.spawn_pose.", FutureWarning)
        return self._send({"type": "GetInitialSpawnPositionOrientation", "script": script}).recv(
            "GetInitialSpawnPositionOrientation"
        )["data"]

    def execute_script(self, script, cling: bool = True, start_delay: float = 0.0, no_reset: bool = False) -> None:
        """
        Deprecated in favor of :meth:`drive` with a :class:`.ScriptRecording` or :class:`.DrivePath`.

        Executes a raw ScriptAI node list on the vehicle.

        Args:
            script: List of time-based or velocity-based ScriptAI node dictionaries.
            cling: Whether to align node ``z`` coordinates to the ground. Defaults to True.
            start_delay: Delay in seconds before starting script playback. Defaults to ``0.0``.
            no_reset: If True, does not reset the vehicle before playback. Defaults to False.
        """
        create_warning("AIApi.execute_script() is deprecated, use drive(path).", FutureWarning)
        data = {"type": "ExecuteScript", "script": script, "cling": cling, "startDelay": start_delay, "noReset": no_reset}
        self._send(data).ack("CompletedExecuteScript")

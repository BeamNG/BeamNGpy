from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Literal, Sequence

from beamngpy.logging import BNGValueError
from beamngpy.misc.quat import dir_up_to_quat
from beamngpy.types import Float3, Quat

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy

SpeedMode = Literal["limit", "set", "legal", "off"]
RoamMode = Literal["traffic", "span", "random"]
RecordMode = Literal["time", "speed", "trajectory"]
ResetMode = Literal["always", "start_only", "never"]


def _as_xyz(v: Any) -> Float3:
    return (float(v["x"]), float(v["y"]), float(v["z"])) if isinstance(v, dict) else (float(v[0]), float(v[1]), float(v[2]))


def _pose_from_nodes(nodes: Sequence[Any], z_offset: float = 0.0) -> tuple[Float3, Quat] | None:
    if not nodes:
        return None
    first = nodes[0]
    p0 = first.pos if isinstance(first, DrivePathNode) else _as_xyz(first)
    pos = (p0[0], p0[1], p0[2] + z_offset)
    if isinstance(first, dict) and first.get("dir"):
        up = _as_xyz(first["up"]) if first.get("up") else (0.0, 0.0, 1.0)
        return (pos, dir_up_to_quat(_as_xyz(first["dir"]), up))
    for item in nodes[1:]:
        pk = item.pos if isinstance(item, DrivePathNode) else _as_xyz(item)
        dx, dy, dz = pk[0] - p0[0], pk[1] - p0[1], pk[2] - p0[2]
        if dx * dx + dy * dy > 0.01:
            return (pos, dir_up_to_quat((dx, dy, dz)))
    return (pos, (0.0, 0.0, 0.0, 1.0))


@dataclass
class DrivePathNode:
    """
    Single control node along a world-space :class:`DrivePath`.

    Args:
        pos: World-space ``(x, y, z)`` position in meters.
        width: Optional road/corridor width at this node in meters. Overrides :attr:`DrivePath.width`.
        target_speed: Optional forced target speed at this node in m/s (maps to ``v`` in Lua).
        speed_limit: Optional legal speed limit at this node in m/s (maps to ``vl`` in Lua).
    """

    pos: Float3
    width: float | None = None
    target_speed: float | None = None
    speed_limit: float | None = None


@dataclass
class AIPath:
    """
    Base class for vehicle AI routes, world-space drive paths, and script/trajectory recordings.

    Args:
        name: Human-readable path or spline name. Defaults to ``""``.
        map_name: Name of the BeamNG level this path was authored on, if known. Defaults to ``None``.
    """

    name: str = field(default="", kw_only=True)
    map_name: str | None = field(default=None, kw_only=True)
    _spawn_pose: tuple[Float3, Quat] | None = field(default=None, kw_only=True, repr=False)

    @property
    def spawn_pose(self) -> tuple[Float3, Quat]:
        """
        Initial vehicle spawn pose ``(pos, rot_quat)`` aligned with the start of this path.

        Returns:
            A ``(pos, rot_quat)`` tuple suitable for ``scenario.add_vehicle(vehicle, *path.spawn_pose)``.
        """
        pose = self._spawn_pose or _pose_from_nodes(getattr(self, "nodes", ()))
        if pose is not None:
            return pose
        if hasattr(self, "waypoints"):
            map_hint = f"map '{self.map_name}'" if self.map_name else "its level"
            raise BNGValueError(
                f"NavGraph spline '{self.name or self.waypoints[:1]}' stores waypoint names without XYZ coordinates; "
                f"load {map_hint} in BeamNG before reading `.spawn_pose`."
            )
        raise BNGValueError(f"{type(self).__name__} contains no nodes to derive `.spawn_pose`.")

    @classmethod
    def load(cls, filepath: str | Path, bng: BeamNGpy | None = None, *, name: str | None = None) -> AIPath:
        """
        Loads a single AI path from a BeamNG World Editor file (Drive Path Editor,
        ScriptAI Editor, Script AI Manager ``.track.json``, Race Editor ``.race.json``,
        or single-script Traffic Manager file).

        Args:
            filepath: Local host filesystem path or BeamNG userfolder VFS path.
            bng: Connected :class:`.BeamNGpy` instance, required for VFS paths and formats
                evaluated in Game Engine Lua (Drive Path splines, ScriptAI ``lpack`` sessions,
                and ``.race.json`` files). Defaults to ``None``.
            name: Optional path/spline name to select when the file contains multiple paths.

        Returns:
            The loaded :class:`WaypointRoute`, :class:`DrivePath`, or :class:`ScriptRecording`.
        """
        paths = cls.load_all(filepath, bng)
        if not paths:
            raise BNGValueError(f"'{filepath}' contains no enabled AI paths.")
        if name is not None:
            if name not in paths:
                raise BNGValueError(f"Path '{name}' not found in '{filepath}'. Available paths: {list(paths.keys())}.")
            return paths[name]
        if len(paths) > 1:
            raise BNGValueError(
                f"'{filepath}' contains multiple paths: {list(paths.keys())}. "
                "Pass `name='...'` to `AIPath.load(...)`, use `AIPath.load_all(...)`, or use `AISetup.load(...)` for multi-vehicle execution."
            )
        return next(iter(paths.values()))

    @classmethod
    def load_all(cls, filepath: str | Path, bng: BeamNGpy | None = None) -> dict[str, AIPath]:
        """
        Loads all enabled AI paths from a single- or multi-path World Editor file.

        Args:
            filepath: Local host filesystem path or BeamNG userfolder VFS path.
            bng: Connected :class:`.BeamNGpy` instance, required for VFS paths and
                GE-evaluated formats. Defaults to ``None``.

        Returns:
            Mapping from path/spline/trajectory name to the corresponding :class:`AIPath`.
        """
        from ._loaders import _parse_all_ai_paths, _read_ai_data

        path = Path(filepath)
        return _parse_all_ai_paths(_read_ai_data(path, bng), path, bng)


@dataclass
class _PlannerPath(AIPath):
    laps: int = field(default=1, kw_only=True)
    delay: float = field(default=0.0, kw_only=True)
    aggression: float | None = field(default=None, kw_only=True)
    avoid_cars: bool | str | None = field(default=None, kw_only=True)
    drive_in_lane: bool | None = field(default=None, kw_only=True)
    speed: float | None = field(default=None, kw_only=True)
    speed_mode: SpeedMode | None = field(default=None, kw_only=True)


@dataclass
class WaypointRoute(_PlannerPath):
    """
    Navgraph waypoint route executed by BeamNG's AI planner.

    Args:
        waypoints: Ordered sequence of map navgraph waypoint names to traverse.
        exact_path: If True, treats ``waypoints`` as an explicit node-by-node navgraph path
            rather than routing shortest paths between targets. Defaults to False.
        waypoint_speeds: Optional mapping of waypoint name to target speed in m/s.
        laps: Number of laps to drive when the route forms a loop. Defaults to ``1``.
        delay: Start delay in simulation seconds before the vehicle begins moving. Defaults to ``0.0``.
        aggression: Optional planner aggression override (typically ``0.3`` to ``1.0``).
        avoid_cars: Optional car avoidance override (``True``, ``False``, ``"on"``, or ``"off"``).
        drive_in_lane: Optional lane-keeping override.
        speed: Optional route speed in m/s used with ``speed_mode``.
        speed_mode: Optional speed mode (``"limit"``, ``"set"``, ``"legal"``, or ``"off"``).
        name: Human-readable route name.
        map_name: Name of the level this route was authored on, if known.
    """

    waypoints: Sequence[str]
    exact_path: bool = False
    waypoint_speeds: dict[str, float] | None = None


@dataclass
class DrivePath(_PlannerPath):
    """
    World-space corridor or polyline path executed by BeamNG's AI planner without requiring a navgraph.

    Args:
        nodes: Sequence of :class:`DrivePathNode` objects, raw Lua node dicts, or ``(x, y, z)`` tuples.
        width: Default corridor width in meters for nodes that do not set their own width.
        target_speed: Default forced target speed in m/s for nodes without a per-node ``target_speed``.
        speed_limit: Default speed limit in m/s for nodes without a per-node ``speed_limit``.
        cling: Whether to project node ``z`` coordinates onto the ground surface. Defaults to True.
        is_loop: Whether the path forms a closed loop. Defaults to False.
        laps: Number of laps to drive when ``is_loop`` is True or the path closes on itself. Defaults to ``1``.
        delay: Start delay in simulation seconds before the vehicle begins moving. Defaults to ``0.0``.
        aggression: Optional planner aggression override.
        avoid_cars: Optional car avoidance override (``True``, ``False``, ``"on"``, or ``"off"``).
        drive_in_lane: Optional lane-keeping override.
        speed: Optional route speed in m/s used with ``speed_mode``.
        speed_mode: Optional speed mode (``"limit"``, ``"set"``, ``"legal"``, or ``"off"``).
        name: Human-readable path name.
        map_name: Name of the level this path was authored on, if known.
    """

    nodes: Sequence[DrivePathNode | dict[str, Any] | Float3]
    width: float | None = None
    target_speed: float | None = None
    speed_limit: float | None = None
    cling: bool = True
    is_loop: bool = False

    def _to_lua_script(self) -> tuple[list[dict[str, Any]], bool]:
        out: list[dict[str, Any]] = []
        has_vl = False
        for item in self.nodes:
            if isinstance(item, DrivePathNode):
                n = {"x": float(item.pos[0]), "y": float(item.pos[1]), "z": float(item.pos[2])}
                w = item.width if item.width is not None else self.width
                v = item.target_speed if item.target_speed is not None else self.target_speed
                vl = item.speed_limit if item.speed_limit is not None else self.speed_limit
            elif isinstance(item, dict):
                n = dict(item)
                w = self.width if "r" not in n else None
                v = self.target_speed if "v" not in n else None
                vl = self.speed_limit if "vl" not in n else None
            else:
                n = {"x": float(item[0]), "y": float(item[1]), "z": float(item[2])}
                w, v, vl = self.width, self.target_speed, self.speed_limit
            for key, val in (("r", float(w) * 0.5 if w is not None else None), ("v", v), ("vl", vl)):
                if val is not None:
                    n[key] = float(val)
            has_vl = has_vl or ("vl" in n)
            out.append(n)
        if len(out) >= 2 and (self.is_loop or self.laps > 1) and (out[0]["x"], out[0]["y"], out[0]["z"]) != (out[-1]["x"], out[-1]["y"], out[-1]["z"]):
            out.append({k: val for k, val in out[0].items() if k not in ("dir", "up")})
        return out, has_vl


@dataclass
class ScriptRecording(AIPath):
    """
    Timestamped ScriptAI or 20 Hz trajectory recording replayed by BeamNG's ``scriptai`` follower.

    Args:
        nodes: List of timestamped node dicts with ``x``, ``y``, ``z``, ``t`` (and optional ``dir``/``up``).
        samples: Optional 20 Hz trajectory physics/input samples recorded by Script AI Manager.
        start_delay: Delay in seconds before replay begins. Defaults to ``0.0``.
        time_offset: Starting timestamp offset into the recording in seconds. Defaults to ``0.0``.
        runs: Number of times to replay the recording (``-1`` for infinite loop). Defaults to ``1``.
        reset_mode: Vehicle reset behavior on replay start/loop: ``"always"``, ``"start_only"``,
            or ``"never"``. Defaults to ``"always"``.
        external_force: Whether to enable ScriptAI external-force assist, or ``None`` for Lua default.
        cling: Whether to project node ``z`` coordinates onto the ground surface. Defaults to False.
        vehicle_model: Optional BeamNG vehicle model name (jBeam) stored with the recording.
        name: Human-readable recording name.
        map_name: Name of the level this recording was authored on, if known.
    """

    nodes: list[dict[str, Any]]
    samples: list[list[float]] | None = None
    start_delay: float = 0.0
    time_offset: float = 0.0
    runs: int = 1
    reset_mode: ResetMode = "always"
    external_force: bool | None = None
    cling: bool = False
    vehicle_model: str | None = None


@dataclass
class AIState:
    """
    Snapshot of a vehicle's live AI controller state returned by :meth:`.AIApi.get_state`.

    Args:
        mode: Active AI mode (e.g. ``"disabled"``, ``"traffic"``, ``"span"``, ``"manual"``, ``"chase"``, ``"script"``).
        is_driving: Whether the AI planner or script follower is currently driving (or awaiting a start delay).
        speed: Configured target/limit speed in m/s, if available.
        speed_mode: Active speed mode (``"limit"``, ``"set"``, ``"legal"``, or ``"off"``), if available.
        aggression: Active planner aggression factor, if available.
        drive_in_lane: Whether lane keeping is enabled.
        avoid_cars: Active car-avoidance setting (e.g. ``"on"`` or ``"off"``).
        target_name: Vehicle ID of the active target vehicle for chase/flee/follow modes, if any.
        script_state: Live ScriptAI playback status dict when replaying a script, or ``None``.
    """

    mode: str
    is_driving: bool
    speed: float | None = None
    speed_mode: str | None = None
    aggression: float | None = None
    drive_in_lane: bool = False
    avoid_cars: str | bool | None = None
    target_name: str | None = None
    script_state: dict[str, Any] | None = None

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from beamngpy.logging import BNGValueError
from beamngpy.misc.quat import y_forward_to_spawn_quat
from beamngpy.types import Float3, Quat
from beamngpy.vehicle import Vehicle

from ._loaders import _check_level_match, _parse_all_ai_paths, _parse_drive_path_spline, _parse_scriptai_traj, _read_ai_data
from .models import AIPath, ScriptRecording, WaypointRoute

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy


@dataclass
class _SlotAction:
    kind: str  # "path" | "roam" | "target" | "target_pos" | "none"
    mode: str = "disabled"
    target: Any = None
    overrides: dict[str, Any] | None = None
    enable_traffic: bool = False


def _clean_vid(raw: str, fallback: str) -> str:
    return "".join(c if c.isalnum() or c == "_" else "_" for c in raw) or fallback


def _load_traffic_setup(data: dict[str, Any], bng: BeamNGpy, user_vehs: dict[str, Vehicle], level: str | None) -> AISetup:
    vehs: dict[str, Vehicle] = {}
    poses: dict[str, tuple[Float3, Quat]] = {}
    paths: dict[str, AIPath] = {}
    actions: dict[str, _SlotAction] = {}
    for vd in data["vehicles"]:
        slot = vd["name"]
        vehs[slot] = user_vehs.get(slot) or Vehicle(slot, model=vd["model"], part_config=vd.get("config") or None)
        poses[slot] = (tuple(vd["home"]["pos"]), y_forward_to_spawn_quat(vd["home"]["rot"]))  # type: ignore[assignment]
        if vd.get("locked") or vd.get("vehType") == "Prop" or not vd.get("isDrivable", True):
            actions[slot] = _SlotAction("none")
            continue
        ad, ai_type, ai_mode = vd.get("aiData") or {}, vd.get("aiType", "basic"), vd.get("aiMode", "traffic")
        ov: dict[str, Any] = {}
        for src, dst in (("aggression", "aggression"), ("driveInLane", "drive_in_lane"), ("avoidCars", "avoid_cars")):
            if src in ad and ad[src] is not None:
                ov[dst] = ad[src]
        if ad.get("useSpeedLimit"):
            ov["speed_mode"] = "legal"
        elif ad.get("speed") is not None:
            ov["speed"], ov["speed_mode"] = ad["speed"], "limit"
        en_tr = bool(ad.get("enableTraffic", False))
        if ai_type == "script":
            paths[slot] = AIPath.load(ad["scriptFile"], bng)
            actions[slot] = _SlotAction("path", overrides=ov, enable_traffic=en_tr)
        elif ai_type == "user":
            raise BNGValueError(f"Traffic Manager vehicle '{slot}' uses a custom flowgraph ('{ad.get('flowgraphFile')}'), which is not supported by AISetup.")
        elif ai_type == "target":
            if ad.get("targetName"):
                actions[slot] = _SlotAction("target", mode="follow", target=ad["targetName"], overrides=ov, enable_traffic=en_tr)
            else:
                actions[slot] = _SlotAction("target_pos", target=ad.get("targetPos"), overrides=ov, enable_traffic=en_tr)
        elif ai_mode in ("chase", "flee", "follow"):
            actions[slot] = _SlotAction("target", mode=ai_mode, target=ad.get("targetName") or "thePlayer", overrides=ov, enable_traffic=en_tr)
        elif ai_mode in ("traffic", "span", "random"):
            actions[slot] = _SlotAction("roam", mode=ai_mode, overrides=ov, enable_traffic=en_tr)
        else:
            actions[slot] = _SlotAction("none")
    return AISetup(bng, data.get("name") or "traffic_setup", level or data.get("level"), vehs, poses, paths, actions)


def _load_scriptai_setup(data: dict[str, Any], bng: BeamNGpy, stem: str, user_vehs: dict[str, Vehicle], default_model: str | None, level: str | None) -> AISetup:
    vehs: dict[str, Vehicle] = {}
    poses: dict[str, tuple[Float3, Quat]] = {}
    paths: dict[str, AIPath] = {}
    actions: dict[str, _SlotAction] = {}
    veh_defs = data.get("vehicles") or {}
    used_vids: set[str] = set()
    for idx, (tid, tr) in enumerate((data.get("trajectories") or {}).items()):
        slot = str(tid)
        p = _parse_scriptai_traj(slot, tr)
        paths[slot] = p
        old_vid = str(tr["vid"]) if tr.get("vid") is not None else ""
        vdef = veh_defs.get(old_vid) or {}
        if old_vid:
            used_vids.add(old_vid)
        mdl = vdef.get("jBeam") or tr.get("jBeam") or default_model
        veh = user_vehs.get(slot) or (Vehicle(_clean_vid(slot, f"sai_veh_{idx + 1}"), model=mdl, part_config=vdef.get("config") or None) if mdl else None)
        if veh is not None:
            vehs[slot], poses[slot], actions[slot] = veh, p.spawn_pose, _SlotAction("path")
    for idx, (old_vid, vdef) in enumerate(veh_defs.items()):
        if str(old_vid) in used_vids:
            continue
        slot = f"veh_{old_vid}"
        vehs[slot] = user_vehs.get(slot) or Vehicle(slot, model=vdef["jBeam"], part_config=vdef.get("config") or None)
        poses[slot], actions[slot] = ((idx * 4.0, 0.0, 0.5), (0.0, 0.0, 0.0, 1.0)), _SlotAction("none")
    return AISetup(bng, stem, level, vehs, poses, paths, actions)


def _load_drive_path_setup(
    data: dict[str, Any], filepath: Path, bng: BeamNGpy, user_vehs: dict[str, Vehicle], default_model: str | None, level: str | None
) -> AISetup:
    lvl = level or data.get("mapName")
    live_by_id: dict[str, str] = data.get("liveVehiclesById") or {}
    live_map = bng.vehicles.get_current(include_config=False) if live_by_id else {}
    vehs: dict[str, Vehicle] = {}
    poses: dict[str, tuple[Float3, Quat]] = {}
    paths: dict[str, AIPath] = {}
    actions: dict[str, _SlotAction] = {}
    for idx, sp in enumerate(data.get("splines") or []):
        if not sp.get("isEnabled", True) or not sp.get("isVehicleLink", True):
            continue
        slot, p = sp.get("name") or f"spline_{idx + 1}", _parse_drive_path_spline(sp, lvl)
        live_vid = live_by_id.get(str(sp.get("linkVehId")))
        veh = user_vehs.get(slot) or (live_map.get(live_vid) if live_vid else None)
        if veh is None:
            if not default_model:
                raise BNGValueError(
                    f"Drive Path file '{filepath}' stores path links (`linkVehId`) without vehicle models; "
                    f"pass `vehicles={{'{slot}': Vehicle(...)}}` or `default_model='etk800'` to `AISetup.load(...)`, "
                    "or keep the linked vehicles spawned in the World Editor."
                )
            veh = Vehicle(_clean_vid(slot, f"dp_veh_{idx + 1}"), model=default_model)
        vehs[slot], poses[slot], paths[slot], actions[slot] = veh, p.spawn_pose, p, _SlotAction("path")
    return AISetup(bng, filepath.stem, lvl, vehs, poses, paths, actions)


def _load_paths_setup(
    data: dict[str, Any], filepath: Path, bng: BeamNGpy, user_vehs: dict[str, Vehicle], default_model: str | None, level: str | None
) -> AISetup:
    paths = _parse_all_ai_paths(data, filepath, bng)
    vehs: dict[str, Vehicle] = {}
    poses: dict[str, tuple[Float3, Quat]] = {}
    actions: dict[str, _SlotAction] = {}
    lvl = level
    for idx, (slot, p) in enumerate(paths.items()):
        lvl = lvl or p.map_name
        model = (p.vehicle_model if isinstance(p, ScriptRecording) else None) or default_model
        veh = user_vehs.get(slot) or (Vehicle(_clean_vid(slot, f"ai_veh_{idx + 1}"), model=model) if model else None)
        if veh is None:
            raise BNGValueError(
                f"File '{filepath}' does not specify a vehicle model for '{slot}'; "
                f"pass `vehicles={{'{slot}': Vehicle(...)}}` or `default_model='etk800'`."
            )
        vehs[slot], poses[slot], actions[slot] = veh, p.spawn_pose, _SlotAction("path")
    return AISetup(bng, filepath.stem, lvl, vehs, poses, paths, actions)


class AISetup:
    """
    Multi-vehicle World Editor AI setup with a linear ``load`` -> ``drive`` -> ``stop`` lifecycle.

    Use :meth:`AISetup.load` to construct an instance from a Traffic Manager, ScriptAI Editor,
    Drive Path Editor, Script AI Manager, or Race Editor file, then optionally register its
    vehicles via :meth:`.Scenario.add_ai_setup` before calling :meth:`drive`.

    Args:
        bng: Connected :class:`.BeamNGpy` instance.
        name: Human-readable setup name.
        level: Target BeamNG level name, or ``None`` when the source file does not record a level.
        vehicles: Mapping from slot name to :class:`.Vehicle` instance.
        poses: Mapping from slot name to spawn pose ``(pos, rot_quat)``.
        paths: Mapping from slot name to :class:`AIPath` for path-driven slots.
        actions: Internal per-slot execution descriptors.
    """

    def __init__(
        self, bng: BeamNGpy, name: str, level: str | None, vehicles: dict[str, Vehicle],
        poses: dict[str, tuple[Float3, Quat]], paths: dict[str, AIPath], actions: dict[str, _SlotAction],
    ):
        self._bng = bng
        self.name = name
        self.level = level
        self.vehicles = vehicles
        self.poses = poses
        self.paths = paths
        self._actions = actions

    @classmethod
    def load(
        cls, filepath: str | Path, bng: BeamNGpy, *,
        vehicles: dict[str, Vehicle] | None = None, default_model: str | None = None, level: str | None = None,
    ) -> AISetup:
        """
        Loads a single- or multi-vehicle World Editor AI setup without spawning vehicles
        or starting AI until :meth:`.Scenario.add_ai_setup` or :meth:`drive` is called.

        Args:
            filepath: Local host filesystem path or BeamNG userfolder VFS path.
            bng: Connected :class:`.BeamNGpy` instance.
            vehicles: Optional mapping of slot name to pre-constructed or already-spawned
                :class:`.Vehicle` instances to reuse instead of creating new ones.
            default_model: Optional fallback vehicle model name (e.g. ``"etk800"``) for formats
                that do not store vehicle models (such as Drive Path Editor files).
            level: Optional level name override (useful for ScriptAI sessions that omit a map name).

        Returns:
            An :class:`AISetup` ready to add to a scenario or execute via :meth:`drive`.
        """
        path = Path(filepath)
        user_vehs = dict(vehicles or {})
        data = _read_ai_data(path, bng)
        if isinstance(data.get("vehicles"), list) and "level" in data:
            return _load_traffic_setup(data, bng, user_vehs, level)
        if data.get("kind") == "scriptai_session":
            return _load_scriptai_setup(data, bng, path.stem, user_vehs, default_model, level)
        if data.get("kind") == "drive_path":
            return _load_drive_path_setup(data, path, bng, user_vehs, default_model, level)
        return _load_paths_setup(data, path, bng, user_vehs, default_model, level)

    def drive(self, *, ignore_map_mismatch: bool = False) -> None:
        """
        Spawns any missing setup vehicles into the currently loaded level, attaches to
        already-spawned vehicles by ID, and starts all configured AI behaviors and traffic.

        Args:
            ignore_map_mismatch: If True, skips checking whether the currently loaded level
                matches :attr:`level`. Defaults to False.
        """
        _check_level_match(
            self._bng, None if ignore_map_mismatch else self.level, f"Setup '{self.name}'", require_loaded=True
        )

        live = self._bng.vehicles.get_current(include_config=False)
        for slot, veh in list(self.vehicles.items()):
            if getattr(veh, "connection", None) is not None:
                continue
            live_veh = live.get(veh.vid)
            if live_veh is not None:
                if getattr(live_veh, "connection", None) is None:
                    live_veh.connect(self._bng)
                self.vehicles[slot] = live_veh
            else:
                self._bng.vehicles.spawn(veh, *self.poses[slot], safe_spawn=False, cling=False, auto_enter=False)

        traffic_participants: list[Vehicle] = []
        for slot, veh in self.vehicles.items():
            act = self._actions.get(slot)
            if not act or act.kind == "none":
                continue
            if act.enable_traffic:
                traffic_participants.append(veh)
            ov = dict(act.overrides or {})
            if act.kind == "path":
                if ov:
                    veh.ai.configure(**ov)
                veh.ai.drive(self.paths[slot], ignore_map_mismatch=True)
            elif act.kind == "roam":
                veh.ai.roam(act.mode, **ov)
            elif act.kind == "target":
                getattr(veh.ai, act.mode)(self.vehicles.get(act.target, act.target), **ov)
            elif act.kind == "target_pos":
                if ov:
                    veh.ai.configure(**ov)
                res = self._bng._send({"type": "ResolveAiTarget", "targetPos": list(act.target)}).recv("AiTargetResolved")
                veh.ai.drive(WaypointRoute([res["waypoint"]]), ignore_map_mismatch=True)
        if traffic_participants and hasattr(self._bng, "traffic"):
            self._bng.traffic.start(traffic_participants)

    def stop(self, *, brake: bool = True) -> None:
        """
        Stops AI control on all active AI-driven vehicles belonging to this setup.

        Args:
            brake: If True, brakes vehicles to a halt before disabling AI; if False,
                disables AI immediately. Defaults to True.
        """
        for slot, veh in self.vehicles.items():
            act = self._actions.get(slot)
            if act and act.kind != "none" and getattr(veh, "connection", None) is not None:
                veh.ai.stop(brake=brake)

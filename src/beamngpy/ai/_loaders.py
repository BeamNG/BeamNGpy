from __future__ import annotations

import json
from pathlib import Path
from typing import TYPE_CHECKING, Any

from beamngpy.logging import BNGError, BNGValueError
from beamngpy.misc.quat import dir_up_to_quat, y_forward_to_spawn_quat

from .models import AIPath, DrivePath, ScriptRecording, WaypointRoute, _pose_from_nodes

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy

_SUPPORTED_FORMATS = (
    "Drive Path Editor (.json), ScriptAI Editor (.json), Script AI Manager (.track.json), "
    "Traffic Manager (.json), and Race Editor (.race.json)"
)


def _check_level_match(
    bng: BeamNGpy, expected: str | None, label: str, *, require_loaded: bool = False, use_scenario_cache: bool = False
) -> None:
    active = ""
    if use_scenario_cache:
        scen = getattr(bng, "_scenario", None)
        active = str(scen.level) if scen is not None else ""
    if not active and (require_loaded or getattr(bng, "connection", None) is not None):
        active = bng._send({"type": "ResolveAiTarget"}).recv("AiTargetResolved").get("activeLevel", "")
    if require_loaded and not active:
        extra = " (ScriptAI sessions do not store a map name; pass level='<map>' explicitly.)" if expected is None else ""
        raise BNGValueError(
            "No level is currently loaded in BeamNG. Load a level or scenario first "
            f"(`Scenario(..., ...)` -> `scenario.add_ai_setup(setup)` -> `bng.scenario.load(scenario)` -> `bng.scenario.start()`).{extra}"
        )
    if expected and active and expected.lower() != active.lower():
        raise BNGValueError(
            f"{label} was authored for map '{expected}', but '{active}' is currently loaded. "
            f"Load '{expected}' first or pass `ignore_map_mismatch=True`."
        )


def _read_ai_data(filepath: Path, bng: BeamNGpy | None) -> dict[str, Any]:
    if not filepath.is_file():
        if bng is None:
            raise FileNotFoundError(
                f"AI file '{filepath}' not found on local host or in BeamNG userfolder VFS "
                "(pass a connected `bng` instance to load VFS paths like '/replays/scriptai/tracks/...')."
            )
        vfs = "/" + filepath.as_posix().lstrip("/")
        try:
            return bng._send({"type": "LoadAiData", "filepath": vfs}).recv("LoadAiData")["data"]
        except (BNGError, BNGValueError, FileNotFoundError) as exc:
            if isinstance(exc, FileNotFoundError) or "not found" in str(exc).lower():
                raise FileNotFoundError(
                    f"AI file '{filepath}' not found on local host or in BeamNG userfolder VFS (e.g. '/replays/scriptai/tracks/...')."
                ) from exc
            raise

    raw = json.loads(filepath.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise BNGValueError(f"Unsupported AI file '{filepath}'; expected JSON object ({_SUPPORTED_FORMATS}).")
    ge_fmt = (
        "ScriptAI Editor session" if isinstance(raw.get("data"), str)
        else "Drive Path Editor spline" if raw.get("tool") == "Drive Path Spline"
        else "Race Editor (.race.json)" if ("pathnodes" in raw and "segments" in raw)
        else None
    )
    if ge_fmt is not None:
        if bng is None:
            raise BNGValueError(
                f"Loading '{filepath}' ({ge_fmt}) requires a connected BeamNGpy instance; "
                "pass `bng` to `AIPath.load(filepath, bng)` or `AISetup.load(filepath, bng)`."
            )
        return bng._send({"type": "LoadAiData", "rawData": raw}).recv("LoadAiData")["data"]
    return raw


def _build_script_or_drive_path(
    nodes: list[dict[str, Any]], *, name: str = "", map_name: str | None = None,
    samples: list[list[float]] | None = None, start_delay: float = 0.0, time_offset: float = 0.0,
    external_force: bool | None = None, vehicle_model: str | None = None,
) -> DrivePath | ScriptRecording:
    pose = _pose_from_nodes(nodes)
    if nodes and "t" not in nodes[0]:
        return DrivePath(nodes=nodes, cling=False, delay=float(start_delay or 0.0), name=name, map_name=map_name, _spawn_pose=pose)
    return ScriptRecording(
        nodes=nodes, samples=samples, start_delay=float(start_delay or 0.0), time_offset=float(time_offset or 0.0),
        external_force=external_force, vehicle_model=vehicle_model, name=name, map_name=map_name, _spawn_pose=pose,
    )


def _parse_drive_path_spline(sp: dict[str, Any], map_name: str | None) -> AIPath:
    z_offset = 0.3
    name = sp.get("name") or str(sp.get("id", "spline"))
    r_mode = "legal" if sp.get("speedProfileMode") == 2 else (None if sp.get("routeSpeedMode") == "off" else sp.get("routeSpeedMode"))
    common: dict[str, Any] = dict(
        laps=max(int(sp.get("numLaps") or 1), 1), delay=sp.get("delayTime") or 0.0,
        aggression=sp.get("aggression"), avoid_cars=sp.get("isAvoidCars"), drive_in_lane=sp.get("isDriveInLane"),
        speed=sp.get("routeSpeed") if r_mode else None, speed_mode=r_mode, name=name, map_name=map_name,
    )
    if sp.get("isFreeMode", True):
        nodes = sp.get("script") or sp.get("nodes") or []
        return DrivePath(nodes=nodes, cling=False, is_loop=bool(sp.get("isLoop", False)), _spawn_pose=_pose_from_nodes(nodes, z_offset), **common)
    pose = None
    if sp.get("startPos") and sp.get("startDir"):
        p, d = sp["startPos"], sp["startDir"]
        pose = ((float(p[0]), float(p[1]), float(p[2]) + z_offset), dir_up_to_quat((float(d[0]), float(d[1]), float(d[2]))))
    return WaypointRoute(waypoints=list(sp.get("graphNodes") or []), waypoint_speeds=sp.get("wpSpeeds") or None, _spawn_pose=pose, **common)


def _parse_scriptai_traj(traj_id: str, tr: dict[str, Any]) -> AIPath:
    poly = tr.get("spline") if (tr.get("isUseSpline") and tr.get("spline")) else tr.get("polyLine") or []
    nodes = [dict(n) for n in poly]
    delay = nodes[0]["t"] if (tr.get("isTimeBased", True) and nodes and nodes[0].get("t", 0.0) > 0.0) else 0.0
    if delay > 0.0:
        for n in nodes:
            n["t"] -= delay
    return _build_script_or_drive_path(
        nodes, name=str(traj_id), start_delay=delay, external_force=tr.get("isExternalForce"), vehicle_model=tr.get("jBeam")
    )


def _parse_all_ai_paths(data: dict[str, Any], filepath: Path, bng: BeamNGpy | None = None) -> dict[str, AIPath]:
    stem = filepath.stem
    if "markers" in data:
        raise BNGValueError(f"'{filepath}' is a Camera Path file, not a vehicle AI file. Supported: {_SUPPORTED_FORMATS}.")
    if isinstance(data.get("recording"), dict):
        rec = data["recording"]
        return {
            stem: _build_script_or_drive_path(
                rec.get("path") or [], name=stem, map_name=data.get("levelName"), samples=rec.get("samples"),
                start_delay=data.get("startDelay") or 0.0, time_offset=data.get("timeOffset") or 0.0,
                external_force=rec.get("externalForce"), vehicle_model=data.get("vehicle"),
            )
        }
    if isinstance(data.get("path"), list):
        return {stem: _build_script_or_drive_path(data["path"], name=stem, external_force=data.get("externalForce"))}
    if data.get("kind") == "drive_path" or data.get("tool") == "Drive Path Spline":
        map_name = data.get("mapName")
        return {
            (sp.get("name") or f"spline_{i + 1}"): _parse_drive_path_spline(sp, map_name)
            for i, sp in enumerate(data.get("splines") or [])
            if sp.get("isEnabled", True)
        }
    if data.get("kind") == "scriptai_session":
        return {str(tid): _parse_scriptai_traj(str(tid), tr) for tid, tr in (data.get("trajectories") or {}).items()}
    if data.get("kind") == "race_path":
        sp = data.get("startPose")
        pose = (tuple(sp["pos"]), y_forward_to_spawn_quat(sp["rot"])) if sp else None  # type: ignore[arg-type]
        laps = max(int(data.get("defaultLaps") or 1), 1)
        if data.get("aiPath"):
            return {stem: WaypointRoute(waypoints=list(data["aiPath"]), laps=laps, name=stem, _spawn_pose=pose)}
        return {stem: DrivePath(nodes=data.get("corridor") or [], cling=False, laps=laps, is_loop=bool(data.get("closed")), name=stem, _spawn_pose=pose)}
    if isinstance(data.get("vehicles"), list) and "level" in data:
        out = {
            veh["name"]: AIPath.load(veh["aiData"]["scriptFile"], bng)
            for veh in data["vehicles"]
            if veh.get("aiType") == "script" and veh.get("aiData", {}).get("scriptFile")
        }
        if not out:
            raise BNGValueError(f"'{filepath}' is a multi-vehicle Traffic Manager setup with no standalone paths; load it with `AISetup.load('{filepath}', bng)`.")
        return out
    raise BNGValueError(f"Unrecognized AI file format in '{filepath}'. Supported: {_SUPPORTED_FORMATS}.")

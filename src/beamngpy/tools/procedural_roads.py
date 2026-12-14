"""Procedural road networks and traffic-light lamps for a level.

Road class: every road here is a ``DecalRoad`` - the engine's own road type:
a spline whose visible mesh the engine generates, and the ONLY object kind
carrying navgraph metadata (drivability, speed limit, lanes, one-way) that
traffic AI, the span routing and traffic signals bind to. Authored road art
stays a plain TSStatic mesh (:func:`mesh_item`): collision and looks only, so
custom mesh roads work by laying the mesh over an invisible DecalRoad spine.

Writes level item files (roads, markings, lamp meshes) into the level overlay
in the user folder — the same mechanism the simulator's own tech_ground road
generator uses — and creates traffic-signal logic at runtime through
``core_trafficSignals``. Roads and lamps are loaded with the level (a level
reload activates them and gives roads their navgraph nodes); signal instances,
controllers and sequences merge into the running level via
:func:`beamngpy.TrafficSignalsApi.create` / :func:`build_signals_lua`.

Not technical? :func:`signalized_junction` is the one-call entry point: a
preset signalized junction with AI vehicles, start to finish. Everything below it
is the building blocks it uses, exposed for custom networks.

Key constraints (enforced by the engine, documented here so callers fail fast):

* Road junctions must be built from roads that SHARE their end node at the
  junction point; roads merely crossing mid-way build a navgraph the AI
  pathfinder cannot traverse.
* A signal instance must sit on a navgraph road, or the simulator marks it
  invalid and its lamps never light.
* Lamp meshes must load with ``useInstanceRenderData`` already enabled
  (level-file path); toggling the flag after a shape has loaded leaves the
  lenses dark.

Road/lamp entry shapes::

    roads = [procedural_roads.road_item("arm_w", nodes), ...]
    lamps = [procedural_roads.lamp_item("lamp_1", pos, (1.0, 0.0), "signal_1"), ...]

Signal shapes (``lights`` for build_signals_lua / TrafficSignalsApi.create)::

    lights = [{"name": "signal_1", "pos": (x, y, z), "direction": (dx, dy),
               "type": "lightsBasic",                     # or "states": [...]
               "durations": {"greenTrafficLight": 10.0, ...}}, ...]
    sequences = [{"name": "seq", "phases": [["signal_1"], ["signal_2"]]}, ...]
"""
from __future__ import annotations

import json
import math
from collections import namedtuple
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Sequence, Tuple

from beamngpy.types import Float3, Quat

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy

DEFAULT_ROAD_MATERIAL = "road_asphalt_2lane"
DEFAULT_LINE_MATERIAL = "m_line_yellow"  # yellow centre-line paint decal
DEFAULT_LAMP_SHAPE = "/art/shapes/objects/s_trafficlight_boom_sn.dae"  # boom signal head
KERB_DEFAULT = 5.6  # lamp pole offset from the road centre line, metres

# Controller definitions shipped in settings/trafficSignals.json.
CONTROLLER_TYPES = (
    "lightsBasic",  # green -> yellow -> red
    "lightsBasicEU",  # red+yellow -> green -> yellow -> red
    "lightsBasicProtectedGreen",  # flashing green -> yellow -> red
    "lightsRedFlashing",  # single flashing red state (hazard beacon)
    "lightsYellowFlashing",  # single flashing yellow state
    "signStop",  # static stop sign (AI action: briefStop)
    "signSlow",  # slow sign (AI action: slow)
)
STATE_NAMES = (
    "greenTrafficLight", "yellowTrafficLight", "redTrafficLight",
    "redYellowTrafficLight", "greenFlashingTrafficLight",
    "redFlashingTrafficLight", "yellowFlashingTrafficLight",
    "basicStop", "basicSlow", "none",
)
# State order per stock type (used for the red/default row of sequence phases).
TYPE_STATES = {
    "lightsBasic": ["greenTrafficLight", "yellowTrafficLight", "redTrafficLight"],
    "lightsBasicEU": ["redYellowTrafficLight", "greenTrafficLight", "yellowTrafficLight", "redTrafficLight"],
    "lightsBasicProtectedGreen": ["greenFlashingTrafficLight", "yellowTrafficLight", "redTrafficLight"],
    "lightsRedFlashing": ["redFlashingTrafficLight"],
    "lightsYellowFlashing": ["yellowFlashingTrafficLight"],
    "signStop": ["basicStop"],
    "signSlow": ["basicSlow"],
}

# The field set the engine's own road generators write. Without these defaults
# thin/dark decals may not render on levels like tech_ground.
_ROAD_DEFAULTS = {
    "improvedSpline": True, "overObjects": True, "smoothness": 0.01,
    "breakAngle": 1, "detail": 0.25, "textureLength": 8, "zBias": 0,
    "distanceFade": [4000, 800], "startEndFade": [0, 0],
}


def yaw_quat(dx: float, dy: float) -> Quat:
    """Yaw quaternion for a level/scenario MESH (e.g. a signal lamp TSStatic)
    so its local +Y axis points along (dx, dy).

    Standard right-handed Z-up rotation: rotating +Y by theta gives
    (-sin(theta), cos(theta)), so theta = atan2(-dx, dy).
    For VEHICLE spawn rotations use :func:`vehicle_yaw_quat` instead — the
    engine's vehicle state `dir` reports a different axis convention.
    """
    norm = math.hypot(dx, dy)
    if norm == 0:
        raise ValueError("direction must be non-zero")
    dx, dy = dx / norm, dy / norm
    yaw = math.atan2(-dx, dy)
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def vehicle_yaw_quat(dx: float, dy: float) -> Quat:
    """Yaw quaternion for a scenario VEHICLE spawn so its travel direction
    (the state ``dir`` vector) points along (dx, dy).

    Measured against the live simulator: a vehicle spawned with a yaw-quaternion
    of angle theta reports ``dir = (-sin(theta), -cos(theta))``, so facing
    (dx, dy) needs theta = atan2(-dx, -dy). (North is therefore 180 deg, and
    east matches the stock examples' ``angle_to_quat((0, 0, -90))``.)
    """
    norm = math.hypot(dx, dy)
    if norm == 0:
        raise ValueError("direction must be non-zero")
    dx, dy = dx / norm, dy / norm
    yaw = math.atan2(-dx, -dy)
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def straight_nodes(start: Float3, end: Float3, width: float = 10.0, step: float = 10.0) -> List[List[float]]:
    """Decal-road nodes ``[x, y, z, width]`` from `start` to `end`, spaced by
    `step` metres (>= 3 nodes)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    dist = math.hypot(dx, dy)
    if dist == 0:
        raise ValueError("start and end must differ")
    count = max(int(dist / step), 2)
    z = start[2] if len(start) > 2 else 0.0
    return [[start[0] + dx * i / count, start[1] + dy * i / count, z, width] for i in range(count + 1)]


def circle_nodes(center: Float3, radius: float, segments: int = 36, start_angle: float = 0.0, width: float = 10.0) -> List[List[float]]:
    """Closed-loop decal-road nodes around `center`, starting at
    `start_angle` degrees; pair with ``road_item(..., looped=True)`` (the
    looped flag closes the gap back to node 1)."""
    if segments < 3:
        raise ValueError("segments must be >= 3")
    step = 360.0 / segments
    z = center[2] if len(center) > 2 else 0.0
    return [
        [center[0] + radius * math.cos(math.radians(start_angle + i * step)),
         center[1] + radius * math.sin(math.radians(start_angle + i * step)),
         z, width]
        for i in range(segments)
    ]


def lamp_placement(pos: Float3, direction: Tuple[float, float], kerb: float = KERB_DEFAULT) -> Tuple[Float3, Quat]:
    """Lamp-pole position kerb-side (right of the controlled travel
    `direction`) and the yaw quaternion orienting the signal head so it faces
    oncoming drivers (head along local -Y, boom reaching over the carriageway
    from the right-hand kerb)."""
    dx, dy = direction
    norm = math.hypot(dx, dy)
    if norm == 0:
        raise ValueError("direction must be non-zero")
    dx, dy = dx / norm, dy / norm
    z = pos[2] if len(pos) > 2 else 0.0
    return (pos[0] + dy * kerb, pos[1] - dx * kerb, z), yaw_quat(dx, dy)


def road_item(name: str, nodes: Sequence[Sequence[float]], material: str = DEFAULT_ROAD_MATERIAL,
              looped: bool = False, drivable: bool = True, speed_limit: float = 13.9) -> Dict[str, Any]:
    """Level item entry for a DecalRoad through `nodes` (see
    :func:`straight_nodes` / :func:`circle_nodes`). DecalRoad is the engine
    road class: the engine generates the drivable surface mesh from `nodes`
    and registers the navgraph attributes from this same entry.

    Markings (centre lines) are just non-drivable road items, e.g.
    ``road_item("line", nodes, material=DEFAULT_LINE_MATERIAL, drivable=False)``.
    """
    if len(nodes) < 3:
        raise ValueError("a road needs at least 3 nodes")
    entry: Dict[str, Any] = {
        "name": name, "class": "DecalRoad", "position": list(nodes[0][:3]),
        "nodes": [list(n) for n in nodes], "material": material,
        "drivability": 1 if drivable else 0, "speedLimit": speed_limit,
        "renderPriority": 11 if drivable else 1, **_ROAD_DEFAULTS,
    }
    if looped:
        entry["looped"] = True
    return entry


def lamp_item(name: str, pos: Float3, direction: Tuple[float, float], signal_instance: str,
              shape: str = DEFAULT_LAMP_SHAPE, kerb: float = KERB_DEFAULT,
              scale: Optional[Float3] = None) -> Dict[str, Any]:
    """Level item entry for a signal-head mesh bound to a signal `signal_instance`
    name via its ``signalInstance`` field (one instance may drive several lamps).

    Loads with ``useInstanceRenderData`` enabled and all lenses off; the
    traffic-signal system then lights them per state.
    """
    lamp_pos, _ = lamp_placement(pos, direction, kerb)
    dx, dy = direction
    norm = math.hypot(dx, dy)
    if norm == 0:
        raise ValueError("direction must be non-zero")
    dx, dy = dx / norm, dy / norm
    entry: Dict[str, Any] = {
        "name": name, "class": "TSStatic", "position": list(lamp_pos),
        # rotationMatrix maps local +Y onto the travel direction (head -Y faces
        # the driver) — same construction the shipped generator uses
        "rotationMatrix": [dy, -dx, 0.0, dx, dy, 0.0, 0.0, 0.0, 1.0],
        "shapeName": shape, "dynamic": True, "collisionType": "None", "decalType": "None",
        "annotation": "TRAFFIC_SIGNALS", "useInstanceRenderData": True,
        "instanceColor": [0, 0, 0, 1], "instanceColor1": [0, 0, 0, 1], "instanceColor2": [0, 0, 0, 1],
        "signalInstance": signal_instance,
    }
    if scale is not None:
        entry["scale"] = list(scale)
    return entry


def mesh_item(name: str, shape: str, position: Float3, direction: Tuple[float, float],
              scale: Float3 = (1.0, 1.0, 1.0)) -> Dict[str, Any]:
    """Level item entry for a plain static mesh (TSStatic), e.g. a road segment
    authored as art. `direction` rotates the mesh's local +Y onto a travel
    direction (same yaw convention as :func:`lamp_item`).

    A mesh is collision and looks only: the navgraph, lanes, speed limits and
    signal binding exist solely on DecalRoads (:func:`road_item`). To drive on
    custom road art, lay the mesh over an invisible DecalRoad spine of the same
    shape, e.g. ``road_item("spine", nodes, material="road_invisible")``.
    """
    dx, dy = direction
    norm = math.hypot(dx, dy)
    if norm == 0:
        raise ValueError("direction must be non-zero")
    dx, dy = dx / norm, dy / norm
    return {
        "name": name, "class": "TSStatic", "position": list(position),
        # same row-major rotationMatrix the level files and the engine's own
        # signal objects use; maps local +Y onto the travel direction
        "rotationMatrix": [dy, -dx, 0.0, dx, dy, 0.0, 0.0, 0.0, 1.0],
        "scale": list(scale), "shapeName": shape, "dynamic": False,
        "collisionType": "Default", "decalType": "None", "useInstanceRenderData": False,
    }


def validate_lights(lights: Sequence[Dict[str, Any]], sequences: Sequence[Dict[str, Any]] = ()) -> None:
    """Raise ``ValueError`` on unknown controller types, state names, duplicate
    light names, or sequence phases referencing unknown lights."""
    names = set()
    for light in lights:
        name = light.get("name")
        if not name:
            raise ValueError(f"light without name: {light!r}")
        if name in names:
            raise ValueError(f"duplicate light name: {name}")
        names.add(name)
        if "states" in light:
            for st in light["states"]:
                if st.get("state") not in STATE_NAMES:
                    raise ValueError(f"{name}: unknown state {st.get('state')!r}, known: {list(STATE_NAMES)}")
        else:
            ltype = light.get("type", "lightsBasic")
            if ltype not in CONTROLLER_TYPES:
                raise ValueError(f"{name}: unknown type {ltype!r}, known: {list(CONTROLLER_TYPES)}")
            for state in light.get("durations", {}):
                if state not in STATE_NAMES:
                    raise ValueError(f"{name}: unknown duration key {state!r}, known: {list(STATE_NAMES)}")
    for seq in sequences:
        for phase in seq.get("phases", []):
            for ref in phase:
                if ref not in names:
                    raise ValueError(f"sequence {seq.get('name')!r}: unknown light {ref!r}")


def build_signals_lua(lights: Sequence[Dict[str, Any]], sequences: Sequence[Dict[str, Any]] = (),
                      id_base: int = 900) -> str:
    """Lua chunk creating one controller (+ instance) per light plus sequences,
    then merging them into the level signals with
    ``core_trafficSignals.setupSignals(data, merge=true, autoRun=true)`` — the
    same objects a level ``signals.json`` produces.

    Uses ids from `id_base` upward; pick a range that cannot collide with the
    level's own signal element ids. Lights listed in no sequence hold their
    default (red when present) row until controlled via the API.
    """
    validate_lights(lights, sequences)
    next_id = id_base
    ctrl_ids: Dict[str, int] = {}
    lines = ["local ts = core_trafficSignals", "local controllers, instances, sequences = {}, {}, {}"]

    for light in lights:
        var = f'c_{light["name"]}'
        ctrl_ids[light["name"]] = next_id
        lines.append(f'local {var} = ts.newController({{ id = {next_id}, name = "ctrl_{light["name"]}" }})')
        if "states" in light:  # fully custom cycle
            entries = ", ".join(
                f'{{ state = "{st["state"]}", duration = {float(st["duration"])} }}' for st in light["states"]
            )
            lines.append(f"{var}.states = {{ {entries} }}")
            rows = [st["state"] for st in light["states"]]
        else:
            ltype = light.get("type", "lightsBasic")
            rows = TYPE_STATES[ltype]
            lines.append(f'{var}:applyDefinition("{ltype}")')
            for state, duration in light.get("durations", {}).items():
                lines.append(f'for _, st in ipairs({var}.states) do if st.state == "{state}" then st.duration = {float(duration)} end end')
        # Row held while the light sits outside its sequence phase (red when present).
        default_row = rows.index("redTrafficLight") + 1 if "redTrafficLight" in rows else 1
        lines.append(f"{var}.defaultIndex = {default_row}")
        lines.append(f"{var}:calcDuration()")
        lines.append(f"controllers[#controllers + 1] = {var}")
        next_id += 1

    seq_id = id_base + 1000
    seq_ids: Dict[str, int] = {}
    for seq in sequences:
        seq_ids[seq["name"]] = seq_id
        phase_lua = ", ".join(
            "{ autoReset = true, controllerIds = { "
            + ", ".join(str(ctrl_ids[name]) for name in phase)
            + " } }"
            for phase in seq["phases"]
        )
        lines.append(
            f'sequences[#sequences + 1] = ts.newSequence({{ id = {seq_id}, name = "{seq["name"]}", '
            f"startTime = 0, startDisabled = false, ignoreTimer = false, phases = {{ {phase_lua} }} }})"
        )
        seq_id += 1

    for light in lights:
        seq_name = next(
            (s["name"] for s in sequences if light["name"] in {n for phase in s["phases"] for n in phase}), None
        )
        x, y, z = light["pos"]
        dx, dy = light["direction"]
        lines.append(
            f'instances[#instances + 1] = ts.newSignal({{ id = {next_id}, name = "{light["name"]}", '
            f"pos = vec3({x}, {y}, {z}), dir = vec3({dx}, {dy}, 0), "
            f"controllerId = {ctrl_ids[light['name']]}, sequenceId = {seq_ids.get(seq_name, 0)} }})"
        )
        next_id += 1

    lines.append("ts.setupSignals({ instances = instances, controllers = controllers, sequences = sequences }, true, true)")
    return "\n".join(lines)


def build_level_files_lua(level: str, items: Sequence[Dict[str, Any]], group: str = "RoadNetwork") -> str:
    """Lua chunk writing `items` (road/lamp entries from :func:`road_item` /
    :func:`lamp_item`) into ``levels/<level>/main/MissionGroup/<group>/`` in
    the user-folder overlay and registering the group with the level (original
    parent file content backed up for :func:`build_clear_lua`)."""
    if not items:
        raise ValueError("no level items to write")
    level_dir = f"/levels/{level}/"
    payload = "\n".join(
        json.dumps({
            **item,
            "persistentId": item.get("persistentId", f"00000000-0000-4000-a000-{9000 + i:012d}"),
            "__parent": group,
        })
        for i, item in enumerate(items)
    )
    parent_entry = json.dumps({
        "name": group, "class": "SimGroup",
        "persistentId": "00000000-0000-4000-a000-000000999999", "__parent": "MissionGroup",
    })
    return "\n".join([
        "local groupDir = '" + level_dir + "main/MissionGroup/" + group + "'",
        "if not FS:directoryExists(groupDir) then FS:directoryCreate(groupDir, true) end",
        f"writeFile(groupDir..'/items.level.json', [==[{payload}]==] .. '\\n')",
        "local parentFile = '" + level_dir + "main/MissionGroup/items.level.json'",
        "local existing = readFile(parentFile) or ''",
        "writeFile('" + level_dir + "main/MissionGroup/procedural_roads_parent_backup.txt', existing)",
        f"if not existing:find('\"{group}\"', 1, true) then",
        "  if existing ~= '' and not existing:match('\\n$') then existing = existing..'\\n' end",
        f"  writeFile(parentFile, existing .. [==[{parent_entry}]==] .. '\\n')",
        "end",
    ])


def build_clear_lua(level: str, group: str = "RoadNetwork") -> str:
    """Lua chunk removing the overlay content written by :func:`build_level_files_lua`
    and restoring the backed-up parent registration."""
    level_dir = f"/levels/{level}/"
    return "\n".join([
        f"FS:remove('{level_dir}main/MissionGroup/{group}/items.level.json')",
        f"FS:remove('{level_dir}main/MissionGroup/{group}')",
        "local backupFile = '" + level_dir + "main/MissionGroup/procedural_roads_parent_backup.txt'",
        "local backup = readFile(backupFile)",
        "if backup then writeFile('" + level_dir + "main/MissionGroup/items.level.json', backup) end",
        "FS:remove(backupFile)",
    ])


def add_level_content(bng: BeamNGpy, level: str, items: Sequence[Dict[str, Any]], group: str = "RoadNetwork") -> None:
    """Write generated roads/lamps into the level overlay (they load with the
    level: (re)load the scenario afterwards to activate them)."""
    bng.control.queue_lua_command(build_level_files_lua(level, items, group), response=True)


def clear_level_content(bng: BeamNGpy, level: str, group: str = "RoadNetwork") -> None:
    """Remove generated overlay content previously written for `level`."""
    bng.control.queue_lua_command(build_clear_lua(level, group), response=True)


# ---------------------------------------------------------------- one-call API
# The friendly front door: plain numbers in (where, how big, how long each
# colour lasts, which vehicles), junction in the simulator out. Everything above
# stays available for hand-built networks.

JUNCTION_LAYOUTS = ("t_junction", "crossroads", "ring_junction")

_ARM_UNITS = {"e": (1.0, 0.0), "w": (-1.0, 0.0), "n": (0.0, 1.0), "s": (0.0, -1.0)}

Junction = namedtuple("Junction", ["scenario", "vehicles", "lights"])


def junction_layout(layout="t_junction", center=(0.0, 0.0), arm=120.0, ring_radius=60.0,
                    road_width=10.0, centre_lines=True, green=10.0, yellow=3.0, red=2.0):
    """Preset network, lamps, signal timing and vehicle poses as ready-to-use entries.

    Arms radiate from `center` and share their junction node (required for AI
    pathfinding). Each arm gets a signal 15 m before the junction facing its
    inbound traffic, a boom lamp kerb-side, and -- with `centre_lines` -- a yellow
    centre line that stops 12 m short of the junction box. Opposing arms share a
    green phase (the main line of a T, each axis of a crossroads).

    Returns:
        ``(items, lights, sequences, poses)`` -- feed straight into
        :func:`add_level_content` and :func:`build_signals_lua`.
    """
    if layout not in JUNCTION_LAYOUTS:
        raise ValueError(f"unknown layout {layout!r}; use one of {list(JUNCTION_LAYOUTS)}")
    cx, cy = float(center[0]), float(center[1])
    durations = {"greenTrafficLight": float(green),
                 "yellowTrafficLight": float(yellow),
                 "redTrafficLight": float(red)}
    items, lights, poses = [], [], []

    if layout == "ring_junction":
        # Ring with a signalized branch road on its east side: AI vehicles keep
        # lapping the ring and stop at the junction lights. The branch shares
        # the ring's own start node at (cx + radius, cy); a shared node is a
        # traversable junction, a mid-way crossing is not.
        jx, jy = cx + ring_radius, cy
        stop, lane = 8.0, road_width / 4.0
        items.append(road_item("ring", circle_nodes((cx, cy, 0.0), ring_radius, width=road_width), looped=True))
        items.append(road_item("branch_east", straight_nodes((jx, jy, 0.0), (jx + arm, cy, 0.0), road_width)))
        if centre_lines:
            # markings are not looped: a closed-loop thin decal hangs the load,
            # and the gap lands at the junction where no line belongs anyway
            items.append(road_item("line_ring", circle_nodes((cx, cy, 0.0), ring_radius, width=0.2),
                                   material=DEFAULT_LINE_MATERIAL, drivable=False))
            items.append(road_item("line_branch", straight_nodes((jx + 12.0, cy, 0.0), (jx + arm, cy, 0.0), 0.2),
                                   material=DEFAULT_LINE_MATERIAL, drivable=False))

        def add_signal(name, pos, direction):
            lights.append({"name": name, "pos": pos, "direction": direction,
                           "type": "lightsBasic", "durations": durations})
            items.append(lamp_item("lamp_" + name, pos, direction, name))

        a = stop / ring_radius  # stop-line stand-off as arc angle at the junction
        add_signal("signal_ring_n", (cx + (ring_radius + lane) * math.cos(a), cy - (ring_radius + lane) * math.sin(a), 0.0),
                   (math.sin(a), math.cos(a)))
        add_signal("signal_ring_s", (cx + (ring_radius - lane) * math.cos(a), cy + (ring_radius - lane) * math.sin(a), 0.0),
                   (math.sin(a), -math.cos(a)))
        add_signal("signal_branch", (jx + stop, jy, 0.0), (-1.0, 0.0))

        A = 35.0 / ring_radius  # queue-up points 35 m back along the lanes
        poses.append({"arm": "ring_n", "pos": (cx + (ring_radius + lane) * math.cos(A), cy - (ring_radius + lane) * math.sin(A), 0.0),
                      "outward": (-math.sin(A), -math.cos(A)), "direction": (math.sin(A), math.cos(A))})
        poses.append({"arm": "ring_s", "pos": (cx + (ring_radius - lane) * math.cos(A), cy + (ring_radius - lane) * math.sin(A), 0.0),
                      "outward": (-math.sin(A), math.cos(A)), "direction": (math.sin(A), -math.cos(A))})
        poses.append({"arm": "branch_w", "pos": (jx + 35.0, cy + lane, 0.0),
                      "outward": (1.0, 0.0), "direction": (-1.0, 0.0)})
        sequences = [{"name": "ring_junction_sequence",
                      "phases": [["signal_ring_n", "signal_ring_s"], ["signal_branch"]]}]
        return items, lights, sequences, poses

    arms = {"t_junction": ("w", "e", "s"), "crossroads": ("w", "e", "s", "n")}[layout]
    for name in arms:
        ux, uy = _ARM_UNITS[name]
        outer = (cx + ux * arm, cy + uy * arm, 0.0)
        items.append(road_item(f"arm_{name}", straight_nodes((cx, cy, 0.0), outer, road_width)))
        if centre_lines:
            items.append(road_item(
                f"line_{name}",
                straight_nodes((cx + ux * 12.0, cy + uy * 12.0, 0.0), outer, 0.2),
                material=DEFAULT_LINE_MATERIAL, drivable=False))
        stop = (cx + ux * 15.0, cy + uy * 15.0, 0.0)  # stop line, before the junction
        toward = (-ux, -uy)  # inbound travel direction the signal controls
        signal = f"signal_{name}"
        lights.append({"name": signal, "pos": stop, "direction": toward,
                       "type": "lightsBasic", "durations": durations})
        items.append(lamp_item(f"lamp_{name}", stop, toward, signal))
        poses.append({"arm": name, "pos": (cx + ux * 35.0, cy + uy * 35.0, 0.0),
                      "outward": (ux, uy), "direction": toward})
    if layout == "crossroads":
        phases = [["signal_n", "signal_s"], ["signal_e", "signal_w"]]
    else:
        phases = [["signal_w", "signal_e"], ["signal_s"]]
    sequences = [{"name": f"{layout}_sequence", "phases": phases}]
    return items, lights, sequences, poses


def signalized_junction(bng, level="tech_ground", *, layout="t_junction",
                        center=(0.0, 0.0), arm=120.0, ring_radius=60.0, road_width=10.0,
                        centre_lines=True, green=10.0, yellow=3.0, red=2.0,
                        vehicles=(("ego_vehicle", "etk800"), ("driver_a", "pickup"),
                                  ("driver_b", "suv_netker")),
                        scenario_name="signalized_junction", drive=True):
    """Build a working signalised junction in one call.

    Writes the preset roads and lamps into the level overlay, creates a
    scenario with the vehicles queued on the arms, loads and starts it (the load
    activates the roads), then creates the signal logic in the running level.
    With ``drive=True`` the vehicles get traffic AI and obey the new lights.

    Args:
        layout: ``"ring_junction"``, ``"t_junction"`` or ``"crossroads"`` (see
            :func:`junction_layout`).
        center: Junction centre in world (x, y); flat ground assumed (z=0).
        arm: Metres from junction centre to each road end.
        ring_radius: Ring radius for the ``ring_junction`` layout.
        green/yellow/red: Seconds per colour, shared by every signal.
        vehicles: ``(vid, model)`` pairs queued on the arms (first vehicle per arm,
            then 18 m further out); ignored when ``vehicles=()``.
        drive: Hand the vehicles to the traffic system after start.

    Returns:
        ``Junction(scenario, vehicles, lights)`` -- for :func:`bng.scenario.restart`,
        AI calls, inspection; pass the same level to :func:`remove_junction`
        afterwards to delete everything again.

    Example::

        junction = signalized_junction(bng)  # default T-junction, three AI vehicles
    """
    from beamngpy import Scenario, Vehicle

    items, lights, sequences, poses = junction_layout(
        layout, center, arm=arm, ring_radius=ring_radius, road_width=road_width,
        centre_lines=centre_lines, green=green, yellow=yellow, red=red)
    add_level_content(bng, level, items)
    scenario = Scenario(level, scenario_name, description=f"{layout} built by procedural_roads")
    spawned = []
    for i, spec in enumerate(vehicles):
        vid, model = spec[0], spec[1]
        plate = spec[2] if len(spec) > 2 else None
        pose = poses[i % len(poses)]
        back = 18.0 * (i // len(poses))
        pos = (pose["pos"][0] + pose["outward"][0] * back,
               pose["pos"][1] + pose["outward"][1] * back, 0.0)
        veh = Vehicle(vid, model=model, license=plate)
        scenario.add_vehicle(veh, pos=pos, rot_quat=vehicle_yaw_quat(*pose["direction"]),
                             safe_spawn=True)
        spawned.append(veh)
    scenario.make(bng)
    # the level reload activates the new roads and lamps
    bng.scenario.load(scenario, precompile_shaders=False)
    bng.scenario.start()
    bng.control.resume()
    if lights:
        bng.traffic_signals.create(lights, sequences)
    if drive and spawned:
        bng.traffic.start(spawned)  # vehicles now stop at red and go on green
    return Junction(scenario=scenario, vehicles=spawned, lights=lights)


def remove_junction(bng, level="tech_ground"):
    """Delete overlay content written by :func:`signalized_junction` /
    :func:`add_level_content` and unload the signal logic (spawned vehicles of that
    scenario stay until the next level load)."""
    clear_level_content(bng, level)
    bng.control.queue_lua_command("core_trafficSignals.setupSignals(nil)", response=True)

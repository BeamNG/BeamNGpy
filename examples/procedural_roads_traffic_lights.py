"""Live example: a signalized junction you build in one call - pure BeamNGpy API.

Everything is generated from the CONFIG block with the friendly API only
(no hand-written Lua, no node lists, no signals.json schema):

* beamngpy.tools.procedural_roads.signalized_junction writes the roads, centre
  lines and signal lamps into the level overlay, creates the lights and the
  junction sequence, and spawns AI vehicles that stop at red and go on green all
  by themselves - they keep circling the ring while you watch
* LAYOUT = "custom" builds the same kind of network from the procedural_roads
  blocks: shared-node roads, lamps, lights and a sequence
* beamngpy.tools.procedural_roads.remove_junction deletes everything again

Requires BeamNGpy with beamngpy.tools.procedural_roads (dev) and a simulator
>= v0.40.5. Run (connects to a simulator on localhost:25252, else launches the
default configured installation):

    python examples/procedural_roads_traffic_lights.py
"""
from __future__ import annotations

import time
import warnings

from beamngpy import BeamNGpy, Scenario, Vehicle, set_up_simple_logging
from beamngpy.tools import procedural_roads

# silence BeamNGpy-internal socket/log-handle ResourceWarnings (harmless)
warnings.filterwarnings("ignore", category=ResourceWarning)

# ---------------------------------------------------------------- CONFIG ----

LEVEL = "tech_ground"
LAYOUT = "ring_junction"  # "t_junction" / "crossroads" / "ring_junction" / "custom"
CENTER = (780.0, 730.0)  # flat open ground, away from the default spawns
TIMINGS = {"green": 10.0, "yellow": 3.0, "red": 2.0}  # seconds per colour
VEHICLES = (("ego", "etk800", "API"), ("npc_b", "pickup", "AP2"), ("npc_c", "etk800", "AP3"))
WATCH_SECONDS = 210  # watch the vehicles lap the junction (3.5 min), live states printed
CUSTOM_ARM = 60.0  # custom T-junction arm length, metres

# ------------------------------------------------------------- example ------


def custom_layout(center, arm, timings):
    """T-junction from the procedural_roads blocks: three arms share the centre node."""
    cx, cy = float(center[0]), float(center[1])
    durations = {
        "greenTrafficLight": float(timings["green"]),
        "yellowTrafficLight": float(timings["yellow"]),
        "redTrafficLight": float(timings["red"]),
    }
    lights = [
        {"name": "light_w", "pos": (cx - 8.0, cy, 0.0), "direction": (1.0, 0.0),
         "durations": durations},
        {"name": "light_e", "pos": (cx + 8.0, cy, 0.0), "direction": (-1.0, 0.0),
         "durations": durations},
        {"name": "light_n", "pos": (cx, cy + 8.0, 0.0), "direction": (0.0, -1.0),
         "durations": durations},
    ]
    sequences = [{"name": "custom_seq", "phases": [["light_w", "light_e"], ["light_n"]]}]
    items = [
        procedural_roads.road_item("arm_w", procedural_roads.straight_nodes((cx - arm, cy, 0.0), (cx, cy, 0.0))),
        procedural_roads.road_item("arm_e", procedural_roads.straight_nodes((cx, cy, 0.0), (cx + arm, cy, 0.0))),
        procedural_roads.road_item("arm_n", procedural_roads.straight_nodes((cx, cy, 0.0), (cx, cy + arm, 0.0))),
        procedural_roads.lamp_item("lamp_w", (cx - 8.0, cy, 0.0), (1.0, 0.0), "light_w"),
        procedural_roads.lamp_item("lamp_e", (cx + 8.0, cy, 0.0), (-1.0, 0.0), "light_e"),
        procedural_roads.lamp_item("lamp_n", (cx, cy + 8.0, 0.0), (0.0, -1.0), "light_n"),
    ]
    poses = [
        {"pos": (cx - 35.0, cy, 0.0), "direction": (1.0, 0.0)},
        {"pos": (cx + 35.0, cy, 0.0), "direction": (-1.0, 0.0)},
        {"pos": (cx, cy + 35.0, 0.0), "direction": (0.0, -1.0)},
    ]
    return items, lights, sequences, poses


def spawn_custom(bng, items, lights, sequences, poses):
    procedural_roads.add_level_content(bng, LEVEL, items)
    scenario = Scenario(LEVEL, "custom_layout")
    vehicles = []
    for i, spec in enumerate(VEHICLES):
        vid, model = spec[0], spec[1]
        plate = spec[2] if len(spec) > 2 else None
        pose = poses[i % len(poses)]
        veh = Vehicle(vid, model=model, license=plate)
        scenario.add_vehicle(
            veh, pos=pose["pos"], rot_quat=procedural_roads.vehicle_yaw_quat(*pose["direction"]),
            safe_spawn=True,
        )
        vehicles.append(veh)
    scenario.make(bng)
    bng.scenario.load(scenario)
    bng.scenario.start()
    bng.control.resume()
    bng.traffic_signals.create(lights, sequences)
    bng.traffic.start(vehicles)
    return vehicles, lights


def main() -> None:
    set_up_simple_logging()

    bng = BeamNGpy("localhost", 25252, socket_timeout=240)
    bng = bng.open(launch=True)  # connect to a running simulator, else launch one

    if LAYOUT == "custom":
        items, lights, sequences, poses = custom_layout(CENTER, CUSTOM_ARM, TIMINGS)
        vehicles, lights = spawn_custom(bng, items, lights, sequences, poses)
        print("\nCreated signals:", ", ".join(light["name"] for light in lights))
        names = {light["name"] for light in lights}
    else:
        # One call: ring + branch roads, centre lines, lamps, signal logic,
        # scenario and AI vehicles. The scenario load activates the generated
        # roads, so the signals bind to them right away.
        junction = procedural_roads.signalized_junction(
            bng, LEVEL, layout=LAYOUT, center=CENTER, vehicles=VEHICLES, **TIMINGS
        )
        print("\nCreated signals:", ", ".join(light["name"] for light in junction.lights))
        names = {light["name"] for light in junction.lights}

    # Watch: npc_b and npc_c drive on traffic AI; ego stays manual
    # (player vehicle). Live lamp states are printed.
    deadline = time.monotonic() + WATCH_SECONDS
    while time.monotonic() < deadline:
        states = "  ".join(
            f"{inst['name'].replace('signal_', '').replace('light_', '')}={inst['state'].replace('TrafficLight', '')}"
            for inst in bng.traffic_signals.list_instances()
            if inst["name"] in names
        )
        print(f" {states}", flush=True)
        time.sleep(3)

    input("Press Enter to exit...")
    try:
        procedural_roads.remove_junction(bng, LEVEL)
    except Exception:
        print("cleanup failed; leftover files under <userpath>/levels/" + LEVEL + "/main/MissionGroup/")
    bng.quit_on_close = bng.process is not None  # only close a simulator we launched
    bng.close()


if __name__ == "__main__":
    main()

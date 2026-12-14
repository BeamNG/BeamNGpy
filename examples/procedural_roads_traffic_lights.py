"""Live example: a signalized junction you build in one call - pure BeamNGpy API.

Everything is generated from the CONFIG block with the friendly API only
(no hand-written Lua, no node lists, no signals.json schema):

* beamngpy.tools.procedural_roads.signalized_junction writes the roads, centre
  lines and signal lamps into the level overlay, creates the lights and the
  junction sequence, and spawns AI cars that stop at red and go on green all
  by themselves - they keep circling the ring while you watch
* bng.traffic_signals.set_instance_strict_state - live control / verification
* beamngpy.tools.procedural_roads.remove_junction deletes everything again

Requires BeamNGpy with beamngpy.tools.procedural_roads (dev) and a simulator
>= v0.40.5. Run (connects to a simulator on localhost:25252, else launches the
default configured installation):

    python examples/procedural_roads_traffic_lights.py
"""
from __future__ import annotations

import time
import warnings

from beamngpy import BeamNGpy, set_up_simple_logging
from beamngpy.tools import procedural_roads 

# silence BeamNGpy-internal socket/log-handle ResourceWarnings (harmless)
warnings.filterwarnings("ignore", category=ResourceWarning)

# ---------------------------------------------------------------- CONFIG ----

LEVEL = "tech_ground"
LAYOUT = "ring_junction"  # ring with a signalized branch; also "t_junction" / "crossroads"
CENTER = (780.0, 730.0)  # flat open ground, away from the default spawns
TIMINGS = {"green": 10.0, "yellow": 3.0, "red": 2.0}  # seconds per colour
CARS = (("ego", "etk800", "API"), ("npc_b", "pickup", "AP2"), ("npc_c", "etk800", "AP3"))
WATCH_SECONDS = 210  # watch the cars lap the junction (3.5 min), live states printed
FREEZE_LIGHT = "signal_branch"  # the branch approach gets frozen red
FREEZE_SECONDS = 10  # how long the forced red lasts

# ------------------------------------------------------------- example ------


def main() -> None:
    set_up_simple_logging()

    bng = BeamNGpy("localhost", 25252, socket_timeout=240)
    bng = bng.open(launch=True)  # connect to a running simulator, else launch one

    # 1. One call: ring + branch roads, centre lines, lamps, signal logic,
    #    scenario and AI cars. The scenario load activates the generated
    #    roads, so the signals bind to them right away.
    junction = procedural_roads.signalized_junction(
        bng, LEVEL, layout=LAYOUT, center=CENTER, cars=CARS, **TIMINGS
    )
    print("\nCreated signals:", ", ".join(light["name"] for light in junction.lights))

    # 2. Watch: npc_b and npc_c lap the ring on traffic AI; ego stays manual
    #    (player car). Live lamp states are printed.
    names = {light["name"] for light in junction.lights}
    names = {light["name"] for light in junction.lights}
    deadline = time.monotonic() + WATCH_SECONDS
    while time.monotonic() < deadline:
        states = "  ".join(
            f"{inst['name'].replace('signal_', '')}={inst['state'].replace('TrafficLight', '')}"
            for inst in bng.traffic_signals.list_instances()
            if inst["name"] in names
        )
        print(f" {states}", flush=True)
        time.sleep(3)

    # 3. Live override: freeze the branch red, watch its queue build up, then
    #    release it back to the automatic sequence.
    bng.traffic_signals.set_instance_strict_state(FREEZE_LIGHT, 3)
    print(f"\nOverride: {FREEZE_LIGHT} forced RED for {FREEZE_SECONDS} s...", flush=True)
    time.sleep(FREEZE_SECONDS)
    bng.traffic_signals.set_instance_strict_state(FREEZE_LIGHT, None)
    print("Override cleared; back to the automatic sequence.", flush=True)

    # 4. The only break: Enter exits, deleting the junction (overlay files and
    #    signal logic) and closing the simulator we launched.
    input("Press Enter to exit...")
    try:
        procedural_roads.remove_junction(bng, LEVEL)
    except Exception:
        print("cleanup failed; leftover files under <userpath>/levels/" + LEVEL + "/main/MissionGroup/")
    bng.quit_on_close = bng.process is not None  # only close a simulator we launched
    bng.close()


if __name__ == "__main__":
    main()

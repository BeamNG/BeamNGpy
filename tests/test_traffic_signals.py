from __future__ import annotations

import time
import uuid

from beamngpy import BeamNGpy, Scenario, Vehicle
from beamngpy.tools.tech_ground_util import add_simple_road_network, clear_tech_ground
from tests.helpers import using_timeout

# On the generated network's loop, west leg north of the signal-controlled T
# junction at (260, 128).
_SPAWN_POS = (260.0, 150.0, 0.0)


def test_traffic_signals_api(beamng: BeamNGpy) -> None:
    rid = uuid.uuid4().hex[:8]
    with using_timeout(beamng, 240) as bng:
        # Writes roads/signals into the level folder; the scenario load below is
        # the level reload that picks them up.
        add_simple_road_network(bng)
        try:
            scenario = Scenario("tech_ground", f"ts_{rid}")
            vehicle = Vehicle(f"ego_{rid}", model="etk800", license="TS1")
            scenario.add_vehicle(
                vehicle,
                pos=_SPAWN_POS,
                safe_spawn=True,
            )
            scenario.make(bng)
            bng.scenario.load(scenario, precompile_shaders=False)
            bng.scenario.start()
            bng.control.resume()

            deadline = time.monotonic() + 180
            while time.monotonic() < deadline:
                if vehicle.vid in bng.get_current_vehicles_info(include_config=False):
                    vehicle.connect(bng)
                    break
                time.sleep(0.35)
            else:
                raise TimeoutError(f"{vehicle.vid!r} not spawned")

            ts = bng.traffic_signals
            name = ts.list_instances()[0]["name"]

            assert ts.get_map_node_signals()
            editor = ts.get_editor_signals(name)
            assert editor["controller"]["states"]
            assert ts.get_timing_snapshot()["controllers"]

            light = ts.get_traffic_light(name, distance_m=12.0)
            vehicle.teleport(light["pos"], light["rot"], reset=True)

            assert ts.set_instance_strict_state(name, 1)["after"]["state"]
            assert ts.set_instance_strict_state(name, None)["after"]["state"]

            ctrl = editor["controller"]
            old = float(ctrl["states"][0]["duration"])
            ts.set_controller_state_duration(ctrl["name"], 1, old + 0.25)
            assert abs(
                float(ts.get_editor_signals(name)["controller"]["states"][0]["duration"]) - (old + 0.25)
            ) < 1e-3
            ts.set_controller_state_duration(ctrl["name"], 1, old)
        finally:
            clear_tech_ground(bng)


def test_custom_traffic_signals_api(beamng: BeamNGpy) -> None:
    rid = uuid.uuid4().hex[:8]
    name = f"custom_signal_{rid}"
    with using_timeout(beamng, 240) as bng:
        add_simple_road_network(bng)
        try:
            scenario = Scenario("tech_ground", f"cst_{rid}")
            vehicle = Vehicle(f"ego_{rid}", model="etk800", license="TS2")
            scenario.add_vehicle(vehicle, pos=(400.0, 118.0, 0.0))
            scenario.make(bng)
            bng.scenario.load(scenario, precompile_shaders=False)
            bng.scenario.start()
            bng.control.resume()

            ts = bng.traffic_signals
            result = ts.add_custom_signals(
                f"custom_{rid}",
                [{
                    "name": name,
                    "pos": (600.0, 118.0, 0.0),
                    "dir": (1.0, 0.0, 0.0),
                    "shape": "/art/shapes/objects/s_trafficlight_boom_sn.dae",
                    "object_pos": (600.0, 124.0, 0.0),
                }],
                cycle=[
                    ("greenTrafficLight", 10.0),
                    ("yellowTrafficLight", 3.0),
                    ("redTrafficLight", 2.0),
                ],
            )
            assert {row["name"] for row in result["instances"]} == {name}
            assert result["missing"] == []
            assert result["createdObjects"] == 1

            assert ts.get_map_node_signals()  # bound to the spur road's nodes
            editor = ts.get_editor_signals(name)
            assert editor["controller"]["name"] == f"custom_{rid}_phase0"
            assert ts.set_instance_strict_state(name, 1)["after"]["state"]

            ts.clear_custom_signals()
            restored = {row["name"] for row in ts.list_instances()}
            assert restored == {"rn_signal_north", "rn_signal_south", "rn_signal_branch"}
        finally:
            clear_tech_ground(bng)

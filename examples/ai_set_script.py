"""
Minimal example: built-in AI replays a time-stamped path via ``Vehicle.ai.drive(ScriptRecording(...))``.

Each node is ``{"x": ..., "y": ..., "z": ..., "t": ...}``. Speed comes from the
timestamps, and ``cling=True`` projects node ``z`` onto the ground surface. To save
or author a script JSON file manually, wrap the node list in a dict under ``"path"``
(``{"path": [...]}``) and load it with ``AIPath.load("my_script.json")``.

Compare:

* ``ai_set_line.py`` — ``DrivePath`` with world-space positions and speeds (no timestamps).
* ``ai_waypoints.py`` — named navgraph waypoints via ``WaypointRoute``.
"""

import numpy as np

from beamngpy import BeamNGpy, Scenario, ScriptRecording, Vehicle, set_up_simple_logging


def main():
    set_up_simple_logging()

    beamng = BeamNGpy("localhost", 25252)
    beamng.open(launch=True)

    orig = (-769.1, 400.8, 142.8)
    script = []
    points = []
    sphere_coordinates = []
    sphere_radii = []
    sphere_colors = []

    for i in range(2400):
        node = {
            # Calculate the position as a sine curve. The z-coordinate is not
            # computed because ``cling=True`` projects the path onto the ground.
            "x": float(4 * np.sin(np.radians(i)) + orig[0]),
            "y": float(i * 0.2 + orig[1]),
            "z": orig[2],
            # Calculate timestamps so the speed between points varies sinusoidally.
            "t": float((2 * i + (np.abs(np.sin(np.radians(i)))) * 64) / 64),
        }
        script.append(node)
        points.append((node["x"], node["y"], node["z"]))
        if i % 10 == 0:
            sphere_coordinates.append((node["x"], node["y"], node["z"]))
            sphere_radii.append(float(np.abs(np.sin(np.radians(i))) * 0.25))
            sphere_colors.append((float(np.sin(np.radians(i))), 0.0, 0.0, 0.8))

    recording = ScriptRecording(nodes=script, cling=True, reset_mode="never")

    scenario = Scenario("west_coast_usa", "ai_sine")
    vehicle = Vehicle("ego_vehicle", model="etk800", license="AI")
    scenario.add_vehicle(vehicle, *recording.spawn_pose)
    scenario.make(beamng)

    beamng.control.pause()
    beamng.settings.set_deterministic(60)
    beamng.scenario.load(scenario)
    beamng.scenario.start()

    sphere_ids = beamng.debug.add_spheres(sphere_coordinates, sphere_radii, sphere_colors, cling=True, offset=0.1)
    poly_id = beamng.debug.add_polyline(points, (0, 0, 0, 0.1), cling=True, offset=0.1)
    print("Initial spawn pose:", recording.spawn_pose)
    vehicle.ai.drive(recording)

    for _ in range(65):
        beamng.control.step(60)

    beamng.debug.remove_spheres(sphere_ids)
    beamng.debug.remove_polyline(poly_id)
    beamng.control.resume()
    beamng.disconnect()
    print("Scenario finished!")
    input("Press Enter to exit...")


if __name__ == "__main__":
    main()

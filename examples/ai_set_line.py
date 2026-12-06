"""
Minimal example: built-in AI follows a world-space drive path via ``Vehicle.ai.drive(DrivePath(...))``.

Each :class:`~beamngpy.DrivePathNode` defines ``pos=(x, y, z)``, optional ``width``, and
``speed_limit`` (keeps obstacle avoidance active) or ``target_speed``. This does **not** use
the navgraph—use it on off-road terrain or procedural roads. Manually authored JSON files
follow ``{"path": [{"x": ..., "y": ..., "z": ..., "vl": ...}, ...]}`` and load via
``AIPath.load("my_path.json")``.

Compare:

* ``ai_set_script.py`` — ``ScriptRecording`` with ``x, y, z, t`` (time-stamped path).
* ``ai_waypoints.py`` — named navgraph waypoints via ``WaypointRoute``.
"""

from beamngpy import BeamNGpy, DrivePath, DrivePathNode, Scenario, Vehicle, set_up_simple_logging

LINE_SPEED_M_S = 12.0
STEP_M = 15.0
LENGTH_M = 120.0


def build_drive_path() -> DrivePath:
    nodes = [
        DrivePathNode(pos=(0.0, float(y), 0.0), width=6.0, speed_limit=LINE_SPEED_M_S)
        for y in range(0, int(LENGTH_M) + 1, int(STEP_M))
    ]
    return DrivePath(nodes=nodes, cling=True)


def main():
    set_up_simple_logging()

    beamng = BeamNGpy("localhost", 25252)
    beamng.open(launch=True)

    drive_path = build_drive_path()
    scenario = Scenario("tech_ground", "ai_drive_path_demo")
    vehicle = Vehicle("ego", model="etk800", license="AI")
    scenario.add_vehicle(vehicle, *drive_path.spawn_pose)
    scenario.make(beamng)

    beamng.settings.set_deterministic(60)
    beamng.control.pause()
    beamng.scenario.load(scenario)
    beamng.scenario.start()

    vehicle.ai.drive(drive_path)

    for _ in range(80):
        beamng.control.step(60)

    beamng.control.resume()
    beamng.disconnect()
    print("Finished ai_set_line demo.")
    input("Press Enter to exit...")


if __name__ == "__main__":
    main()

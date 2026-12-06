"""
World Editor / ScriptAI recording, loading, and replay example using ``AIPath`` and ``vehicle.ai.drive``:

* ``vehicle.ai.start_recording`` / ``stop_recording`` — record time (``t``), speed (``v``), or 20 Hz trajectory paths
* ``AIPath.load`` — load World Editor or manually authored ``{"path": [...]}`` JSON files (exposing ``spawn_pose``)
* ``vehicle.ai.drive`` — polymorphic execution for both ``ScriptRecording`` and ``DrivePath``

Also plays shipped editor samples ``data/t_based_scriptAI.json`` and
``data/v_based_scriptAI.json`` on ``smallgrid``.
"""

from pathlib import Path

from beamngpy import AIPath, BeamNGpy, Scenario, ScriptRecording, Vehicle, set_up_simple_logging

SCRIPT_DIR = Path(__file__).parent.resolve()
T_BASED = SCRIPT_DIR / "data" / "t_based_scriptAI.json"
V_BASED = SCRIPT_DIR / "data" / "v_based_scriptAI.json"


def play_path(bng: BeamNGpy, vehicle: Vehicle, path: AIPath, label: str, **overrides):
    kind = "t-based ScriptRecording" if isinstance(path, ScriptRecording) else "v-based DrivePath"
    print(f"Playing {label} ({kind}, overrides={overrides})", flush=True)
    vehicle.teleport(*path.spawn_pose)
    vehicle.ai.drive(path, **overrides)
    for _ in range(80):
        bng.control.step(60)


def main():
    set_up_simple_logging()

    bng = BeamNGpy("localhost", 25252)
    bng.open(launch=True)

    t_sample = AIPath.load(T_BASED)
    scenario = Scenario("smallgrid", "script_ai_editor_demo")
    vehicle = Vehicle("ego", model="etk800", license="SCRIPT")
    scenario.add_vehicle(vehicle, *t_sample.spawn_pose, safe_spawn=True)
    scenario.make(bng)

    bng.settings.set_deterministic(60)
    bng.control.pause()
    bng.scenario.load(scenario)
    bng.scenario.start()

    # mode="time" writes timestamped ``t`` nodes; "speed" writes ``v`` nodes; "trajectory" adds 20 Hz samples
    recording_name = "script_ai_record_import_replay.json"
    vehicle.ai.start_recording(mode="time")
    vehicle.control(throttle=0.3, steering=0.0, brake=0.0)
    for _ in range(40):
        bng.control.step(60)
    vehicle.control(throttle=0.0, steering=0.0, brake=0.5)
    for _ in range(10):
        bng.control.step(60)
    recorded = vehicle.ai.stop_recording(recording_name)

    play_path(bng, vehicle, recorded, recording_name, start_delay=1.0)
    play_path(bng, vehicle, t_sample, T_BASED.name)
    play_path(bng, vehicle, AIPath.load(V_BASED), V_BASED.name)

    bng.control.resume()
    bng.disconnect()
    print("Scenario finished!", flush=True)
    input("Press Enter to exit...")


if __name__ == "__main__":
    main()

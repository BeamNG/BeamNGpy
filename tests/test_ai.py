from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Iterator

import numpy as np
import pytest

from beamngpy import AIPath, AISetup, DrivePath, ScriptRecording, Vehicle, WaypointRoute
from beamngpy.logging import BNGError, BNGValueError
from beamngpy.misc.quat import compute_rotation_matrix, dir_up_to_quat, y_forward_to_spawn_quat
from beamngpy.sensors import Electrics

from tests.helpers import loaded_scenario, restart_vehicles

SCRIPT_DATA = Path(__file__).resolve().parent.parent / "examples" / "data"


# --- Offline tests (no simulator required) ---


def test_offline_path_loading_and_manual_json(tmp_path: Path):
    t_path = AIPath.load(SCRIPT_DATA / "t_based_scriptAI.json")
    assert isinstance(t_path, ScriptRecording)
    pos, rot = t_path.spawn_pose
    assert len(pos) == 3 and len(rot) == 4
    assert math.isclose(sum(c * c for c in rot), 1.0, rel_tol=1e-5)

    v_path = AIPath.load(SCRIPT_DATA / "v_based_scriptAI.json")
    assert isinstance(v_path, DrivePath)
    script_nodes, has_vl = v_path._to_lua_script()
    assert len(script_nodes) >= 2 and "v" in script_nodes[0] and has_vl is False

    track_file = tmp_path / "sample.track.json"
    track_file.write_text(
        json.dumps(
            {
                "levelName": "hirochi_raceway",
                "vehicle": "vivace",
                "startDelay": 1.25,
                "timeOffset": 0.5,
                "recording": {
                    "externalForce": False,
                    "path": [{"x": 0.0, "y": 0.0, "z": 0.2, "t": 0.0}, {"x": 0.0, "y": 10.0, "z": 0.2, "t": 1.0}],
                    "samples": [[0.0, 0.0, 0.0, 0.5, 0.0, 10.0, 0.0]],
                },
            }
        ),
        encoding="utf-8",
    )
    rec = AIPath.load(track_file)
    assert isinstance(rec, ScriptRecording)
    assert rec.map_name == "hirochi_raceway"
    assert rec.vehicle_model == "vivace"
    assert rec.start_delay == 1.25
    assert rec.time_offset == 0.5
    assert rec.samples is not None and len(rec.samples) == 1

    # Hand-authored {"path": [...]} without "t" (speed limit or plain XYZ) loads as DrivePath
    vl_file = tmp_path / "manual_vl.json"
    vl_file.write_text(json.dumps({"path": [{"x": 0, "y": 0, "z": 0, "vl": 14.0}, {"x": 0, "y": 20, "z": 0, "vl": 14.0}]}), encoding="utf-8")
    vl_path = AIPath.load(vl_file)
    assert isinstance(vl_path, DrivePath)
    _, vl_flag = vl_path._to_lua_script()
    assert vl_flag is True

    xyz_file = tmp_path / "manual_xyz.json"
    xyz_file.write_text(json.dumps({"path": [{"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 20, "z": 0}]}), encoding="utf-8")
    assert isinstance(AIPath.load(xyz_file), DrivePath)

    bare_array = tmp_path / "bare_array.json"
    bare_array.write_text(json.dumps([{"x": 0, "y": 0, "z": 0, "t": 0.0}]), encoding="utf-8")
    with pytest.raises(BNGValueError, match="expected JSON object"):
        AIPath.load(bare_array)

    cam_file = tmp_path / "cam.camPath.json"
    cam_file.write_text(json.dumps({"markers": [{"pos": [0, 0, 0]}]}), encoding="utf-8")
    with pytest.raises(BNGValueError, match="Camera Path"):
        AIPath.load(cam_file)

    dp_file = tmp_path / "dp_offline.json"
    dp_file.write_text(json.dumps({"tool": "Drive Path Spline", "mapName": "smallgrid", "splines": []}), encoding="utf-8")
    with pytest.raises(BNGValueError, match="requires a connected BeamNGpy instance"):
        AIPath.load(dp_file)


def test_sloped_road_quaternion_preserves_surface_normal():
    pitch = math.radians(22.0)
    fwd = np.array([0.0, math.cos(pitch), math.sin(pitch)])
    up = np.array([0.0, -math.sin(pitch), math.cos(pitch)])
    # Traffic Manager stores +Y=fwd, +Z=up: pure +pitch rotation around X
    q_tm = (math.sin(pitch * 0.5), 0.0, 0.0, math.cos(pitch * 0.5))

    q_spawn = y_forward_to_spawn_quat(q_tm)
    rot_mat = compute_rotation_matrix(q_spawn)
    # Columns of R map local axes (+X, +Y, +Z) to world; BeamNG vehicle has -Y=fwd, +Z=up
    assert np.allclose(rot_mat[:, 2], up, atol=1e-5)
    assert np.allclose(-rot_mat[:, 1], fwd, atol=1e-5)

    q_dir = dir_up_to_quat(tuple(fwd), tuple(up))  # type: ignore[arg-type]
    rot_dir = compute_rotation_matrix(q_dir)
    assert np.allclose(rot_dir[:, 2], up, atol=1e-5)
    assert np.allclose(-rot_dir[:, 1], fwd, atol=1e-5)


# --- Live simulator tests ---


@pytest.fixture(scope="module")
def ai_sim_scene(beamng) -> Iterator[tuple]:
    ego = Vehicle("ego", model="etk800")
    with loaded_scenario(
        beamng,
        level="smallgrid",
        name="ai_refactor_live_test",
        label="AI refactor live test",
        vehicles=[(ego, {"pos": (0, 0, 0), "safe_spawn": True})],
        precompile_shaders=False,
        pause=True,
    ) as (bng, scenario):
        bng.settings.set_deterministic(60)
        bng.settings.remove_step_limit()
        yield bng, scenario, ego


@pytest.fixture(autouse=True)
def _reset_ego(request):
    if "ai_sim_scene" not in request.fixturenames:
        return
    bng, _scenario, ego = request.getfixturevalue("ai_sim_scene")
    ego.ai.stop(brake=False)
    restart_vehicles(bng, ego)


def test_configure_persistence_roam_and_stop(ai_sim_scene):
    bng, _scenario, ego = ai_sim_scene

    ego.ai.configure(aggression=0.72, avoid_cars=True, drive_in_lane=True, speed=19.5, speed_mode="limit")
    st = ego.ai.get_state()
    assert st.aggression == pytest.approx(0.72)
    assert st.avoid_cars == "on"
    assert st.drive_in_lane is True
    assert st.speed == pytest.approx(19.5)
    assert st.speed_mode == "limit"

    # Driving a drive path without overrides preserves sticky planner settings
    drive_path = DrivePath([(0.0, 0.0, 0.2), (0.0, 30.0, 0.2), (0.0, 60.0, 0.2)], width=6.0, cling=True)
    ego.ai.drive(drive_path)
    bng.control.step(5, wait=True)
    st_after = ego.ai.get_state()
    assert st_after.aggression == pytest.approx(0.72)
    assert st_after.avoid_cars == "on"
    assert st_after.drive_in_lane is True
    assert st_after.speed == pytest.approx(19.5)
    assert st_after.speed_mode == "limit"

    # Traffic roam enforces native legal speed mode and lane keeping
    ego.ai.roam("traffic")
    bng.control.step(5, wait=True)
    st_traffic = ego.ai.get_state()
    assert st_traffic.mode == "traffic"
    assert st_traffic.speed_mode == "legal"
    assert st_traffic.drive_in_lane is True

    ego.ai.stop(brake=False)
    bng.control.step(5, wait=True)
    st_stop = ego.ai.get_state()
    assert st_stop.mode == "disabled"
    assert st_stop.is_driving is False


def test_target_modes_and_missing_target_validation(ai_sim_scene):
    bng, _scenario, ego = ai_sim_scene

    with pytest.raises(BNGValueError, match="ghost_vehicle_999"):
        ego.ai.chase("ghost_vehicle_999")

    npc = Vehicle("target_npc", model="etk800")
    bng.vehicles.spawn(npc, pos=(0.0, 45.0, 0.2), rot_quat=(0.0, 0.0, 0.0, 1.0), auto_enter=False)
    try:
        ego.ai.chase(npc, aggression=0.95)
        bng.control.step(5, wait=True)
        st = ego.ai.get_state()
        assert st.mode == "chase"
        assert st.target_name == "target_npc"
        assert st.aggression == pytest.approx(0.95)

        ego.ai.follow(npc)
        bng.control.step(5, wait=True)
        assert ego.ai.get_state().mode == "follow"

        ego.ai.flee(npc)
        bng.control.step(5, wait=True)
        assert ego.ai.get_state().mode == "flee"
    finally:
        bng.vehicles.despawn(npc)


def test_drive_path_unpack_delay_and_vfs_race_json(ai_sim_scene, tmp_path: Path):
    bng, _scenario, ego = ai_sim_scene

    dp_data = {
        "tool": "Drive Path Spline",
        "mapName": "smallgrid",
        "splines": [
            {
                "name": "delayed_corridor",
                "id": "sp_1",
                "isEnabled": True,
                "isFreeMode": True,
                "isVehicleLink": True,
                "linkVehId": 999999,
                "delayTime": 0.6,
                "routeSpeed": 25.0,
                "routeSpeedMode": "off",
                "aggression": 0.6,
                "numLaps": 1,
                "isAvoidCars": True,
                "isDriveInLane": False,
                "isLoop": False,
                "startingNode": 1,
                "speedProfileMode": 2,
                "nodes": [
                    {"x": 0.0, "y": 0.0, "z": 0.2},
                    {"x": 0.0, "y": 25.0, "z": 0.2},
                    {"x": 0.0, "y": 55.0, "z": 0.2},
                ],
                "widths": [6.0, 6.0, 6.0],
                "vels": [15.0, 15.0, 15.0],
                "velLimits": [15.0, 15.0, 15.0],
                "velLimitsEnabled": [True, True, True],
            }
        ],
    }
    dp_file = tmp_path / "delayed_dp.json"
    dp_file.write_text(json.dumps(dp_data), encoding="utf-8")

    ego.sensors.poll()
    p0 = np.array(ego.sensors["state"]["pos"])

    # 1-line editor file execution on running vehicle
    ego.ai.drive(dp_file)

    # During first 0.25s (15 steps @ 60 Hz), 0.6s delay has not elapsed yet
    bng.control.step(15, wait=True)
    ego.sensors.poll()
    p_mid = np.array(ego.sensors["state"]["pos"])
    assert np.linalg.norm(p_mid[:2] - p0[:2]) < 0.5

    # Step past the 0.6s delay (another 240 steps = 4.0s) -> vehicle drives along spline
    bng.control.step(240, wait=True)
    ego.sensors.poll()
    p_end = np.array(ego.sensors["state"]["pos"])
    assert np.linalg.norm(p_end[:2] - p0[:2]) > 3.0
    assert ego.ai.get_state().speed_mode == "legal"

    # Load shipped .race.json directly from BeamNG VFS
    race_path = AIPath.load("/gameplay/missions/tech_ground/timeTrial/001-unitTest/race.race.json", bng)
    assert isinstance(race_path, (DrivePath, WaypointRoute))
    r_pos, r_rot = race_path.spawn_pose
    assert len(r_pos) == 3 and len(r_rot) == 4


def test_trajectory_recording_and_sanitized_state(ai_sim_scene, tmp_path: Path):
    bng, _scenario, ego = ai_sim_scene

    ego.ai.start_recording(mode="trajectory")
    ego.control(throttle=0.5, steering=0.0, brake=0.0)
    bng.control.step(120, wait=True)
    ego.control(throttle=0.0, steering=0.0, brake=0.6)
    bng.control.step(30, wait=True)

    out_track = tmp_path / "captured.track.json"
    rec = ego.ai.stop_recording(out_track)
    assert out_track.is_file()
    assert isinstance(rec, ScriptRecording)
    assert rec.samples is not None and len(rec.samples) > 5

    restart_vehicles(bng, ego)
    ego.sensors.poll()
    start_pos = np.array(ego.sensors["state"]["pos"])

    ego.ai.drive(rec)
    bng.control.step(20, wait=True)
    state = ego.ai.get_state()
    assert state.is_driving is True
    assert state.script_state is not None
    assert isinstance(state.script_state.get("targetPos"), list)

    bng.control.step(100, wait=True)
    ego.sensors.poll()
    end_pos = np.array(ego.sensors["state"]["pos"])
    assert np.linalg.norm(end_pos - start_pos) > 1.5

    ego.ai.stop(brake=True)


def test_linear_aisetup_live_and_scenario_add_ai_setup(ai_sim_scene, tmp_path: Path):
    bng, scenario, ego = ai_sim_scene

    # Shipped Traffic Manager config parses cleanly (level, vehicles, poses, skipping non-AI entries)
    shipped_setup = AISetup.load(SCRIPT_DATA / "traffic_config_ex.json", bng)
    assert shipped_setup.level == "italy"
    assert "etk" in shipped_setup.vehicles and "etk" in shipped_setup.poses

    tm_data = {
        "level": "smallgrid",
        "name": "LiveSetupDemo",
        "vehicles": [
            {
                "name": "ego",
                "model": "etk800",
                "config": "",
                "vehType": "Car",
                "locked": False,
                "home": {"pos": [0.0, 0.0, 0.2], "rot": [0.0, 0.0, 0.0, 1.0]},
                "aiType": "script",
                "aiMode": "traffic",
                "aiData": {"scriptFile": str(SCRIPT_DATA / "v_based_scriptAI.json")},
            },
            {
                "name": "setup_follower",
                "model": "etk800",
                "config": "",
                "vehType": "Car",
                "locked": False,
                "home": {"pos": [8.0, -320.0, 0.5], "rot": [0.0, 0.0, 0.0, 1.0]},
                "aiType": "basic",
                "aiMode": "chase",
                "aiData": {"targetName": "ego", "aggression": 0.8},
            },
        ],
    }
    tm_file = tmp_path / "live_tm.json"
    tm_file.write_text(json.dumps(tm_data), encoding="utf-8")

    setup = AISetup.load(tm_file, bng)
    try:
        # Running-scenario linear flow: add_ai_setup reuses `ego` and spawns `setup_follower`
        scenario.add_ai_setup(setup)
        setup.vehicles["setup_follower"].sensors.attach("electrics_test", Electrics())

        setup.drive()
        bng.control.step(90, wait=True)

        setup.vehicles["setup_follower"].sensors.poll()
        assert "wheelspeed" in setup.vehicles["setup_follower"].sensors["electrics_test"]
        assert setup.vehicles["setup_follower"].ai.get_state().mode == "chase"

        setup.stop(brake=True)

        # Real GE lpack-encoded ScriptAI Editor session unpacking & AISetup.load -> setup.drive()
        lpack_str = bng.control.queue_lua_command(
            "return lpack.encode({vehicles = {[701] = {jBeam = 'etk800', config = ''}}, "
            "trajectories = {t1 = {vid = 701, jBeam = 'etk800', isTimeBased = true, isUseSpline = false, "
            "isExternalForce = true, polyLine = {{x = 0, y = 0, z = 0.2, t = 0.5}, {x = 0, y = 12, z = 0.2, t = 2.0}, {x = 0, y = 25, z = 0.2, t = 3.5}}}}})",
            response=True,
        )
        sess_file = tmp_path / "live_lpack_session.json"
        sess_file.write_text(json.dumps({"data": lpack_str}), encoding="utf-8")
        sess_setup = AISetup.load(sess_file, bng, vehicles={"t1": ego})
        assert isinstance(sess_setup.paths["t1"], ScriptRecording)
        assert sess_setup.paths["t1"].start_delay == pytest.approx(0.5)
        sess_setup.drive()
        bng.control.step(20, wait=True)
        assert ego.ai.get_state().is_driving is True
        sess_setup.stop(brake=False)
    finally:
        if "setup_follower" in setup.vehicles and setup.vehicles["setup_follower"].connection is not None:
            bng.vehicles.despawn(setup.vehicles["setup_follower"])


def test_live_validation_and_guiding_errors(ai_sim_scene, tmp_path: Path):
    bng, _scenario, ego = ai_sim_scene

    # Disconnected vehicle raises BNGError via Vehicle._send
    with pytest.raises(BNGError):
        Vehicle("unconnected", model="etk800").ai.configure(aggression=0.5)

    # Drive Path AISetup without vehicles= or default_model= when linked vehicle isn't in scene
    dp_file = tmp_path / "unlinked_dp.json"
    dp_file.write_text(
        json.dumps(
            {
                "tool": "Drive Path Spline",
                "mapName": "smallgrid",
                "splines": [
                    {
                        "name": "s1",
                        "id": "s1",
                        "isEnabled": True,
                        "isFreeMode": True,
                        "isVehicleLink": True,
                        "linkVehId": 999999,
                        "nodes": [{"x": 0, "y": 0, "z": 0.2}, {"x": 0, "y": 10, "z": 0.2}],
                        "widths": [6.0, 6.0],
                    }
                ],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(BNGValueError, match="default_model"):
        AISetup.load(dp_file, bng)

    # Traffic Manager file with no scripts passed to AIPath.load
    with pytest.raises(BNGValueError, match="AISetup.load"):
        AIPath.load(SCRIPT_DATA / "traffic_config_ex.json", bng)

    # Wrong map active
    wrong_map = DrivePath([(0, 0, 0), (0, 20, 0)], map_name="italy", name="italy_route")
    with pytest.raises(BNGValueError, match="ignore_map_mismatch=True"):
        ego.ai.drive(wrong_map)
    ego.ai.drive(wrong_map, ignore_map_mismatch=True)
    ego.ai.stop(brake=False)

    # Unsupported ScriptRecording overrides (planner-only and structural fields)
    rec = ScriptRecording(nodes=[{"x": 0, "y": 0, "z": 0, "t": 0.0}, {"x": 0, "y": 10, "z": 0, "t": 1.0}])
    for bad_kw in ({"avoid_cars": True}, {"nodes": []}, {"name": "x"}):
        with pytest.raises(BNGValueError, match="not supported by ScriptRecording"):
            ego.ai.drive(rec, **bad_kw)

    # Missing file on both host and VFS
    with pytest.raises(FileNotFoundError, match="BeamNG userfolder VFS"):
        AIPath.load("does_not_exist_anywhere.json", bng)

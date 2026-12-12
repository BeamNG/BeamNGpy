from __future__ import annotations

import json
from pathlib import Path
from time import sleep

import pytest

from beamngpy import Vehicle
from beamngpy.logging import BNGDisconnectedError
from beamngpy.sensors import Mesh, VehicleSensorConfig
from tests.helpers import (
    assert_negative_update,
    exercise_roundtrip,
    module_scene,
    poll_auto_or_adhoc,
    restart_vehicles,
    using_sensor,
    wait_until_poll_valid,
)

mesh_scene = module_scene("mesh_test2", "Mesh analysis", "Mesh test")


@pytest.mark.parametrize("is_auto", [True, False], ids=["automatic", "ad_hoc"])
def test_mesh_batch_and_adhoc_polling(mesh_scene, is_auto):
    """Automatic PollMeshGE and ad-hoc polling return 0-indexed batches linked to GetMeshCatalog."""
    bng, vehicle = mesh_scene
    with using_sensor(
        Mesh("mesh_batch", bng, vehicle, gfx_update_time=0.05, physics_update_time=0.005),
        "mesh_batch removed.",
    ) as mesh:
        assert len(mesh.nodes) > 0
        assert len(mesh.beams) > 0
        assert len(mesh.parts) > 0

        sleep(0.3)
        batch = poll_auto_or_adhoc(mesh, is_auto, adhoc_wait=0.3)
        if not batch and is_auto:
            batch = wait_until_poll_valid(bng, mesh, bool)
        assert 0 in batch
        sample = batch[0]
        assert sample["time"] >= 0.0
        assert sample["broken"] == []
        assert len(sample["nodes"]) == len(mesh.nodes)
        assert len(sample["beams"]) == len(mesh.beams)

        first_nid, first_node = next(iter(sample["nodes"].items()))
        assert type(first_nid) is int
        assert first_nid in mesh.nodes
        assert set(first_node.keys()) == {"pos", "force", "vel", "mass"}
        assert set(first_node["pos"].keys()) == {"x", "y", "z"}

        first_cid, first_stress = next(iter(sample["beams"].items()))
        assert type(first_cid) is int
        assert isinstance(first_stress, (int, float))
        assert first_cid in mesh.beams
        assert "broken" not in mesh.beams[first_cid]
        assert mesh.beams[first_cid]["id1"] in mesh.nodes
        assert mesh.beams[first_cid]["id2"] in mesh.nodes
        assert len(mesh.get_node_positions()) == len(mesh.nodes)


def test_mesh_immediate_and_negative_update(mesh_scene):
    """Immediate mode returns a single sample via PollMeshVE; negative gfx_update_time disables auto-updates."""
    bng, vehicle = mesh_scene
    with using_sensor(
        Mesh("mesh_imm", bng, vehicle, is_send_immediately=True, physics_update_time=0.005),
        "mesh_imm removed.",
    ) as mesh_imm:
        sample = wait_until_poll_valid(bng, mesh_imm, lambda d: "time" in d)
        assert set(sample.keys()) == {"time", "nodes", "beams", "broken"}
        assert sample["broken"] == []
        assert len(sample["nodes"]) == len(mesh_imm.nodes)

    with using_sensor(
        Mesh("mesh_neg", bng, vehicle, gfx_update_time=-1.0, physics_update_time=0.005),
        "mesh_neg removed.",
    ) as mesh_neg:
        assert_negative_update(mesh_neg, lambda d: len(d) == 0, sleep_s=0.4)
        adhoc_batch = poll_auto_or_adhoc(mesh_neg, False, adhoc_wait=0.4)
        assert 0 in adhoc_batch
        assert len(adhoc_batch[0]["beams"]) > 0
        assert adhoc_batch[0]["broken"] == []
        assert mesh_neg.poll() == {}


def test_mesh_selectors_node_modes_and_sparse_plots(mesh_scene):
    """Selectors filter beams/nodes on the vehicle VM, and all 6 plot helpers handle sparse or empty nodes."""
    bng, vehicle = mesh_scene
    with using_sensor(Mesh("mesh_ref", bng, vehicle), "mesh_ref removed.") as ref_mesh:
        total_nodes = len(ref_mesh.nodes)
        total_beams = len(ref_mesh.beams)
        target_part = next(
            p for p, info in ref_mesh.parts.items() if p and 0 < len(info["nodes"]) < total_nodes
        )
        target_cid, target_beam = next(
            (cid, b) for cid, b in ref_mesh.beams.items() if b["node1"] and b["node2"]
        )
        node_pair = (target_beam["node1"], target_beam["node2"])
        named_beams = {cid: b["name"] for cid, b in ref_mesh.beams.items() if b["name"]}
        assert named_beams, "test vehicle has no named beams for beam_names selector"
        name_needle = sorted(named_beams.values())[0].lower()
        expected_named_cids = {cid for cid, n in named_beams.items() if name_needle in n.lower()}

    with using_sensor(
        Mesh(
            "mesh_part",
            bng,
            vehicle,
            groups_list=[target_part],
            node_mode="endpoints",
            physics_update_time=0.005,
        ),
        "mesh_part removed.",
    ) as mesh_part:
        batch = wait_until_poll_valid(bng, mesh_part, bool)
        sample = batch[max(batch)]
        assert 0 < len(sample["beams"]) < total_beams
        assert 0 < len(sample["nodes"]) < total_nodes
        assert set(sample["beams"].keys()) == set(mesh_part.parts[target_part]["beams"])
        assert all(target_part in mesh_part.beams[cid]["parts"] for cid in sample["beams"])

        mesh_part.mesh_plot()
        mesh_part.mass_distribution_plot(sample["nodes"])
        mesh_part.force_distribution_plot(sample["nodes"])
        mesh_part.force_direction_plot(sample["nodes"])
        mesh_part.velocity_distribution_plot(sample["nodes"])
        mesh_part.velocity_direction_plot(sample["nodes"])

    with using_sensor(
        Mesh(
            "mesh_beams_only",
            bng,
            vehicle,
            beam_nodes=[node_pair],
            node_mode="none",
            physics_update_time=0.005,
        ),
        "mesh_beams_only removed.",
    ) as mesh_none:
        batch = wait_until_poll_valid(bng, mesh_none, bool)
        sample = batch[max(batch)]
        assert target_cid in sample["beams"]
        assert sample["nodes"] == {}
        mesh_none.mesh_plot()

    with using_sensor(
        Mesh(
            "mesh_named",
            bng,
            vehicle,
            beam_names=[name_needle],
            node_mode="none",
            physics_update_time=0.005,
        ),
        "mesh_named removed.",
    ) as mesh_named:
        batch = wait_until_poll_valid(bng, mesh_named, bool)
        sample = batch[max(batch)]
        assert set(sample["beams"].keys()) == expected_named_cids
        assert sample["nodes"] == {}

    with using_sensor(
        Mesh(
            "mesh_unresolved",
            bng,
            vehicle,
            beam_nodes=[("__nonexistent_node_a__", "__nonexistent_node_b__")],
            node_mode="endpoints",
            physics_update_time=0.005,
        ),
        "mesh_unresolved removed.",
    ) as mesh_unresolved:
        batch = wait_until_poll_valid(bng, mesh_unresolved, bool)
        sample = batch[max(batch)]
        assert sample["beams"] == {}
        assert sample["nodes"] == {}
        assert sample["broken"] == []


def _segment_counts(mesh: Mesh, **kw) -> list[int]:
    return [len(c.get_segments()) for c in mesh.compute_beam_line_segments(**kw)]


def test_mesh_broken_beam_excluded_from_plots(mesh_scene):
    """Breaking a monitored beam reports it in sample['broken'] and excludes it from plot line segments."""
    bng, vehicle = mesh_scene
    cid = 1
    try:
        with using_sensor(
            Mesh(
                "mesh_broken",
                bng,
                vehicle,
                beam_cids=[cid],
                node_mode="endpoints",
                gfx_update_time=0.05,
                physics_update_time=0.005,
            ),
            "mesh_broken removed.",
        ) as mesh:
            batch = wait_until_poll_valid(bng, mesh, bool)
            sample = batch[max(batch)]
            assert cid in sample["beams"]
            assert sample["broken"] == []
            assert "broken" not in mesh.beams[cid]
            assert _segment_counts(mesh) == [1, 1, 1]

            vehicle.queue_lua_command(f"obj:breakBeam({cid})")
            batch = wait_until_poll_valid(bng, mesh, lambda d: bool(d) and cid in d[max(d)]["broken"])
            sample = batch[max(batch)]
            assert sample["broken"] == [cid]
            assert cid in sample["beams"]
            assert _segment_counts(mesh) == [0, 0, 0]
            assert _segment_counts(mesh, broken=[]) == [1, 1, 1]
    finally:
        restart_vehicles(bng, vehicle, pause=False)


def test_mesh_property_roundtrips_and_sensor_config(mesh_scene):
    """Assert getter/setter round-trips and VehicleSensorConfig import for Mesh properties."""
    bng, vehicle = mesh_scene
    with using_sensor(Mesh("mesh_props", bng, vehicle), "mesh_props removed.") as mesh:
        exercise_roundtrip(
            mesh,
            cases=[
                ("get_requested_update_time", 0.2, mesh.set_requested_update_time),
                ("get_is_visualised", True, mesh.set_is_visualised),
                ("get_is_visualised", False, mesh.set_is_visualised),
            ],
        )

    user_dir = Path(bng.system.get_environment_paths()["user"])
    cfg_rel = "mesh_test_sensor_cfg.json"
    cfg_path = user_dir / cfg_rel
    cfg_payload = {
        "jBeam": "etk800",
        "config": "vehicles/etk800/854_190d_A.pc",
        "sensors": [
            {
                "name": "Mesh Distribution",
                "type": "mesh",
                "GFXUpdateTime": 0.05,
                "physicsUpdateTime": 0.005,
                "isLive": False,
                "isSendImmediately": False,
                "dir": {"x": 1, "y": 0, "z": 0},
                "up": {"x": 0, "y": 0, "z": 1},
                "beamCids": [1],
                "beamNodes": {},
                "beamNames": {},
                "partOrigins": {},
                "nodeMode": "endpoints",
                "isVisualised": True,
            }
        ],
    }
    cfg_path.write_text(json.dumps(cfg_payload), encoding="utf-8")
    vsc = None
    try:
        vsc = VehicleSensorConfig("imported", bng, vehicle, "/" + cfg_rel)
        assert len(vsc.sensors) == 1
        imported_mesh = vsc.sensors[0]
        assert isinstance(imported_mesh, Mesh)
        assert imported_mesh.node_mode == "endpoints"
        assert imported_mesh.get_is_visualised() is True
        batch = wait_until_poll_valid(bng, imported_mesh, bool)
        sample = batch[max(batch)]
        assert set(sample["beams"].keys()) == {1}
    finally:
        if vsc is not None:
            vsc.remove()
        cfg_path.unlink(missing_ok=True)


def test_mesh_init_failure_no_sensor_opened(mesh_scene):
    """A disconnected vehicle fails in catalog fetch before OpenMesh is sent."""
    bng, vehicle = mesh_scene
    with pytest.raises(BNGDisconnectedError):
        Mesh("mesh_no_veh", bng, Vehicle(vehicle.vid, model="etk800"))
    resp = bng.connection.send({"type": "GetMeshId", "name": "mesh_no_veh"}).recv()
    assert "data" not in resp

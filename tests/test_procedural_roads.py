"""Tests for beamngpy.tools.procedural_roads and TrafficSignalsApi.create."""
from __future__ import annotations

import math
import re
import time
import uuid

import pytest

from beamngpy import Scenario, Vehicle
from beamngpy.tools import procedural_roads as pr

LEVEL = "tech_ground"


def _mesh_forward_yaw(q) -> tuple:
    """Engine world direction of local +Y for a pure yaw quaternion.

    Measured against loaded TSStatic matrices (procedural_roads probes): the
    engine applies the row-vector convention, giving (-2wz, 1 - 2z^2).
    """
    z, w = q[2], q[3]
    return (-2 * w * z, 1 - 2 * z * z)


def _vehicle_dir_yaw(q) -> tuple:
    """Engine vehicle state `dir` for a pure yaw spawn quaternion.

    Measured live: dir = (-sin(theta), -cos(theta)) = (-2wz, -(1 - 2z^2)) —
    note the identity rotation faces SOUTH, hence vehicle_yaw_quat's offset
    versus the mesh helper.
    """
    z, w = q[2], q[3]
    return (-2 * w * z, -(1 - 2 * z * z))


# ----------------------------------------------------------- pure helpers ----


@pytest.mark.parametrize("d", [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0), (0.7071, 0.7071), (2.0, -1.0)])
def test_vehicle_yaw_quat_faces_direction(d):
    fx, fy = _vehicle_dir_yaw(pr.vehicle_yaw_quat(*d))
    norm = math.hypot(*d)
    assert fx == pytest.approx(d[0] / norm, abs=1e-6)
    assert fy == pytest.approx(d[1] / norm, abs=1e-6)


@pytest.mark.parametrize("d", [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0), (0.7071, 0.7071), (2.0, -1.0)])
def test_mesh_yaw_quat_points_plus_Y_at_direction(d):
    fx, fy = _mesh_forward_yaw(pr.yaw_quat(*d))
    norm = math.hypot(*d)
    assert fx == pytest.approx(d[0] / norm, abs=1e-6)
    assert fy == pytest.approx(d[1] / norm, abs=1e-6)


def test_yaw_quat_rejects_zero():
    with pytest.raises(ValueError):
        pr.yaw_quat(0.0, 0.0)
    with pytest.raises(ValueError):
        pr.vehicle_yaw_quat(0.0, 0.0)


def test_straight_nodes():
    nodes = pr.straight_nodes((-60.0, 0.0), (0.0, 0.0), width=10.0, step=20.0)
    assert nodes[0][:2] == [-60.0, 0.0]
    assert nodes[-1][:2] == [0.0, 0.0]
    assert all(n[3] == 10.0 for n in nodes)
    spacing = {round(nodes[i + 1][0] - nodes[i][0], 6) for i in range(len(nodes) - 1)}
    assert spacing == {20.0}


def test_circle_nodes():
    nodes = pr.circle_nodes((0.0, 0.0), 60.0, segments=36)
    assert len(nodes) == 36
    assert nodes[0][0] == pytest.approx(60.0) and nodes[0][1] == pytest.approx(0.0)
    for n in nodes:
        assert math.hypot(n[0], n[1]) == pytest.approx(60.0)


def test_lamp_placement_kerb_side_right():
    # travelling north: right-hand kerb is +x
    pos, _ = pr.lamp_placement((0.0, 0.0, 0.0), (0.0, 1.0), kerb=5.0)
    assert pos == pytest.approx((5.0, 0.0, 0.0))
    # travelling east: right-hand kerb is -y
    pos, _ = pr.lamp_placement((0.0, 0.0, 0.0), (1.0, 0.0), kerb=5.0)
    assert pos == pytest.approx((0.0, -5.0, 0.0))


def test_road_item_fields():
    item = pr.road_item("r", pr.straight_nodes((-20.0, 0.0), (20.0, 0.0)), looped=False)
    assert item["class"] == "DecalRoad"
    assert item["drivability"] == 1 and item["renderPriority"] == 11
    assert "looped" not in item
    marked = pr.road_item("m", pr.straight_nodes((-20.0, 0.0), (20.0, 0.0)), material=pr.DEFAULT_LINE_MATERIAL, drivable=False)
    assert marked["drivability"] == 0 and marked["renderPriority"] == 1
    loop = pr.road_item("l", pr.circle_nodes((0.0, 0.0), 30.0, 12), looped=True)
    assert loop["looped"] is True
    with pytest.raises(ValueError):
        pr.road_item("bad", [[0, 0, 0, 5], [1, 1, 1, 5]])


def test_lamp_item_render_flags_and_binding():
    item = pr.lamp_item("lamp1", (8.0, 0.0, 0.0), (-1.0, 0.0), "sig1")
    assert item["class"] == "TSStatic"
    assert item["useInstanceRenderData"] is True
    assert item["instanceColor"] == [0, 0, 0, 1] and item["instanceColor2"] == [0, 0, 0, 1]
    assert item["signalInstance"] == "sig1"
    # travelling west: kerb-side pole sits north (+y) of the centre line
    assert item["position"][1] == pytest.approx(5.6)
    # rotationMatrix maps local +Y onto the travel direction (-1, 0)
    assert item["rotationMatrix"][3:5] == [-1.0, 0.0]


@pytest.mark.parametrize(
    "lights, sequences",
    [
        ([{"name": "a", "pos": (0, 0, 0), "direction": (1, 0), "type": "noSuchType"}], ()),
        ([{"name": "a", "pos": (0, 0, 0), "direction": (1, 0), "states": [{"state": "nope", "duration": 1}]}], ()),
        ([{"name": "a", "pos": (0, 0, 0), "direction": (1, 0), "durations": {"nope": 1}}], ()),
        ([{"name": "a", "pos": (0, 0, 0), "direction": (1, 0)}, {"name": "a", "pos": (0, 0, 0), "direction": (1, 0)}], ()),
        ([{"name": "a", "pos": (0, 0, 0), "direction": (1, 0)}], [{"name": "s", "phases": [["ghost"]]}]),
    ],
)
def test_validate_lights_rejects_bad_config(lights, sequences):
    with pytest.raises(ValueError):
        pr.validate_lights(lights, sequences)


def test_build_signals_lua_structure():
    lights = [
        {"name": "a", "pos": (0, 0, 0), "direction": (1, 0)},
        {"name": "b", "pos": (0, 0, 0), "direction": (0, -1),
         "states": [{"state": "yellowFlashingTrafficLight", "duration": 4}]},
    ]
    sequences = [{"name": "s", "phases": [["a"]]}]
    lua = pr.build_signals_lua(lights, sequences, id_base=900)
    ids = [int(m) for m in re.findall(r"id = (\d+)", lua)]
    assert len(ids) == len(set(ids))
    assert "applyDefinition(\"lightsBasic\")" in lua
    assert 'defaultIndex = 3' in lua  # red held outside a sequence phase
    assert "yellowFlashingTrafficLight" in lua
    assert "setupSignals" in lua and "true, true)" in lua


# ------------------------------------------------------- integration test ----


def test_create_custom_signals(beamng):
    lights = [
        {"name": "pr_light_w", "pos": (-8.0, 0.0, 0.0), "direction": (1.0, 0.0),
         "durations": {"greenTrafficLight": 5.0, "yellowTrafficLight": 2.0, "redTrafficLight": 5.0}},
        {"name": "pr_light_n", "pos": (0.0, 8.0, 0.0), "direction": (0.0, -1.0),
         "durations": {"greenTrafficLight": 5.0, "yellowTrafficLight": 2.0, "redTrafficLight": 5.0}},
    ]
    sequences = [{"name": "pr_seq", "phases": [["pr_light_w"], ["pr_light_n"]]}]
    items = [
        # T-junction: two main-road arms and a branch sharing the junction node
        pr.road_item("pr_arm_w", pr.straight_nodes((-60.0, 0.0), (0.0, 0.0))),
        pr.road_item("pr_arm_e", pr.straight_nodes((0.0, 0.0), (60.0, 0.0))),
        pr.road_item("pr_arm_n", pr.straight_nodes((0.0, 0.0), (0.0, 60.0))),
        pr.lamp_item("pr_lamp_w", (-8.0, 0.0, 0.0), (1.0, 0.0), "pr_light_w"),
        pr.lamp_item("pr_lamp_n", (0.0, 8.0, 0.0), (0.0, -1.0), "pr_light_n"),
    ]

    with beamng as bng:
        try:
            pr.add_level_content(bng, LEVEL, items)

            scenario = Scenario(LEVEL, f"pr_{uuid.uuid4().hex[:8]}")
            vehicle = Vehicle("pr_ego", model="etk800", license="PM")
            scenario.add_vehicle(vehicle, pos=(25.0, 25.0, 0.3), rot_quat=pr.vehicle_yaw_quat(1.0, 0.0), safe_spawn=True)
            scenario.make(bng)
            # the level reload picks up the generated roads and lamps
            bng.scenario.load(scenario, precompile_shaders=False)
            bng.scenario.start()
            bng.control.resume()
            time.sleep(4)  # let the navgraph built from the new roads settle

            bng.traffic_signals.create(lights, sequences)

            names = {i["name"] for i in bng.traffic_signals.list_instances()}
            assert {"pr_light_w", "pr_light_n"} <= names
            # non-empty mapping proves both instances bound to a navgraph road
            assert bng.traffic_signals.get_map_node_signals()

            report = bng.traffic_signals.set_instance_strict_state("pr_light_w", 3)
            assert report["after"]["state"] == "redTrafficLight"
            assert bng.traffic_signals.set_instance_strict_state("pr_light_w", None)["after"]["state"]

            editor = bng.traffic_signals.get_editor_signals("pr_light_w")
            assert editor["controller"]["states"]
            assert editor["instance"]["sequenceId"]

            # an off-navgraph light is marked invalid by the engine; create()
            # must report that instead of failing silently later
            with pytest.raises(ValueError, match="pr_light_off"):
                bng.traffic_signals.create(
                    [{"name": "pr_light_off", "pos": (2000.0, 2000.0, 0.0),
                      "direction": (1.0, 0.0)}],
                    id_base=2900,
                )
        finally:
            try:
                bng.control.return_to_main_menu()
            except Exception:
                pass
            pr.clear_level_content(bng, LEVEL)

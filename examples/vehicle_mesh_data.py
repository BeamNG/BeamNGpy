from time import sleep

from beamngpy import BeamNGpy, Scenario, Vehicle, set_up_simple_logging
from beamngpy.sensors import Mesh


def main():
    set_up_simple_logging()

    # Start up the simulator.
    bng = BeamNGpy("localhost", 25252)
    bng.open(launch=True)
    # Create a vehicle.
    vehicle = Vehicle("ego_vehicle", model="etki", licence="PYTHON", color="Red")
    # Create a scenario.
    scenario = Scenario("industrial", "mesh_test", description="Mesh analysis")
    # Add the vehicle to the scenario.
    scenario.add_vehicle(
        vehicle, pos=(408.36, -336.56, 35.54), rot_quat=(0, 0, 0.99, -0.17)
    )
    scenario.make(bng)
    # Set simulator to 60hz temporal resolution
    bng.settings.set_deterministic(60)
    bng.scenario.load(scenario)
    bng.ui.hide_hud()
    bng.scenario.start()

    # Monitor selected JBeam partOrigin groups and their beam endpoint nodes.
    selected_groups = ["etki_suspension_F", "etki_bumper_F"]
    mesh = Mesh(
        "mesh1",
        bng,
        vehicle,
        groups_list=selected_groups,
        node_mode="endpoints",
        is_visualised=True,
    )
    print(f"Available parts ({len(mesh.parts)}): {sorted(mesh.parts)[:8]} ...")
    for g in selected_groups:
        p = mesh.parts[g]
        print(f"  {g}: {len(p['beams'])} beams, {len(p['nodes'])} nodes")

    print("Driving around, polling the mesh data every 5 seconds...")
    vehicle.ai.set_mode("traffic")
    for _ in range(3):
        sleep(5)
        batch = mesh.poll()
        if not batch:
            continue
        sample = batch[max(batch)]
        beams, nodes, broken = sample["beams"], sample["nodes"], set(sample["broken"])
        print(
            f"received {len(batch)} physics samples; latest time: {sample['time']:.3f}s "
            f"({len(beams)} monitored beams, {len(broken)} broken, {len(nodes)} nodes)"
        )

        # Link polled readings to static catalog metadata (mesh.beams / mesh.nodes).
        if beams:
            cid, stress = next(iter(beams.items()))
            b = mesh.beams[cid]
            print(
                f"  beam {cid} ({b['node1']} <-> {b['node2']}, parts={b['parts']}, "
                f"broken={cid in broken}): stress={stress:.1f} N"
            )
        if nodes:
            nid, node = next(iter(nodes.items()))
            n = mesh.nodes[nid]
            print(
                f"  node {nid} ({n['name']}, part={n['part']}): "
                f"pos={node['pos']}, mass={node['mass']} kg"
            )

        mesh.mesh_plot()
        mesh.mass_distribution_plot(nodes)
        mesh.force_distribution_plot(nodes)
        mesh.force_direction_plot(nodes)
        mesh.velocity_distribution_plot(nodes)
        mesh.velocity_direction_plot(nodes)

    mesh.remove()
    vehicle.ai.set_mode("disabled")
    bng.ui.show_hud()
    input("Press Enter to exit...")
    bng.disconnect()


if __name__ == "__main__":
    main()

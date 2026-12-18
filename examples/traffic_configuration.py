import shutil
from pathlib import Path
from time import sleep

from beamngpy import AISetup, BeamNGpy, Scenario, set_up_simple_logging
from beamngpy.sensors import MapSensorConfig, VehicleSensorConfig

SCRIPT_DIR = Path(__file__).parent.resolve()


def copy_sensor_config_files(dest_dir: Path):
    files = [
        "data/traffic_map_sens_config.json",
        "data/traffic_veh_sens_config.json",
    ]
    dest_dir.mkdir(parents=True, exist_ok=True)
    for file in files:
        shutil.copy(SCRIPT_DIR / file, dest_dir)


def main():
    set_up_simple_logging()
    beamng = BeamNGpy("localhost", 25252)
    bng = beamng.open()

    # Sensor config JSONs are read from the BeamNG userfolder VFS; AISetup.load reads host paths directly
    destination_path = Path(bng.user_with_version) / "tech"
    copy_sensor_config_files(destination_path)

    setup = AISetup.load(SCRIPT_DIR / "data" / "traffic_config_ex.json", bng)
    scenario = Scenario(setup.level, setup.name)
    scenario.add_ai_setup(setup)
    scenario.make(bng)
    bng.scenario.load(scenario)
    bng.scenario.start()

    # Access each vehicle by its name in the traffic configuration via setup.vehicles[<name>]
    veh_sensors = VehicleSensorConfig("vehicle_sensors", bng, setup.vehicles["etk"], "/tech/traffic_veh_sens_config.json")
    map_sensors = MapSensorConfig("map_sensors", bng, "/tech/traffic_map_sens_config.json")
    setup.drive()

    for _ in range(20):
        sleep(1)
        for sensor in veh_sensors.sensors:
            print(sensor.name)
            print(sensor.poll())
        for sensor in map_sensors.sensors:
            print(sensor.name)
            print(sensor.poll())

    setup.stop()
    veh_sensors.remove()
    map_sensors.remove()
    bng.close()


if __name__ == "__main__":
    main()

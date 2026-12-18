from __future__ import annotations

from typing import TYPE_CHECKING

from beamngpy import AISetup, Scenario
from beamngpy.logging import create_warning

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy


class TrafficConfig:
    """
    Deprecated in favor of :meth:`.AISetup.load`, :meth:`.Scenario.add_ai_setup`,
    and :meth:`.AISetup.drive`.

    Creates and starts a scenario based on a traffic configuration save file.
    Loads level with a set of vehicles/props with unique AI settings.

    Vehicle objects, created by this tool, should be accessed like so: ``TrafficConfig.vehicles[<vehicle_name>]``

    Args:
        bng: The BeamNGpy instance, with which to communicate to the simulation.
        config_path: The BeamNG local path to the wanted traffic configuration file (example: "/traffic.json").
    """

    def __init__(self, bng: BeamNGpy, config_path: str):
        create_warning("TrafficConfig is deprecated, use AISetup.load(config_path, bng).", FutureWarning)
        setup = AISetup.load(config_path, bng)
        scenario = Scenario(setup.level or "smallgrid", setup.name)
        scenario.add_ai_setup(setup)
        scenario.make(bng)
        bng.scenario.load(scenario)
        bng.scenario.start()
        setup.drive()
        self.vehicles = setup.vehicles

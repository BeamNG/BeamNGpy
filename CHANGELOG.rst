=========
Changelog
=========

Version 1.38
==============
- Reworked the :pydocs:`Mesh sensor <mesh-sensor>` to match the reworked in-simulation sensor of
  BeamNG.tech 0.41. It samples JBeam beam stress and node kinematics at physics rate for a
  selectable beam and node set, instead of scanning the whole vehicle mesh on the graphics step.

  - The ``examples/vehicle_mesh_data.py`` example demonstrates part-group monitoring with beam
    endpoint nodes, batched polling and in-simulation visualization.
  - ``groups_list``, ``beam_cids``, ``beam_nodes`` and ``beam_names`` select the monitored beams,
    and ``node_mode`` switches node sampling between ``all``, ``endpoints`` and ``none``.
    ``is_visualised`` highlights the monitored beams in the simulation.
  - Samples are taken at a configurable physics period (``physics_update_time``).
    :pydocs:`Mesh.poll() <beamngpy.sensors.Mesh.poll>` returns indexed batches of samples, or the
    latest single sample when ``is_send_immediately`` is set. A static JBeam catalog of nodes,
    beams and parts is fetched once on creation.

- Reworked :pydocs:`Vehicle.ai <beamngpy.api.vehicle.AIApi>` into the feature-based methods
  ``configure``, ``roam``, ``chase``, ``flee``, ``follow``, ``drive``, ``stop``, ``get_state``,
  ``start_recording`` and ``stop_recording``. The previous methods and
  :pydocs:`TrafficConfig <beamngpy.tools.TrafficConfig>` keep working as deprecated.

  - The new ``beamngpy.ai`` module adds :pydocs:`WaypointRoute <beamngpy.ai.WaypointRoute>` for
    navgraph routes, :pydocs:`DrivePath <beamngpy.ai.DrivePath>` with
    :pydocs:`DrivePathNode <beamngpy.ai.DrivePathNode>` for world-space splines, and
    :pydocs:`ScriptRecording <beamngpy.ai.ScriptRecording>` for timestamped recordings.
    :pydocs:`AIPath.load() <beamngpy.ai.AIPath.load>` and
    :pydocs:`AIPath.load_all() <beamngpy.ai.AIPath.load_all>` read Drive Path Editor, ScriptAI
    Editor, Script AI Manager, Traffic Manager and Race Editor files. Every path exposes a
    ``spawn_pose`` for spawning a vehicle at its start.
  - :pydocs:`drive() <beamngpy.api.vehicle.AIApi.drive>` executes any of the new path types, or
    loads and drives a World Editor file directly. It validates the path's home map and applies
    per-call overrides such as ``laps``, ``delay``, ``speed`` and ``aggression``, or replay
    options such as ``runs`` and ``reset_mode``.
  - :pydocs:`get_state() <beamngpy.api.vehicle.AIApi.get_state>` returns a live
    :pydocs:`AIState <beamngpy.ai.AIState>` snapshot with the active mode, driving status,
    planner parameters, target vehicle and ScriptAI playback state.
  - :pydocs:`AISetup.load() <beamngpy.ai.AISetup.load>` builds a multi-vehicle AI scene from a
    World Editor file, executed and stopped through
    :pydocs:`AISetup.drive() <beamngpy.ai.AISetup.drive>` and
    :pydocs:`AISetup.stop() <beamngpy.ai.AISetup.stop>`.
    :pydocs:`Scenario.add_ai_setup() <beamngpy.Scenario.add_ai_setup>` adds its vehicles to a
    scenario, reusing vehicles already in the scene by ID, both before scenario creation and on a
    loaded scenario.

- Added a procedural road-network toolkit for building roads, markings and traffic lights programmatically:

  - :pydocs:`BeamNGpy.traffic_signals.create <beamngpy.api.beamng.TrafficSignalsApi.create>` merges
    custom signal instances, controllers (any of the stock definitions or a fully custom state
    cycle) and junction sequences into the running level, mirroring what a level signals.json holds.
  - ``beamngpy.tools.procedural_roads`` writes road networks (straight/circle node helpers,
    lane markings) and signal lamp meshes into the level overlay as level files, so they load
    with the level and receive navgraph nodes; ``clear_level_content`` removes them again.
  - Geometry helpers ``yaw_quat`` (mesh facing) and ``vehicle_yaw_quat`` (vehicle spawn facing)
    encode the engine's quaternion conventions.



Version 1.37
============
- Added :pydocs:`BeamNGpy.settings.get_physics_frequency <beamngpy.api.beamng.SettingsApi.get_physics_frequency>`,
  which returns the physics rate of the simulator in Hz (2000 Hz unless changed with the
  ``-physicsfps`` startup argument). Useful for converting the ``steps`` of
  :pydocs:`Vehicle.logging.start <beamngpy.api.vehicle.LoggingApi.start>` into a sampling rate.
- Fixed the OpenDRIVE, OpenStreetMap and SUMO road network importers creating untextured roads.
  They passed the road name where :pydocs:`MeshRoad <beamngpy.MeshRoad>` expects ``top_material``,
  so every imported road referenced a material that does not exist in the level. The importers now
  use ``track_editor_C_center`` and accept a ``material`` argument to override it.
- Added ``record_speed`` to :pydocs:`AIApi.start_recording <beamngpy.api.vehicle.AIApi.start_recording>`
  (default ``False``, matching Lua ``recordSpeed``). With ``record_speed=True`` the
  recording stores node speeds (``v``) instead of timestamps (``t``), matching
  the ScriptAI Editor file format.
- Added ``auto_enter`` to
  :pydocs:`BeamNGpy.vehicles.spawn <beamngpy.api.beamng.VehiclesApi.spawn>` and
  :pydocs:`Scenario.add_vehicle <beamngpy.Scenario.add_vehicle>` so a spawned
  vehicle does not have to become the player vehicle.
- Replaced the SUMO importer example data ``examples/data/wcusa`` (a West Coast USA
  export) with ``examples/data/London``, a node/edge pair built from the
  ``examples/data/London.osm`` that the OpenStreetMap importer already uses. Both
  importers now cover the same area, and the SUMO pair is far smaller (836 exported
  roads instead of about 114k).
- Added :pydocs:`BeamNGpy.editor <beamngpy.api.beamng.EditorApi>`, which reports the
  World Editor's unsaved changes
  (:pydocs:`EditorApi.is_dirty <beamngpy.api.beamng.EditorApi.is_dirty>`) and drops
  them (:pydocs:`EditorApi.discard_changes <beamngpy.api.beamng.EditorApi.discard_changes>`).
  While the editor is dirty it puts its save prompt in front of every level load, and
  a headless simulator cannot answer that prompt, so the level load behind it fails.
  Discarding changes works like declining that prompt: nothing is written to the
  level folder.
- A ``TimeoutError`` during a send or receive is now raised. Before, it triggered a silent
  reconnect and retry, which could hang well past the timeout.
- Fixed an issue that could make :pydocs:`BeamNGpy.close() <beamngpy.BeamNGpy.close>` hang.
- Added :pydocs:`BeamNGpy.ros2 <beamngpy.api.beamng.Ros2Api>` to control the C++ version of the
  ROS2 integration.
- Sensors improvements:

  - Added getters and setters to read and change the sensor settings listed under BeamNG.tech.
  - Added camera exposure control: new ``auto_exposure`` and ``manual_exposure`` arguments of the
    :pydocs:`Camera <camera>` sensor, and the methods
    :pydocs:`get_is_auto_exposure <beamngpy.sensors.Camera.get_is_auto_exposure>` /
    :pydocs:`set_auto_exposure <beamngpy.sensors.Camera.set_auto_exposure>` and
    :pydocs:`get_manual_exposure <beamngpy.sensors.Camera.get_manual_exposure>` /
    :pydocs:`set_manual_exposure <beamngpy.sensors.Camera.set_manual_exposure>`.
  - Sensor position and orientation now follow the BeamNG.tech rules for coordinate spaces:

    - ``pos`` and ``set_position``: ``pos`` is relative to the vehicle for attached sensors and in
      world space for static sensors (``is_static=True``). ``set_position(pos, world_space=False)``
      follows the same rule. ``world_space=True`` is only accepted for static sensors.
    - ``dir``, ``up``, ``set_direction`` and ``set_up``: relative to the vehicle by default. With
      ``is_dir_world_space=True`` they are in world space. ``is_dir_world_space`` no longer affects ``pos``.
    - ``get_position(world_space=True)``: returns the current world position by default, as before.
      ``world_space=False`` returns the configured ``pos``.
    - ``get_direction`` and ``get_up``: now return the vector in the space it was configured in. With
      the default ``is_dir_world_space=False``, this is the configured vehicle-relative vector, not the
      current world direction.

Version 1.36
============
- Fixed function :pydocs:`VehiclesApi.get_available <beamngpy.api.beamng.VehiclesApi.get_available>`: it now behaves as
  described in the documentation. Note that existing code needs to be updated: You don't need to extract the ``vehicles``
  key from the function return value anymore to get the dict of available vehicles.

- Added ``safe_spawn`` and ``cling`` parameters to vehicle placement and teleport functions.

  - ``safe_spawn`` places vehicle on ground, avoiding collisions/air/underground (default True for most functions).
  - ``cling`` is an alias for ``safe_spawn``, for backwards compatibility.
  - Both supported in: :pydocs:`Scenario.add_vehicle <beamngpy.Scenario.add_vehicle>`,
    :pydocs:`BeamNGpy.vehicles.spawn <beamngpy.api.beamng.VehiclesApi.spawn>`,
    :pydocs:`Vehicle.teleport <beamngpy.Vehicle.teleport>`, and
    :pydocs:`BeamNGpy.teleport_vehicle <beamngpy.api.beamng.VehiclesApi.teleport>`.

- Scenario API improvements

  - :pydocs:`ScenarioApi.teleport_object <beamngpy.api.beamng.ScenarioApi.teleport_object>` now supports ``cling``
    (snap to ground) and ``offset`` (z offset), matching :pydocs:`DebugApi <beamngpy.api.beamng.DebugApi>` shape
    teleport functions.
  - :pydocs:`Scenario <beamngpy.Scenario>` now errors if modified after
    :pydocs:`make() <beamngpy.Scenario.make>` but before
    :pydocs:`load() <beamngpy.api.beamng.ScenarioApi.load>`, to prevent silent failures.

- Platooning

  - Added :pydocs:`PlatoonApi.launch <beamngpy.api.beamng.PlatoonApi.launch>` functionality.
  - Simplified usage, leveraging its improved flexibility.

- Added :pydocs:`set_avoid_cars <beamngpy.api.vehicle.AIApi.set_avoid_cars>` to the
  :pydocs:`Vehicle AI API <beamngpy.api.vehicle.AIApi>`.
- Adaptive Cruise Control

  - Simplified usage, reflecting the changes made in the Lua.
  - Added :pydocs:`change_speed <beamngpy.api.vehicle.AccApi.change_speed>` to the
    :pydocs:`Vehicle ACC API <beamngpy.api.vehicle.AccApi>`.

- Any missions can now be loaded through BeamNGpy, no matter its unlock requirements.
- Fixed a race condition during scenario start which could cause invalid scenario state.
- Optimized scenario loading performance.
- Added a traffic signals API

  - Added the :pydocs:`TrafficSignalsApi <beamngpy.api.beamng.TrafficSignalsApi>` (``bng.traffic_signals``) that reads
    and controls level traffic signals from the Traffic Signals Editor / ``signals.json`` data via BeamNG.tech. A loaded
    level with signal data is required.
  - Lists active signal instances (name, state, action, controller/sequence ids, position), reads a single instance's
    live state including direction, and returns the navgraph map-node signal snapshot. Also exposes the same instance,
    controller, and sequence data used by the Traffic Signals Editor and ``signals.json`` (including durations and
    phases), plus a timing snapshot with runtime sequence step fields.
    :pydocs:`get_traffic_light <beamngpy.api.beamng.TrafficSignalsApi.get_traffic_light>` returns a vehicle pose facing
    a signal for teleport setups.
  - Live control supports forcing a signal to a controller state with
    :pydocs:`set_instance_strict_state <beamngpy.api.beamng.TrafficSignalsApi.set_instance_strict_state>` (or clearing
    the override), and changing a controller state's **Duration** with
    :pydocs:`set_controller_state_duration <beamngpy.api.beamng.TrafficSignalsApi.set_controller_state_duration>` (same
    as the editor; ``-1`` = infinite). Duration changes apply live and reset the signal timer; they do not write
    ``signals.json`` unless saved in the editor.

- Vehicle Signal Logger API

  - :pydocs:`Vehicle.logging <beamngpy.api.vehicle.LoggingApi>` now controls the new Vehicle Signal Logger
    (``tech/vehicleSignalLogger``), the same logger as the World Editor *Vehicle Signal Logger* window. It replaces the
    API of the removed Log Vehicle Stats logger.
  - :pydocs:`logging.start() <beamngpy.api.vehicle.LoggingApi.start>` logs to a CSV in the user folder and accepts
    ``signals`` (signal names), ``steps`` (log every N-th physics step) and ``output_file``.
    :pydocs:`logging.stop() <beamngpy.api.vehicle.LoggingApi.stop>` stops logging and unloads the logger.
  - ``config_path`` accepts a VSL configuration CSV exported from the World Editor, so the same signal selection can be
    reused from Python. Explicit keyword arguments take priority over the values from the config file.
  - Breaking change: ``set_options_from_json`` and ``write_options_to_json`` were removed, and ``start()`` now takes an
    output file path instead of an output directory.
  - Logging sensor signals through BeamNGpy is not supported yet; use the Vehicle Signal Logger window in the World
    Editor instead.
  - See the updated ``vehicle_logging.py`` example.

- Improved OpenDRIVE import in Road Architect

  - Improved **OpenDRIVE** import reliability in Road Architect, including crest-curve handling, safer terrain
    conforming, and whole-network terraform when no road group is selected.

- Camera: optional translucent surfaces in depth

  - Added a ``Render Translucents In Depth`` option (Sensor Configuration Editor / camera
    sensor config). When enabled, translucent materials (e.g. glass) are treated as opaque for the depth pass only, so
    depth no longer "sees through" them. Colour output is unchanged. Off by default; may increase cost because depth
    uses an extra pass.

Version 1.35.1
==============
- Fixed missing dependencies

Version 1.35
============
- Added the ``speed_factor`` argument to :pydocs:`BeamNGpy.settings.set_deterministic <beamngpy.api.beamng.SettingsApi.set_deterministic>`.

  - Can be used for faster-than-realtime simulation, as explained in the documentation and in the :repo:`v1.35/examples/faster_than_realtime.py` BeamNGpy example.

- Added an error log on BeamNG.tech side if BeamNGpy protocol versions mismatch.
- Fixed crashes which happened when using the JBeam Editor Visual Studio Code extension and BeamNGpy at the same time.
- Fixed the ``-tcom-capture`` argument not automatically loading the ``techCore`` extension.
- Added ESC control functions.
- Fixed :pydocs:`beamngpy.Vehicle.deflate_tire <beamngpy.Vehicle.deflate_tire>` deflating all tires instead of the chosen one.
- Added annotation support for procedural objects.

  - You can check the updated example :repo:`v1.35/examples/procedural_meshes.py` for the usage.

- Added :pydocs:`TemplateCarGenerator <template-car-generator>` class for programmatic use of the new Template Car Generator.
- Made examples overview page available in BeamNGpy documentation.
- Added new functions :pydocs:`get_mass_properties <beamngpy.Vehicle.get_mass_properties>`, :pydocs:`get_ref_nodes <beamngpy.Vehicle.get_ref_nodes>` and :pydocs:`get_node_info <beamngpy.Vehicle.get_node_info>` to the Vehicle class.

  - These functions allow the user to get a vehicle's current mass properties, including total mass, center of gravity and inertias, get information about the vehicle's reference nodes as well as the mass and current position of every desired node.

- Improve connection and reconnection to BeamNG.tech.

  - We now detect if BeamNG.tech was closed and stop doing further connection attempts in this case, for a more responsive user experience.
  - Fixed some bugs in the connection/reconnection code.
  - Lowered connection attempt time intervals for faster response time.

- Added more launch arguments to the :pydocs:`BeamNGpy <beamngpy.BeamNGpy>` object.

  - ``BeamNGpy(..., headless=True)`` - Will start BeamNG.tech in headless mode (server mode, no window is used, GPU is required).
  - ``BeamNGpy(..., nogfx=True)`` - Will start BeamNG.tech with the null graphics mode (does not require a GPU, camera-based sensors are unavailable).
  - ``BeamNGpy(..., gfx=GFX)`` - Will start with the specified rendering API. Possible values are ``dx11`` (only on Windows), ``vk``, and ``null``.

- Added the :pydocs:`BeamNGpy.get_launch_arguments <beamngpy.BeamNGpy.get_launch_arguments>` function to return a command-line string which would be or was used to launch BeamNG.tech. 

Version 1.34, 1.34.1
====================
- The **default userpath CHANGED** to ``%localappdata%/BeamNG/BeamNG.tech`` on Linux and ``~/.local/share/BeamNG/BeamNG.tech`` on Windows. As a reminder, the simulator paths can be read at runtime using :pydocs:`BeamNGpy.system.get_environment_paths <beamngpy.api.beamng.SystemApi.get_environment_paths>` and the default userpath can be overriden with ``BeamNGpy(user='C:/requested/userpath')``.
- Updated and added World Editor tools for BeamNG.tech, read the :blog:`BeamNG.tech 0.37 changelog <beamng-tech-037>` for details.
- :pydocs:`Advanced IMU <advanced-imu>` arguments changed, ``smoother_strength`` is used instead of the old smoothing parameters.
- New API for parking assist and blind spot detection (:repo:`v1.34/examples/adas_ultrasonic.py`).
- Lane-keeping assist implementation (:repo:`v1.34/examples/lka_example.py`).
- Added method :pydocs:`save_plot <beamngpy.sensors.Radar.save_plot>` to the Radar sensor.
- Deprecated the :pydocs:`get_full_poll_request <beamngpy.sensors.Camera.get_full_poll_request>` method of the Camera sensor.
- Added :pydocs:`import_script_ai_file <beamngpy.api.vehicle.AIApi.import_script_ai_file>` API to import script AI paths into BeamNGpy.
- Added the :pydocs:`vehicle.ai.drive_using_waypoints <beamngpy.api.vehicle.AIApi.drive_using_waypoints>` API to set a list of the waypoints the AI should drive to.
- Fix the ``autoEnterVehicle`` field in the scenario prefab template file.

Version 1.33.1
==============
- Fixed an issue where the :pydocs:`Camera <camera>` sensor with ``is_streaming=True`` could fail to decode data because of a data race.
- Fixed a possible error while getting the data from the :pydocs:`Mesh sensor <mesh-sensor>`.
- Fixed the :repo133:`examples/radar_analysis.ipynb` example.

Version 1.33
============
- Various fixes for BeamNG.tech included, read the :blog:`BeamNG.tech 0.36 changelog <beamng-tech-036>` for details.
- Renamed RADAR and ultrasonic parameter from 'resolution' to 'size' for naming consistency with other sensors and outside the Python API.
- Expanded and/or improved tests for ultrasonic, RADAR, LiDAR, advanced IMU and camera sensors.

Version 1.32
============
- Headless mode added and various Linux fixes, read the :blog:`BeamNG.tech 0.35 changelog <beamng-tech-035>` for details.
- Added an 'Export to Python' button to Sensor Configuration Editors.
- Optimized :pydocs:`Scenario.sync_scene <beamngpy.Scenario.sync_scene>`.
- Created optimized :pydocs:`get_road_network <beamngpy.api.beamng.ScenarioApi.get_road_network>`, which replaces ``get_roads`` and ``get_road_edges``.
- New command-line arguments ``-tcom`` and ``-tport`` are used to launch BeamNG, read the :techdocs:`documentation <arguments_and_settings/#connect-to-beamngpy>` for more details.
- Optimized the :pydocs:`Mesh sensor <mesh-sensor>` message size.
- The :pydocs:`Camera <camera>` and :pydocs:`Lidar <lidar>` sensors were optimized to send RGB instead of RGBA data for colors.
- Added the ``integer_depth`` parameter to the ``Camera`` sensor which quantizes depth data to 1 byte per pixel on BeamNG side.
- Added the ``density`` parameter to the ``Lidar`` sensor used to control density of the point cloud.
- Updated examples to prefer disconnecting from the simulator over closing it.
- Added the adaptive cruise control API :pydocs:`AccApi <beamngpy.api.vehicle.AccApi>`. Example available at :repo132:`examples/acc_test.py`.
- Improved the Lidar tests.
- Added :pydocs:`BeamNGpy.system.get_environment_paths <beamngpy.api.beamng.SystemApi.get_environment_paths>` to get BeamNG environment paths at runtime. This is used to fill in the :pydocs:`BeamNGpy.user <beamngpy.BeamNGpy.user>` and :pydocs:`BeamNGpy.user_with_version <beamngpy.BeamNGpy.user_with_version>` fields after connecting to BeamNG.
- Added the :pydocs:`tools.TrafficConfig <beamngpy.tools.TrafficConfig>` tool for loading traffic configurations. Example available at :repo132:`examples/traffic_configuration.py`.
- The :pydocs:`Vehicle.get_part_config <beamngpy.Vehicle.get_part_config>` and :pydocs:`Vehicle.set_part_config <beamngpy.Vehicle.set_part_config>` functions now use a tree of parts instead of a list. This is to conform with BeamNG's changes of the part/slot system (check out the :drivedocs:`docs <modding/vehicle/intro_jbeam/partslotsystem>`).
- Deprecated :pydocs:`Vehicle.get_part_options <beamngpy.Vehicle.get_part_options>` because of the part configuration tree change.
- Fixed a bug where some levels (Johnson Valley) could not be loaded using :pydocs:`BeamNGpy.scenario.load <beamngpy.api.beamng.ScenarioApi.load>`.

Version 1.31
============
- Changed the default BeamNGpy TCP port to a non-ephemeral port **25252**. This should fix the "permission denied" error while trying to open a BeamNGpy connection. Please update your scripts appropriately (you can keep using the previous default port 64256 without issues).
- Various Linux fixes and a Docker template released, read the `BeamNG.tech 0.34 changelog <https://beamng.tech/blog/beamng-tech-034/>`__ for details.
- New version of :pydocs:`RoadsSensor <roads-sensor>` with:

  - spline interpolation for road width
  - filtered heading error
  - linear interpolation for curvature estimation
  - bugs fixed
  - new output added ``numlane`` (number of lanes in current travel direction)

- Added Camera/Lidar/Radar outputs to the `Tech Capture Player <https://documentation.beamng.com/beamng_tech/beamngpy/tools/capture_player/>`__.
- Fixed Radar sensor outputs on Vulkan.
- Fixed captures on case-sensitive filesystems.
- Fixed scenario loading on case-sensitive filesystems.
- Fixed some issues related to blocking in the BeamNGpy protocol on Lua side.
- Optimized TCP buffer copying on Lua side.
- Fixed hanging caused by :pydocs:`BeamNGpy.scenario.start() <beamngpy.api.beamng.ScenarioApi.start>` in some cases.
- :pydocs:`BeamNGpy.control.queue_lua_command <beamngpy.api.beamng.ControlApi.queue_lua_command>` and :pydocs:`Vehicle.queue_lua_command <beamngpy.Vehicle.queue_lua_command>` now accept the ``response`` argument to get Lua responses from the simulator.
- :pydocs:`BeamNGpy.open <beamngpy.BeamNGpy.open>` now loads the extensions specified in the ``extensions`` argument also in the case the simulator was already open.
- Fixed BeamNGpy examples which were using an invalid navigation waypoint on the ``west_coast_usa`` map.
- Fixed :pydocs:`BeamNGpy.scenario.load <beamngpy.api.beamng.ScenarioApi.load>` when the scenario was located in a non-standard location.
- Fixed the `ai_line.py <https://github.com/BeamNG/BeamNGpy/blob/v1.31/examples/ai_line.py>`__ example to have an end.
- :pydocs:`Vehicle.set_license_plate <beamngpy.api.beamng.VehiclesApi.set_license_plate>` now raises an error if the license plate cannot be set (when the "Dynamic license plates" option is disabled).
- Fixed the `beamngpyDissector.lua <https://github.com/BeamNG/BeamNGpy/tree/v1.31/debug>`__ debug plugin to properly parse ``GetScenarios`` and other messages.
- Updated most BeamNGpy examples.
- Fixed the warnings related to resources cleanup (shared memory, sockets, processes) on closing.
- **Known issues:**

  - Some multi-sensor configurations on Vulkan can cause BeamNG to stop responding.
  - The annotation camera doesn't update in some multi-sensor configurations.

Version 1.30
============
- BeamNGpy sensors are supported on Vulkan and Linux now.

  - including shared memory
  - **Known issues:**

      - ``Radar`` sensor doesn't return any data on Vulkan
      - ``Camera`` sensor doesn't work correctly with annotations on
- Added a new API for attaching and detaching couplers: :pydocs:`CouplersApi <beamngpy.api.vehicle.CouplersApi>`.
- Added a flag to disable :pydocs:`RoadsSensor <roads-sensor>` debug visualization.
- Fixed :pydocs:`BeamNGpy.scenario.restart <beamngpy.Scenario.restart>` breaking some keyboard shortcuts after calling it.
- The :pydocs:`BeamNGpy <beamngpy.BeamNGpy>` and :pydocs:`Vehicle <beamngpy.Vehicle>` objects are threadsafe now.
- Fixed the :pydocs:`set_part_config <beamngpy.Vehicle.set_part_config>` function losing the connection to the :pydocs:`Vehicle <beamngpy.Vehicle>` object
- Fixed :pydocs:`Lidar <lidar>` with ``is_streaming=True``.
- New tool for recording/replaying BeamNGpy protocol runs - `Tech Capture Player <https://documentation.beamng.com/beamng_tech/beamngpy/tools/capture_player/>`__.
- New debugging tool for BeamNGpy communication - Wireshark plugin:

  - decodes all messages exchanged between BeamNGpy and BeamNG
  - included with instructions in the `debug <https://github.com/BeamNG/BeamNGpy/tree/v1.30/debug>`__ folder of the BeamNGpy repository
- The ``determine_userpath`` function is skipped on Linux
- Renamed the ``crash_lua_on_error`` argument of :pydocs:`BeamNGpy <beamngpy.BeamNGpy>` to ``debug``, as the argument also changes other behavior (it starts recording the Tech Captures).

Version 1.29
============
- Added documentation on the sensors output signals.
- Added the ``postprocess_depth`` flag to the :pydocs:`Camera <camera>` sensor, which makes the distinction of the depth image clearer, but is computationally intensive (off by default)
- Added ``time`` as a field of the :pydocs:`State <beamngpy.sensors.State>` sensor, represents the current simulation time (which is different from the ``Timer`` sensor representing the time since the scenario start)
- Added new flag to automated sensors: ``is_dir_world_space``

  - ``False`` by default; if ``True``, then the ``dir`` argument of the sensors represents the world space direction instead of the vehicle space direction vector

- Updated `change_settings.py <https://github.com/BeamNG/BeamNGpy/blob/v1.29/examples/change_settings.py>`__ example with setting a windowed mode resolution
- Examples changed to use the new Tech Ground level (``tech_ground``) instead of the Smallgrid (``smallgrid``). We encourage the users to use the Tech Ground level as the default flat level in BeamNG.tech for the improved support of annotations and materials.

- :pydocs:`BeamNGpy.scenario.load <beamngpy.api.beamng.ScenarioApi.load>` does not resume the physics anymore

  - to pause the physics (:pydocs:`BeamNGpy.control.pause() <beamngpy.api.beamng.ControlApi.pause>`) and allow stepping (:pydocs:`BeamNGpy.control.step() <beamngpy.api.beamng.ControlApi.step>`), it is preferred to call ``BeamNGpy.control.pause()`` before ``BeamNGpy.scenario.load()`` )

- Bugfixes

  - RADAR now works without shared memory.
  - Fixed ``find_objects_class`` when getting data from the simulator.
  - Fixed IdealRADAR with ``is_send_immediately=True``.
  - Fixed ``BeamNGpy.scenario.delete`` not deleting the prefab file.
  - BeamNGpy functions using the ``cling=True`` argument should behave more reasonably when finding the ground level

    - the ``cling=True`` argument still does not work for ``Scenario.add_vehicle``

- Removals/Deprecations

  - Removed the IMU sensor. The :pydocs:`AdvancedIMU <advanced-imu>` is a replacement with more features.
  - Removed examples which used the deprecated old IMU sensor.
  - Removed LidarVisualizer and the pyopengl dependency

Version 1.28
============
- Functionality added to allow the import of heightmaps (from 2D Python arrays).
- Optimized network communication by removing extra acknowledgement messages.
- The way of launching BeamNG.tech from BeamNGpy has changed. If you are launching BeamNG.tech
  without BeamNGpy and want to connect BeamNGpy later, you should change the command-line arguments
  you are using to:

  ``BeamNG.tech.x64.exe -console -nosteam -tcom-listen-ip 127.0.0.1 -lua extensions.load('tech/techCore');tech_techCore.openServer(64256)``
- Added scenarios on ``IdealRADAR`` sensor use, to `plot radar data <https://github.com/BeamNG/BeamNGpy/blob/v1.28/examples/IdealRADARSensor_plot_data.py>`__ and `track objects <https://github.com/BeamNG/BeamNGpy/blob/v1.28/examples/IdealRADARSensor_IDs_tracking.py>`__.
- Added `scenario <https://github.com/BeamNG/BeamNGpy/blob/v1.28/examples/roads_plot.py>`__ on road profile plotting.

- Bugfixes

  - The `Vehicle.logging <beamngpy.html#beamngpy.api.vehicle.LoggingApi>`__ module has been fixed and is usable again.
  - Fixed OpenStreetMap importer to manage mixed data as input in some cases.

Version 1.27.1
==============
- `Camera <beamngpy.html#camera>`__ sensor improvements

  - Added the `Camera.stream <beamngpy.html#beamngpy.sensors.Camera.stream>`__ function
    for easier retrieval of camera images being streamed through shared memory

  - Added the `Camera.poll_raw <beamngpy.html#beamngpy.sensors.Camera.poll_raw>`__ and
    `Camera.stream_raw <beamngpy.html#beamngpy.sensors.Camera.stream_raw>`__ functions
    for getting raw bytes from the simulator, the conversion to a bitmap image is skipped

  - Added the ``camera_streaming.py`` `example <https://github.com/BeamNG/BeamNGpy/blob/v1.27.1/examples/camera_streaming.py>`__
    to showcase these functions

Version 1.27
============

- New features

  - `GPS <beamngpy.html#gps>`__ sensor added

    - check the `documentation <beamngpy.html#gps>`__ or the ``GPS_trajectory.py`` `example script <https://github.com/BeamNG/BeamNGpy/tree/master/examples/GPS_trajectory.py>`__ for more information on usage

  - `RoadsSensor <beamngpy.html#roads-sensor>`__ sensor added
  - `IdealRadar <beamngpy.html#ideal-radar>`__ sensor added
  - RADAR sensor now reads the Doppler velocity from vehicles in the simulation as well as static objects.
  - BeamNGpy now fully supports loading existing missions and Flowgraph scenarios. Look into the `Scenario Control <https://github.com/BeamNG/BeamNGpy/tree/master/examples/scenario_control.ipynb>`__ example notebook to learn more.
  - Beam stresses added as a mode to the ``AdvancedIMU`` sensor.
  - Camera, Lidar, and Radar sensor readings can now be streamed directly to shared memory in BeamNGpy, using dedicated ``stream()`` functions now found in the respective BeamNGpy sensor classes. This represents an alternative to the polling method used previously.

- BeamNGpy projects updated for latest BeamNG.tech version

  - `Impactgen <https://github.com/BeamNG/impactgen>`__: A script to generate various vehicle impact scenarios and output surround views of the affected vehicle in color and semantically annotated images.
  - `BeamNG.gym <https://github.com/BeamNG/BeamNG.gym>`__: A collection of Gymnasium environments that cover various driving tasks simulated in BeamNG.tech.

- API changes

  - Relative camera interface changed to use vectors instead of quaternions.
  - Changed the input and output types of the ``BeamNGpy.scenario.get_scenarios`` function:

    - the ``levels`` argument is now a list of level names or instances of the Level class to get scenarios for
    - the return value is now a dictionary where the keys are the level names, and the values are lists of scenarios for the given level
  - Removed the ``level`` argument of ``BeamNGpy.scenario.get_current``, as the level information is now queried from the simulator.
  - Function added to the ``Vehicle`` class to deflate vehicle tires, e.g. to simulate tire blowout.

- Bugfixes

  - Fixed a bug where loading a BeamNGpy scenario could cause an infinite-loading screen glitch.
  - Fixed the ``Mesh`` sensor not working.
  - Part annotations for vehicles are working again.
  - Bug fixed when using multiple ultrasonic sensors, where the first sensor would not update in simulator.
  - Bug fixed when using ultrasonic sensor, relating to failure to detect at some angles to surfaces
  - Bug fixed with ultrasonic sensor, relating to typos in parameter names, rendering some parameters unusable from BeamNGpy.
  - Bug fixed with ``AdvancedIMU`` sensor, when using gravity. Did not work from BeamNGpy before.
  - Bug fixed with ``AdvancedIMU`` sensor, relating to the smoothing not working from BeamNGpy.
  - Bug fixed with the relative camera, which was not operating correctly.

- Miscellaneous

  - The physics update rate of BeamNG.tech launched from BeamNGpy is being changed from 4000 to 2000 times per second to be consistent with the default for the simulator. To change the physics update rate to a different value, you can pass the ``-physicsfps <DESIRED_VALUE>`` argument to the simulator binary.
  - Scenarios created using BeamNGpy are now using the JSON format for prefab generation instead of the old TorqueScript format.
  - BeamNG.tech connection to the simulator is now by default listening on the local interface only (``127.0.0.1``). You can change it to listen on other IP addresses by using the ``listen_ip`` argument in the ``BeamNGpy.open`` function, or the ``-tcom-listen-ip`` command-line argument, if you are not launching BeamNG.tech using BeamNGpy.
  - Optimized Python processing of the depth camera image (thanks for the `contribution <https://github.com/BeamNG/BeamNGpy/pull/229>`__!)

Version 1.26.1
==============

- New features

  - OpenDrive (.xodr) importer added, and new example created in Examples folder.

  - OpenStreetMap (.osm) importer and exporter added, and new examples created in Examples folder.

  - Eclipse Sumo (.nod.xml and .edg.xml) importer and exporter added, and new examples created in Examples folder.

- BeamNGpy fixes / improvements

  - Improved/added documentation

    - ``Scenario`` class now has all parameters documented.
    - ``BeamNGpy.debug`` API methods are now documented
    - ``BeamNGpy.env`` now contains more information about the 'time of day' object
    - Added documentation for RADAR and Mesh sensors

  - ``Vehicle.set_part_config`` now does not recreate the existing connection to the simulator, as it was not needed

  - Small refactor of unit tests, the automated sensor scripts are now also runnable under the ``pytest`` framework

  - Invalid vehicle and scene object names produced error in the simulation, now the validation is done on BeamNGpy side

    - name cannot start with the ``%`` character or a digit
    - name cannot contain the ``/`` character
  - Added new options to ``BeamNGpy.scenario.load`` called ``connect_player_vehicle`` and ``connect_existing_vehicles``

    - ``connect_player_vehicle`` is ``True`` by default and it connects the player vehicle to the simulation after scenario load
    - ``connect_existing_vehicles`` is ``True`` by default and it connects all the already existing vehicles to the simulation after scenario load
    - setting these options to ``False`` can reduce the loading time by skipping the connection-establishing part, and these vehicles can still be connected manually using ``Vehicle.connect``

  - Added ``crash_lua_on_error`` option to the BeamNGpy constructor

    - behaves in the same way as the option of the same name in ``BeamNGpy.open``


Version 1.26
============
- RADAR sensor

  - Sensor currently works with static scenery but not vehicles.  Will be added in later update.
  - Sensor comes with standard Lua API and BeamNGpy API.
  - Example scripts `provided <https://github.com/BeamNG/BeamNGpy/blob/master/examples/radar_analysis.ipynb>`__ in BeamNGpy.
- Vehicle meshes now available in BeamNGpy

  - Can provide data up to 2000 times per second.
  - Vehicle nodes and physics triangle data available in BeamNGpy, including for individual vehicle wheels.
  - Comes with standard Lua API and BeamNGpy API.
  - Post-processing written in BeamNGpy to compute mesh connectivity data and analyse the mesh data (position, mass, force, velocity).
  - Example scripts `provided <https://github.com/BeamNG/BeamNGpy/blob/master/examples/vehicle_mesh_data.py>`__ in BeamNGpy.
- IMU sensor

  - Added ability to filter gyroscopic readings (as well as acceleration readings). Separate data filtering is used for each.
- Sensor suite bug fixes

  - Fix: problem when changing the requested update times/priority parameters after various sensors were already created, sensor would not update correctly/quickly.
  - Fix: gravity vector was not being applied correctly in IMU sensor.
  - Fix: camera images from static sensors were being rendered upside down.
  - Fix: LiDAR sensor was not returning the whole point cloud in BeamNGpy
- Export BeamNG maps as .xodr files (OpenDrive)

  - BeamNGpy now provides the option to export our map road networks as .xodr files (OpenDrive). The exported road networks contain elevation and road wideness data, along with junction connectivity. On top of this, BeamNGpy also includes a new :pydocs:`class <beamngpy.tools.RoadNetworkExporter>` with which to analyse the road network data oneself, and process it as required.
- BeamNGpy fixes / improvements

  - Optimized the speed of depth camera processing
  - Added new API:

    - ``BeamNGpy.env.get_tod`` for getting the information about the time of day
    - ``BeamNGpy.env.set_tod`` for setting the time-of-day information, allowing to control the day/night cycle from Python
    - ``BeamNGpy.env.get_gravity`` for getting the current value of the strength of gravity in the simulator.
    - ``Vehicle.get_center_of_gravity`` for getting the center of gravity of a vehicle.

  - Added option to remove procedural meshes
  - Added new option to ``BeamNGpy.open`` called ``crash_lua_on_error``

    - If ``False`` (the default), then Lua crashes in the simulator will not break the connection between BeamNG.tech and BeamNGpy. Set to ``True`` for getting proper stacktraces and easier debugging.
  - Added new option to ``BeamNGpy.scenario.load`` called ``precompile_shaders``

    - If ``True`` (the default), asynchronous shader compilation is disabled. That means the first loading of a map will take longer time, but all parts of the map will be preloaded. If ``False``, the camera sensor can have issues shortly after starting the scenario.
  - Better handling of errors and crashes in the BeamNGpy TCP protocol.
  - Fixed ``vehicle.control`` with zero integer arguments being ignored.
  - Re-added ``BeamNGpy.scenario.get_vehicle`` (removed by accident in the last release).
  - ``BeamNGpy.settings.set_deterministic`` and ``BeamNGpy.settings.set_steps_per_second`` are not persistent anymore and are applied only for a single run of the simulation.

Version 1.25.1
==============
- fixed in BeamNG.tech v0.27.1.0: converted all vehicle rotations sent to BeamNGpy to be consistent with each other
  - if the rotation you are using is 180° rotated across the Y axis, you can use the ``beamngpy.quat.flip_y_axis`` function to flip it
- fixed ``BeamNGpy.vehicles.replace`` to respect vehicle color and license plate text

Version 1.25
============
- Added type hints to the whole BeamNGpy codebase
- Updated `documentation <https://documentation.beamng.com/api/beamngpy/>`_ to be more readable

- Modularized BeamNGpy API

  - The functions on the BeamNGpy object are now split into modules for easier navigation:

    - ``BeamNGpy.camera`` - configuring the in-game camera
    - ``BeamNGpy.control`` - controlling the simulator state (pausing, stepping, quitting the simulator)
    - ``BeamNGpy.debug`` - drawing debug objects
    - ``BeamNGpy.env`` - controlling the environment state (time of day, gravity)
    - ``BeamNGpy.scenario`` - loading/starting/stopping a BeamNG scenario
    - ``BeamNGpy.settings`` - changing the simulator's settings
    - ``BeamNGpy.system`` - info about the host system
    - ``BeamNGpy.traffic`` - controlling the traffic
    - ``BeamNGpy.ui`` - controlling the GUI elements of the simulator
    - ``BeamNGpy.vehicles`` - controlling vehicles
  - Some of the functions on the ``Vehicle`` object are also moved into modules for easier navigation:

    - ``Vehicle.ai`` - controlling the AI of the vehicle
    - ``Vehicle.logging`` - controlling the in-game logging
  - the previous, not modularized API is still available for backwards compatibility reasons
  - see more in the `documentation <https://documentation.beamng.com/api/beamngpy/>`_

- Advanced IMU sensor

  - replaces the accelerometer sensor from last release
  - improves upon the existing IMU sensor by using a more advanced algorithm, and provides readings at up to 2000 Hz
- Powertrain sensor

  - new sensor for analysing powertrain properties at high frequency (up to 2000 Hz)
  - new test/demo scripts are available to show execution of this sensor

- New BeamNGpy functionality

  - added support for a custom binary name in BeamNGpy constructor
  - ``BeamNGpy.traffic.spawn`` to spawn traffic without a set of predefined vehicles
  - ``BeamNGpy.traffic.reset`` to reset all traffic vehicles from the player (teleport them away).
  - ``Vehicle.teleport`` now supports changing rotation without resetting the vehicle
  - ``BeamNGpy.open`` now always tries to connect to already running simulator no matter the value of the launch argument
  - ``Vehicle.switch``, ``Vehicle.focus`` to switch the simulator's focus to the selected vehicle
  - ``BeamNGpy.vehicles.spawn`` now has a new argument ``connect`` to allow for not connecting the newly spawned vehicle to BeamNGpy
  - ``Vehicle.recover`` to repair a vehicle and teleport it to a drivable position
  - ``BeamNGpy.vehicles.replace`` to replace a vehicle with another one at the same position
  - ``beamngpy.quat.quat_multiply`` utility function to multiply two quaternions
  - optimized the ``Camera`` sensor decoding to be faster
  - updated the required Python packages to newer versions
  - ``Vehicle.set_license_plate`` to set a license plate text for a vehicle
  - ``Vehicle.sensors.poll`` now allows also polling only a specified list of sensor names
  - ``BeamNGpy.disconnect`` to disconnect from the simulator without closing it
  - changed ``Camera`` sensor default parameters to not include annotation and depth data (for faster polling)
  - added the optional ``steps_per_second`` parameter to ``BeamNGpy.settings.set_deterministic``
  - ``BeamNGpy.control.return_to_main_menu`` to exit the currently loaded scenario
  - added the parameter ``quit_on_close`` to the BeamNGpy constructor. If set to ``False``, ``BeamNGpy.close`` will keep the simulator running.

- Bugfixes

    - ``Vehicle.state['rotation']`` now returns vehicle rotation consistent with the rest of the simulator. Previously, this rotation was rotated 180° around the Y axis.

      - ⚠️ if you are using ``Vehicle.state['rotation']`` in your existing scripts, you may need to flip it back for your intended use. You can use ``beamngpy.quat.quat_multiply((0, 0, 1, 0), <your_rotation>)`` for that purpose.
    - fixed the issue with BeamNGpy scenarios sometimes resetting and not working properly after loading
    - fixed ``Camera.extract_bounding_boxes`` not to crash on non-Windows systems
    - fixed ``beamng.scenario.start()`` not working when the simulator was paused with ``beamng.control.pause()`` before
    - fixed vehicle color and license plate text not being applied to dynamically spawned vehicles

- BeamNGpy protocol: added support for out-of-order protocol messages
- Deprecations

    - the ``remote`` argument of the ``BeamNGpy`` class is not used anymore

Version 1.24
============
- Major changes to the protocol communicating between BeamNG.tech and BeamNGpy

  - Be aware that versions of BeamNG.tech older than 0.26 are not compatible with BeamNGpy 1.24
    and older versions of BeamNGpy will not work with BeamNG.tech 0.26.
- Major updates to BeamNGpy sensor suite and its API

  - The public API of the ``Camera``, ``Lidar`` and ``Ultrasonic`` sensors changed heavily, please see
    the ``examples`` folder to see their usage.
- Accelerometer sensor now available
- Add support for loading TrackBuilder tracks
- Add support for loading Flowgraph scenarios
- Fix: multiple vehicles now do not share color in instance annotations
- Add ``Vehicle.teleport`` helper function which allows to teleport a vehicle directly through its instance
- ``BeamNGpy.open`` now tries to (re)connect to already running local instance
- Removed deprecated BeamNGpy functionality

  - ``setup_logging`` (superseded by ``set_up_simple_logging`` and ``config_logging``)
  - ``rot`` argument used for setting rotation of objects and vehicles in Euler angles, use ``rot_quat`` which expects quaternions
    (you can use the helper function ``angle_to_quat`` to convert Euler angles to quaternions)
  - ``update_vehicle`` function is removed
  - the ``requests`` argument in ``Vehicle.poll_sensors`` is removed
  - ``poll_sensors`` now does not return a value
  - the ``deploy`` argument of ``BeamNGpy.open`` is removed

Version 1.23.1
==============
- Add Feature Overview notebook
- Add argument checking to the IMU sensor
- Add support for Mesh Roads
- Add option to log BeamNGpy protocol messages
- Fix duplicate logging when calling ``config_logging`` multiple times

Version 1.23
============
- Fix semantic annotations (supported maps are Italy and ECA)
- Add option to teleport vehicle without resetting its physics state
- Add option to set velocity of a vehicle by applying force to it
- Support for updated ultrasonic sensor
- New sensor API - LiDAR, ultrasonic sensor
- Fix camera sensor creating three shared memories even when not needed
- Add BeamNGpy feature overview example notebook
- Remove research mod deployment and ``setup-workspace`` phase of setup
- (Experimental) Support for Linux BeamNG.tech servers

Version 1.22
============
- Hide menu on a scenario start
- Do not detach the state sensor on disconnecting a vehicle, as this disallows the reuse of vehicle objects
- Fix camera sensor logging error
- Fix 'Using mods with BeamNGpy' demo notebook

Version 1.21.1
==============
- Fix example notebooks

Version 1.21
============
- Fix and restructure ``logging`` usage
- Add more verbose logging
- Fix message chunking in networking
- Update examples/tests to address GridMap being gone
- Improve handling of userpath discovery and mod deployment

Version 1.20
============
- Adjust userpath handling according to changes in BeamNG.drive from 0.22 onwards
- Overhaul documentation style and structure
- Add function to set up userpath for BeamNG.tech usage
- Add multicam test
- Fix issue when multiple functions are waiting in researchGE.lua
- Fix instance annotations always being rendered even when not desired


Version 1.19.1
==============
- Swap client/server model to allow multiple BeamNGpy instances to connect to one running simulator simultaneously
- Add ``Level`` class representing a level in the simulation
- Change ``Scenario`` class to point to ``Level`` it is in
- Add ``get_levels``, ``get_scenarios``, ``get_level_scenarios``, ``get_levels_and_scenarios`` methods to ``BeamNGpy`` class to query available content
- Add ``get_current_scenario`` method to ``BeamNGpy`` class to query running scenario
- Add ``get_current_vehicles`` method to ``BeamNGpy`` class to query active vehicles
- Add ``SceneObject`` class to the ``scenario`` module as a basis for the various types of objects in a scene in BeamNG.tech, currently including ``DecalRoad``
- Add ``get_scenetree`` and ``get_scene_object`` methods to ``BeamNGpy`` class to enable querying objects in the active scene
- Add ``add_debug_spheres``, ``add_debug_polyline``, ``add_debug_cylinder``, ``add_debug_triangle``, ``add_debug_rectangle``, ``add_debug_text``, ``add_debug_square_prism`` methods to ``BeamNGpy`` class to visualize 3D gizmos in the simulator
- Add Inertial Measurement Unit sensors
- Add Ultrasonic Distance Measurement sensor
- Add noise module to randomize sensor data for cameras and lidars
- Add instance annotation option to ``Camera`` sensor including methods to ``extract_bboxes``, ``export_bbox_xml``, and ``draw_bboxes`` for bounding-box-related operations based on semantic and instance annotations (limited to vehicles right now)
- Add options to use only socket-based communication for ``Camera`` and ``Lidar`` sensor
- Add methods to configure BeamNG.tech's Vehicle Stats Logger from BeamNGpy
- Add FAQ to README
- Add Contributor License Agreement and guidelines
- Fix stray dependency on PyScaffold
- Fix lidar points being visible in camera sensor images

Version 1.18
============
- Add function to switch current viewport to the relative camera mode with options to control the position of the camera
- Add function to display debug lines in the environment
- Add function to send Lua commands to be executed inside the simulation

Version 1.17.1
==============
- Fix deterministic mode ignoring user-defined steps per second

Version 1.17
============
- Add ``change_setting`` and ``apply_graphics_setting`` methods including a usage example
- Add option to specify rotations as quaternions where appropriate
- Add example for querying the road network

Version 1.16.5
==============
- Fix prefab compilation

Version 1.16.4
==============
- Add ``teleport_scenario_object`` method to ``BeamNGpy`` class
- Update vehicle state example
- Fix decal road positioning
- Fix ``spawn_vehicle`` not setting color and license plate correctly
- Fix ``spawn_vehicle`` rotation in degrees

Version 1.16.3
==============
- Fix lidar visualizer using wrong buffer types in newer PyOpenGL version

Version 1.16.2
==============
- Update values of `Electrics` sensor not following our naming conventions
- Fix camera orientation issue
- Add example for using the `Camera` sensor like a multishot camera

Version 1.16.1
==============
- Fix spaces in vehicle names breaking the scenario prefab

Version 1.16
============
- Make BeamNGpy ship required Lua files and deploy them as a mod on launch
- Add traffic controls
- Add option to specify additional Lua extensions to load per vehicle
- Add ``set_lights`` method to vehicle class
- Add test for setting lights
- Add test for vehicle bounding box
- Add ``over_objects`` field to ``Road`` class
- Fix lack of `__version__`
- Fix electrics sensor not returning values directly
- Fix `ai_set_script` teleporting vehicle

Version 1.15
============
- Add option to pass additional Lua extensions to be loaded on startup
- Fix waiting for vehicle spawn after changing parts to hang infinitely

Version 1.13
============
- Add option to disable node interpolation on roads
- Add `get_bbox()` method to `Vehicle` class

Version 1.12
============
- Add option to specify road ID for placed DecalRoads

Version 1.11
============
- Add ``StaticObject`` class to scenario module that allows placement of
  static meshes
- Add option for visualization to the Lidar sensor
- Add helper functions to query scenario for certain objects in the world
- Add example notebook showcasing procedural mesh and static mesh placement
  including a scenario camera
- Fix vehicle state not being synchronized properly
- Fix scenario unloading glitch
- Fix ``ai_drive_in_lane`` not updating GUI state correctly
- Fix camera sensor showing residual head-/taillight flare

Version 1.10
============
- Add functions to spawn/despawn vehicles during a scenario
- Add script AI function to vehicle and update AI line example accordingly
- Add function to change AI aggression
- Add functions to place procedurally generated primitives in the environment
- Add unit tests for sensors, scenarios, and vehicles
- Fix scenario not being cleared when BeamNG instance is closed

Version 1.9.1
=============
- Make scenario generation & loading respect user path setting

Version 1.9
===========
- Add function to switch active vehicle
- Add function to set position & orientation of the ingame camera

Version 1.8
===========
- Add vehicle teleporting function to ``BeamNGpy`` class
- Add time of day control
- Add function to switch weather presets
- Add function to await vehicle spawns
- Expose part configuration options of vehicles
- Expose current part configuration of vehicles
- Add function to change part configuration of vehicles
- Add function to change vehicle colour
- Add more documentation

Version 1.7.1
=============
- Make ai methods switch to appropriate modes

Version 1.7
===========
- Add manual gear control
- Add shift mode control

Version 1.6
===========
- Add option to set target waypoint for builtin vehicle AI
- Make shmem handle unique OS-wide

Version 1.5
===========
- Add ``get_gamestate()`` to ``BeamNGpy`` class
- Make vehicle state being synched upon initial connection
- Fix vehicle state not being updated on poll if only gameengine-specific
  sensors were attached.

Version 1.4
===========
- Add vehicle-level state updates
- Rework code to work with existing scenarios/vehicles

Version 1.3
===========
- Add support to specify polyline with per-vertex speed to the AI

Version 1.2
===========
- Add wait option to step function in ``beamng.py``

Version 1.1
===========
- Add basic Lidar point cloud visualiser
- Add AI control to vehicles
- Add option to attach cameras to scenarios to render frames relative to
  world space

Version 1.0
===========

- Restructure code to offer modular sensor model
- Implement scenario class to specify and generate BeamNG scenarios
- Implement vehicle class that offers control over vehicles and ways  to
  dynamically de-/attach sensors
- Implement shared memory communication to boost performance
- Add Camera sensor with colour, depth, and annotation data
- Add multi-cam support
- Add lidar sensor
- Add G-Force sensor
- Add damage sensor
- Add electrics sensor
- Add control over simulation timescale and stepping through simulation at
  fixed rates
- Add example code demonstrating scenario specification with control of a
  vehicle that has various sensors attached

Version 0.4
===========
- Add ``move_vehicle()`` method.

Version 0.3.6
=============
- Pass configured host and port to BeamNG.drive process.

Version 0.3.5
=============
- Fix ``close()`` in ``BeamNGPy`` not checking if there's even a process to be
  killed.

Version 0.3.4
=============
- Fix messages being split incorrectly when the message happened to contain a
  newline through msgpack encoding.

Version 0.3.3
=============
- Make ``BeamNGPy`` class take ``**options`` and add ``console`` as one to allow
  running BeamNG.drive with the console flag.

Version 0.3.2
=============
- Make BeamNGpy assume a running instance if binary is set to ``None``
- Add option to change vehicle cursor

Version 0.3.1
=============
- Add ``restart_scenario`` method to restart a running scenario

Version 0.3
===========
- Add method to pause simulation
- Add method to resume simulation

Version 0.2
===========
- Add option to specify image size when requesting vehicle state
- Add blocking method to get vehicle state
- Add method to set relative camera
- Add methods to hide/show HUD
- Default to realistic gearbox behaviour
- Add ``gear`` property to vehicle state
- Add ``gear`` as an option to vehicle input representing the gear the vehicle
  is supposed to shift to.

Version 0.1.2
=============
- Remove fstrings from documentation
- Add option to override BeamNG.drive binary being called

Version 0.1
===========
- Basic IPC and example functions

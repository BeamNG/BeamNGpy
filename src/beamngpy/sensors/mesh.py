from __future__ import annotations

import math
from collections.abc import Iterable
from logging import getLogger
from typing import TYPE_CHECKING, Any

import matplotlib
import matplotlib.pyplot as plt
import seaborn as sns
from matplotlib import collections as mc

from beamngpy.connection import CommBase
from beamngpy.logging import LOGGER_ID
from beamngpy.types import StrDict

if TYPE_CHECKING:
    from beamngpy.beamng import BeamNGpy
    from beamngpy.vehicle import Vehicle

__all__ = ["Mesh"]


class Mesh(CommBase):
    """
    An automated sensor to retrieve vehicle JBeam mesh stress and node kinematics at physics rate.
    Static JBeam metadata is fetched once on creation into:

    - ``self.nodes``: ``{nid: {'name': str, 'part': str}}``
    - ``self.beams``: ``{cid: {'id1': int, 'id2': int, 'node1': str, 'node2': str, 'name': str, 'parts': tuple[str, ...]}}``
    - ``self.parts``: ``{part_name: {'nodes': list[int], 'beams': list[int]}}``

    Args:
        name: A unique name for this mesh sensor.
        bng: The BeamNGpy instance, with which to communicate to the simulation.
        vehicle: The vehicle to which this sensor should be attached. Note: a vehicle must be provided for the mesh sensor.
        gfx_update_time: The gfx-step time which should pass between sensor reading updates to the user, in seconds. Negative disables automatic updates.
        physics_update_time: The physics-step sampling period, in seconds.
        is_send_immediately: If True, ``poll()`` queries the latest single physics sample directly from VLUA; if False, returns 0-indexed batches from GE Lua.
        groups_list: A list of JBeam ``partOrigin`` group names to monitor. Optional. If empty (and no other beam selectors are set), all mesh nodes/beams are included.
        beam_cids: Optional 0-based beam ``cid`` indices to monitor.
        beam_nodes: Optional pairs of JBeam node names ``(node1, node2)`` identifying beams to monitor.
        beam_names: Optional substring filters matched against JBeam beam ``name`` or ``tag``.
        node_mode: Node sampling mode: ``'all'``, ``'endpoints'``, or ``'none'`` (beams only).
        is_visualised: Whether monitored beams are highlighted on the vehicle in-simulation.
    """

    def __init__(
        self,
        name: str,
        bng: BeamNGpy,
        vehicle: Vehicle,
        gfx_update_time: float = 0.0,
        physics_update_time: float = 0.015,
        is_send_immediately: bool = False,
        groups_list: Iterable[str] | None = None,
        beam_cids: Iterable[int] | None = None,
        beam_nodes: Iterable[tuple[str, str] | list[str]] | None = None,
        beam_names: Iterable[str] | None = None,
        node_mode: str = "all",
        is_visualised: bool = False,
    ):
        super().__init__(bng, vehicle)

        self.logger = getLogger(f"{LOGGER_ID}.Mesh")

        self.name = name
        self.vehicle = vehicle
        self.vid = vehicle.vid
        self.is_send_immediately = is_send_immediately
        self.node_mode = node_mode

        self.node_positions: dict[int, StrDict] = {}
        self._monitored_beam_cids: set[int] | None = None
        self._latest_broken: set[int] = set()
        self._load_catalog()

        self.send_ack_ge(
            "OpenMesh",
            ack="OpenedMesh",
            name=name,
            vid=self.vid,
            GFXUpdateTime=gfx_update_time,
            physicsUpdateTime=physics_update_time,
            isSendImmediately=is_send_immediately,
            partOrigins=list(groups_list or ()),
            beamCids=[int(c) for c in (beam_cids or ())],
            beamNodes=[[str(p[0]), str(p[1])] for p in (beam_nodes or ())],
            beamNames=[str(n) for n in (beam_names or ())],
            nodeMode=node_mode,
            isVisualised=is_visualised,
        )
        self.logger.info(f'Opened Mesh sensor: "{name}"')

        self.sensor_id = int(self.send_recv_ge("GetMeshId", name=self.name)["data"])
        self.logger.debug(f"Mesh - sensor created: {self.name}")

    def _load_catalog(self) -> None:
        catalog = self.send_recv_veh("GetMeshCatalog")["data"]
        parts: dict[str, dict[str, list[int]]] = {
            p[0]: {"nodes": [], "beams": []} for p in catalog["parts"]
        }
        nodes: dict[int, StrDict] = {}
        for nid, (name, part) in self._as_int_dict(catalog["nodes"]).items():
            nodes[nid] = {"name": name, "part": part}
            parts[part]["nodes"].append(nid)

        beams: dict[int, StrDict] = {}
        for cid, (id1, id2, name, origin) in self._as_int_dict(catalog["beams"]).items():
            i1, i2 = int(id1), int(id2)
            n1 = nodes.get(i1) or {"name": "", "part": ""}
            n2 = nodes.get(i2) or {"name": "", "part": ""}
            beam_parts = tuple(dict.fromkeys(p for p in (origin, n1["part"], n2["part"]) if p))
            beams[cid] = {
                "id1": i1,
                "id2": i2,
                "node1": n1["name"],
                "node2": n2["name"],
                "name": name,
                "parts": beam_parts,
            }
            for part in beam_parts or ("",):
                parts[part]["beams"].append(cid)

        self.parts, self.nodes, self.beams = parts, nodes, beams

    @staticmethod
    def _as_int_dict(raw: Any) -> dict[int, Any]:
        if not raw:
            return {}
        if isinstance(raw, list):
            return {i: v for i, v in enumerate(raw, 1)}
        return {int(k): v for k, v in raw.items()}

    @classmethod
    def _normalize_sample(cls, sample: Any) -> StrDict:
        if not isinstance(sample, dict) or "time" not in sample:
            return {}
        raw_broken = sample.get("broken")
        broken = (
            [int(v) for _, v in sorted(cls._as_int_dict(raw_broken).items())]
            if isinstance(raw_broken, dict)
            else [int(v) for v in (raw_broken or ())]
        )
        return {
            "time": sample["time"],
            "nodes": {
                nid: {"pos": v[0], "force": v[1], "vel": v[2], "mass": v[3]}
                for nid, v in cls._as_int_dict(sample.get("nodes")).items()
            },
            "beams": cls._as_int_dict(sample.get("beams")),
            "broken": broken,
        }

    @classmethod
    def _normalize_batch(cls, raw: Any) -> dict[int, StrDict]:
        return {
            idx: norm
            for idx, sample in sorted(cls._as_int_dict(raw).items())
            if (norm := cls._normalize_sample(sample))
        }

    def _update_state_from_sample(self, sample: StrDict) -> None:
        self.node_positions = sample["nodes"]
        self._monitored_beam_cids = set(sample["beams"].keys())
        self._latest_broken = set(sample["broken"])

    def remove(self) -> None:
        """
        Removes this sensor from the simulation.
        """
        self.send_ack_ge("CloseMesh", ack="ClosedMesh", name=self.name, vid=self.vid)
        self.logger.info(f'Closed Mesh sensor: "{self.name}"')

    def poll(self) -> dict[int | str, Any]:
        """
        Gets the most-recent readings for this sensor.
        Note: if this sensor was created with a negative update rate, then there may have been no readings taken.

        Returns:
            When ``is_send_immediately=False`` (default), a 0-indexed dictionary of physics samples
            ``{0: sample, 1: sample, ...}`` ordered oldest-to-newest (or ``{}`` if no new samples are available).
            When ``is_send_immediately=True``, a single ``sample`` dictionary (or ``{}``).

            Each ``sample`` dictionary has the following structure:

            - ``'time'`` (``float``): Simulation time of the sample, in seconds.
            - ``'beams'`` (``dict[int, float]``): Map of monitored beam ``cid`` to axial stress (``{cid: stress}``), in Newtons.
            - ``'broken'`` (``list[int]``): Monitored beam ``cid`` indices broken at this physics sample (``[]`` when all are intact).
            - ``'nodes'`` (``dict[int, dict]``): Map of monitored node ``cid`` to a dictionary (``{nid: {'pos', 'force', 'vel', 'mass'}}``) with:

              - ``'pos'`` (``{'x': float, 'y': float, 'z': float}``): Node position relative to the vehicle, in meters.
              - ``'force'`` (``{'x': float, 'y': float, 'z': float}``): Force vector acting on the node, in Newtons.
              - ``'vel'`` (``{'x': float, 'y': float, 'z': float}``): Velocity vector of the node, in m/s.
              - ``'mass'`` (``float``): Node mass, in kg.
        """
        if self.is_send_immediately:
            raw = self.send_recv_veh(
                "PollMeshVE", name=self.name, sensorId=self.sensor_id
            )["data"]
            result: dict[int | str, Any] = self._normalize_sample(raw)
            latest = result
        else:
            result = self._normalize_batch(
                self.send_recv_ge("PollMeshGE", name=self.name)["data"]
            )
            latest = result[max(result)] if result else {}
        if result:
            self._update_state_from_sample(latest)
            self.logger.debug(f"Mesh - readings received: {self.name}")
        return result

    def send_ad_hoc_poll_request(self) -> int:
        """
        Sends an ad-hoc polling request to the simulator. This will be executed by the simulator immediately, but will take time to process, so the
        result can be queried after some time has passed. To check if it has been processed, we first call the ``is_ad_hoc_poll_request_ready()`` function,
        then call the ``collect_ad_hoc_poll_request()`` function to retrieve the sensor reading.

        Returns:
            A unique Id number for the ad-hoc request.
        """
        self.logger.debug(f"Mesh - ad-hoc polling request sent: {self.name}")
        return int(
            self.send_recv_ge("SendAdHocRequestMesh", name=self.name, vid=self.vid)["data"]
        )

    def is_ad_hoc_poll_request_ready(self, request_id: int) -> bool:
        """
        Checks if a previously-issued ad-hoc polling request has been processed and is ready to collect.

        Args:
            request_id: The unique Id number of the ad-hoc request. This was returned from the simulator upon sending the ad-hoc polling request.

        Returns:
            A flag which indicates if the ad-hoc polling request is complete.
        """
        self.logger.debug(f"Mesh - ad-hoc polling request checked: {self.name}")
        return bool(
            self.send_recv_ge("IsAdHocPollRequestReadyMesh", requestId=request_id)["data"]
        )

    def collect_ad_hoc_poll_request(self, request_id: int) -> dict[int, StrDict]:
        """
        Collects a previously-issued ad-hoc polling request, if it has been processed.

        Args:
            request_id: The unique Id number of the ad-hoc request. This was returned from the simulator upon sending the ad-hoc polling request.

        Returns:
            A 0-indexed dictionary of physics samples in the same format as ``poll()`` in batched mode.
        """
        raw = self.send_recv_ge("CollectAdHocPollRequestMesh", requestId=request_id)["data"]
        batch = self._normalize_batch(raw)
        if batch:
            self._update_state_from_sample(batch[max(batch)])
        self.logger.debug(f"Mesh - ad-hoc polling request collected: {self.name}")
        return batch

    def get_requested_update_time(self) -> float:
        """
        Gets the current requested graphics-step update time for this sensor.

        Returns:
            The current requested update time, in seconds.
        """
        return float(
            self.send_recv_ge("GetMeshRequestedUpdateTime", name=self.name)["data"]
        )

    def set_requested_update_time(self, requested_update_time: float) -> None:
        """
        Sets the current 'requested update time' value for this sensor.

        Args:
            requested_update_time: The new requested graphics-step update time, in seconds.
        """
        self.send_ack_ge(
            "SetMeshRequestedUpdateTime",
            ack="CompletedSetMeshRequestedUpdateTime",
            name=self.name,
            vid=self.vid,
            GFXUpdateTime=requested_update_time,
        )

    def get_is_visualised(self) -> bool:
        """
        Gets whether monitored beams are currently visualised on the vehicle in-simulation.

        Returns:
            True if beam visualisation is enabled, False otherwise.
        """
        return bool(self.send_recv_ge("GetMeshIsVisualised", name=self.name)["data"])

    def set_is_visualised(self, is_visualised: bool) -> None:
        """
        Sets whether monitored beams are visualised on the vehicle in-simulation.

        Args:
            is_visualised: True to draw monitored beams on the vehicle, False to hide them.
        """
        self.send_ack_ge(
            "SetMeshIsVisualised",
            ack="CompletedSetMeshIsVisualised",
            name=self.name,
            vid=self.vid,
            isVisualised=is_visualised,
        )

    def get_node_positions(self) -> dict[int, StrDict]:
        """
        Gets the most-recently polled node readings cached by this sensor.

        Returns:
            A dictionary mapping node ``cid`` to ``{'pos', 'force', 'vel', 'mass'}``.
        """
        return self.node_positions

    def compute_beam_line_segments(
        self,
        nodes: dict[int, StrDict] | None = None,
        broken: Iterable[int] | None = None,
    ) -> tuple[mc.LineCollection, mc.LineCollection, mc.LineCollection]:
        """
        Builds matplotlib ``LineCollection`` objects for all intact monitored beams in the XY, XZ, and YZ planes.

        Args:
            nodes: Optional node dictionary mapping ``cid`` to ``{'pos', ...}``. Defaults to the last polled nodes.
            broken: Optional iterable of broken beam ``cid`` indices to exclude. Defaults to the last polled sample's broken beams.

        Returns:
            A 3-tuple of ``LineCollection`` instances for the plan (XY), front elevation (XZ), and end elevation (YZ) views.
        """
        pts = self.node_positions if nodes is None else nodes
        broken_set = self._latest_broken if broken is None else set(broken)
        cids = self._monitored_beam_cids if self._monitored_beam_cids is not None else self.beams
        lines_xy, lines_xz, lines_yz = [], [], []
        for cid in cids:
            if cid in broken_set:
                continue
            meta = self.beams.get(cid)
            if meta is None:
                continue
            n1, n2 = pts.get(meta["id1"]), pts.get(meta["id2"])
            if n1 is None or n2 is None:
                continue
            p1, p2 = n1["pos"], n2["pos"]
            lines_xy.append([(p1["x"], p1["y"]), (p2["x"], p2["y"])])
            lines_xz.append([(p1["x"], p1["z"]), (p2["x"], p2["z"])])
            lines_yz.append([(p1["y"], p1["z"]), (p2["y"], p2["z"])])
        beam_color = (0.3, 0.3, 0.3, 0.1)
        return (
            mc.LineCollection(lines_xy, colors=beam_color, linewidths=0.5),
            mc.LineCollection(lines_xz, colors=beam_color, linewidths=0.5),
            mc.LineCollection(lines_yz, colors=beam_color, linewidths=0.5),
        )

    def _plot_projections(
        self,
        data: Any = None,
        *,
        scalar_key: str | None = None,
        vector_key: str | None = None,
        show_arrows: bool = False,
    ) -> None:
        is_sample = isinstance(data, dict) and "nodes" in data
        nodes = self.node_positions if data is None else ((data["nodes"] if is_sample else data) or {})
        broken = data.get("broken") if is_sample else None
        sns.set_theme()
        fig, ax = plt.subplots(2, 2)
        ax[0, 1].axis("off")
        proj_axes = (ax[0, 0], ax[1, 0], ax[1, 1])

        xs, ys, zs, colors = [], [], [], []

        for entry in nodes.values():
            p = entry["pos"]
            px, py, pz = p["x"], p["y"], p["z"]
            xs.append(px)
            ys.append(py)
            zs.append(pz)
            if vector_key is not None:
                vec = entry[vector_key]
                vx, vy, vz = vec["x"], vec["y"], vec["z"]
                mag = math.sqrt(vx * vx + vy * vy + vz * vz)
                colors.append(mag)
                if show_arrows:
                    fac = 1.0 / max(1.0, mag)
                    proj_axes[0].arrow(px, py, vx * fac, vy * fac, width=0.05, ec="red")
                    proj_axes[1].arrow(px, pz, vx * fac, vz * fac, width=0.05, ec="red")
                    proj_axes[2].arrow(py, pz, vy * fac, vz * fac, width=0.05, ec="red")
            elif scalar_key is not None:
                colors.append(entry[scalar_key])

        max_coord = max((abs(v) for seq in (xs, ys, zs) for v in seq), default=0.0)
        lim = max(3.0, max_coord * 1.1)
        beam_collections = self.compute_beam_line_segments(nodes, broken)
        views = (
            (proj_axes[0], "Plan", "x", "y", xs, ys, beam_collections[0]),
            (proj_axes[1], "Front Elevation", "x", "z", xs, zs, beam_collections[1]),
            (proj_axes[2], "End Elevation", "y", "z", ys, zs, beam_collections[2]),
        )
        scatter_handle = None
        for axis, title, xlabel, ylabel, u, v, collection in views:
            axis.set_aspect("equal", adjustable="box")
            axis.set_xlim([-lim, lim])
            axis.set_ylim([-lim, lim])
            axis.set_title(title)
            axis.set_xlabel(xlabel)
            axis.set_ylabel(ylabel)
            if colors:
                scatter_handle = axis.scatter(u, v, s=3.0, c=colors, cmap=matplotlib.cm.viridis)
            elif u:
                axis.plot(u, v, "ro")
            axis.add_collection(collection)

        if scatter_handle is not None:
            fig.colorbar(scatter_handle)

        plt.show()
        plt.close(fig)

    def mesh_plot(self, data: Any = None) -> None:
        """
        Plots the monitored mesh nodes and intact beams in plan, front elevation, and end elevation views.

        Args:
            data: Optional node dictionary or sample dict containing ``'nodes'``. Defaults to the last polled nodes.
        """
        self._plot_projections(data)

    def mass_distribution_plot(self, data: Any = None) -> None:
        """
        Plots monitored mesh nodes colored by node mass across the three orthogonal projections.

        Args:
            data: Optional node dictionary or sample dict containing ``'nodes'``. Defaults to the last polled nodes.
        """
        self._plot_projections(data, scalar_key="mass")

    def force_distribution_plot(self, data: Any = None) -> None:
        """
        Plots monitored mesh nodes colored by node force magnitude across the three orthogonal projections.

        Args:
            data: Optional node dictionary or sample dict containing ``'nodes'``. Defaults to the last polled nodes.
        """
        self._plot_projections(data, vector_key="force")

    def force_direction_plot(self, data: Any = None) -> None:
        """
        Plots monitored mesh nodes with force magnitude colors and unit-scaled force direction arrows.

        Args:
            data: Optional node dictionary or sample dict containing ``'nodes'``. Defaults to the last polled nodes.
        """
        self._plot_projections(data, vector_key="force", show_arrows=True)

    def velocity_distribution_plot(self, data: Any = None) -> None:
        """
        Plots monitored mesh nodes colored by node velocity magnitude across the three orthogonal projections.

        Args:
            data: Optional node dictionary or sample dict containing ``'nodes'``. Defaults to the last polled nodes.
        """
        self._plot_projections(data, vector_key="vel")

    def velocity_direction_plot(self, data: Any = None) -> None:
        """
        Plots monitored mesh nodes with velocity magnitude colors and unit-scaled velocity direction arrows.

        Args:
            data: Optional node dictionary or sample dict containing ``'nodes'``. Defaults to the last polled nodes.
        """
        self._plot_projections(data, vector_key="vel", show_arrows=True)

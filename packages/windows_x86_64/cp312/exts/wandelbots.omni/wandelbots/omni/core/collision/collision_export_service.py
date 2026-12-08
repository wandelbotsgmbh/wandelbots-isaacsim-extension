"""Export the scene's colliders to NOVA as a collision setup.

The pipeline, in order: sweep the stage for colliders, take the equipment
attached to robot links out of the statics, sweep the tool relative to the
flange, drop the robot's own geometry, then store the result.

Where each part of a stored setup lives, fixed by convention so consumers need
no metadata: `colliders` are static obstacles in the stage world frame, `tool`
colliders are in the flange frame, and `link_chain` holds only link-mounted
equipment, in link-local frames.
"""

from typing import Callable

import carb
import omni.physx
import omni.physx.bindings._physx as physx_bindings
import omni.timeline
import omni.usd
import wandelbots_api_client.v2 as wb
from pxr import Usd, UsdPhysics

import wandelbots.omni.core.collision.shapes as collision_shapes
from wandelbots.omni.core.collision.collision_setup_cache import PrimCollisionSetupCache
from wandelbots.omni.core.collision.link_extras import collect_link_extras
from wandelbots.omni.core.collision.prim_colliders import prim_colliders
from wandelbots.omni.core.collision.sweep_parameters import (
    BoxSweepParameters,
    SphereSweepParameters,
    SweepParameters,
    TreeSweepParameters,
)
from wandelbots.omni.core.collision.utils import collider_pose_values, to_nova_collider
from wandelbots.omni.instances.instances_api import get_instances_api
from wandelbots.omni.instances.models import NOVAInstance
from wandelbots.omni.manipulators import get_motion_group_configuration_from_prim
from wandelbots.omni.usd import SchemaUtils
from wandelbots.omni.utils.api import ApiConfiguration
from wandelbots.omni.utils.prims import Pose, PrimUtils, WSPose
from wandelbots.omni.utils.scene import SceneUtils


class _CollisionSetupKeepingEmptyLinks(wb.models.CollisionSetup):
    """Keeps the empty `link_chain` entries that the generated client's
    to_dict() drops as falsy values. Without them every populated entry shifts
    to a lower link index, so a link_4 extra arrives as a base-link collider.
    Remove once the upstream client preserves empty entries."""

    def to_dict(self):
        result = super().to_dict()
        if self.link_chain is not None:
            result["link_chain"] = [
                {key: collider.to_dict() for key, collider in link.items()}
                for link in self.link_chain
            ]
        return result


class CollisionExportService:
    def __init__(self):
        carb.log_verbose("Acquire physx interfaces")
        self._physx_cooking = omni.physx.get_physx_cooking_interface()
        self._physx_sweep = omni.physx.get_physx_scene_query_interface()
        self._cached_collision_setups = PrimCollisionSetupCache()

    def get_prim_collider(self, prim: Usd.Prim) -> list[collision_shapes.Collider]:
        return prim_colliders(prim, self._physx_cooking)

    # -- sweeping ----------------------------------------------------------

    def collision_sweep(
        self,
        sweep_args: SweepParameters,
        stage: Usd.Stage = None,
        reference_prim_pose: Pose | None = None,
    ) -> dict[str, collision_shapes.Collider]:
        """Every collider the sweep hits, keyed by prim path.

        Poses come out in the stage world frame unless `reference_prim_pose` is
        given, in which case they are relative to it. Sphere and box sweeps are
        PhysX queries and need a playing timeline; a tree sweep just walks prims.
        """
        if not omni.timeline.get_timeline_interface().is_playing():
            raise RuntimeError(
                "Timeline is not playing. Please start the timeline before "
                "performing a collision sweep."
            )

        stage = stage if stage else omni.usd.get_context().get_stage()
        carb.log_verbose(f"collision_sweep on stage {stage} {sweep_args}")

        colliders: dict[str, collision_shapes.Collider] = {}
        if sweep_args.sweep_type == "tree":
            self._sweep_tree(colliders, stage, sweep_args)
        else:
            self._sweep_volume(colliders, stage, sweep_args)

        if reference_prim_pose is None:
            return colliders
        return {
            prim_path: self._collider_relative_to(collider, reference_prim_pose)
            for prim_path, collider in colliders.items()
        }

    def _sweep_tree(
        self,
        colliders: dict[str, collision_shapes.Collider],
        stage: Usd.Stage,
        sweep_args: TreeSweepParameters,
    ) -> None:
        base_prim: Usd.Prim = stage.GetPrimAtPath(sweep_args.base_prim_path)
        if not base_prim or not base_prim.IsValid():
            raise ValueError(
                f"Base prim path '{sweep_args.base_prim_path}' is not valid."
            )
        for prim in Usd.PrimRange(base_prim):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                self._add_prim_colliders(colliders, prim)

    def _sweep_volume(
        self,
        colliders: dict[str, collision_shapes.Collider],
        stage: Usd.Stage,
        sweep_args: SphereSweepParameters | BoxSweepParameters,
    ) -> None:
        def on_sweep_hit(hit: physx_bindings.SweepHit) -> bool:
            self._add_prim_colliders(colliders, stage.GetPrimAtPath(hit.collision))
            return True

        if sweep_args.sweep_type == "sphere":
            self._physx_sweep.sweep_sphere_all(
                sweep_args.radius,
                carb.Float3(*sweep_args.position),
                carb.Float3(*sweep_args.direction),
                sweep_args.max_distance,
                on_sweep_hit,
            )
        elif sweep_args.sweep_type == "box":
            self._physx_sweep.sweep_box_all(
                halfExtent=sweep_args.half_extent,
                pos=carb.Float3(*sweep_args.position),
                dir=carb.Float3(*sweep_args.direction),
                rot=carb.Float4(*sweep_args.rotation),
                distance=sweep_args.max_distance,
                reportFn=on_sweep_hit,
            )
        else:
            raise ValueError(f"Unknown sweep type: {sweep_args.sweep_type}")

    def _add_prim_colliders(
        self, colliders: dict[str, collision_shapes.Collider], prim: Usd.Prim
    ) -> None:
        """Add a prim's colliders, keyed by prim path. A prim that converts into
        several hulls gets one entry per hull."""
        prim_path = prim.GetPath().pathString
        if prim_path in colliders:
            return
        converted = [
            collider
            for collider in self.get_prim_collider(prim)
            if collider is not None
        ]
        if len(converted) == 1:
            colliders[prim_path] = converted[0]
            return
        for hull_index, collider in enumerate(converted):
            colliders[f"{prim_path}/{hull_index}"] = collider

    @staticmethod
    def _collider_relative_to(
        collider: collision_shapes.Collider, reference_prim_pose: Pose
    ) -> collision_shapes.Collider:
        return collision_shapes.Collider(
            shape=collider.shape,
            pose=PrimUtils.get_relative_pose(
                reference_prim_pose,
                WSPose(pose=collider_pose_values(collider)),
            ).to_nova_pose(),
            prim_path=collider.prim_path,
        )

    # -- building a setup --------------------------------------------------

    async def collision_sweep_to_collision_setup(
        self,
        sweep_parameters: SweepParameters,
        motion_group_prim: Usd.Prim | None = None,
        tool_prim: Usd.Prim | None = None,
        export_tool_colliders: bool = False,
        export_link_colliders: bool = False,
        self_collision: bool = True,
        stabilization_wait_time: float = 1.0,
    ) -> wb.models.CollisionSetup:
        """Sweep the stage and build a CollisionSetup from what it finds."""
        if motion_group_prim is None and tool_prim is not None:
            raise ValueError(
                "tool_prim requires motion_group_prim to resolve the flange "
                "frame it is swept relative to."
            )

        tool_colliders: dict[str, wb.models.Collider] = {}
        link_chain_colliders: list[dict[str, wb.models.Collider]] | None = None

        async with SceneUtils.playing_timeline(stabilization_wait_time):
            colliders = self.collision_sweep(sweep_args=sweep_parameters)
            swept_count = len(colliders)

            if motion_group_prim is not None:
                # Extras first: the strip below removes them along with the
                # robot body.
                if export_link_colliders:
                    link_chain_colliders, colliders = await collect_link_extras(
                        colliders, motion_group_prim
                    )
                if export_tool_colliders and tool_prim and tool_prim.IsValid():
                    tool_colliders = self._sweep_tool_colliders(
                        motion_group_prim, tool_prim
                    )
                self._strip_robot_colliders(colliders, motion_group_prim, tool_prim)

        return self._build_collision_setup(
            colliders=colliders,
            tool_colliders=tool_colliders,
            link_chain_colliders=link_chain_colliders,
            self_collision=self_collision,
            swept_count=swept_count,
        )

    def _sweep_tool_colliders(
        self, motion_group_prim: Usd.Prim, tool_prim: Usd.Prim
    ) -> dict[str, wb.models.Collider]:
        """Sweep the tool subtree and express its colliders in the flange frame."""
        flange_tcp_prim = SchemaUtils.find_motion_group_tcp(motion_group_prim)
        if not flange_tcp_prim or not flange_tcp_prim.IsValid():
            raise RuntimeError(
                "Could not find flange TCP for motion group prim "
                f"'{motion_group_prim.GetPath()}'"
            )
        tool_colliders = self.collision_sweep(
            stage=motion_group_prim.GetStage(),
            sweep_args=TreeSweepParameters(
                sweep_type="tree", base_prim_path=tool_prim.GetPath().pathString
            ),
            reference_prim_pose=PrimUtils.get_prim_pose(
                flange_tcp_prim.GetPath().pathString, coordinate_system="world"
            ),
        )
        return {
            shape_id: to_nova_collider(shape)
            for shape_id, shape in tool_colliders.items()
        }

    def _strip_robot_colliders(
        self,
        colliders: dict[str, collision_shapes.Collider],
        motion_group_prim: Usd.Prim,
        tool_prim: Usd.Prim | None,
    ) -> None:
        """Drop the robot's own and its tools' colliders from the statics.

        Robot-attached geometry left in the statics is baked in as a frozen
        obstacle wherever it stood during the sweep. Every ToolAPI-linked tool
        goes, not just the picked one: clearing the tool picker must not turn
        the gripper into a static.
        """
        robot_prims = [
            motion_group_prim,
            *SchemaUtils.list_motion_group_tools(motion_group_prim),
        ]
        if tool_prim:
            robot_prims.append(tool_prim)

        subtrees = [
            prim.GetPath().pathString for prim in robot_prims if prim and prim.IsValid()
        ]
        for collider_id, collider in list(colliders.items()):
            if any(
                collider.prim_path == subtree
                or collider.prim_path.startswith(subtree + "/")
                for subtree in subtrees
            ):
                del colliders[collider_id]

    @staticmethod
    def _build_collision_setup(
        colliders: dict[str, collision_shapes.Collider],
        tool_colliders: dict[str, wb.models.Collider],
        link_chain_colliders: list[dict[str, wb.models.Collider]] | None,
        self_collision: bool,
        swept_count: int,
    ) -> wb.models.CollisionSetup:
        extras_count = sum(len(link) for link in link_chain_colliders or [])
        static_colliders = {
            shape_id: to_nova_collider(shape) for shape_id, shape in colliders.items()
        }
        carb.log_info(
            f"Swept {swept_count} colliders: {len(static_colliders)} statics (world), "
            f"{len(tool_colliders)} tool colliders (flange), "
            f"{extras_count} link extras (link-local), "
            f"{swept_count - len(colliders) - extras_count} stripped."
        )
        return _CollisionSetupKeepingEmptyLinks(
            colliders=static_colliders,
            link_chain=link_chain_colliders if extras_count else None,
            tool=tool_colliders if tool_colliders else None,
            self_collision_detection=self_collision,
        )

    # -- storing and reading back ------------------------------------------

    async def export_collision_sweep_to_nova(
        self,
        instance: NOVAInstance,
        sweep_parameters: SweepParameters,
        collision_setup_id: str,
        progress_callback_fn: Callable[[float], None] | None = None,
        motion_group_prim: Usd.Prim | None = None,
        tool_prim: Usd.Prim | None = None,
        export_tool_colliders: bool = False,
        export_link_colliders: bool = False,
        self_collision: bool = True,
        stabilization_wait_time: float = 1.0,
    ) -> tuple[wb.models.CollisionSetup, str]:
        """Returns the stored CollisionSetup and the cell it was stored in."""
        cell_id = await get_instances_api().fetch_primary_cell_id(instance)
        if not cell_id:
            raise ValueError(f"Instance '{instance.display_name}' has no cell.")

        api_client = await get_instances_api().create_api_client_for_instance_async(
            instance
        )
        if api_client is None:
            raise ValueError(f"Cannot connect to instance '{instance.display_name}'.")

        if progress_callback_fn:
            progress_callback_fn(0.1)
        try:
            collision_setup = await self.collision_sweep_to_collision_setup(
                sweep_parameters=sweep_parameters,
                motion_group_prim=motion_group_prim,
                tool_prim=tool_prim,
                export_tool_colliders=export_tool_colliders,
                export_link_colliders=export_link_colliders,
                self_collision=self_collision,
                stabilization_wait_time=stabilization_wait_time,
            )
            if progress_callback_fn:
                progress_callback_fn(0.5)
            await wb.StoreCollisionSetupsApi(api_client).store_collision_setup(
                cell=cell_id,
                setup=collision_setup_id,
                collision_setup=collision_setup,
            )
        finally:
            await api_client.close()

        if progress_callback_fn:
            progress_callback_fn(1.0)
        return collision_setup, cell_id

    async def get_collision_setup_by_cell(
        self,
        cell: str,
        api_configuration: ApiConfiguration,
        setup_name: str,
        force_refresh: bool = False,
    ) -> wb.models.CollisionSetup | None:
        return await self._cached_collision_setups.get_by_cell(
            cell, api_configuration, setup_name, force_refresh
        )

    async def get_collision_setup(
        self, motion_group_prim: Usd.Prim, setup_name: str, force_refresh: bool = False
    ) -> wb.models.CollisionSetup | None:
        if not get_motion_group_configuration_from_prim(motion_group_prim):
            carb.log_warn(
                f"Prim '{motion_group_prim.GetPath().pathString}' is not part of "
                "a motion group, cannot fetch collision setup."
            )
            return None
        return await self._cached_collision_setups.get(
            motion_group_prim, setup_name, force_refresh
        )


_collision_export_service: CollisionExportService | None = None


def get_collision_export_service() -> CollisionExportService:
    """The shared service. Built on first use, because the constructor
    acquires PhysX interfaces and importing a module must not depend on the
    physics extension being up yet."""
    global _collision_export_service
    if _collision_export_service is None:
        _collision_export_service = CollisionExportService()
    return _collision_export_service

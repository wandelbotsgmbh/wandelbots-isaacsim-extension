import asyncio
import weakref
from dataclasses import dataclass
from typing import Callable

import carb
import isaacsim.core.utils.prims as prims_utils
import isaacsim.core.utils.stage as stage_utils
import omni.client
import omni.kit.commands
import omni.usd
import omni.usd.commands
import wandelbots_api_client.v2.models as wb_models
from omni.kit.property.usd import prim_selection_payload
from omni.usd.commands import DeletePrimsCommand
from pxr import Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

import wandelbots.usd as wb_schema
from wandelbots.omni.datatypes import (
    GHOST_MATERIAL_MDL_EXT_FILE,
    GHOST_MATERIAL_MDL_PROJECT_FILE,
    SHADER_IDENTIFIER,
    GhostObject,
    GhostObjectSource,
    TCPSource,
    WSPose,
)
from wandelbots.omni.usd import SchemaUtils, TcpUtils
from wandelbots.omni.utils.ghost_mesh_cache import (
    GHOST_MESH_PENDING_KEY,
    GhostMeshCache,
)
from wandelbots.omni.utils.mesh import GHOST_MESH_BUILD_TOKEN_KEY
from wandelbots.omni.utils.prims import PrimUtils, RelativePoseMode


CARB_SETTINGS_PREFIX = "/persistent/exts/wandelbots.omni/ghost_teaching"

PREFERRED_JOINT_VALUES_ATTR = "preferredJointValues"
PREFERRED_KINEMATIC_CONFIGURATION_ATTR = "preferredKinematicConfiguration"


@dataclass
class PreferredConfiguration:
    """The IK solution a user picked for a pose prim: joint vector plus NOVA branch."""

    joint_values: list[float] | None = None
    kinematic_configuration: wb_models.KinematicConfiguration | None = None


class GhostObjectUtils:
    @staticmethod
    def clear_ghost_mesh_cache():
        """Drop all cached ghost meshes; see GhostMeshCache.clear."""
        GhostMeshCache.clear()

    @staticmethod
    def repair_pending_ghost_meshes():
        """Restart the build for any ghost-object mesh still marked pending
        and not already tracked as in-flight.

        A ghost stays pending until its background build finishes; if a Kit
        Duplicate clones it (or a stage got saved) while that flag was still
        set, the copy is stuck at whatever quality it had. This is meant to
        run on stage HIERARCHY_CHANGED - cheap unless a pending ghost is
        actually found, and a Duplicate is exactly a hierarchy change.
        """
        # The stage the ghost paths below are collected from.
        stage = stage_utils.get_current_stage()
        if stage is None:
            return
        # A deletion is a hierarchy change too, whichever route it came by.
        GhostMeshCache.cancel_deleted_builds(stage)
        for prim_path in GhostObjectUtils.get_ghost_object_prim_paths():
            if GhostMeshCache.is_building(prim_path) or GhostMeshCache.is_following(
                prim_path
            ):
                continue
            prim = stage.GetPrimAtPath(prim_path)
            if not prim or not GhostMeshCache.is_pending(prim):
                continue
            GhostObjectUtils._repair_ghost_mesh(prim)

    @staticmethod
    def _repair_ghost_mesh(ghost_prim: Usd.Prim) -> None:
        target_path = ghost_prim.GetPath().pathString
        ghost_object_api = wb_schema.GhostObjectAPI.Get(
            ghost_prim.GetStage(), ghost_prim.GetPath()
        )
        tcp_targets = ghost_object_api.GetSourceTcpRel().GetForwardedTargets()
        if not tcp_targets:
            carb.log_warn(
                f"Ghost object {target_path} has no linked TCP; cannot repair its mesh."
            )
            return
        tcp_target_path = tcp_targets[0]
        tcp_prim = ghost_prim.GetStage().GetPrimAtPath(tcp_target_path)
        source_prim = SchemaUtils.find_parent_tool(tcp_prim)
        if not source_prim:
            carb.log_warn(
                f"Could not resolve the source tool for ghost object {target_path}; "
                f"cannot repair its mesh."
            )
            return

        relative_tcp_transform, mesh_offset_transform = (
            GhostMeshCache.compute_transforms(source_prim, tcp_target_path.pathString)
        )
        source_path = source_prim.GetPath().pathString
        source_stamp = GhostMeshCache.compute_source_stamp(source_prim)
        cached_mesh = GhostMeshCache.find_mesh(
            source_path, relative_tcp_transform, source_stamp
        )
        if cached_mesh is not None:
            GhostObjectUtils._write_cached_mesh(UsdGeom.Mesh(ghost_prim), cached_mesh)
            ghost_prim.ClearCustomDataByKey(GHOST_MESH_PENDING_KEY)
            # A duplicate was cloned with the original's build token; drop it
            # so no build can mistake this prim for its own target.
            ghost_prim.ClearCustomDataByKey(GHOST_MESH_BUILD_TOKEN_KEY)
            carb.log_info(
                f"Repaired ghost object mesh for {target_path} from the cache."
            )
            return

        pending_task = GhostMeshCache.find_pending_build(
            source_path, relative_tcp_transform, source_stamp
        )
        if pending_task is not None:
            # Someone else - typically the ghost this one was duplicated
            # from - is already building the exact same mesh. Piggyback
            # instead of starting a redundant second build: once it lands in
            # the cache, retry from there.
            carb.log_info(
                f"Ghost object mesh for {target_path} will reuse the "
                f"in-flight build for {source_path}."
            )

            GhostMeshCache.follow(target_path, pending_task)
            pending_task.add_done_callback(
                lambda _task: GhostObjectUtils._adopt_finished_mesh(ghost_prim)
            )
            return

        carb.log_info(
            f"Ghost object mesh for {target_path} is still pending (likely a "
            f"duplicate made mid-build); restarting its build."
        )
        GhostMeshCache.start_build(
            source_prim,
            target_path,
            mesh_offset_transform,
            source_path,
            source_stamp,
            relative_tcp_transform,
        )

    @staticmethod
    def _write_cached_mesh(mesh: UsdGeom.Mesh, cached_mesh: tuple) -> None:
        points, face_indices, face_counts = cached_mesh
        # The default catmullClark smooths the low-poly hull into a blob.
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreatePointsAttr().Set(points)
        mesh.CreateFaceVertexIndicesAttr().Set(face_indices)
        mesh.CreateFaceVertexCountsAttr().Set(face_counts)

    @staticmethod
    def _adopt_finished_mesh(ghost_prim: Usd.Prim) -> None:
        """Take the mesh a shared build left in the cache, unless the ghost
        was repaired already or is gone."""
        if ghost_prim and GhostMeshCache.is_pending(ghost_prim):
            GhostObjectUtils._repair_ghost_mesh(ghost_prim)

    @staticmethod
    def refresh_all_ghost_objects_material():
        for prim_path in GhostObjectUtils.get_ghost_object_prim_paths():
            prim = stage_utils.get_current_stage().GetPrimAtPath(prim_path)
            if prim:
                GhostObjectUtils.refresh_ghost_material(prim)

    @staticmethod
    def refresh_ghost_material(prim: Usd.Prim) -> None:
        omni.usd.commands.DeletePrimsCommand(
            [prim.GetPath().pathString + "/Looks"], destructive=False
        ).do()
        GhostObjectUtils.add_material_to_prim(prim)

    @staticmethod
    def add_material_to_prim(prim: Usd.Prim) -> None:
        """
        Applies ghost material and shader to the prim given its path
        """

        stage_url = omni.usd.get_context().get_stage_url()
        copy_destination = omni.client.combine_urls(
            stage_url,
            GHOST_MATERIAL_MDL_PROJECT_FILE.as_posix(),
        )
        copy_result = omni.client.copy_file(
            GHOST_MATERIAL_MDL_EXT_FILE.as_posix(),
            copy_destination,
            behavior=omni.client.CopyBehavior.ERROR_IF_EXISTS,
        )
        relative_url = omni.client.make_relative_url(stage_url, copy_destination)
        carb.log_verbose(f"Copy ghost material result: {copy_result} at {relative_url}")

        stage = prim.GetStage()
        looks_path = prim.GetPath().AppendChild("Looks")
        if not stage.GetPrimAtPath(looks_path):
            stage.DefinePrim(looks_path, "Scope")

        material_path = looks_path.AppendChild("GhostMaterial")
        material = UsdShade.Material.Define(stage, material_path)

        shader_path = material_path.AppendChild("Shader")
        shader = UsdShade.Shader.Define(stage, shader_path)
        shader.SetSourceAsset(relative_url, "mdl")
        shader.SetSourceAssetSubIdentifier(SHADER_IDENTIFIER)

        material.CreateSurfaceOutput().ConnectToSource(
            shader.ConnectableAPI(), "surface"
        )
        material.CreateDisplacementOutput().ConnectToSource(
            shader.ConnectableAPI(), "displacement"
        )
        material.CreateVolumeOutput().ConnectToSource(shader.ConnectableAPI(), "volume")
        UsdShade.MaterialBindingAPI(prim).Bind(
            material, UsdShade.Tokens.strongerThanDescendants
        )

    @staticmethod
    def is_ghost_object(prim: Usd.Prim) -> bool:
        has_ghost_object_api: bool = prim.HasAPI(wb_schema.GhostObjectAPI)
        return has_ghost_object_api

    @staticmethod
    def register_ghost_object(prim: Usd.Prim, tcp_prim: Usd.Prim) -> None:
        """
        Registers custom data to ghost object to make them discoverable
        """
        if prim.HasAPI(wb_schema.ToolAPI):
            if not prim.RemoveAPI(wb_schema.ToolAPI):
                raise RuntimeError(f"Failed to remove ToolAPI from {prim.GetPath()}")
        if not prim.ApplyAPI(wb_schema.GhostObjectAPI):
            raise RuntimeError(f"Failed to apply GhostObjectAPI to {prim.GetPath()}")
        ghost_object_api = wb_schema.GhostObjectAPI.Get(prim.GetStage(), prim.GetPath())
        ghost_object_api.GetSourceTcpRel().AddTarget(tcp_prim.GetPath())

    @staticmethod
    def get_ghost_object_sources() -> list[GhostObjectSource]:
        return [
            GhostObjectSource(
                prim_path=prim.GetPrimPath().pathString, name=prim.GetName()
            )
            for prim in stage_utils.traverse_stage()
            if prim.HasAPI(wb_schema.ToolAPI)
        ]

    @staticmethod
    async def add_ghost_object(
        source_prim: Usd.Prim,
        tcp_world_pose: WSPose | None,
        target_path: str | None = None,
        tcp_prim: Usd.Prim = None,
        wait_for_mesh: bool = False,
    ) -> None:
        """Create a ghost object for source_prim at target_path.

        The ghost prim is set up and posable immediately; its mesh is built
        in the background. wait_for_mesh=True waits for that build - for
        callers that copy or serve the geometry right after this returns.
        """
        source_parent_prim = source_prim.GetParent()

        carb.log_info(
            f"Add ghost object {source_prim.GetPath()} ref_world_pose={tcp_world_pose}"
        )

        clone_prim_path = f"{source_parent_prim.GetPath().pathString}/poses/{source_prim.GetName()}_Pose"
        if target_path is None:
            target_path = stage_utils.get_next_free_path(clone_prim_path)

        tcp_sources: list[TCPSource] = GhostObjectUtils.get_all_tcp_sources(source_prim)
        if len(tcp_sources) == 0:
            carb.log_error(
                f"Failed to add ghost object {source_prim.GetPath()} because no TCP source was found."
            )
            return

        if tcp_prim:
            tcp_sources_filtered = [
                source
                for source in tcp_sources
                if source.prim_path == tcp_prim.GetPath().pathString
            ]
            if len(tcp_sources_filtered) == 0:
                carb.log_error(
                    f"Failed to add ghost object {source_prim.GetPath()} because TCP prim {tcp_prim.GetPath()} was not found in available TCP sources."
                )
                return
            if len(tcp_sources_filtered) > 1:
                carb.log_warn(
                    f"Found multiple TCP sources {[tcp.prim_path for tcp in tcp_sources_filtered]} for ghost object {source_prim.GetPath()} with TCP prim {tcp_prim.GetPath()}. Using the first one."
                )
            tcp_source: TCPSource = tcp_sources_filtered[0]
        else:
            if len(tcp_sources) > 1:
                carb.log_warn(
                    f"Found multiple TCP sources {[tcp.prim_path for tcp in tcp_sources]} for ghost object {source_prim.GetPath()}. Using the first one."
                )
            tcp_source = tcp_sources[0]

        ghost_prim = await GhostObjectUtils._convert_prim_to_ghost_prim(
            source_prim=source_prim,
            tcp_prim_path=tcp_source.prim_path,
            target_path=target_path,
            wait_for_mesh=wait_for_mesh,
        )

        if tcp_world_pose:
            parent = ghost_prim.GetParent()
            local_pose = PrimUtils.get_relative_pose(
                PrimUtils.get_prim_pose(
                    parent.GetPrimPath().pathString, coordinate_system="world"
                ),
                tcp_world_pose,
                mode=RelativePoseMode.NORMAL,
            )
            carb.log_verbose(
                f"Setting ghost object {ghost_prim.GetPath()} local_pose={local_pose} world_pose={tcp_world_pose} parent_pose={PrimUtils.get_prim_pose(parent.GetPrimPath().pathString)}"
            )

            PrimUtils.set_prim_pose(ghost_prim.GetPrimPath().pathString, local_pose)

    @staticmethod
    def get_linked_motion_group_to_ghost_object_prim(
        ghost_prim: Usd.Prim,
    ) -> Usd.Prim | None:
        """
        Get the motion group linked to the ghost object prim.
        """
        # The prim handle may have expired since the caller collected it
        # (ghost conversion is async and replaces prims); bool() is the one
        # safe check on an expired prim.
        if not ghost_prim:
            carb.log_verbose("Ghost prim handle expired; skipping.")
            return None
        stage: Usd.Stage = ghost_prim.GetStage()
        if not GhostObjectUtils.is_ghost_object(ghost_prim):
            carb.log_error(
                f"Ghost prim {ghost_prim.GetPath()} does not have GhostObjectAPI."
            )
            return None

        ghost_object_api = wb_schema.GhostObjectAPI.Get(stage, ghost_prim.GetPath())
        tcp_prim_paths: list[Sdf.Path] = (
            ghost_object_api.GetSourceTcpRel().GetForwardedTargets()
        )
        if len(tcp_prim_paths) == 0:
            carb.log_error(f"Ghost prim {ghost_prim.GetPath()} has no linked TCP.")
            return None
        if len(tcp_prim_paths) > 1:
            carb.log_warn(
                f"Ghost prim {ghost_prim.GetPath()} has multiple linked TCPs: {tcp_prim_paths}. Using the first one."
            )
        tcp_prim: Usd.Prim = stage.GetPrimAtPath(tcp_prim_paths[0])
        flange_tcp = SchemaUtils.get_flange_tcp_from_tool_tcp(tcp_prim)
        if not flange_tcp:
            carb.log_error(
                f"Failed to find flange TCP for ghost object {ghost_prim.GetPath()} with TCP {tcp_prim.GetPath()}. Cannot find motion group."
            )
            return None
        return SchemaUtils.find_parent_motion_group(flange_tcp)

    @staticmethod
    def get_ghost_object_from_prim(
        ghost_prim: Usd.Prim, relative_to_prim: str | None = None
    ) -> GhostObject | None:
        if not GhostObjectUtils.is_ghost_object(ghost_prim):
            return None

        path = ghost_prim.GetPrimPath().pathString
        robot_prim = GhostObjectUtils.get_linked_motion_group_to_ghost_object_prim(
            ghost_prim
        )
        if not robot_prim:
            carb.log_verbose(f"Robot prim for ghost object {path} not found.")
            return None
        robot_prim_path = robot_prim.GetPath().pathString
        ws_pose = PrimUtils.get_relative_prim_pose(
            relative_to_prim if relative_to_prim else robot_prim_path, path
        )

        preferred = GhostObjectUtils.read_preferred_configuration(ghost_prim)
        return GhostObject(
            name=ghost_prim.GetName(),
            prim_path=ghost_prim.GetPath().pathString,
            robot_prim_path=robot_prim_path,
            pose=ws_pose,
            tcp_name=GhostObjectUtils.get_nova_tcp_name(ghost_prim),
            preferred_joint_values=preferred.joint_values,
            preferred_kinematic_configuration=(
                preferred.kinematic_configuration.to_dict()
                if preferred.kinematic_configuration is not None
                else None
            ),
        )

    @staticmethod
    def get_ghost_objects(relative_to_prim: str | None = None) -> list[GhostObject]:
        ghost_objects: list[GhostObject] = []
        prim: Usd.Prim

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return []

        for prim in stage_utils.traverse_stage():
            ghost_prim = GhostObjectUtils.get_ghost_object_from_prim(
                prim, relative_to_prim=relative_to_prim
            )

            if not ghost_prim:
                continue
            ghost_objects.append(ghost_prim)
        return ghost_objects

    @staticmethod
    def get_ghost_object_prim_paths() -> list[str]:
        """Enumerate ghost-object prim paths without touching physics.

        Unlike get_ghost_objects this never builds a GhostObject and never reads
        a pose, so it does NOT construct RigidPrim views over robot links. Use it
        wherever only the prim paths are needed -- especially on stage-event hot
        paths (e.g. HIERARCHY_CHANGED), where a physics-view query would hit the
        simulation view PhysX is rebuilding and raise "Simulation view object is
        invalidated".
        """
        # Checked and traversed as one: a stage event can arrive while the current
        # stage is gone, and traverse_stage() would then call Traverse on None.
        stage = stage_utils.get_current_stage()
        if stage is None:
            return []
        paths: list[str] = []
        try:
            for prim in stage.Traverse():
                path = GhostObjectUtils._live_ghost_path(prim)
                if path:
                    paths.append(path)
        except (Tf.CppException, RuntimeError) as error:
            # The stage changed under the traversal. That change raises its own
            # HIERARCHY_CHANGED, which lists the ghosts again.
            carb.log_warn(f"Ghost objects listed before the stage changed: {error}")
        return paths

    @staticmethod
    def _live_ghost_path(prim: Usd.Prim) -> str | None:
        # A stage event can arrive while the stage is rebuilt under the traversal, and a
        # prim can expire between bool() and the next call on it.
        try:
            if prim and GhostObjectUtils.is_ghost_object(prim):
                return str(prim.GetPath().pathString)
        except (Tf.CppException, RuntimeError):
            pass
        return None

    @staticmethod
    def delete_ghost_objects(prim_paths: list[str]) -> None:
        ghost_paths = set(GhostObjectUtils.get_ghost_object_prim_paths())
        valid_paths = ghost_paths.intersection(prim_paths)
        for path in valid_paths:
            prims_utils.delete_prim(path)

    @staticmethod
    def remove_physics_attributes(prim):
        # If this is a joint prim, remove it and stop further recursion
        if prim.GetTypeName() in ["PhysicsPrismaticJoint", "PhysicsFixedJoint"]:
            DeletePrimsCommand([prim.GetPath()], destructive=False).do()
            return

        # Delete all configured physics APIs
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.RemoveAPI(UsdPhysics.RigidBodyAPI)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            prim.RemoveAPI(UsdPhysics.CollisionAPI)

        # Recurse into child prims
        for child in prim.GetChildren():
            GhostObjectUtils.remove_physics_attributes(child)

    @staticmethod
    def get_all_tcp_sources(tool_prim: Usd.Prim = None) -> list[TCPSource]:
        """
        Return the prim paths of all tcps that are defined in the scene which follows a strict predicate `tcp_` or 'TCP_'
        """

        source_tcp_prims: list[Usd.Prim] = []

        if tool_prim:
            source_tcp_prims += prims_utils.get_all_matching_child_prims(
                tool_prim.GetPath().pathString,
                lambda prim_path: TcpUtils.is_tcp(
                    tool_prim.GetStage().GetPrimAtPath(prim_path)
                ),
            )
        else:
            stage: Usd.Stage = omni.usd.get_context().get_stage()
            for source_prim in GhostObjectUtils.get_ghost_object_sources():
                source_tcp_prims += prims_utils.get_all_matching_child_prims(
                    source_prim.prim_path,
                    lambda prim_path: TcpUtils.is_tcp(stage.GetPrimAtPath(prim_path)),
                )

        tcp_sources = []
        for prim in set(source_tcp_prims):
            name = str(prim.GetPath()).rsplit("/", 1)[-1]
            prim_path = str(prim.GetPath())

            flange_prim: Usd.Prim = SchemaUtils.get_flange_tcp_from_tool_tcp(prim)
            if not flange_prim:
                carb.log_warn(f"Failed to find flange TCP for {prim_path}. Skipping.")
                continue
            rel_pose = PrimUtils.get_relative_prim_pose(
                prim_path, flange_prim.GetPrimPath().pathString
            )
            tcp_sources.append(
                TCPSource(name=name, prim_path=prim_path, value=rel_pose)
            )
        return tcp_sources

    @staticmethod
    async def _convert_prim_to_ghost_prim(
        source_prim: Usd.Prim,
        tcp_prim_path: str,
        target_path: str,
        wait_for_mesh: bool,
    ) -> Usd.Prim:
        stage: Usd.Stage = source_prim.GetStage()

        relative_tcp_transform, mesh_offset_transform = (
            GhostMeshCache.compute_transforms(source_prim, tcp_prim_path)
        )

        # The source-to-TCP offset is world-pose independent and, for
        # unchanged tool geometry (the stamp), fully determines the baked,
        # TCP-centered mesh - together they form the cache key.
        source_path = source_prim.GetPath().pathString
        source_stamp = GhostMeshCache.compute_source_stamp(source_prim)
        cached_mesh = GhostMeshCache.find_mesh(
            source_path, relative_tcp_transform, source_stamp
        )
        mesh_build_task: asyncio.Task | None = None
        shared_build_task: asyncio.Task | None = None
        if cached_mesh is not None:
            carb.log_info(f"Ghost mesh for {source_path}: reusing cached mesh.")
            ghost_mesh_prim = UsdGeom.Mesh.Define(stage, target_path)
            GhostObjectUtils._write_cached_mesh(ghost_mesh_prim, cached_mesh)
        else:
            # Structure first: an empty mesh is a valid Xformable, so the
            # setup and posing below need no geometry. The build started
            # here fills the prim progressively in the background (hull
            # preview, then the refined mesh) unless wait_for_mesh blocks on
            # it below.
            ghost_mesh_prim = UsdGeom.Mesh.Define(stage, target_path)
            # One refinement per tool and TCP: a ghost made while it runs
            # gets its own preview now and the refined mesh when it ends.
            shared_build_task = GhostMeshCache.find_pending_build(
                source_path, relative_tcp_transform, source_stamp
            )
            if shared_build_task is not None:
                carb.log_info(
                    f"Ghost mesh for {target_path} follows the running build "
                    f"for {source_path}."
                )
                mesh_build_task = GhostMeshCache.start_preview_only(
                    source_prim, target_path, mesh_offset_transform
                )
            else:
                mesh_build_task = GhostMeshCache.start_build(
                    source_prim,
                    target_path,
                    mesh_offset_transform,
                    source_path,
                    source_stamp,
                    relative_tcp_transform,
                )

        omni.kit.commands.execute(
            "AddXformOp",
            payload=prim_selection_payload.PrimSelectionPayload(
                weakref.ref(stage), paths=[ghost_mesh_prim.GetPath()]
            ),
            precision=UsdGeom.XformOp.PrecisionDouble,
            rotation_order="ZYX",
            add_translate_op=True,
            add_rotate_xyz_op=False,  # we are using orient_op since this is what set_prim_pose uses
            add_orient_op=True,
            add_scale_op=True,
            add_transform_op=False,
            add_pivot_op=False,
        )

        GhostObjectUtils.add_material_to_prim(ghost_mesh_prim.GetPrim())

        tcp_prim = stage.GetPrimAtPath(tcp_prim_path)
        GhostObjectUtils.register_ghost_object(ghost_mesh_prim.GetPrim(), tcp_prim)

        ghost_prim = ghost_mesh_prim.GetPrim()
        if shared_build_task is not None:
            GhostMeshCache.follow(target_path, shared_build_task)
            shared_build_task.add_done_callback(
                lambda _task: GhostObjectUtils._adopt_finished_mesh(ghost_prim)
            )
            if wait_for_mesh and mesh_build_task is not None:
                await mesh_build_task
                await asyncio.wait([shared_build_task])
                GhostObjectUtils._adopt_finished_mesh(ghost_prim)
                # A failed or cancelled shared build leaves this ghost with
                # a build of its own, started by the adopt step.
                own_build_task = GhostMeshCache.find_build(target_path)
                if own_build_task is not None:
                    await asyncio.wait([own_build_task])
        elif wait_for_mesh and mesh_build_task is not None:
            await mesh_build_task
        return ghost_prim

    @staticmethod
    def get_ghost_object_tcp_offset(ghost_prim: Usd.Prim) -> WSPose | None:
        stage: Usd.Stage = ghost_prim.GetStage()
        if not GhostObjectUtils.is_ghost_object(ghost_prim):
            carb.log_error(
                f"Ghost prim {ghost_prim.GetPath()} does not have GhostObjectAPI."
            )
            return None

        ghost_object_api = wb_schema.GhostObjectAPI.Get(stage, ghost_prim.GetPath())
        tcp_prim_paths: list[Sdf.Path] = (
            ghost_object_api.GetSourceTcpRel().GetForwardedTargets()
        )
        if len(tcp_prim_paths) == 0:
            carb.log_error(f"Ghost prim {ghost_prim.GetPath()} has no linked TCP.")
            return None
        if len(tcp_prim_paths) > 1:
            carb.log_warn(
                f"Ghost prim {ghost_prim.GetPath()} has multiple linked TCPs: {tcp_prim_paths}. Using the first one."
            )
        tcp_prim: Usd.Prim = stage.GetPrimAtPath(tcp_prim_paths[0])
        flange_tcp = SchemaUtils.get_flange_tcp_from_tool_tcp(tcp_prim)
        if not flange_tcp:
            carb.log_error(
                f"Failed to find flange TCP for ghost object {ghost_prim.GetPath()} with TCP {tcp_prim.GetPath()}."
            )
            return None
        offset = PrimUtils.get_relative_prim_pose(
            flange_tcp.GetPrimPath().pathString,
            tcp_prim.GetPrimPath().pathString,
        )
        carb.log_info(
            f"Ghost object {ghost_prim.GetPath()} TCP offset: flange={flange_tcp.GetPrimPath()}, "
            f"tcp={tcp_prim.GetPath()}, offset={offset.pose if offset else None}"
        )
        return offset

    @staticmethod
    def get_preferred_joint_values(ghost_object_prim: Usd.Prim) -> list[float] | None:
        """Read ``preferredJointValues`` from a prim (ghost object or plain pose)."""
        if not ghost_object_prim or not ghost_object_prim.IsValid():
            return None
        attr = ghost_object_prim.GetAttribute(PREFERRED_JOINT_VALUES_ATTR)
        if not attr or not attr.HasValue():
            return None
        return list(attr.Get())

    @staticmethod
    def get_preferred_kinematic_configuration(
        prim: Usd.Prim,
    ) -> wb_models.KinematicConfiguration | None:
        """Read ``preferredKinematicConfiguration`` (NOVA branch and turns) from a prim."""
        if not prim or not prim.IsValid():
            return None
        attr = prim.GetAttribute(PREFERRED_KINEMATIC_CONFIGURATION_ATTR)
        if not attr or not attr.HasValue():
            return None
        try:
            return wb_models.KinematicConfiguration.from_json(attr.Get())
        except (ValueError, TypeError) as error:
            carb.log_warn(
                f"Ignoring unreadable {PREFERRED_KINEMATIC_CONFIGURATION_ATTR} "
                f"on {prim.GetPath()}: {error}"
            )
            return None

    @staticmethod
    def read_preferred_configuration(prim: Usd.Prim) -> PreferredConfiguration:
        return PreferredConfiguration(
            joint_values=GhostObjectUtils.get_preferred_joint_values(prim),
            kinematic_configuration=(
                GhostObjectUtils.get_preferred_kinematic_configuration(prim)
            ),
        )

    @staticmethod
    def set_preferred_joint_values(
        prim: Usd.Prim,
        joint_values: list[float],
        kinematic_configuration: wb_models.KinematicConfiguration | None = None,
    ) -> None:
        """Persist the chosen IK solution on a prim (ghost object or plain pose).

        The joint vector always goes to ``preferredJointValues``; the NOVA
        kinematic configuration goes to ``preferredKinematicConfiguration`` and
        is removed when the solution has none, so both attributes describe the
        same selection.
        """
        if not prim or not prim.IsValid():
            return
        # One change block so listeners see both attributes updated together.
        with Sdf.ChangeBlock():
            attr = prim.GetAttribute(PREFERRED_JOINT_VALUES_ATTR)
            if not attr:
                attr = prim.CreateAttribute(
                    PREFERRED_JOINT_VALUES_ATTR, Sdf.ValueTypeNames.FloatArray
                )
            attr.Set(Vt.FloatArray(joint_values))
            GhostObjectUtils.set_preferred_kinematic_configuration(
                prim, kinematic_configuration
            )

    @staticmethod
    def set_preferred_kinematic_configuration(
        prim: Usd.Prim,
        kinematic_configuration: wb_models.KinematicConfiguration | None,
    ) -> None:
        """Persist the NOVA kinematic configuration on a prim; None removes it.

        On its own it keeps a dataset pose's configuration where the joint values
        cannot be computed, such as a pose whose robot is not on the stage.
        """
        if kinematic_configuration is None:
            GhostObjectUtils._remove_attribute(
                prim, PREFERRED_KINEMATIC_CONFIGURATION_ATTR
            )
            return
        attr = prim.GetAttribute(PREFERRED_KINEMATIC_CONFIGURATION_ATTR)
        if not attr:
            attr = prim.CreateAttribute(
                PREFERRED_KINEMATIC_CONFIGURATION_ATTR, Sdf.ValueTypeNames.String
            )
        attr.Set(kinematic_configuration.to_json())

    @staticmethod
    def write_preferred_configuration(
        prim: Usd.Prim, preferred: PreferredConfiguration
    ) -> None:
        """Restore a snapshot from ``read_preferred_configuration``; clears when empty.

        A configuration without joint values is kept on its own.
        """
        if preferred.joint_values is None:
            GhostObjectUtils.clear_preferred_joint_values(prim)
            GhostObjectUtils.set_preferred_kinematic_configuration(
                prim, preferred.kinematic_configuration
            )
            return
        GhostObjectUtils.set_preferred_joint_values(
            prim, preferred.joint_values, preferred.kinematic_configuration
        )

    @staticmethod
    def clear_preferred_joint_values(prim: Usd.Prim) -> None:
        """Remove the persisted selection from a prim, if present.

        Used when a genuine pose edit invalidates a previously manual-selected
        config: without this, a later batch IK refresh, stage reload, or
        re-add would call ``get_preferred_joint_values`` again and resurrect
        the stale selection.
        """
        if not prim or not prim.IsValid():
            return
        GhostObjectUtils._remove_attribute(prim, PREFERRED_JOINT_VALUES_ATTR)
        GhostObjectUtils._remove_attribute(prim, PREFERRED_KINEMATIC_CONFIGURATION_ATTR)

    @staticmethod
    def _remove_attribute(prim: Usd.Prim, attribute_name: str) -> None:
        if prim.HasAttribute(attribute_name):
            prim.RemoveProperty(attribute_name)

    @staticmethod
    def get_nova_tcp_name(ghost_prim: Usd.Prim) -> str | None:
        """Derive the candidate NOVA TCP name from a ghost object's source TCP prim.

        Strips the ``tcp_`` prefix from the linked TCP prim name to recover the
        NOVA TCP key (e.g. prim ``tcp_schunk`` → NOVA name ``"schunk"``).  Used
        as a tiebreaker when multiple NOVA TCPs share the same offset.
        """
        try:
            ghost_api = wb_schema.GhostObjectAPI.Get(
                ghost_prim.GetStage(), ghost_prim.GetPath()
            )
            targets = ghost_api.GetSourceTcpRel().GetForwardedTargets()
            if not targets:
                return None
            prim_name: str = targets[0].name
            if prim_name.startswith("tcp_"):
                return prim_name[4:]
        except Exception:
            pass
        return None


def make_ghost_tcp_matcher(ghost_prim: Usd.Prim) -> Callable[[dict], str | None]:
    """Return a TCP matcher callable for use with TcpSelector.

    Prefers the TCP explicitly linked on the ghost object (its source TCP prim
    name) whenever that name is a valid TCP of the motion group — that is the
    user-defined TCP and must be shown.  Falls back to matching by flange-relative
    TCP offset (pose) when no such name is available, using the source prim name to
    disambiguate ties.  Returns ``None`` when nothing matches, allowing the caller's
    fallback chain to proceed.
    """
    ghost_offset = GhostObjectUtils.get_ghost_object_tcp_offset(ghost_prim)
    candidate_name = GhostObjectUtils.get_nova_tcp_name(ghost_prim)

    _TOLERANCE = 1e-4

    def _pose_matches(nova_pose: wb_models.Pose, ws_pose: WSPose) -> bool:
        pos = getattr(nova_pose, "position", None) or []
        ori = getattr(nova_pose, "orientation", None) or []
        if len(pos) != 3 or len(ori) != 3:
            return False
        return all(abs(a - b) < _TOLERANCE for a, b in zip(pos + ori, ws_pose.pose))

    def matcher(nova_tcps: dict) -> str | None:
        # The TCP explicitly linked on the ghost object is the user-defined TCP;
        # use it whenever it is a valid TCP of this motion group.
        if candidate_name is not None and candidate_name in nova_tcps:
            return candidate_name
        if ghost_offset is None:
            return candidate_name
        matches: list[str] = [
            name
            for name, tcp_offset in nova_tcps.items()
            if hasattr(tcp_offset, "pose")
            and tcp_offset.pose is not None
            and _pose_matches(tcp_offset.pose, ghost_offset)
        ]
        if len(matches) == 1:
            return matches[0]
        if len(matches) > 1:
            return candidate_name if candidate_name in matches else matches[0]
        return None

    return matcher


class RefreshGhostMaterialsCommand(omni.kit.commands.Command):
    def __init__(self) -> None:
        super().__init__()

    def do(self) -> None:
        GhostObjectUtils.refresh_all_ghost_objects_material()
        return

    def undo(self) -> None:
        return


class ClearGhostMeshCacheCommand(omni.kit.commands.Command):
    """Drop all cached ghost object meshes.

    Cache entries are invalidated automatically on stage changes and on
    in-stage edits of a cached tool; this command is the manual fallback to
    force the next ghost conversion to rebuild the mesh.
    """

    def __init__(self) -> None:
        super().__init__()

    def do(self) -> None:
        GhostObjectUtils.clear_ghost_mesh_cache()
        return

    def undo(self) -> None:
        return

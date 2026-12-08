"""Service logic for converting prims into ghost objects and pose prims.

Holds the non-UI work behind ``Convert to Ghost Object`` and ``Convert to Pose``:
resolving the convertible selection, enumerating motion groups and their TCP
sources, matching the NOVA-configured TCP, and creating the ghost objects or
pose prims. Kept separate from ``convert_pose_window.py`` so the window only
deals with widgets.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import carb
import isaacsim.core.utils.prims as prims_utils
import isaacsim.core.utils.stage as stage_utils
import omni.kit.app
import omni.usd
from pxr import Sdf, Tf, Usd, UsdGeom

import wandelbots_api_client.v2 as wb_v2

from wandelbots.omni.datatypes import TCPSource, WSPose
from wandelbots.omni.manipulators import get_motion_group_configuration_from_prim
from wandelbots.omni.manipulators.utils import get_scene_motion_group_prim_paths
from wandelbots.omni.usd import SchemaUtils, TcpUtils
from wandelbots.omni.utils.api import get_api_client_from_config
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.pose_prim import (
    get_motion_group_prim_path,
    is_ghost_object,
    is_pose_marker,
    mark_as_pose_marker,
    resolve_motion_group_prim,
    resolve_tcp_name,
    set_motion_group_prim_path,
    set_pose_tcp_name,
)
from wandelbots.omni.utils.teaching import GhostObjectUtils, PreferredConfiguration

_USD_ERRORS = (Tf.ErrorException, RuntimeError, ValueError)


def is_nova_managed_prim(prim: Usd.Prim) -> bool:
    """True when *prim* is (or is nested inside) a robot/tool schema hierarchy.

    Covers motion-group roots and their links, tools, and TCPs. None of these
    should be eligible for a generic scene-marker conversion, since overwriting
    them in place would destroy part of the robot/tool setup.
    """
    return (
        SchemaUtils.find_parent_motion_group(prim) is not None
        or SchemaUtils.find_parent_tool(prim) is not None
        or TcpUtils.is_tcp(prim)
    )


def is_convertible_prim(prim: Usd.Prim) -> bool:
    """True when *prim* can be converted to a ghost object.

    Any transformable prim (Xform, mesh, pose prim, ...) qualifies, since the ghost
    is created at the prim's transform. Ghost objects themselves are excluded; they
    are already ghosts and would otherwise be re-cloned.
    """
    if not prim or not prim.IsValid():
        return False
    if GhostObjectUtils.is_ghost_object(prim):
        return False
    return bool(UsdGeom.Xformable(prim))


def is_pose_convertible_prim(prim: Usd.Prim) -> bool:
    """True when *prim* can become a pose prim.

    Any transformable prim that is not already a pose and not part of a robot or
    tool schema hierarchy (motion groups, links, tools, TCPs): the in-place
    conversion overwrites the prim's spec, which would destroy those NOVA-managed
    prims instead of just tagging a scene marker. A ghost object qualifies; it
    keeps its robot, TCP and taught posture across the conversion.
    """
    if not prim or not prim.IsValid():
        return False
    if is_pose_marker(prim) or is_nova_managed_prim(prim):
        return False
    return bool(UsdGeom.Xformable(prim))


@dataclass(frozen=True)
class _CarriedPoseData:
    """What a prim keeps when the gizmo replaces its spec."""

    local_pose: WSPose
    preferred: PreferredConfiguration
    motion_group_prim_path: str | None
    tcp_name: str | None
    import_stamps: dict[str, object]


def _read_import_stamps(prim: Usd.Prim) -> dict[str, object]:
    # Imported on use: the dataset manager package loads its window, which the context
    # menu has no reason to load when the extension starts.
    from wandelbots.omni.ui.tool.dataset_manager.import_service import (
        read_import_stamps,
    )

    return read_import_stamps(prim)


def _write_import_stamps(prim: Usd.Prim, stamps: dict[str, object]) -> None:
    from wandelbots.omni.ui.tool.dataset_manager.import_service import (
        write_import_stamps,
    )

    write_import_stamps(prim, stamps)


def _carried_pose_data(stage: Usd.Stage, prim: Usd.Prim) -> _CarriedPoseData:
    path = prim.GetPath().pathString
    return _CarriedPoseData(
        local_pose=PrimUtils.get_prim_pose(
            path, coordinate_system="local", stage=stage
        ),
        preferred=GhostObjectUtils.read_preferred_configuration(prim),
        motion_group_prim_path=_explicit_motion_group_prim_path(prim),
        tcp_name=resolve_tcp_name(prim),
        import_stamps=_read_import_stamps(prim),
    )


def _explicit_motion_group_prim_path(prim: Usd.Prim) -> str | None:
    """Only a robot link the prim states itself is carried over.

    A parent robot found by walking up stays implicit, so moving the pose out
    from under it later does not pin it to a robot it has left.
    """
    if is_ghost_object(prim):
        linked = resolve_motion_group_prim(prim)
        return linked.GetPath().pathString if linked else None
    return get_motion_group_prim_path(prim)


def _write_carried_pose_data(prim: Usd.Prim, carried: _CarriedPoseData) -> None:
    mark_as_pose_marker(prim)
    prim.SetMetadata("kind", "assembly")
    set_pose_tcp_name(prim, carried.tcp_name)
    set_motion_group_prim_path(prim, carried.motion_group_prim_path)
    GhostObjectUtils.write_preferred_configuration(prim, carried.preferred)
    _write_import_stamps(prim, carried.import_stamps)


def convert_prims_to_poses(
    prim_paths: list[str], stage: Usd.Stage | None = None
) -> int:
    """Convert each prim into a pose prim in place. Returns the count converted.

    Mirrors "Add Pose" (``pose_prim.create_pose_prim``): the gizmo replaces the
    prim's spec, the translate/orient/scale ops are added back and the prim is
    tagged ``type: POSE``. The prim keeps its local pose, its taught posture, its
    robot link, its TCP name and what ties it to a dataset import, so a converted
    ghost object loses nothing but the mesh.
    """
    from wandelbots.omni.utils.pose_prim import (
        add_pose_xform_ops,
        embed_gizmo,
    )

    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        return 0
    converted = 0
    for path in prim_paths:
        prim = stage.GetPrimAtPath(path)
        if not is_pose_convertible_prim(prim):
            continue
        try:
            carried = _carried_pose_data(stage, prim)
            # The gizmo embed clears the spec, so the ops, the pose and the
            # metadata are all written back after it.
            embed_gizmo(stage, path)
            xform = UsdGeom.Xform.Get(stage, path) or UsdGeom.Xform.Define(stage, path)
            add_pose_xform_ops(xform)
            PrimUtils.set_prim_pose(path, carried.local_pose, stage=stage)
            _write_carried_pose_data(xform.GetPrim(), carried)
            converted += 1
        except _USD_ERRORS as exc:
            carb.log_error(f"Failed to convert prim '{path}' to pose: {exc}")
    return converted


def ghost_has_hull(stage: Usd.Stage, prim_path: str) -> bool:
    """Whether the ghost at *prim_path* already carries geometry."""
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(prim_path))
    if not mesh:
        return False
    points = mesh.GetPointsAttr().Get()
    return points is not None and len(points) > 0


async def wait_for_ghost_hull(
    stage: Usd.Stage, prim_path: str, timeout_s: float
) -> bool:
    """Wait for the hull preview of a ghost whose mesh is still being built.

    The hull takes about a second. The refined mesh that follows is not waited
    for. Returns False when *timeout_s* passes first.
    """
    deadline = time.monotonic() + timeout_s
    while not ghost_has_hull(stage, prim_path):
        if time.monotonic() >= deadline:
            return False
        await omni.kit.app.get_app().next_update_async()
    return True


class ConvertPoseService:
    """Stateless helpers used by ``ConvertPoseWindow``."""

    @staticmethod
    def resolve_convertible_prim_paths(payload: dict | None) -> list[str]:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return []

        candidate_paths: list[str] = []
        if payload:
            for prim in payload.get("prim_list", []):
                candidate_paths.append(prim.GetPath().pathString)
        if not candidate_paths:
            candidate_paths = (
                omni.usd.get_context().get_selection().get_selected_prim_paths()
            )

        pose_paths: list[str] = []
        for path in candidate_paths:
            prim = stage.GetPrimAtPath(path)
            if prim and prim.IsValid() and is_convertible_prim(prim):
                pose_paths.append(path)
        return pose_paths

    @staticmethod
    def list_motion_group_paths() -> list[str]:
        return get_scene_motion_group_prim_paths(include_prims_without_api=False)

    @staticmethod
    def list_tcp_sources(mg_path: str) -> list[TCPSource]:
        """All TCP sources of the motion group's tools, de-duplicated and sorted.

        ``get_all_tcp_sources`` iterates a set (non-deterministic order); sorting by
        name keeps the default selection stable.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return []
        mg_prim = stage.GetPrimAtPath(mg_path)
        if not mg_prim or not mg_prim.IsValid():
            return []

        seen: set[str] = set()
        sources: list[TCPSource] = []
        for tool in SchemaUtils.list_motion_group_tools(mg_prim):
            for source in GhostObjectUtils.get_all_tcp_sources(tool):
                if source.prim_path not in seen:
                    seen.add(source.prim_path)
                    sources.append(source)
        sources.sort(key=lambda s: s.name)
        return sources

    @staticmethod
    async def match_nova_tcp_index(
        mg_prim: Usd.Prim | None,
        tcp_sources: list[TCPSource],
        preferred_tcp_name: str | None = None,
    ) -> int | None:
        """Index of the TCP source to preselect, or ``None`` when nothing matches.

        A source named like *preferred_tcp_name* wins, so a pose that names its
        TCP (a converted ghost object does) gets the same TCP back. Otherwise the
        first source configured for the motion group in NOVA is taken, mirroring
        the ghost-teaching toolbar's TCP matching.
        """
        if not mg_prim or not tcp_sources:
            return None
        mg_config = get_motion_group_configuration_from_prim(mg_prim)
        if not mg_config:
            return None
        msc = mg_config.motion_stream_configuration
        try:
            api_configuration = await msc.get_api_configuration_async()
            async with get_api_client_from_config(api_configuration) as api:
                desc = await wb_v2.MotionGroupApi(api).get_motion_group_description(
                    cell=msc.cell,
                    controller=msc.controller,
                    motion_group=msc.motion_group,
                )
        except Exception as exc:
            carb.log_warn(f"Convert: could not fetch motion group TCPs: {exc}")
            return None
        nova_tcps = getattr(desc, "tcps", None) or {}
        if not nova_tcps:
            return None

        def _nova_name(name: str) -> str:
            return name[4:] if name.lower().startswith("tcp_") else name

        if preferred_tcp_name in nova_tcps:
            for index, source in enumerate(tcp_sources):
                if preferred_tcp_name in (source.name, _nova_name(source.name)):
                    return index
        return next(
            (
                i
                for i, src in enumerate(tcp_sources)
                if src.name in nova_tcps or _nova_name(src.name) in nova_tcps
            ),
            None,
        )

    @staticmethod
    async def create_ghost_override(
        stage: Usd.Stage,
        pose_path: str,
        tcp_prim: Usd.Prim,
        tool_prim: Usd.Prim,
    ) -> str | None:
        """Convert the pose at *pose_path* into a ghost object **in place**.

        The pose prim is replaced by the ghost at the same path/name (no ``_go``
        sibling). Returns the ghost prim path (== ``pose_path``) on success, or
        ``None`` on failure. The returned ghost serves as the reusable template for
        :meth:`copy_ghost_to_pose` (material and TCP link are identical for every
        pose in the batch, so only this first one is built from scratch).

        The ghost comes back before its mesh exists, like a freshly created one.
        The copy carries the pending-mesh marker, and the stage's pending-mesh
        repair builds the hull and then the refined mesh for it in the
        background. Waiting here kept the window open for the whole refinement,
        half an hour for a large tool.
        """
        tmp_path = stage_utils.get_next_free_path(f"{pose_path}_convert_tmp")
        try:
            pose_prim = stage.GetPrimAtPath(pose_path)
            if not pose_prim or not pose_prim.IsValid():
                carb.log_warn(f"Pose prim '{pose_path}' is no longer valid.")
                return None
            pose_local = PrimUtils.get_prim_pose(
                pose_path, coordinate_system="local", stage=stage
            )
            world_pose = PrimUtils.get_prim_pose(
                pose_path, coordinate_system="world", stage=stage
            )
            preferred = GhostObjectUtils.read_preferred_configuration(pose_prim)
            import_stamps = _read_import_stamps(pose_prim)

            # Build the ghost at a scratch path first; a failure here (e.g. no
            # TCP source found) must not delete the pose it would have replaced.
            await GhostObjectUtils.add_ghost_object(
                source_prim=tool_prim,
                tcp_world_pose=world_pose,
                target_path=tmp_path,
                tcp_prim=tcp_prim,
                wait_for_mesh=False,
            )
            tmp_prim = stage.GetPrimAtPath(tmp_path)
            if not tmp_prim or not GhostObjectUtils.is_ghost_object(tmp_prim):
                carb.log_error(f"Failed to build ghost object for pose '{pose_path}'.")
                return None

            # Only now overwrite the pose: CopySpec replaces the destination
            # spec (including stale children/customData) in one step, so the
            # original is never left deleted without a replacement.
            layer = stage.GetEditTarget().GetLayer()
            if not Sdf.CopySpec(layer, Sdf.Path(tmp_path), layer, Sdf.Path(pose_path)):
                carb.log_error(
                    f"Failed to move ghost object into place for pose '{pose_path}'."
                )
                return None
            # The ghost origin is the TCP; reuse the pose's local transform so the
            # TCP coincides with where the pose was.
            PrimUtils.set_prim_pose(pose_path, pose_local, stage=stage)
            ghost = stage.GetPrimAtPath(pose_path)
            GhostObjectUtils.write_preferred_configuration(ghost, preferred)
            # An imported pose stays the same pose of its dataset as a ghost.
            _write_import_stamps(ghost, import_stamps)
            return pose_path
        except Exception as exc:
            carb.log_error(
                f"Failed to convert pose '{pose_path}' to ghost object: {exc}"
            )
            return None
        finally:
            if stage.GetPrimAtPath(tmp_path).IsValid():
                prims_utils.delete_prim(tmp_path)

    @staticmethod
    async def copy_ghost_to_pose(
        stage: Usd.Stage,
        template_path: str,
        pose_path: str,
        hull_timeout_s: float = 5.0,
    ) -> bool:
        """Override the pose at *pose_path* with a copy of the *template_path* ghost.

        Reuses the already-built ghost (geometry + ``Looks`` material +
        ``GhostObjectAPI``/``SourceTcpRel``) via ``Sdf.CopySpec`` instead of
        re-merging the tool meshes, then re-applies the pose's local transform.

        The template comes back from :meth:`create_ghost_override` before its
        hull preview exists, so the copy waits for that hull, bounded by
        *hull_timeout_s*. A copy made without it would have no body until the
        pending-mesh repair lands the refined mesh, half an hour for a large
        tool. The refined mesh reaches the copy through that repair either way.
        """
        if not await wait_for_ghost_hull(stage, template_path, hull_timeout_s):
            carb.log_warn(
                f"Ghost template '{template_path}' has no hull yet; copying it to "
                f"'{pose_path}' without geometry."
            )
        try:
            pose_prim = stage.GetPrimAtPath(pose_path)
            if not pose_prim or not pose_prim.IsValid():
                carb.log_warn(f"Pose prim '{pose_path}' is no longer valid.")
                return False
            pose_local = PrimUtils.get_prim_pose(
                pose_path, coordinate_system="local", stage=stage
            )
            preferred = GhostObjectUtils.read_preferred_configuration(pose_prim)
            import_stamps = _read_import_stamps(pose_prim)

            # CopySpec replaces the destination spec in place (including stale
            # children/customData), so the pose is only ever overwritten once the
            # copy has actually succeeded. It is never deleted up front, which
            # would otherwise lose the pose if the copy failed.
            layer = stage.GetEditTarget().GetLayer()
            if not Sdf.CopySpec(
                layer, Sdf.Path(template_path), layer, Sdf.Path(pose_path)
            ):
                carb.log_warn(
                    f"Failed to copy ghost template '{template_path}' to '{pose_path}'."
                )
                return False
            PrimUtils.set_prim_pose(pose_path, pose_local, stage=stage)
            # CopySpec above also copied the template's own preferred
            # configuration (if any). Restore this pose's own preference, or
            # clear the inherited template value if it didn't have one; otherwise
            # every pose without a manual selection would silently inherit the
            # first pose's preferred config.
            copy = stage.GetPrimAtPath(pose_path)
            GhostObjectUtils.write_preferred_configuration(copy, preferred)
            # The same holds for the template's import stamps: a copy that kept them
            # would claim the template's identifier and name.
            _write_import_stamps(copy, import_stamps)
            return True
        except Exception as exc:
            carb.log_error(f"Failed to copy ghost to pose '{pose_path}': {exc}")
            return False

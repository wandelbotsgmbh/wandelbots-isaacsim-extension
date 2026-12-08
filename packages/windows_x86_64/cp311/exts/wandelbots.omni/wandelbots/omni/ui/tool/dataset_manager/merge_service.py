"""Compare an incoming dataset against an earlier import, and apply the result to the stage.

Only the USD half lives here: reading the existing poses out of a container and creating,
moving or removing prims. What counts as added, changed, removed or unchanged is decided by
:mod:`wandelbots.omni.core.teaching_datasets.pose_merge`, which is pure and unit-tested.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Iterator, Optional

import omni.kit.undo
import omni.usd
from pxr import Sdf, Tf, Usd, UsdGeom

from wandelbots_api_client.v2.models import GetDatasetResponse

from wandelbots.omni.core.teaching_datasets import (
    DatasetDiff,
    DiffKind,
    ExistingPose,
    Kinematics,
    PoseDiff,
    diff_dataset,
)
from wandelbots.omni.core.teaching_datasets.pose_export import (
    FRAME_STAMP,
    POSE_NAME_STAMP,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    imported_pose_id,
    is_pose_prim,
)
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    DATASET_CUSTOM_DATA,
    IMPORT_CONTAINER_CUSTOM_DATA,
    build_frame_hierarchy,
    create_pose_on_stage,
    drop_legacy_frame_prefix,
    frame_anchors_of,
    frame_of_pose,
    frames_for_dataset,
    joints_for_dataset_poses,
    moved_path,
    pose_tcp_name,
    record_frame_anchors,
    rename_container_for_revision,
    routine_custom_data,
    set_pose_if_moved,
)
from wandelbots.omni.utils.math import relative_pose
from wandelbots.omni.utils.pose_prim import (
    get_pose_description,
    set_pose_description,
)
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

__all__ = [
    "MergeResult",
    "apply_merge",
    "diff_import",
    "read_existing_poses",
]


@dataclass
class MergeResult:
    added: int = 0
    updated: int = 0
    removed: int = 0
    warnings: list[str] = field(default_factory=list)
    #: Where the container is after the merge renamed it to the merged version.
    container_path: str = ""


def read_existing_poses(
    container_path: str,
    stage: Optional[Usd.Stage] = None,
) -> list[ExistingPose]:
    """Read the poses of an earlier import out of *container_path*.

    Poses in a robot's frame were created beside the robot, outside the container, so the
    whole stage is searched for poses stamped with this container. The robots a new
    revision still uses are not a reason to look there: a robot whose last pose was
    deleted is exactly where the removal has to be found.

    World poses, not local ones: comparing local poses is only valid when both sides sit
    under the same frame, which is not guaranteed for a container written before the current
    layout existed.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        return []
    container = stage.GetPrimAtPath(container_path)
    if not container or not container.IsValid():
        return []

    poses: list[ExistingPose] = []
    for prim in _imported_pose_prims(stage, container_path):
        path = prim.GetPath().pathString
        try:
            world = PrimUtils.get_prim_pose(
                prim_path=path, coordinate_system="world", stage=stage
            )
        except (Tf.ErrorException, RuntimeError, ValueError):
            continue
        poses.append(
            ExistingPose(
                name=str(prim.GetCustomDataByKey(POSE_NAME_STAMP) or prim.GetName()),
                frame=prim.GetCustomDataByKey(FRAME_STAMP),
                world_pose=WSPose(pose=list(world.pose)),
                prim_path=path,
                dataset_pose=imported_pose_id(prim),
                kinematic_configuration=(
                    GhostObjectUtils.get_preferred_kinematic_configuration(prim)
                ),
                tcp=pose_tcp_name(prim),
                description=get_pose_description(prim),
            )
        )
    return poses


def _imported_pose_prims(stage: Usd.Stage, container_path: str) -> Iterator[Usd.Prim]:
    container = Sdf.Path(container_path)
    for prim in stage.Traverse():
        if not is_pose_prim(prim):
            continue
        stamp = prim.GetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA)
        if prim.GetPath().HasPrefix(container) or stamp == container_path:
            yield prim


def diff_import(
    dataset: GetDatasetResponse,
    container_path: str,
    *,
    stage: Optional[Usd.Stage] = None,
    anchors: Optional[dict[str, str]] = None,
) -> DatasetDiff:
    """What would change if *dataset* replaced the import at *container_path*.

    The frames sit on the prims *anchors* names; without it, where the earlier import
    anchored them.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open.")

    warnings: list[str] = []
    frames = frames_for_dataset(
        stage, dataset, warnings, _anchors_in_use(container_path, stage, anchors)
    )
    return diff_dataset(
        dataset,
        read_existing_poses(container_path, stage),
        frame_world_poses={
            frame_id: frame.world_pose for frame_id, frame in frames.items()
        },
        existing_routine_names=_existing_routine_names(stage, container_path),
        existing_routine_fingerprints=_existing_routine_fingerprints(
            stage, container_path
        ),
    )


def _anchors_in_use(
    container_path: str, stage: Usd.Stage, chosen: Optional[dict[str, str]]
) -> Optional[dict[str, str]]:
    return chosen if chosen is not None else frame_anchors_of(container_path, stage)


def _container_custom_data(stage: Usd.Stage, container_path: str) -> dict:
    """The dataset custom data of the container; empty when it is gone."""
    container = stage.GetPrimAtPath(container_path)
    if not container:
        return {}
    return dict(container.GetCustomDataByKey(DATASET_CUSTOM_DATA) or {})


def _existing_routine_names(stage: Usd.Stage, container_path: str) -> list[str]:
    """Routine names recorded on the container by the previous import.

    Routines have no representation on the stage, so the container remembers which ones the
    imported version carried; that is what makes an added or removed routine visible.
    """
    names = _container_custom_data(stage, container_path).get("routine_names")
    return list(names) if names else []


def _existing_routine_fingerprints(
    stage: Usd.Stage, container_path: str
) -> dict[str, str]:
    """What each routine held at the previous import; empty for an import made
    before the container kept it."""
    data = _container_custom_data(stage, container_path)
    stored = dict(data.get("routine_fingerprints") or {})
    return {str(name): str(value) for name, value in stored.items()}


async def apply_merge(
    dataset: GetDatasetResponse,
    container_path: str,
    accepted: list[PoseDiff],
    *,
    kinematics: Optional[Kinematics] = None,
    stage: Optional[Usd.Stage] = None,
    anchors: Optional[dict[str, str]] = None,
) -> MergeResult:
    """Apply the *accepted* differences to the import at *container_path*.

    *anchors* is the choice the differences were computed with; it is kept on the
    container, so the next merge starts from it. The container is renamed to the
    merged version, so *container_path* is stale afterwards; the result has the new
    path. The stage changes as one undo step.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open.")

    result = MergeResult()
    frames = frames_for_dataset(
        stage, dataset, result.warnings, _anchors_in_use(container_path, stage, anchors)
    )
    # Asked before the first stage write: a failed or cancelled request then leaves
    # the earlier import as it was.
    joints = await _joints_for_accepted(
        stage, dataset, frames, accepted, kinematics, result.warnings
    )
    with omni.kit.undo.group():
        renames = drop_legacy_frame_prefix(stage, container_path, dataset)
        # The differences were read before the frames above the poses were renamed.
        accepted = [_after_renames(diff, renames) for diff in accepted]
        kept = _poses_staying_put(stage, container_path, accepted)
        # Same chain the import lays down, so a merged pose lands in the same place a
        # freshly imported one would. A frame the revision moved takes its poses along.
        frame_paths = build_frame_hierarchy(
            stage, container_path, dataset, frames, update_existing=True
        )
        _put_back(stage, kept)
        for diff in accepted:
            _apply_diff(
                stage,
                container_path,
                diff,
                _PlacedPoses(frames, joints, frame_paths),
                result,
            )
        _restamp_container(stage, container_path, dataset)
        if anchors is not None:
            record_frame_anchors(container_path, anchors, stage)
        result.container_path = rename_container_for_revision(
            stage, container_path, dataset
        )
    return result


@dataclass
class _PlacedPoses:
    """Where the merge puts a pose: its frames, joint values and frame prims."""

    frames: dict
    joints: dict[str, list[float]]
    frame_paths: dict[str, str]


def _apply_diff(
    stage: Usd.Stage,
    container_path: str,
    diff: PoseDiff,
    placed: _PlacedPoses,
    result: MergeResult,
) -> None:
    if diff.kind is DiffKind.REMOVED:
        if diff.existing and _remove_prim_if_present(stage, diff.existing.prim_path):
            result.removed += 1
        return
    if diff.incoming is None:
        return
    if diff.only_description_changed and diff.existing:
        # Nothing moved, so the prim stays and only takes the new text.
        set_pose_description(
            stage.GetPrimAtPath(diff.existing.prim_path), diff.incoming.description
        )
        result.updated += 1
        return
    # A changed pose is replaced rather than nudged: its posture may have changed
    # too, and with it the joint values it keeps.
    if diff.kind is DiffKind.CHANGED and diff.existing:
        _remove_prim_if_present(stage, diff.existing.prim_path)
    create_pose_on_stage(
        stage,
        container_path,
        diff.incoming,
        frame_of_pose(diff.incoming, placed.frames),
        placed.joints.get(diff.incoming.dataset_pose),
        placed.frame_paths,
    )
    if diff.kind is DiffKind.CHANGED:
        result.updated += 1
    else:
        result.added += 1


def _remove_prim_if_present(stage: Usd.Stage, prim_path: str) -> bool:
    if not stage.GetPrimAtPath(prim_path):
        return False
    stage.RemovePrim(prim_path)
    return True


def _after_renames(diff: PoseDiff, renames: list[tuple[str, str]]) -> PoseDiff:
    if not renames or diff.existing is None:
        return diff
    existing = replace(
        diff.existing, prim_path=moved_path(diff.existing.prim_path, renames)
    )
    return replace(diff, existing=existing)


def _poses_staying_put(
    stage: Usd.Stage, container_path: str, accepted: list[PoseDiff]
) -> list[ExistingPose]:
    """The poses of the import that the merge neither replaces nor removes.

    Their frame may move under them, and they keep their place in the world: a pose the
    user left out of the merge has not been changed.
    """
    # A pose whose description alone changed stays too; it only takes the text.
    replaced = {
        diff.existing.prim_path
        for diff in accepted
        if diff.existing
        and diff.kind in (DiffKind.CHANGED, DiffKind.REMOVED)
        and not diff.only_description_changed
    }
    return [
        pose
        for pose in read_existing_poses(container_path, stage)
        if pose.prim_path not in replaced
    ]


def _put_back(stage: Usd.Stage, poses: list[ExistingPose]) -> None:
    """Return each pose to its world pose, whatever happened to the frame above it."""
    for pose in poses:
        prim = stage.GetPrimAtPath(pose.prim_path)
        if not prim or not prim.IsValid():
            continue
        local = relative_pose(_inherited_pose(stage, prim), list(pose.world_pose.pose))
        set_pose_if_moved(stage, pose.prim_path, local)


def _inherited_pose(stage: Usd.Stage, prim: Usd.Prim) -> list[float]:
    """The world pose *prim*'s own transform is applied on top of.

    That is its parent's, unless the prim resets the transform stack and stands in the
    world directly.
    """
    if UsdGeom.Xformable(prim).GetResetXformStack():
        return [0.0] * 6
    parent_world = PrimUtils.get_prim_pose(
        prim_path=prim.GetParent().GetPath().pathString,
        coordinate_system="world",
        stage=stage,
    )
    return list(parent_world.pose)


async def _joints_for_accepted(
    stage: Usd.Stage,
    dataset: GetDatasetResponse,
    frames: dict,
    accepted: list[PoseDiff],
    kinematics: Optional[Kinematics],
    warnings: list[str],
) -> dict[str, list[float]]:
    """Resolve taught postures, but only for the poses actually being written."""
    if kinematics is None:
        return {}
    wanted = {d.incoming.dataset_pose for d in accepted if d.incoming is not None}
    if not wanted:
        return {}

    subset = GetDatasetResponse(
        dataset=dataset.dataset,
        name=dataset.name,
        revision=dataset.revision,
        created_at=dataset.created_at,
        updated_at=dataset.updated_at,
        poses=[p for p in dataset.poses if p.dataset_pose in wanted],
        frames=list(dataset.frames),
        # The routines say which TCP and robot model each pose is solved for.
        command_routines=list(dataset.command_routines),
    )
    return await joints_for_dataset_poses(stage, subset, frames, kinematics, warnings)


def _restamp_container(
    stage: Usd.Stage,
    container_path: str,
    dataset: GetDatasetResponse,
) -> None:
    """Record which dataset revision the container now reflects."""
    container = stage.GetPrimAtPath(container_path)
    if not container:
        return
    data = _container_custom_data(stage, container_path)
    data.update(
        {
            "dataset": dataset.dataset,
            "revision": dataset.revision,
            **routine_custom_data(dataset),
        }
    )
    container.SetCustomDataByKey(DATASET_CUSTOM_DATA, data)

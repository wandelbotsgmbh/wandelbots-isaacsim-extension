"""Targets a command routine holds itself, brought onto the stage as stand-in poses.

A move may target an inline pose or a pose of another dataset instead of a pose of
its own dataset; NovaFlow's resolved routines target inline poses only. The import
places dataset poses, so each such target becomes a stand-in dataset pose first and
the move points at it. The stand-in carries the original target, so the routine
publishes that target again and the stand-in itself is never published.
"""

from __future__ import annotations

import json
from collections.abc import Awaitable, Callable
from typing import Optional

import carb
import wandelbots_api_client.v2 as wb_v2
from wandelbots_api_client.v2.models import (
    DatasetFrameReference,
    DatasetPose,
    FrameReference,
    GetDatasetResponse,
    Pose,
    WorldFrameReference,
)

from wandelbots.omni.core.teaching_datasets.anchoring import frame_reference
from wandelbots.omni.core.teaching_datasets.datasets import DatasetService
from wandelbots.omni.core.teaching_datasets.errors import TeachingApiError
from wandelbots.omni.core.teaching_datasets.routine_import import ROUTINE_TARGET_KEY
from wandelbots.omni.core.teaching_datasets.routine_models import (
    CommandRoutine,
    DatasetPoseReference,
    InlinePose,
    LocalPoseReference,
    PoseRef,
    is_motion_command,
    unwrap,
)
from wandelbots.omni.core.teaching_datasets.slugs import SlugAllocator
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.dataset_manager.import_service import frame_world_pose
from wandelbots.omni.utils.math import compose_pose

__all__ = ["FetchDataset", "dataset_reader", "with_routine_targets_as_poses"]

#: Reads the latest revision of a dataset by cell and identifier; None when it
#: cannot be read.
FetchDataset = Callable[[str, str], Awaitable[Optional[GetDatasetResponse]]]


def dataset_reader(api_client: wb_v2.ApiClient) -> FetchDataset:
    """Reads datasets through *api_client*; a dataset that cannot be read is None,
    and the move that targets it is left out with a warning."""

    async def read(cell: str, dataset: str) -> Optional[GetDatasetResponse]:
        try:
            return await DatasetService(api_client, cell).get(dataset)
        except TeachingApiError as exc:
            carb.log_warn(f"Dataset Exchange: {exc}")
            return None

    return read


#: NovaFlow's id of a command, the best name for its stand-in pose.
_NOVAFLOW_ID_KEY = "novaflow.id"


async def with_routine_targets_as_poses(
    dataset: GetDatasetResponse, *, cell: str, fetch_dataset: FetchDataset
) -> tuple[GetDatasetResponse, list[str]]:
    """*dataset* with a stand-in pose for every target its routines hold themselves,
    and the warnings for the targets that could not be placed."""
    warnings: list[str] = []
    slugs = SlugAllocator()
    for pose in dataset.poses:
        slugs.reserve(pose.dataset_pose)
    for routine in dataset.command_routines:
        slugs.reserve(routine.command_routine)
    sources = _SourceDatasets(dataset, cell, fetch_dataset)
    poses = list(dataset.poses)
    routines = []
    for routine in dataset.command_routines:
        routine = routine.model_copy(deep=True)
        poses += await _stand_ins_of(routine, dataset, sources, slugs, warnings)
        routines.append(routine)
    prepared = dataset.model_copy(update={"poses": poses, "command_routines": routines})
    return prepared, warnings


async def _stand_ins_of(
    routine: CommandRoutine,
    dataset: GetDatasetResponse,
    sources: "_SourceDatasets",
    slugs: SlugAllocator,
    warnings: list[str],
) -> list[DatasetPose]:
    """A stand-in pose per target *routine* holds itself; its moves are pointed at
    them in place."""
    stand_ins = []
    commands = [unwrap(command) for command in routine.commands]
    motions = [command for command in commands if is_motion_command(command)]
    for number, command in enumerate(motions, start=1):
        target = unwrap(command.target)
        if not isinstance(target, (InlinePose, DatasetPoseReference)):
            continue
        label = f"Routine '{routine.name or routine.command_routine}', move {number}"
        placed = await _placed_target(target, sources, label, warnings)
        if placed is None:
            continue
        pose_id = slugs.allocate_slug(f"{routine.command_routine}-target-{number}")
        name = (command.metadata or {}).get(_NOVAFLOW_ID_KEY) or (
            f"{routine.name or routine.command_routine} target {number}"
        )
        stand_ins.append(
            placed.model_copy(
                update={
                    "dataset_pose": pose_id,
                    "dataset": dataset.dataset,
                    "name": name,
                    "metadata": {ROUTINE_TARGET_KEY: json.dumps(target.to_dict())},
                }
            )
        )
        command.target = PoseRef(
            LocalPoseReference(type="local_pose", dataset_pose=pose_id)
        )
    return stand_ins


async def _placed_target(
    target: InlinePose | DatasetPoseReference,
    sources: "_SourceDatasets",
    label: str,
    warnings: list[str],
) -> Optional[DatasetPose]:
    """Where *target* stands, as a dataset pose without identifier, else None."""
    if isinstance(target, InlinePose):
        return _pose_like(target, target.frame)
    source = await sources.get(target.cell, target.dataset)
    poses = source.poses if source is not None else []
    pose = next(
        (pose for pose in poses if pose.dataset_pose == target.dataset_pose), None
    )
    if source is None or pose is None:
        warnings.append(
            f"{label} targets pose '{target.dataset_pose}' of dataset "
            f"'{target.dataset}', which could not be read; the move is left out."
        )
        return None
    if source is sources.own:
        return _pose_like(pose, pose.frame)
    # The other dataset's frames are not imported, so the pose goes in the world.
    world = _world_pose(pose, source)
    if world is None:
        warnings.append(
            f"{label} targets pose '{target.dataset_pose}' of dataset "
            f"'{target.dataset}' in a frame that cannot be placed; the move is left out."
        )
        return None
    return _pose_like(pose, frame_reference(None), world)


def _pose_like(
    pose: InlinePose | DatasetPose,
    frame: FrameReference,
    nova_pose: Optional[Pose] = None,
) -> DatasetPose:
    return DatasetPose(
        pose=nova_pose or pose.pose,
        frame=frame,
        tcp=pose.tcp,
        kinematic_configuration=pose.kinematic_configuration,
        dataset_pose="stand-in",
        dataset="stand-in",
    )


def _world_pose(pose: DatasetPose, source: GetDatasetResponse) -> Optional[Pose]:
    """*pose* composed through its frames into the world, or None for a frame of
    the controller or one the dataset does not define."""
    frame = unwrap(pose.frame)
    local = list(WSPose.from_nova_pose(pose.pose).pose)
    if isinstance(frame, WorldFrameReference):
        return pose.pose
    if not isinstance(frame, DatasetFrameReference):
        return None
    by_id = {entry.frame: entry for entry in source.frames}
    frame_world = frame_world_pose(frame.frame, by_id)
    if frame_world is None:
        return None
    return WSPose(pose=compose_pose(frame_world.pose, local)).to_nova_pose()


class _SourceDatasets:
    """The datasets targets refer to, each read once."""

    def __init__(
        self, own: GetDatasetResponse, cell: str, fetch_dataset: FetchDataset
    ) -> None:
        self.own = own
        self._cell = cell
        self._fetch = fetch_dataset
        self._read: dict[tuple[str, str], Optional[GetDatasetResponse]] = {}

    async def get(self, cell: str, dataset: str) -> Optional[GetDatasetResponse]:
        if cell == self._cell and dataset == self.own.dataset:
            return self.own
        key = (cell, dataset)
        if key not in self._read:
            self._read[key] = await self._fetch(cell, dataset)
        return self._read[key]

"""Publish a dataset as the next revision in the Dataset Exchange.

A publish reads the current revision first and re-sends what it does not replace, because
a new revision drops everything the request leaves out. ``replace_poses`` has no default
on purpose: getting it backwards silently deletes poses.
"""

from __future__ import annotations

import asyncio

from dataclasses import dataclass, field
from typing import Optional

import carb
import wandelbots_api_client.v2 as wb_v2
from wandelbots_api_client.v2.exceptions import ApiException
from wandelbots_api_client.v2.models import CommandRoutine, GetDatasetResponse

from wandelbots.omni.core.teaching_datasets.datasets import DatasetService
from wandelbots.omni.core.teaching_datasets.errors import (
    TeachingContractError,
    TeachingNotSupportedError,
)
from wandelbots.omni.core.teaching_datasets.frames import FrameBuilder, PrimFrame
from wandelbots.omni.utils.kinematics import Kinematics
from wandelbots.omni.core.teaching_datasets.pose_export import (
    ExportPlan,
    PoseSource,
    RoutineFactory,
    build_create_request,
)
from wandelbots.omni.core.teaching_datasets.validation import pose_reference_problem
from wandelbots.omni.core.teaching_datasets.routine_models import (
    iter_local_pose_ids,
    retag_routine,
)

__all__ = [
    "PublishResult",
    "carried_routines",
    "publish_dataset",
    "motion_group_models_for",
]


@dataclass
class PublishResult:
    dataset: Optional[GetDatasetResponse] = None
    pose_count: int = 0
    routine_count: int = 0
    warnings: list[str] = field(default_factory=list)


async def current_revision(
    service: DatasetService, dataset: str
) -> Optional[GetDatasetResponse]:
    """The dataset's latest revision, or None on the first publish.

    This 404 is not the one for a missing dataset API; that one comes from
    :meth:`DatasetService.list_latest`.
    """
    try:
        return await service.get(dataset)
    except TeachingNotSupportedError:
        return None


async def publish_dataset(
    api_client: wb_v2.ApiClient,
    *,
    cell: str,
    dataset: str,
    sources: list[PoseSource],
    host: Optional[str] = None,
    name: Optional[str] = None,
    description: Optional[str] = None,
    replace_poses: bool,
    command_routines: Optional[list[CommandRoutine]] = None,
    drop_routines: Optional[set[str]] = None,
    routine_factory: Optional[RoutineFactory] = None,
    replace_routines: bool = False,
    motion_group_models: Optional[dict[str, str]] = None,
    frame_prims: Optional[list[PrimFrame]] = None,
) -> PublishResult:
    """Publish *sources* and *command_routines* as a new revision of *dataset*.

    *frame_prims* are published even when none of *sources* is in them.
    *command_routines* replaces routines with the same identifier. The previous
    revision's other routines are carried over, except those named in *drop_routines*.
    *host* is the instance *api_client* talks to; without it no imported pose keeps
    its identifier.
    *replace_routines* says the caller owns every routine, for a *routine_factory* whose
    routines are not known before the carry-over.
    """
    service = DatasetService(api_client, cell)
    result = PublishResult()

    previous = await current_revision(service, dataset)
    carried = (
        []
        if replace_routines
        else carried_routines(
            previous,
            replaced={routine.command_routine for routine in command_routines or []},
            drop_routines=drop_routines,
        )
    )

    plan = await build_create_request(
        sources,
        dataset=dataset,
        host=host,
        cell=cell,
        # None keeps the previous text; an empty one clears it.
        name=name if name is not None else (previous.name if previous else None),
        description=(
            description
            if description is not None
            else (previous.description if previous else None)
        ),
        frame_builder=FrameBuilder(dataset, previous.frames if previous else None),
        kinematics=Kinematics(api_client, cell),
        motion_group_models=motion_group_models or {},
        command_routines=carried + list(command_routines or []),
        previous=previous,
        routine_factory=routine_factory,
        frame_prims=frame_prims,
    )
    result.warnings = list(plan.warnings)

    if not replace_poses and previous is not None:
        _merge_previous_poses(plan, previous)

    _drop_dangling_routines(plan, result.warnings)

    result.dataset = await service.create(plan.request)
    # The revision is stored already, so a broken reference is reported, not raised.
    problem = pose_reference_problem(result.dataset)
    if problem is not None:
        result.warnings.append(problem)
    result.pose_count = len(result.dataset.poses)
    result.routine_count = len(result.dataset.command_routines)
    return result


def carried_routines(
    previous: Optional[GetDatasetResponse],
    *,
    replaced: set[str],
    drop_routines: Optional[set[str]] = None,
) -> list[CommandRoutine]:
    """The routines of *previous* the new revision carries over, ready to be sent.

    Raises TeachingContractError for a routine this client cannot send back: left
    out silently, it would be gone from the next revision.
    """
    carried = []
    for routine in previous.command_routines if previous else []:
        identifier = routine.command_routine
        if identifier in replaced or identifier in (drop_routines or set()):
            continue
        try:
            carried.append(retag_routine(routine))
        except ValueError as exc:
            raise TeachingContractError(
                f"The routine '{routine.name or identifier}' of the dataset uses a "
                f"setting this version cannot send back ({exc}). Untick it to publish "
                "without it, or update the extension."
            ) from exc
    return carried


def _merge_previous_poses(plan: ExportPlan, previous: GetDatasetResponse) -> None:
    """Add back the poses this publish did not speak about.

    Keyed on the pose identifier: a pose the caller published again wins, everything else
    survives untouched. Frames are merged the same way, because a carried-over pose whose
    frame was dropped would be reinterpreted as sitting in the world.
    """
    request = plan.request
    published = {pose.dataset_pose for pose in request.poses or []}
    request.poses = list(request.poses or []) + [
        pose for pose in previous.poses if pose.dataset_pose not in published
    ]

    known_frames = {frame.frame for frame in request.frames or []}
    request.frames = list(request.frames or []) + [
        frame for frame in previous.frames if frame.frame not in known_frames
    ]


def _drop_dangling_routines(plan: ExportPlan, warnings: list[str]) -> None:
    """Remove routines that reference poses this revision does not contain.

    A carried-over routine points at poses by identifier. An imported pose keeps its
    identifier, but a pose deleted on the stage, or one taught anew in its place, leaves
    the old routine pointing at a pose that is gone. Dropping it with an explicit warning is
    better than letting the server store an unusable routine, and far better than the
    contract check failing the whole publish over data the user did not touch.
    """
    request = plan.request
    known = {pose.dataset_pose for pose in request.poses or []}
    kept = []
    for routine in request.command_routines or []:
        missing = [
            pid for pid in iter_local_pose_ids(routine.commands) if pid not in known
        ]
        if missing:
            warnings.append(
                f"Command routine '{routine.name or routine.command_routine}' targets "
                f"poses that are no longer in this dataset ({', '.join(sorted(set(missing)))}), "
                "so it was not carried into this revision."
            )
            continue
        kept.append(routine)
    request.command_routines = kept


async def motion_group_models_for(
    api_client: wb_v2.ApiClient,
    cell: str,
    motion_group_controllers: dict[str, Optional[str]],
    warnings: list[str],
) -> dict[str, str]:
    """One motion group model per motion group, keyed like *motion_group_controllers*.

    A robot whose description cannot be read gets a warning, because its poses then lose
    their posture.
    """
    if not motion_group_controllers:
        return {}

    api = wb_v2.MotionGroupApi(api_client)
    addressable: dict[str, str] = {}
    for motion_group in sorted(motion_group_controllers):
        controller = motion_group_controllers[motion_group]
        if controller:
            addressable[motion_group] = controller
            continue
        warnings.append(
            f"Motion group '{motion_group}' has no controller on the stage, so its "
            "description cannot be read and its poses are stored without a robot "
            "configuration."
        )

    async def model_of(motion_group: str, controller: str) -> Optional[str]:
        try:
            description = await api.get_motion_group_description(
                cell=cell, controller=controller, motion_group=motion_group
            )
        except ApiException as exc:
            carb.log_warn(
                f"Dataset Exchange: no description for '{motion_group}': {exc}"
            )
            warnings.append(
                f"Could not read the description of motion group '{motion_group}', so "
                "its poses are stored without a robot configuration. Motions targeting "
                "them pin the configuration on the command instead."
            )
            return None
        return description.motion_group_model or None

    fetched = await asyncio.gather(
        *(model_of(group, controller) for group, controller in addressable.items())
    )
    return {group: model for group, model in zip(addressable, fetched) if model}

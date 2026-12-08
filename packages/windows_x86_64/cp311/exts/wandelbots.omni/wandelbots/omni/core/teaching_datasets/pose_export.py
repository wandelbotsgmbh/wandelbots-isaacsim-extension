"""Assemble a dataset creation request from poses collected off the stage.

A pose's identity is its dataset pose identifier, read from its prim name with "_"
written as "-". The import names the prim from the identifier, so a pose that came in
through an import goes out under the same identifier, and routines that target it still
find it after a republish. It also keeps the frame and metadata it arrived with.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, Optional

import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.models import (
    CreateDatasetRequest,
    DatasetFrame,
    DatasetPose,
    GetDatasetResponse,
)

from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    UNKNOWN_TCP_KEY,
    anchored_configuration,
    frame_id_of,
    frame_reference,
)
from wandelbots.omni.core.teaching_datasets.frames import (
    MOTION_GROUP_KEY,
    PRIM_PATH_KEY,
    FrameBuilder,
    FrameResolution,
    PrimFrame,
)
from wandelbots.omni.utils.kinematics import Kinematics
from wandelbots.omni.core.teaching_datasets.slugs import (
    SlugAllocator,
    pose_id_from_prim_name,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.math import relative_pose

__all__ = [
    "FRAME_BESIDE_STAMP",
    "FRAME_BUILT_STAMP",
    "FRAME_PRIM_STAMP",
    "FRAME_STAMP",
    "POSE_ID_STAMP",
    "POSE_NAME_STAMP",
    "PRIM_PATH_KEY",
    "DatasetOrigin",
    "ExportPlan",
    "FrameOnStage",
    "PoseBinding",
    "PoseSource",
    "PostureResolution",
    "RoutineFactory",
    "build_create_request",
    "known_postures",
    "resolve_postures",
    "stage_metadata",
    "unique_pose_names",
]

#: Builds the routines for a dataset once its poses have identifiers.
RoutineFactory = Callable[[dict[str, "PoseBinding"], SlugAllocator], Awaitable[list]]

_NAME_SUFFIX = re.compile(r"_(\d+)$")

#: Custom data an imported pose carries, so the next export publishes it under the same
#: name and frame. The prim name holds the identifier, so it cannot hold the name too.
POSE_NAME_STAMP = "wandelbots:pose_name"
#: The identifier an import from before identifier-based prim names stamped on the pose.
POSE_ID_STAMP = "wandelbots:dataset_pose"
FRAME_STAMP = "wandelbots:frame"
#: Set on the stand-in pose of a target a routine holds itself, which is no dataset
#: pose and is never published.
ROUTINE_TARGET_STAMP = "wandelbots:routine_target"
#: The prim the import placed the pose under, which stands for its frame.
FRAME_PRIM_STAMP = "wandelbots:frame_prim_path"
#: Set on a frame prim the import built itself, to the frame's identifier. Only such a
#: prim stands for a frame definition; a frame placed on an existing prim does not.
FRAME_BUILT_STAMP = "wandelbots:built_frame"
#: Set on the prim an import builds beside a robot for a frame anchored on that robot,
#: to the frame's identifier. It stands in the frame, but the robot defines it.
FRAME_BESIDE_STAMP = "wandelbots:frame_beside_robot"


@dataclass(frozen=True)
class DatasetOrigin:
    """Where a dataset lives. A dataset identifier is only unique within one cell of
    one instance, so all three are needed to tell two datasets apart."""

    host: str
    cell: str
    dataset: str


@dataclass(frozen=True)
class FrameOnStage:
    """A frame the import built, as it stands on the stage now.

    ``pose`` is relative to the parent prim and ``world_pose`` is in the world, both in
    millimetres. ``stage_reference`` is the identifier of the frame that parent stands
    for, a frame the import built or one it anchored on that prim; None when the parent
    stands for no frame.
    """

    pose: WSPose
    world_pose: WSPose
    stage_reference: Optional[str] = None


@dataclass(frozen=True)
class PoseBinding:
    """The dataset pose a stage pose is published as.

    Without ``carries_posture`` a routine targeting it has to pin the posture itself.
    ``target`` replaces the reference to the dataset pose: a routine planned straight
    from the stage has no dataset and targets the pose as an inline world pose.
    """

    pose_id: str
    carries_posture: bool = True
    target: Optional[Any] = None


@dataclass(frozen=True)
class PoseSource:
    """One taught pose, as read off the stage. Both world poses are in millimetres.

    No motion group model: reading it is a network call and the traversal stays offline
    for the export preview. The publish step passes the models in.
    """

    prim_path: str
    name: str
    world_pose: WSPose
    is_ghost: bool = False
    motion_group: Optional[str] = None
    #: The controller the motion group is addressed through. Read from the same prim
    #: configuration as ``motion_group``, because the two are independent strings -
    #: splitting the identifier on "@" happens to work today and is not guaranteed.
    controller: Optional[str] = None
    motion_group_prim_path: Optional[str] = None
    #: The prim the pose sits under, which is the frame it is stored in. None for a pose
    #: stored in the world.
    frame_prim: Optional[PrimFrame] = None
    joint_values: Optional[list[float]] = None
    #: The NOVA name of the TCP the pose is reached with, if the prim says.
    tcp: Optional[str] = None
    #: The text the user wrote on the prim. None, for a prim that never had one,
    #: keeps the previous version's text; "" clears it.
    description: Optional[str] = None
    #: Already on the prim for exactly these joint values, so no request is needed.
    kinematic_configuration: Optional[wb_v2_models.KinematicConfiguration] = None
    #: The dataset frame the pose was imported into, and where that frame is now. A pose
    #: published in it keeps frames such as a KRL base, which programs look up by id.
    dataset_frame: Optional[str] = None
    dataset_frame_world_pose: Optional[WSPose] = None
    #: The built frames from the pose's frame up, by frame identifier.
    dataset_frame_poses: dict[str, FrameOnStage] = field(default_factory=dict)
    #: The identifier the import gave the pose and the dataset it came from. None for a
    #: pose taught on the stage, and the origin also for an import that did not record
    #: its instance and cell.
    imported_pose: Optional[str] = None
    imported_from: Optional[DatasetOrigin] = None


@dataclass
class PostureResolution:
    """Kinematic configurations by prim path, and why a taught pose has none."""

    configurations: dict[str, wb_v2_models.KinematicConfiguration] = field(
        default_factory=dict
    )
    #: Poses with joint values that NOVA computed no posture for. A pose without
    #: joint values is not listed.
    missing: dict[str, str] = field(default_factory=dict)
    #: Poses that need a request to NOVA which has not been made.
    pending: set[str] = field(default_factory=set)
    warnings: list[str] = field(default_factory=list)


@dataclass
class ExportPlan:
    """A ready-to-send creation request, the pose bindings and what could not be kept."""

    request: CreateDatasetRequest
    bindings: dict[str, PoseBinding] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    @property
    def pose_count(self) -> int:
        return len(self.request.poses or [])


def published_description(
    source: PoseSource, previous_pose: Optional[DatasetPose]
) -> Optional[str]:
    """The prim's description; the previous version's when the prim never had one."""
    if source.description is None:
        return previous_pose.description if previous_pose else None
    return source.description or None


def published_tcp(
    source: PoseSource, previous: Optional[DatasetPose], metadata: dict[str, str]
) -> str:
    """The TCP a pose is published with: its own, else the one it was imported with.

    Without either it is published with the flange as a placeholder, and *metadata*
    takes the marker that tells the placeholder from a flange somebody chose.
    """
    tcp = source.tcp or (previous.tcp if previous else None)
    if tcp:
        return tcp
    metadata[UNKNOWN_TCP_KEY] = "true"
    return FLANGE_TCP


def stage_metadata(
    source: PoseSource, previous: Optional[DatasetPose] = None
) -> dict[str, str]:
    """The pose's prim path and robot, on top of the metadata it was imported with.

    The prim path is only a hint for pre-filling the import target. Earlier metadata,
    such as the KRL point a pose was converted from, is kept.
    """
    metadata = dict((previous.metadata if previous else None) or {})
    metadata[PRIM_PATH_KEY] = source.prim_path
    metadata.pop(MOTION_GROUP_KEY, None)
    if source.tcp:
        metadata.pop(UNKNOWN_TCP_KEY, None)
    if source.motion_group:
        metadata[MOTION_GROUP_KEY] = source.motion_group
    return metadata


def unique_pose_names(sources: list[PoseSource]) -> dict[str, str]:
    """Map each source's prim path to a name that is unique within the dataset.

    ``name`` is the identity a pose is found by on import and on merge, so a duplicate
    would make two poses indistinguishable. Collisions get a numeric suffix, which is
    stable for a given ordering and therefore survives republishing.
    """
    taken: set[str] = set()
    names: dict[str, str] = {}
    for source in sources:
        candidate = source.name or "Pose"
        if candidate in taken:
            base = _NAME_SUFFIX.sub("", candidate)
            index = 2
            while f"{base}_{index}" in taken:
                index += 1
            candidate = f"{base}_{index}"
        taken.add(candidate)
        names[source.prim_path] = candidate
    return names


async def build_create_request(
    sources: list[PoseSource],
    *,
    dataset: str,
    host: Optional[str] = None,
    cell: Optional[str] = None,
    name: Optional[str] = None,
    description: Optional[str] = None,
    frame_builder: Optional[FrameBuilder] = None,
    kinematics: Optional[Kinematics] = None,
    motion_group_models: Optional[dict[str, str]] = None,
    command_routines: Optional[list] = None,
    previous: Optional[GetDatasetResponse] = None,
    routine_factory: Optional[RoutineFactory] = None,
    frame_prims: Optional[list[PrimFrame]] = None,
) -> ExportPlan:
    """Build the dataset creation request for *sources*.

    *frame_prims* are published even when no pose uses them, each with the frames it
    hangs from; they need a *frame_builder*.
    Without *kinematics* and *motion_group_models* poses are stored without a posture.
    *previous* is the revision this one replaces: it supplies the identifiers prims are
    bound to, the metadata of poses that keep their identifier and the definitions of the
    frames they keep. A pose imported in a frame that *previous* does not define is
    published without it. An imported pose keeps its identifier only when it came from
    *dataset* in *cell* of *host*.
    *routine_factory* runs after the poses have identifiers and gets the slug allocator,
    so its routines cannot take a pose's identifier.
    """
    names = unique_pose_names(sources)
    postures = await resolve_postures(sources, kinematics, motion_group_models or {})
    configurations = postures.configurations
    warnings = list(postures.warnings)

    poses: list[DatasetPose] = []
    bindings: dict[str, PoseBinding] = {}
    slugs = SlugAllocator()
    # Routines carried over from an earlier revision already own their identifiers, so
    # reserve them before allocating: a pose must never be handed a slug a routine uses.
    for routine in command_routines or []:
        slugs.reserve(routine.command_routine)
    destination = DatasetOrigin(host, cell, dataset) if host and cell else None
    pose_ids = _pose_ids(sources, slugs, previous, destination)
    previous_poses = {
        pose.dataset_pose: pose for pose in (previous.poses if previous else [])
    }
    defined_frames = {frame.frame for frame in (previous.frames if previous else [])}
    if frame_builder is not None:
        frame_builder.reserve(
            [source.frame_prim for source in sources if source.frame_prim is not None]
            + list(frame_prims or [])
        )
    claimed = _frames_claimed_by_robots(previous, frame_builder)

    for source in sources:
        resolution = None
        keeps_frame = source.dataset_frame in defined_frames
        if source.dataset_frame and not keeps_frame:
            warnings.append(
                f"Pose '{source.name}' was imported in frame '{source.dataset_frame}', "
                "which the dataset it is published to does not define. It is "
                "published without that frame."
            )
        elif source.dataset_frame in claimed:
            # The identifier now names a robot's base, so the old definition cannot be
            # kept beside it, nor a frame hanging from it. The pose is stored where it
            # stands instead.
            keeps_frame = False
            warnings.append(_claimed_frame_warning(source, claimed))
        if keeps_frame and source.dataset_frame_world_pose is not None:
            resolution = FrameResolution(
                frame=source.dataset_frame,
                frame_world_pose=source.dataset_frame_world_pose,
            )
        elif frame_builder is not None:
            resolution = frame_builder.resolve(source.frame_prim)

        if resolution is not None and resolution.frame:
            local = relative_pose(
                resolution.frame_world_pose.pose, source.world_pose.pose
            )
            frame = resolution.frame
        else:
            # No frame: the stored pose *is* the world pose.
            local = list(source.world_pose.pose)
            frame = None

        configuration = configurations.get(source.prim_path)
        pose_name = names[source.prim_path]
        pose_id = pose_ids[source.prim_path]
        previous_pose = previous_poses.get(pose_id)
        metadata = stage_metadata(source, previous_pose)
        pose = DatasetPose(
            dataset_pose=pose_id,
            dataset=dataset,
            name=pose_name,
            pose=WSPose(pose=local).to_nova_pose(),
            frame=frame_reference(frame),
            tcp=published_tcp(source, previous_pose, metadata),
            description=published_description(source, previous_pose),
            kinematic_configuration=anchored_configuration(configuration),
            metadata=metadata,
        )
        poses.append(pose)
        bindings[source.prim_path] = PoseBinding(
            pose_id=pose.dataset_pose, carries_posture=configuration is not None
        )

    routines = list(command_routines or [])
    if routine_factory is not None:
        routines += await routine_factory(bindings, slugs)

    if frame_builder is not None:
        for frame_prim in frame_prims or []:
            frame_builder.resolve(frame_prim)
    frames = frame_builder.frames() if frame_builder is not None else []
    frames += _kept_frames(poses, frames, previous, sources)
    request = CreateDatasetRequest(
        dataset=dataset,
        name=name,
        description=description,
        poses=poses,
        frames=frames,
        command_routines=routines,
    )

    return ExportPlan(request=request, bindings=bindings, warnings=warnings)


def _pose_ids(
    sources: list[PoseSource],
    slugs: SlugAllocator,
    previous: Optional[GetDatasetResponse],
    destination: Optional[DatasetOrigin],
) -> dict[str, str]:
    """The identifier of each source, by prim path.

    A prim keeps the identifier the previous revision published it under, and a pose
    imported from *destination* the one it was imported with. A dataset of the same
    identifier on another instance or cell is a different dataset. Any other prim
    named like a pose of the previous revision takes that pose's place, routines
    included. Only the second prim of two in this export that share a name gets a
    numeric suffix, never a prim whose own name already ends in one.
    """
    ids: dict[str, str] = {}
    bound = _bound_ids(previous)
    for source in sources:
        pose_id = bound.get(source.prim_path)
        if pose_id and slugs.try_reserve(pose_id):
            ids[source.prim_path] = pose_id
    previous_ids = {pose.dataset_pose for pose in (previous.poses if previous else [])}
    for source in sources:
        pose_id = source.imported_pose
        if (
            source.prim_path not in ids
            and pose_id in previous_ids
            and destination is not None
            and source.imported_from == destination
            and slugs.try_reserve(pose_id)
        ):
            ids[source.prim_path] = pose_id
    wanted = {
        source.prim_path: source.imported_pose
        or pose_id_from_prim_name(source.prim_path.rsplit("/", 1)[-1])
        for source in sources
        if source.prim_path not in ids
    }
    for prim_path, pose_id in list(wanted.items()):
        if slugs.try_reserve(pose_id):
            ids[prim_path] = pose_id
            del wanted[prim_path]
    for prim_path, pose_id in wanted.items():
        ids[prim_path] = slugs.allocate_slug(pose_id)
    return ids


def _frames_claimed_by_robots(
    previous: Optional[GetDatasetResponse], frame_builder: Optional[FrameBuilder]
) -> dict[str, tuple[str, str]]:
    """The frames of *previous* that hang, directly or through others, from an
    identifier a robot of this export claims although it stood for another prim.

    Each is mapped to the claimed identifier and that robot's prim path.
    """
    if previous is None or frame_builder is None:
        return {}
    taken: dict[str, str] = {}
    for frame in previous.frames:
        robot = frame_builder.claimant(frame.frame)
        prim_path = (frame.metadata or {}).get(PRIM_PATH_KEY)
        if robot is not None and prim_path and prim_path != robot:
            taken[frame.frame] = robot
    by_id = {frame.frame: frame for frame in previous.frames}
    claimed: dict[str, tuple[str, str]] = {}
    for frame in previous.frames:
        current: Optional[str] = frame.frame
        seen: set[str] = set()
        while current and current not in seen:
            if current in taken:
                claimed[frame.frame] = (current, taken[current])
                break
            seen.add(current)
            above = by_id.get(current)
            current = above.reference_frame if above is not None else None
    return claimed


def _claimed_frame_warning(
    source: PoseSource, claimed: dict[str, tuple[str, str]]
) -> str:
    identifier, robot = claimed[str(source.dataset_frame)]
    frame = f"frame '{source.dataset_frame}', which is now"
    if identifier != source.dataset_frame:
        frame = f"frame '{source.dataset_frame}', which hangs from '{identifier}', now"
    return (
        f"Pose '{source.name}' was imported in {frame} the base of the robot at "
        f"{robot}. It is published in the frame of the prim it sits under instead."
    )


def _bound_ids(previous: Optional[GetDatasetResponse]) -> dict[str, str]:
    """The identifier of each prim path in *previous*, as recorded in the pose metadata."""
    bound: dict[str, str] = {}
    for pose in previous.poses if previous else []:
        prim_path = (pose.metadata or {}).get(PRIM_PATH_KEY)
        if prim_path:
            bound.setdefault(prim_path, pose.dataset_pose)
    return bound


def _kept_frames(
    poses: list[DatasetPose],
    built: list[DatasetFrame],
    previous: Optional[GetDatasetResponse],
    sources: list[PoseSource],
) -> list[DatasetFrame]:
    """Frames of *previous* that the poses still use, with every frame they hang from.

    A frame the stage shows somewhere else than *previous* stores it is published where
    it stands, because the poses are relative to the frame as it is now. The chain above
    it is the one the stage shows, which differs from the stored one once the frame was
    hung under another.
    """
    if previous is None:
        return []
    by_id = {frame.frame: frame for frame in previous.frames}
    on_stage: dict[str, FrameOnStage] = {}
    for source in sources:
        for frame_id, reading in source.dataset_frame_poses.items():
            on_stage.setdefault(frame_id, reading)
    known = {frame.frame for frame in built}
    defined = known | set(by_id)
    kept: list[DatasetFrame] = []
    for pose in poses:
        current = frame_id_of(pose.frame)
        while current and current not in known and current in by_id:
            known.add(current)
            frame = _frame_as_on_stage(by_id[current], on_stage.get(current), defined)
            kept.append(frame)
            current = frame.reference_frame
    return kept


def _frame_as_on_stage(
    frame: DatasetFrame, on_stage: Optional[FrameOnStage], defined: set[str]
) -> DatasetFrame:
    """*frame* with the pose it has on the stage, if the stage says where it is.

    It hangs from the frame its parent prim stands for. A parent that stands for no frame
    the dataset defines cannot carry it, so it is published in the world instead, where
    its poses still land where the stage shows them.
    """
    if on_stage is None:
        return frame
    reference = on_stage.stage_reference
    if reference is not None and reference != frame.frame and reference in defined:
        update = {"reference_frame": reference, "pose": on_stage.pose.to_nova_pose()}
    else:
        update = {"reference_frame": None, "pose": on_stage.world_pose.to_nova_pose()}
    return frame.model_copy(update=update)


def known_postures(sources: list[PoseSource]) -> PostureResolution:
    """What is settled without asking NOVA: stored configurations and dead ends.

    Every pose that still needs a request ends up in ``pending``.
    """
    resolution = PostureResolution()
    for source in sources:
        if source.kinematic_configuration is not None:
            resolution.configurations[source.prim_path] = source.kinematic_configuration
        elif source.joint_values:
            resolution.pending.add(source.prim_path)
    return resolution


async def resolve_postures(
    sources: list[PoseSource],
    kinematics: Optional[Kinematics],
    motion_group_models: dict[str, str],
) -> PostureResolution:
    """Resolve every taught posture, one request per motion group model.

    A configuration already stored on the prim is used as it is. Without *kinematics*
    nothing is requested and the result is :func:`known_postures`.
    """
    resolution = known_postures(sources)
    if kinematics is None:
        return resolution

    by_model: dict[str, list[tuple[PoseSource, list[float]]]] = {}
    for source in sources:
        if source.prim_path not in resolution.pending or not source.joint_values:
            continue
        model = motion_group_models.get(source.motion_group or "")
        if not model:
            resolution.missing[source.prim_path] = (
                "The robot model is unknown, so the kinematic configuration cannot be "
                "computed."
            )
            continue
        by_model.setdefault(model, []).append((source, list(source.joint_values)))
    resolution.pending.clear()

    for model, model_sources in by_model.items():
        configurations = await kinematics.configurations_for_joints(
            model, [joints for _, joints in model_sources]
        )
        if configurations is None:
            reason = (
                f"NOVA computes no kinematic configuration for '{model}' (only 6-axis "
                "robots with a spherical or offset wrist)."
            )
            resolution.warnings.append(
                f"{reason} Its poses are stored without one; motions targeting them "
                "pin the configuration on the command instead."
            )
        elif len(configurations) != len(model_sources):
            reason = (
                f"Expected {len(model_sources)} kinematic configurations for '{model}' "
                f"but got {len(configurations)}."
            )
            resolution.warnings.append(f"{reason} Poses are stored without one.")
        else:
            for (source, _), configuration in zip(model_sources, configurations):
                resolution.configurations[source.prim_path] = configuration
            continue
        for source, _ in model_sources:
            resolution.missing[source.prim_path] = reason
    return resolution

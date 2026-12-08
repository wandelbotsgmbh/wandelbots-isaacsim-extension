"""Read the taught poses off the stage.

Everything here is USD work and nothing else: this step runs on every rebuild of the
export preview, so it must not make a network call. Turning the result into a dataset
creation request - resolving frames, asking the server for kinematic configurations,
serializing - is
:func:`wandelbots.omni.core.teaching_datasets.pose_export.build_create_request`.
"""

from __future__ import annotations

import dataclasses
from typing import Optional

import carb
import omni.usd
from pxr import Tf, Usd, UsdGeom

import wandelbots.usd as wb_schema
from wandelbots.omni.core.teaching_datasets.pose_export import (
    FRAME_BESIDE_STAMP,
    FRAME_BUILT_STAMP,
    FRAME_PRIM_STAMP,
    FRAME_STAMP,
    POSE_ID_STAMP,
    POSE_NAME_STAMP,
    ROUTINE_TARGET_STAMP,
    DatasetOrigin,
    FrameOnStage,
    PoseSource,
    PostureResolution,
)
from wandelbots.omni.core.teaching_datasets.frames import (
    PrimFrame,
    frame_id_for_motion_group,
)
from wandelbots.omni.core.teaching_datasets.slugs import pose_id_from_prim_name
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.manipulators.motion_group import (
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    DATASET_CUSTOM_DATA,
    IMPORT_CONTAINER_CUSTOM_DATA,
    frame_anchors_of,
    is_anchor_offset_of,
    is_import_group,
    is_world_group,
    pose_tcp_name,
)
from wandelbots.omni.manipulators.utils import get_link_0_from_motion_group_prim
from wandelbots.omni.usd.schema_utils import SchemaUtils
from wandelbots.omni.utils.pose_prim import (
    MOTION_GROUP_PRIM_PATH_KEY,
    POSE_CUSTOM_DATA_KEY,
    POSE_TYPE,
    authored_pose_description,
)
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

__all__ = [
    "CollectedPoses",
    "collect_pose_sources",
    "import_container_of",
    "imported_pose_id",
    "is_pose_prim",
    "motion_group_controllers",
]


class CollectedPoses:
    """The poses found on a stage, plus anything the user should know about them."""

    def __init__(
        self, sources: list[PoseSource], warnings: Optional[list[str]] = None
    ) -> None:
        self.sources = sources
        self.warnings = warnings or []

    def __len__(self) -> int:
        return len(self.sources)


def is_pose_prim(prim: Usd.Prim) -> bool:
    """Whether *prim* is a taught pose: a ghost object or a ``type=POSE`` xform."""
    try:
        if prim.HasAPI(wb_schema.GhostObjectAPI):
            return True
        custom_data = prim.GetCustomDataByKey(POSE_CUSTOM_DATA_KEY)
        return bool(custom_data and custom_data.get("type") == POSE_TYPE)
    except (Tf.ErrorException, RuntimeError, ValueError) as exc:
        carb.log_warn(f"Dataset Exchange: cannot classify {prim.GetPath()}: {exc}")
        return False


def motion_group_controllers(sources: list[PoseSource]) -> dict[str, Optional[str]]:
    """Each motion group the poses belong to, mapped to its controller.

    The publish step needs both to read a motion group description. They are kept
    as a pair rather than derived from one another: the identifiers are independent
    strings, and a motion group named without the usual ``index@controller`` shape
    would otherwise be looked up against a controller that does not exist.
    """
    return {
        source.motion_group: source.controller
        for source in sources
        if source.motion_group
    }


def collect_pose_sources(
    stage: Optional[Usd.Stage] = None,
    prim_paths: Optional[set[str]] = None,
) -> CollectedPoses:
    """Find every taught pose on *stage*.

    ``prim_paths`` restricts the traversal to those poses, which is what the trajectory
    planner needs: it publishes the poses of one skill, not the whole stage.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open.")

    sources: list[PoseSource] = []
    warnings: list[str] = []
    # One lookup per motion group prim rather than per pose; a cell has few robots and
    # many poses.
    robots: dict[str, _Robot] = {}

    pose_prims: list[Usd.Prim] = []
    for prim in stage.Traverse():
        if not is_pose_prim(prim):
            continue
        # A routine publishes the target it stands in for, not the prim.
        if prim.GetCustomDataByKey(ROUTINE_TARGET_STAMP):
            continue
        if prim_paths is not None and prim.GetPath().pathString not in prim_paths:
            continue
        if not UsdGeom.Xformable(prim):
            warnings.append(f"Skipping {prim.GetPath()}: it has no transform.")
            continue
        pose_prims.append(prim)

    warnings += _poses_inside_robots(pose_prims)
    frame_prims = _frame_prims(pose_prims, warnings)
    for prim in pose_prims:
        source = _pose_source(prim, robots, warnings, frame_prims)
        if source is not None:
            sources.append(source)

    return CollectedPoses(sources, warnings)


def _poses_inside_robots(pose_prims: list[Usd.Prim]) -> list[str]:
    """One warning per robot that holds poses inside its own prim.

    They are published all the same, but an import never creates anything inside a
    robot, so they come back beside it.
    """
    inside: dict[str, int] = {}
    for prim in pose_prims:
        motion_group = SchemaUtils.find_parent_motion_group(prim)
        if motion_group is not None:
            path = motion_group.GetPath().pathString
            inside[path] = inside.get(path, 0) + 1
    return [
        f"{count} {'poses sit' if count > 1 else 'pose sits'} inside the robot {path}. "
        "Keep poses beside a robot, in a prim on the same level as the robot prim: an "
        "import never creates anything inside a robot and brings them back beside it."
        for path, count in sorted(inside.items())
    ]


def _frame_prims(
    pose_prims: list[Usd.Prim], warnings: list[str]
) -> dict[str, PrimFrame]:
    """Every prim that holds one of *pose_prims*, and every prim above it, as a
    frame, by prim path."""
    holders = {path for path in (_frame_prim_path(prim) for prim in pose_prims) if path}
    stage = pose_prims[0].GetStage() if pose_prims else None
    paths = set(holders)
    for path in holders:
        paths |= _frames_above(stage.GetPrimAtPath(path)) if stage else set()
    frames: dict[str, PrimFrame] = {}
    for path in sorted(paths):
        prim = stage.GetPrimAtPath(path) if stage else None
        if not prim:
            continue
        base, frame_id = _robot_base(prim)
        try:
            world = PrimUtils.get_prim_pose(
                prim_path=base, coordinate_system="world", stage=stage
            )
        except (Tf.ErrorException, RuntimeError, ValueError) as exc:
            warnings.append(
                f"Poses under {path} are stored in the world: its pose could not be "
                f"read ({exc})."
            )
            continue
        parent_path = _nearest_frame_above(prim, paths)
        frames[path] = PrimFrame(
            prim_path=path,
            name=str(prim.GetName()),
            world_pose=WSPose(pose=list(world.pose)),
            parent_frame_path=parent_path,
            frame_id=frame_id,
            # Sorted, so a parent is built before its children.
            parent_frame=frames.get(parent_path or ""),
        )
    return frames


def _frames_above(prim: Usd.Prim) -> set[str]:
    """The prims between *prim* and the top of the stage that become frames too.

    A prim at the top, such as ``/World``, stands for the world itself, and an
    import's own group carries no transform, so neither is one.
    """
    found: set[str] = set()
    current = prim.GetParent()
    while current and current.IsValid() and not current.IsPseudoRoot():
        if current.GetParent().IsPseudoRoot() or is_world_group(current):
            break
        if not is_import_group(current):
            found.add(str(current.GetPath().pathString))
        current = current.GetParent()
    return found


def _robot_base(prim: Usd.Prim) -> tuple[str, Optional[str]]:
    """Where the frame of *prim* stands, and the identifier it must have.

    A motion group's frame is its base, ``link_0``, under the identifier the import
    matches robots by. Any other prim's frame is the prim itself.
    """
    path = prim.GetPath().pathString
    if not prim.HasAPI(wb_schema.MotionGroupAPI):
        return path, None
    config = get_motion_group_configuration_from_prim(prim)
    motion_group = config.motion_stream_configuration.motion_group if config else None
    link_0 = get_link_0_from_motion_group_prim(prim)
    base = link_0.GetPath().pathString if link_0 else path
    try:
        return base, frame_id_for_motion_group(motion_group or "")
    except ValueError:
        return base, None


def _frame_prim_path(prim: Usd.Prim) -> Optional[str]:
    """The prim whose frame the pose *prim* is stored in, None for the world.

    That is its parent. A group an import owns carries no transform, so the prim it sits
    on stands in for it. A pose an import placed in the world stays there.
    """
    parent = prim.GetParent()
    while parent and parent.IsValid() and is_import_group(parent):
        parent = parent.GetParent()
    if not parent or not parent.IsValid() or parent.IsPseudoRoot():
        return None
    if is_world_group(parent):
        return None
    return str(parent.GetPath().pathString)


def _nearest_frame_above(prim: Usd.Prim, frame_paths: set[str]) -> Optional[str]:
    current = prim.GetParent()
    while current and current.IsValid() and not current.IsPseudoRoot():
        path = str(current.GetPath().pathString)
        if path in frame_paths:
            return path
        current = current.GetParent()
    return None


class _Robot:
    """A motion group on the stage, resolved once."""

    def __init__(self, prim: Usd.Prim) -> None:
        self.prim_path = prim.GetPath().pathString
        config = get_motion_group_configuration_from_prim(prim)
        self.motion_group = (
            config.motion_stream_configuration.motion_group if config else None
        )
        self.controller = (
            config.motion_stream_configuration.controller if config else None
        )


def _pose_source(
    prim: Usd.Prim,
    robots: dict[str, _Robot],
    warnings: list[str],
    frame_prims: dict[str, PrimFrame],
) -> Optional[PoseSource]:
    prim_path = prim.GetPath().pathString
    is_ghost = bool(prim.HasAPI(wb_schema.GhostObjectAPI))

    try:
        world_pose = PrimUtils.get_prim_pose(
            prim_path=prim_path, coordinate_system="world", stage=prim.GetStage()
        )
    except (Tf.ErrorException, RuntimeError, ValueError) as exc:
        warnings.append(f"Skipping {prim_path}: could not read its pose ({exc}).")
        return None

    robot = _robot_for(prim, is_ghost, robots)
    # A plain pose carries the same attributes as a ghost, so both publish the same
    # data.
    preferred = GhostObjectUtils.read_preferred_configuration(prim)
    joint_values = preferred.joint_values

    dataset_frame, frame_world_pose = _dataset_frame(prim)
    container = import_container_of(prim)
    return PoseSource(
        prim_path=prim_path,
        name=str(prim.GetCustomDataByKey(POSE_NAME_STAMP) or prim.GetName()),
        world_pose=WSPose(pose=list(world_pose.pose)),
        is_ghost=is_ghost,
        motion_group=robot.motion_group if robot else None,
        controller=robot.controller if robot else None,
        motion_group_prim_path=robot.prim_path if robot else None,
        frame_prim=frame_prims.get(_frame_prim_path(prim) or ""),
        joint_values=list(joint_values) if joint_values else None,
        tcp=pose_tcp_name(prim),
        description=authored_pose_description(prim),
        kinematic_configuration=preferred.kinematic_configuration,
        dataset_frame=dataset_frame,
        dataset_frame_world_pose=frame_world_pose,
        dataset_frame_poses=(
            _built_frames(prim.GetParent(), _anchored_frames(container))
            if dataset_frame
            else {}
        ),
        imported_pose=imported_pose_id(prim),
        imported_from=_import_origin(container),
    )


def _import_origin(container: Optional[Usd.Prim]) -> Optional[DatasetOrigin]:
    """The dataset the import in *container* came from, None unless it recorded the
    instance and cell as well as the dataset."""
    data = (
        (container.GetCustomDataByKey(DATASET_CUSTOM_DATA) or {}) if container else {}
    )
    host, cell, dataset = (data.get(key) for key in ("host", "cell", "dataset"))
    if not host or not cell or not dataset:
        return None
    return DatasetOrigin(host=str(host), cell=str(cell), dataset=str(dataset))


def imported_pose_id(prim: Usd.Prim) -> Optional[str]:
    """The identifier an import gave *prim*, None for a pose taught on the stage.

    A current import names the prim after the identifier and stamps the pose name; an
    older one stamped the identifier itself. An import older still is told by neither.
    """
    stamped = prim.GetCustomDataByKey(POSE_ID_STAMP)
    if stamped:
        return str(stamped)
    if prim.GetCustomDataByKey(POSE_NAME_STAMP) is not None:
        return pose_id_from_prim_name(prim.GetName())
    return None


def imported_pose_prims(stage: Usd.Stage, container_path: str) -> dict[str, str]:
    """The prim each dataset pose became in the import at *container_path*, by pose.

    The whole stage is searched: a pose in a robot's frame sits beside the robot,
    outside the container.
    """
    found: dict[str, str] = {}
    for prim in stage.Traverse():
        pose_id = imported_pose_id(prim)
        if not pose_id:
            continue
        container = import_container_of(prim)
        if container is not None and container.GetPath().pathString == container_path:
            found[pose_id] = prim.GetPath().pathString
    return found


def import_container_of(prim: Usd.Prim) -> Optional[Usd.Prim]:
    """The container of the import *prim* came from, or None for a taught pose.

    A pose in a robot's frame lives beside the robot, so the import stamps its container
    on it; a pose of an older import is still found below its container.
    """
    stamped = prim.GetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA)
    if stamped:
        container = prim.GetStage().GetPrimAtPath(str(stamped))
        return container if container and container.IsValid() else None
    current = prim.GetParent()
    while current and current.IsValid() and not current.IsPseudoRoot():
        if current.GetCustomDataByKey(DATASET_CUSTOM_DATA):
            return current
        current = current.GetParent()
    return None


def _dataset_frame(prim: Usd.Prim) -> tuple[Optional[str], Optional[WSPose]]:
    """The dataset frame an imported pose still sits in, and where that frame is now.

    The import places a pose under the prim that stands for its frame and records which
    one. Only while the pose is still under it does its pose relative to that prim mean a
    pose in the frame. Moved elsewhere, it is published in its robot's frame like a taught
    pose.
    """
    frame = prim.GetCustomDataByKey(FRAME_STAMP)
    parent = prim.GetParent()
    if not frame or not parent or not parent.IsValid():
        return None, None
    if parent.GetPath().pathString != prim.GetCustomDataByKey(FRAME_PRIM_STAMP):
        return None, None
    try:
        world = PrimUtils.get_prim_pose(
            prim_path=parent.GetPath().pathString,
            coordinate_system="world",
            stage=parent.GetStage(),
        )
    except (Tf.ErrorException, RuntimeError, ValueError):
        return None, None
    return str(frame), WSPose(pose=list(world.pose))


def _anchored_frames(container: Optional[Usd.Prim]) -> dict[str, str]:
    """The frame each prim stands for that the import anchored a frame on, by prim path."""
    if container is None:
        return {}
    anchors = frame_anchors_of(container.GetPath().pathString, container.GetStage())
    return {prim_path: frame_id for frame_id, prim_path in (anchors or {}).items()}


def _built_frames(
    frame_prim: Usd.Prim, anchored: dict[str, str]
) -> dict[str, FrameOnStage]:
    """Where the frames the import built stand, from *frame_prim* up through its parents.

    A frame placed on an existing prim, such as a robot, has no stamp: it is not a
    definition of its own, so the dataset keeps what it stores. Its prim, found in
    *anchored*, still tells which frame a built frame below it stands in.
    """
    frames: dict[str, FrameOnStage] = {}
    prim = frame_prim
    while prim and prim.IsValid():
        frame_id = prim.GetCustomDataByKey(FRAME_BUILT_STAMP)
        parent = prim.GetParent()
        if not frame_id or not parent or not parent.IsValid():
            break
        try:
            local = PrimUtils.get_prim_pose(
                prim_path=prim.GetPath().pathString,
                coordinate_system="local",
                stage=prim.GetStage(),
            )
            world = PrimUtils.get_prim_pose(
                prim_path=prim.GetPath().pathString,
                coordinate_system="world",
                stage=prim.GetStage(),
            )
        except (Tf.ErrorException, RuntimeError, ValueError):
            break
        reference = _frame_standing_for(parent, anchored)
        frames[str(frame_id)] = FrameOnStage(
            pose=WSPose(pose=list(local.pose)),
            world_pose=WSPose(pose=list(world.pose)),
            stage_reference=str(reference) if reference else None,
        )
        prim = parent
    return frames


def _frame_standing_for(prim: Usd.Prim, anchored: dict[str, str]) -> Optional[str]:
    """The dataset frame *prim* stands in: a frame the import built, the prim it built
    beside a robot for that robot's frame, the prim a frame was anchored on, or the
    child that carries that frame's offset from it."""
    built = prim.GetCustomDataByKey(FRAME_BUILT_STAMP) or prim.GetCustomDataByKey(
        FRAME_BESIDE_STAMP
    )
    if built:
        return str(built)
    if is_import_group(prim):
        prim = prim.GetParent()
    anchored_here = anchored.get(prim.GetPath().pathString)
    if anchored_here:
        return anchored_here
    parent = prim.GetParent()
    frame_id = anchored.get(parent.GetPath().pathString) if parent else None
    if frame_id and is_anchor_offset_of(prim, frame_id):
        return frame_id
    return None


def _robot_for(
    prim: Usd.Prim, is_ghost: bool, robots: dict[str, _Robot]
) -> Optional[_Robot]:
    """Find the motion group a pose belongs to, or ``None`` for a world pose."""
    motion_group_prim = _motion_group_prim(prim, is_ghost)
    if motion_group_prim is None:
        return None
    path = motion_group_prim.GetPath().pathString
    if path not in robots:
        robots[path] = _Robot(motion_group_prim)
    return robots[path]


def _motion_group_prim(prim: Usd.Prim, is_ghost: bool) -> Optional[Usd.Prim]:
    """Resolve the motion group of a taught pose. An ancestor walk alone is not enough:

    * ``GhostObjectUtils.add_ghost_object`` places a ghost under
      ``<motion_group_parent>/poses/`` - a *sibling* of the robot, not a descendant - so a
      ghost is linked through the TCP it was taught on.
    * An imported pose lives in the dataset's container, which is not under the robot
      either, so it carries the motion group it belongs to in its custom data.
    """
    if is_ghost:
        linked = GhostObjectUtils.get_linked_motion_group_to_ghost_object_prim(prim)
        if linked is not None:
            return linked

    stamped = prim.GetCustomDataByKey(MOTION_GROUP_PRIM_PATH_KEY)
    if stamped:
        candidate = prim.GetStage().GetPrimAtPath(str(stamped))
        if (
            candidate
            and candidate.IsValid()
            and candidate.HasAPI(wb_schema.MotionGroupAPI)
        ):
            return candidate

    return SchemaUtils.find_parent_motion_group(prim)


def store_postures(
    sources: list[PoseSource], resolution: PostureResolution
) -> list[PoseSource]:
    """Write each resolved kinematic configuration onto its prim.

    Returns *sources* with the configurations filled in, so a publish right after does
    not ask NOVA again.
    """
    stage = omni.usd.get_context().get_stage()
    updated: list[PoseSource] = []
    for source in sources:
        configuration = resolution.configurations.get(source.prim_path)
        if configuration is None or not source.joint_values:
            updated.append(source)
            continue
        if source.kinematic_configuration is None and stage is not None:
            GhostObjectUtils.set_preferred_joint_values(
                stage.GetPrimAtPath(source.prim_path),
                source.joint_values,
                configuration,
            )
        updated.append(
            dataclasses.replace(source, kinematic_configuration=configuration)
        )
    return updated

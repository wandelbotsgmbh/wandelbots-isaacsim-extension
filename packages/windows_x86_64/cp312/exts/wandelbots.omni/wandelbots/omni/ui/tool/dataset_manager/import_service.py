"""Recreate a NOVA teaching dataset on the current stage.

A frame is placed on the prim its ``isaacsim/prim_path`` metadata names, or on a robot whose
frame identifier matches, and the frames that hang from it follow it. Never under the
robot's ``link_0``: children on an articulation link can trigger a physics reparse. Each
pose is stamped with its identifier, name, frame and motion group, so the next export
publishes it under the same identity.
"""

from __future__ import annotations

import dataclasses
import hashlib
import re
from dataclasses import dataclass, field
from typing import Optional

import carb
import omni.kit.undo
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Tf, Usd, UsdGeom, Vt

from wandelbots_api_client.v2.models import DatasetPose, GetDatasetResponse

from wandelbots.omni.core.teaching_datasets import (
    Kinematics,
    frame_id_for_motion_group,
    motion_group_models_for,
)
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    configuration_of,
    frame_id_of,
    tcp_is_known,
)
from wandelbots.omni.core.teaching_datasets.frames import (
    MOTION_GROUP_KEY,
    PRIM_PATH_KEY,
)
from wandelbots.omni.core.teaching_datasets.pose_merge import routine_fingerprint
from wandelbots.omni.core.teaching_datasets.pose_export import (
    FRAME_BESIDE_STAMP,
    FRAME_BUILT_STAMP,
    FRAME_PRIM_STAMP,
    FRAME_STAMP,
    POSE_ID_STAMP,
    POSE_NAME_STAMP,
    ROUTINE_TARGET_STAMP,
)
from wandelbots.omni.core.teaching_datasets.routine_import import routine_target_of
from wandelbots.omni.core.teaching_datasets.slugs import (
    pose_id_from_prim_name,
    prim_name_from_pose_id,
)
from wandelbots.omni.core.teaching_datasets.routine_models import (
    iter_local_pose_ids,
    unwrap,
)
from wandelbots.omni.datatypes import TCPSource, WSPose
from wandelbots.omni.manipulators import get_scene_motion_group_prim_paths
from wandelbots.omni.manipulators.motion_group import (
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.manipulators.utils import (
    get_flange_from_motion_group_prim,
    get_link_0_from_motion_group_prim,
)
from wandelbots.omni.usd.schema_utils import SchemaUtils
from wandelbots.omni.utils.math import (
    compose_pose,
    relative_pose,
    rotvec_angle_between,
)
from wandelbots.omni.utils.pose_prim import (
    MOTION_GROUP_PRIM_PATH_KEY,
    POSE_CUSTOM_DATA_KEY,
    POSE_TYPE,
    embed_gizmo,
    get_pose_tcp_name,
    is_ghost_object,
    set_pose_tcp_name,
    set_pose_description,
)
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

__all__ = [
    "DATASET_CUSTOM_DATA",
    "IMPORT_CONTAINER_CUSTOM_DATA",
    "IMPORT_STAMPS",
    "ImportResult",
    "PlacedFrame",
    "can_hold_frame",
    "imported_revision",
    "create_pose_on_stage",
    "dataset_pose_of_import_path",
    "drop_legacy_frame_prefix",
    "find_existing_import",
    "frame_anchors_of",
    "frame_prim_paths",
    "frame_of_pose",
    "frames_for_dataset",
    "import_dataset",
    "is_anchor_offset_of",
    "is_import_group",
    "is_world_group",
    "joints_for_dataset_poses",
    "matching_tcp",
    "moved_path",
    "named_tcp_offset",
    "pose_tcp_name",
    "planned_frame_paths",
    "read_import_stamps",
    "record_frame_anchors",
    "rename_container_for_revision",
    "set_pose_if_moved",
    "tcp_offset_of",
    "tcp_offsets_for_dataset_poses",
    "write_import_stamps",
]

# Stamped on the container so a later import of the same project can be merged.
DATASET_CUSTOM_DATA = "wandelbots_pose_dataset"
# Set on every imported pose: the container of the import it came from.
IMPORT_CONTAINER_CUSTOM_DATA = "wandelbots:import_container"
#: What ties an imported pose to its import: the merge finds it by these, and the next
#: export keeps its identifier, name and frame.
IMPORT_STAMPS = (
    IMPORT_CONTAINER_CUSTOM_DATA,
    POSE_NAME_STAMP,
    POSE_ID_STAMP,
    FRAME_STAMP,
    FRAME_PRIM_STAMP,
)

# The paths an import records in custom data; a rename repoints them.
_RECORDED_PATH_KEYS = (IMPORT_CONTAINER_CUSTOM_DATA, FRAME_PRIM_STAMP)
# Inside DATASET_CUSTOM_DATA: the prim each frame was anchored on, so a later merge
# places the frames where the import did.
_FRAME_ANCHORS_KEY = "frame_anchors"

# Older imports named their frames with this prefix; a merge renames them.
_LEGACY_FRAME_PREFIX = "_frame__"
# A frame shares its parent with the poses in it, so a frame named like one of
# them gets this suffix.
_FRAME_SUFFIX = "_frame"
# The poses of one import on a prim of the scene, named after its container's path.
_IMPORT_GROUP_PREFIX = "_import__"
_WORLD_GROUP = "world"


@dataclass
class ImportResult:
    container_path: str = ""
    created_count: int = 0
    warnings: list[str] = field(default_factory=list)


_IDENTITY = [0.0] * 6
# Millimetres and radians alike: anything below this is an unmounted robot.
_MOUNTING_TOLERANCE = 1e-6
# Above the rounding of the USD pose helpers, so a frame that sits on its prim is not
# given a wrapper of its own.
_OFFSET_TOLERANCE = 1e-3
# Two TCPs closer than this are the same one: a tool's own offset and the one a routine
# wrote down differ by rounding only.
_TCP_POSITION_TOLERANCE_MM = 0.01
_TCP_ORIENTATION_TOLERANCE_RAD = 1e-3
# A prim whose world transform is this close to its position and rotation alone is not
# scaled or sheared: the difference is rounding.
_RIGID_TOLERANCE = 1e-9


@dataclass
class PlacedFrame:
    """A reference frame, and where it actually is on this stage.

    ``prim_path`` is set for a frame that is a prim of this stage, such as a robot; such
    a frame is not recreated. A frame that hangs from a robot carries that robot's motion
    group, and ``base_pose`` is the frame relative to the robot's base, which is what
    inverse kinematics needs.

    ``mounting`` is set for a robot that NOVA knows as mounted, such as one hanging upside
    down; inverse kinematics is told it. A frame converted from another system sits in the
    frame the mounting sits in, so it is ``link_0`` turned back by the mounting. A frame
    this extension exported is ``link_0`` itself, and ``base_pose`` then carries the
    mounting, which turns a target in ``link_0`` into one in the mounting's frame.

    ``offset_from_prim`` is the frame relative to ``prim_path``, which is not where the
    robot prim stands when ``link_0`` is offset from it or the mounting turns the frame.

    ``beside_path`` is set for a frame on a robot: it is the robot's parent. Nothing an
    import creates goes inside a motion group, so the frame is built there, beside the
    robot, instead of on its prim.

    ``robots`` holds the frame once per robot on this stage whose poses it holds, by
    motion group, for a frame that is not a robot's own. See :func:`frame_of_pose`.
    """

    frame: str
    world_pose: WSPose
    motion_group: Optional[str] = None
    motion_group_prim_path: Optional[str] = None
    on_stage: bool = True
    prim_path: Optional[str] = None
    base_pose: list[float] = field(default_factory=lambda: list(_IDENTITY))
    mounting: Optional[list[float]] = None
    offset_from_prim: list[float] = field(default_factory=lambda: list(_IDENTITY))
    beside_path: Optional[str] = None
    robots: dict[str, "PlacedFrame"] = field(default_factory=dict)


async def import_dataset(
    dataset: GetDatasetResponse,
    *,
    cell: str,
    host: str = "",
    kinematics: Optional[Kinematics] = None,
    root_path: str = "/World",
    stage: Optional[Usd.Stage] = None,
    anchors: Optional[dict[str, str]] = None,
) -> ImportResult:
    """Recreate *dataset* under *root_path*.

    ``kinematics`` is what turns a stored posture back into joint values; without it every
    pose becomes a plain xform. The dataset's own frames are used for any frame that no
    robot on this stage accounts for.

    ``anchors`` maps a frame to the prim it sits on; a frame left out is rebuilt under
    *root_path*, so an empty map puts the whole dataset there. Without it a frame sits
    on the prim its ``isaacsim/prim_path`` metadata names, or on a matching robot.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No USD stage is open.")

    result = ImportResult()
    frames = _resolve_frames(stage, dataset, result.warnings, anchors)
    # Asked before the first stage write: a failed or cancelled request then leaves
    # no half-built import behind for a later merge to match.
    joints = await joints_for_dataset_poses(
        stage, dataset, frames, kinematics, result.warnings
    )
    with omni.kit.undo.group():
        result.container_path = _create_container(
            stage, root_path, dataset, cell=cell, host=host, anchors=anchors
        )
        # The prims found on their own count as chosen: a publish reads from them
        # which frame a built frame hangs from, and a merge places the frames there.
        record_frame_anchors(
            result.container_path,
            {
                frame_id: frame.prim_path
                for frame_id, frame in frames.items()
                if frame.on_stage and frame.prim_path
            },
            stage,
        )
        # The frame chain is laid down first so every pose can be parented into it.
        frame_paths = build_frame_hierarchy(
            stage, result.container_path, dataset, frames
        )
        for pose in dataset.poses:
            create_pose_on_stage(
                stage,
                result.container_path,
                pose,
                frame_of_pose(pose, frames),
                joints.get(pose.dataset_pose),
                frame_paths,
            )
            result.created_count += 1
    return result


def create_pose_on_stage(
    stage: Usd.Stage,
    container_path: str,
    pose: DatasetPose,
    frame: Optional["PlacedFrame"],
    joint_values: Optional[list[float]],
    frame_paths: Optional[dict[str, str]] = None,
) -> str:
    """Create one dataset pose under its frame group. Returns its prim path.

    Shared with the merge, so an added pose is built exactly like an imported one.
    Every pose is a plain pose, never a ghost: *joint_values* solved for its posture
    are kept as its preferred joints.
    """
    group_path = _frame_group(stage, container_path, pose, frame, frame_paths)
    prim_path = _create_pose_prim(
        stage, group_path, prim_name_from_pose_id(pose.dataset_pose)
    )
    prim = stage.GetPrimAtPath(prim_path)
    PrimUtils.set_prim_pose(prim_path, WSPose(pose=_local_pose(pose)), stage)
    if joint_values:
        GhostObjectUtils.set_preferred_joint_values(
            prim,
            [float(value) for value in joint_values],
            configuration_of(pose.kinematic_configuration),
        )
    else:
        # Without joint values the configuration is still the dataset's data,
        # and the next publish has to send it back.
        GhostObjectUtils.set_preferred_kinematic_configuration(
            prim, configuration_of(pose.kinematic_configuration)
        )

    _stamp_pose(prim, pose, frame, container_path)
    if routine_target_of(pose) is not None:
        prim.SetCustomDataByKey(ROUTINE_TARGET_STAMP, True)
    # The next publish and merge read the TCP back from here. A TCP the dataset does
    # not state is left unnamed, so a publish does not make it a choice.
    set_pose_tcp_name(prim, pose.tcp if tcp_is_known(pose) else None)
    set_pose_description(prim, pose.description)
    if frame_id_of(pose.frame):
        prim.SetCustomDataByKey(FRAME_PRIM_STAMP, group_path)
    return prim_path


# -- frames ------------------------------------------------------------------


def frames_for_dataset(
    stage: Usd.Stage,
    dataset: GetDatasetResponse,
    warnings: list[str],
    anchors: Optional[dict[str, str]] = None,
) -> dict[str, "PlacedFrame"]:
    """Public alias: the merge needs the same frame resolution the import performs."""
    return _resolve_frames(stage, dataset, warnings, anchors)


def frame_anchors_of(
    container_path: str, stage: Optional[Usd.Stage] = None
) -> Optional[dict[str, str]]:
    """The frame anchors an earlier import was made with, or None if it recorded none."""
    stage = stage or omni.usd.get_context().get_stage()
    container = stage.GetPrimAtPath(container_path) if stage else None
    if not container or not container.IsValid():
        return None
    anchors = (container.GetCustomDataByKey(DATASET_CUSTOM_DATA) or {}).get(
        _FRAME_ANCHORS_KEY
    )
    return dict(anchors) if anchors is not None else None


def record_frame_anchors(
    container_path: str, anchors: dict[str, str], stage: Optional[Usd.Stage] = None
) -> None:
    """Remember the prims the frames of an import sit on, for the next merge."""
    stage = stage or omni.usd.get_context().get_stage()
    container = stage.GetPrimAtPath(container_path) if stage else None
    if not container or not container.IsValid():
        return
    data = dict(container.GetCustomDataByKey(DATASET_CUSTOM_DATA) or {})
    data[_FRAME_ANCHORS_KEY] = {
        frame_id: prim_path for frame_id, prim_path in anchors.items() if prim_path
    }
    container.SetCustomDataByKey(DATASET_CUSTOM_DATA, data)


def _resolve_frames(
    stage: Usd.Stage,
    dataset: GetDatasetResponse,
    warnings: list[str],
    anchors: Optional[dict[str, str]] = None,
) -> dict[str, PlacedFrame]:
    """Match every frame the dataset references to something on the stage.

    A frame is placed, in this order of preference:

    * on the prim *anchors* names for it, or, without *anchors*, on the prim its
      ``isaacsim/prim_path`` metadata names or a robot whose derived frame identifier
      matches;
    * below such a frame, through its chain of reference frames;
    * where the dataset stores it, as a last resort that no robot moves.
    """
    by_id = {frame.frame: frame for frame in dataset.frames}
    pose_frames = {frame_id_of(pose.frame) for pose in dataset.poses}
    used = _with_reference_frames(
        {frame_id for frame_id in pose_frames if frame_id}, by_id
    )
    # Every frame of the dataset is built, so every one is placed, used or not.
    needed = _with_reference_frames(used | set(by_id), by_id)
    if not needed:
        return {}

    robots = _scene_robots(stage)
    if anchors is None:
        frames = _matched_frames(stage, needed, by_id, robots)
    else:
        frames = _anchored_frames(stage, needed, anchors, robots, warnings)
    mountings = _routine_mountings(dataset)
    _apply_mountings(frames, mountings)

    for frame_id in sorted(needed - set(frames)):
        below = _frame_below_anchor(frame_id, by_id, frames)
        if below is not None:
            frames[frame_id] = below

    missing = needed - set(frames)
    if missing:
        _frames_from_dataset(dataset, missing, frames)
        missing = needed - set(frames)
    _link_robots(frames, dataset, robots, mountings)

    for frame_id in sorted(missing & used):
        warnings.append(
            f"No robot on this stage matches the frame '{frame_id}' and the dataset "
            "does not define it, so its poses are placed in the world instead."
        )
    return frames


def _apply_mountings(
    frames: dict[str, PlacedFrame], mountings: dict[str, list[float]]
) -> None:
    """Tell each frame of a mounted robot its mounting, in place."""
    for frame_id, frame in list(frames.items()):
        mounting = mountings.get(frame.motion_group or "")
        if mounting is None:
            continue
        frames[frame_id] = (
            _mounted(frame, mounting)
            if _is_converted(frame)
            else _with_mounting(frame, mounting)
        )


def _matched_frames(
    stage: Usd.Stage, needed: set[str], by_id: dict, robots: dict[str, PlacedFrame]
) -> dict[str, PlacedFrame]:
    """The frames that their metadata or a robot's frame identifier places on a prim."""
    frames: dict[str, PlacedFrame] = {}
    for frame_id in needed:
        frame = by_id.get(frame_id)
        prim_path = (frame.metadata or {}).get(PRIM_PATH_KEY) if frame else None
        anchored = _frame_on_prim(stage, frame_id, prim_path, robots)
        if anchored is not None:
            frames[frame_id] = anchored
    for robot in robots.values():
        if robot.frame in needed and robot.frame not in frames:
            frames[robot.frame] = robot
    return frames


def _anchored_frames(
    stage: Usd.Stage,
    needed: set[str],
    anchors: dict[str, str],
    robots: dict[str, PlacedFrame],
    warnings: list[str],
) -> dict[str, PlacedFrame]:
    """The frames placed on the prims *anchors* names. A frame left out has none."""
    frames: dict[str, PlacedFrame] = {}
    for frame_id in sorted(needed):
        prim_path = anchors.get(frame_id)
        if not prim_path:
            continue
        prim = stage.GetPrimAtPath(prim_path)
        if prim and prim.IsValid() and not can_hold_frame(prim):
            warnings.append(
                f"Frame '{frame_id}' is anchored on '{prim_path}', which is inside a "
                "robot. Nothing is imported into a robot, so the frame follows the "
                "frame it hangs from instead."
            )
            continue
        anchored = _frame_on_prim(stage, frame_id, prim_path, robots)
        if anchored is None:
            warnings.append(
                f"Frame '{frame_id}' is anchored on '{prim_path}', which is not on "
                "this stage, so it is placed as if it had no anchor."
            )
            continue
        frames[frame_id] = anchored
    return frames


def _with_reference_frames(frame_ids: set[str], by_id: dict) -> set[str]:
    """*frame_ids* plus every frame they hang from, so a whole chain gets placed."""
    needed: set[str] = set()
    for frame_id in frame_ids:
        current: Optional[str] = frame_id
        while current and current not in needed:
            needed.add(current)
            frame = by_id.get(current)
            current = frame.reference_frame if frame is not None else None
    return needed


def _scene_robots(stage: Usd.Stage) -> dict[str, PlacedFrame]:
    """The frame of every robot on this stage, keyed by its prim path."""
    robots: dict[str, PlacedFrame] = {}
    for prim_path in get_scene_motion_group_prim_paths():
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            continue
        config = get_motion_group_configuration_from_prim(prim)
        motion_group = (
            config.motion_stream_configuration.motion_group if config else None
        )
        if not motion_group:
            continue
        try:
            frame_id = frame_id_for_motion_group(motion_group)
        except ValueError:
            continue
        link_0 = get_link_0_from_motion_group_prim(prim)
        base_path = link_0.GetPath().pathString if link_0 else prim_path
        base_world = PrimUtils.get_prim_pose(
            prim_path=base_path, coordinate_system="world", stage=stage
        )
        prim_world = PrimUtils.get_prim_pose(
            prim_path=prim_path, coordinate_system="world", stage=stage
        )
        robots[prim_path] = PlacedFrame(
            frame=frame_id,
            world_pose=base_world,
            motion_group=motion_group,
            motion_group_prim_path=prim_path,
            prim_path=prim_path,
            offset_from_prim=relative_pose(
                list(prim_world.pose), list(base_world.pose)
            ),
            beside_path=prim.GetParent().GetPath().pathString,
        )
    return robots


def _frame_on_prim(
    stage: Usd.Stage,
    frame_id: str,
    prim_path: Optional[str],
    robots: dict[str, PlacedFrame],
) -> Optional[PlacedFrame]:
    """*frame_id* placed on the prim at *prim_path*, if that prim is on this stage and
    can hold a frame."""
    if not prim_path:
        return None
    prim = stage.GetPrimAtPath(str(prim_path))
    if not prim or not prim.IsValid() or not can_hold_frame(prim):
        return None
    robot = robots.get(prim.GetPath().pathString)
    if robot is not None:
        return PlacedFrame(
            frame=frame_id,
            world_pose=robot.world_pose,
            motion_group=robot.motion_group,
            motion_group_prim_path=robot.motion_group_prim_path,
            prim_path=robot.prim_path,
            offset_from_prim=list(robot.offset_from_prim),
            beside_path=robot.beside_path,
        )
    try:
        world = PrimUtils.get_prim_pose(
            prim_path=prim.GetPath().pathString, coordinate_system="world", stage=stage
        )
    except (Tf.ErrorException, RuntimeError, ValueError):
        return None
    return PlacedFrame(
        frame=frame_id,
        world_pose=WSPose(pose=list(world.pose)),
        prim_path=prim.GetPath().pathString,
    )


def can_hold_frame(prim: Usd.Prim) -> bool:
    """Whether a frame can be placed on *prim*: a robot, or a prim outside any robot.

    Poses belong beside a robot, never inside its prim, so a prim inside a robot holds
    no frame. A frame named after one follows the frame it hangs from instead.
    """
    motion_group = SchemaUtils.find_parent_motion_group(prim)
    return motion_group is None or motion_group.GetPath() == prim.GetPath()


def _frame_below_anchor(
    frame_id: str, by_id: dict, frames: dict[str, PlacedFrame]
) -> Optional[PlacedFrame]:
    """A frame whose chain of reference frames ends on a frame placed on this stage.

    It is recreated below that frame, so it follows it, and it belongs to the same robot.
    """
    chain: list = []
    visited: set[str] = set()
    current = frame_id
    while current and current not in frames:
        frame = by_id.get(current)
        if frame is None or current in visited:
            return None
        visited.add(current)
        chain.append(frame)
        current = frame.reference_frame
    anchor = frames.get(current) if current else None
    if anchor is None:
        return None

    offset = list(_IDENTITY)
    for frame in reversed(chain):
        offset = compose_pose(offset, list(WSPose.from_nova_pose(frame.pose).pose))
    return PlacedFrame(
        frame=frame_id,
        world_pose=WSPose(pose=compose_pose(anchor.world_pose.pose, offset)),
        motion_group=anchor.motion_group,
        motion_group_prim_path=anchor.motion_group_prim_path,
        on_stage=False,
        base_pose=compose_pose(anchor.base_pose, offset),
        mounting=anchor.mounting,
    )


def _link_robots(
    frames: dict[str, PlacedFrame],
    dataset: GetDatasetResponse,
    robots: dict[str, PlacedFrame],
    mountings: dict[str, list[float]],
) -> None:
    """Tie each frame to the robots on this stage whose poses it holds.

    A pose names its robot in its metadata. In a frame that is not a robot's own, it is
    then solved in that robot's base, wherever the frame stands relative to it.
    """
    by_motion_group = {robot.motion_group: robot for robot in robots.values()}
    for pose in dataset.poses:
        frame = frames.get(frame_id_of(pose.frame) or "")
        motion_group = (pose.metadata or {}).get(MOTION_GROUP_KEY)
        robot = by_motion_group.get(motion_group)
        if frame is None or frame.motion_group or robot is None:
            continue
        if motion_group in frame.robots:
            continue
        mounting = mountings.get(motion_group or "")
        in_base = relative_pose(robot.world_pose.pose, frame.world_pose.pose)
        frame.robots[str(motion_group)] = dataclasses.replace(
            frame,
            motion_group=robot.motion_group,
            motion_group_prim_path=robot.motion_group_prim_path,
            base_pose=compose_pose(mounting, in_base) if mounting else in_base,
            mounting=list(mounting) if mounting else None,
            robots={},
        )


def frame_of_pose(
    pose: DatasetPose, frames: dict[str, PlacedFrame]
) -> Optional[PlacedFrame]:
    """The frame *pose* is in, as seen from the robot it was taught on, if any."""
    frame = frames.get(frame_id_of(pose.frame) or "")
    if frame is None:
        return None
    motion_group = (pose.metadata or {}).get(MOTION_GROUP_KEY)
    return frame.robots.get(str(motion_group), frame) if motion_group else frame


def _is_converted(frame: PlacedFrame) -> bool:
    """Whether *frame* came from another system rather than from this extension.

    This extension names a robot's frame after its motion group and stores poses in it
    relative to ``link_0``. Any other frame of a robot was taught in the frame the
    mounting sits in.
    """
    try:
        return frame.frame != frame_id_for_motion_group(frame.motion_group or "")
    except ValueError:
        return True


def _mounted(frame: PlacedFrame, mounting: list[float]) -> PlacedFrame:
    """*frame* moved from the robot's ``link_0`` to the frame its mounting sits in."""
    unmount = relative_pose(mounting, list(_IDENTITY))
    return dataclasses.replace(
        frame,
        world_pose=WSPose(pose=compose_pose(frame.world_pose.pose, unmount)),
        mounting=list(mounting),
        offset_from_prim=compose_pose(frame.offset_from_prim, unmount),
    )


def _with_mounting(frame: PlacedFrame, mounting: list[float]) -> PlacedFrame:
    """*frame* kept in ``link_0``, with inverse kinematics told the mounting."""
    return dataclasses.replace(frame, mounting=list(mounting), base_pose=list(mounting))


def _frames_from_dataset(
    dataset: GetDatasetResponse,
    missing: set[str],
    frames: dict[str, PlacedFrame],
) -> None:
    """Fall back to the pose the dataset stores for a frame that is not on the stage."""
    by_id = {frame.frame: frame for frame in dataset.frames}
    for frame_id in sorted(missing):
        world = frame_world_pose(frame_id, by_id)
        if world is None:
            continue
        frames[frame_id] = PlacedFrame(frame=frame_id, world_pose=world, on_stage=False)


def frame_world_pose(frame_id: str, by_id: dict) -> Optional[WSPose]:
    """Compose a frame's pose through its chain of reference frames.

    Frames may be nested (``tool`` relative to ``fixture`` relative to ``table``), so the
    stored pose is only the last step. The chain is walked here rather than through the
    server's resolve endpoint to keep the import working against a dataset already in
    hand. A cycle - which the server should not produce - stops the walk instead of
    hanging.
    """
    chain: list = []
    seen: set[str] = set()
    current = frame_id
    while current and current not in seen:
        seen.add(current)
        frame = by_id.get(current)
        if frame is None:
            return None
        chain.append(frame)
        current = frame.reference_frame

    pose = [0.0] * 6
    for frame in reversed(chain):
        pose = compose_pose(pose, list(WSPose.from_nova_pose(frame.pose).pose))
    return WSPose(pose=pose)


# -- postures ----------------------------------------------------------------


async def joints_for_dataset_poses(
    stage: Usd.Stage,
    dataset: GetDatasetResponse,
    frames: dict[str, PlacedFrame],
    kinematics: Optional[Kinematics],
    warnings: list[str],
) -> dict[str, list[float]]:
    """Resolve the taught joint values for every pose that carries a posture.

    Batched per motion group model and TCP. The model is read from NOVA for the robot each
    frame stands for, or taken from the routines when NOVA does not know that robot. A
    pose is solved in the robot's base frame for the TCP
    :func:`tcp_offsets_for_dataset_poses` finds for it.
    """
    if kinematics is None:
        return {}

    postured = [
        pose
        for pose in dataset.poses
        if configuration_of(pose.kinematic_configuration) is not None
    ]
    controllers = _frame_controllers(
        stage, [frame_of_pose(pose, frames) for pose in postured]
    )
    models = {
        **_routine_models(dataset),
        **await motion_group_models_for(
            kinematics.api_client, kinematics.cell, controllers, warnings
        ),
    }
    tcp_offsets = tcp_offsets_for_dataset_poses(stage, dataset, frames)

    resolved: dict[str, list[float]] = {}
    for batch in _batches(postured, frames, models, tcp_offsets, warnings):
        mounting = batch.mounting
        for pose, values in await _solve_batch(
            kinematics,
            batch.model,
            batch.poses,
            frames,
            batch.tcp_offset,
            WSPose(pose=list(mounting)).to_nova_pose() if mounting else None,
        ):
            if values is None:
                warnings.append(
                    f"Could not compute joint values for pose '{pose.name}' on "
                    f"'{batch.model}'. Its kinematic configuration is kept."
                )
                continue
            resolved[pose.dataset_pose] = values
    return resolved


@dataclass
class _Batch:
    """Poses solved in one request: one robot model, TCP and mounting."""

    model: str
    tcp_offset: wb_v2_models.Pose
    mounting: Optional[tuple[float, ...]]
    poses: list[DatasetPose] = field(default_factory=list)


def _batches(
    postured: list[DatasetPose],
    frames: dict[str, PlacedFrame],
    models: dict[str, str],
    tcp_offsets: dict[str, wb_v2_models.Pose],
    warnings: list[str],
) -> list[_Batch]:
    """*postured* grouped into batches; a pose without a robot or TCP is reported."""
    batches: dict[tuple, _Batch] = {}
    for pose in postured:
        frame = frame_of_pose(pose, frames)
        model = models.get(frame.motion_group or "") if frame else None
        if frame is None or model is None:
            warnings.append(
                f"Pose '{pose.name}' carries a robot configuration but its robot is not "
                "on this stage, so no joint values are computed for it. Its kinematic "
                "configuration is kept."
            )
            continue
        tcp_offset = tcp_offsets.get(pose.dataset_pose)
        if tcp_offset is None:
            warnings.append(
                f"Pose '{pose.name}' was taught with TCP '{pose.tcp}', which no tool "
                "of its robot has, so no joint values are computed for it. Its "
                "kinematic configuration is kept."
            )
            continue
        mounting = tuple(frame.mounting) if frame.mounting else None
        key = (model, tcp_offset.to_json(), mounting)
        batch = batches.setdefault(key, _Batch(model, tcp_offset, mounting))
        batch.poses.append(pose)
    return list(batches.values())


async def _solve_batch(
    kinematics: Kinematics,
    model: str,
    poses: list[DatasetPose],
    frames: dict[str, PlacedFrame],
    tcp_offset: Optional[wb_v2_models.Pose],
    mounting: Optional[wb_v2_models.Pose] = None,
) -> list[tuple[DatasetPose, Optional[list[float]]]]:
    """Joint values for *poses*, one request for all of them.

    The server answers a batch with nothing as soon as one pose is out of reach, so a
    failed batch is retried pose by pose: one unreachable point costs only that point.
    """

    def configured(pose: DatasetPose) -> wb_v2_models.ConfiguredPose:
        frame = frame_of_pose(pose, frames)
        base = frame.base_pose if frame is not None else list(_IDENTITY)
        in_base = compose_pose(base, list(WSPose.from_nova_pose(pose.pose).pose))
        return wb_v2_models.ConfiguredPose(
            pose=WSPose(pose=in_base).to_nova_pose(),
            kinematic_configuration=configuration_of(pose.kinematic_configuration),
        )

    joints = await kinematics.joints_for_poses(
        model,
        [configured(pose) for pose in poses],
        tcp_offset=tcp_offset,
        mounting=mounting,
    )
    if joints is not None and len(joints) == len(poses):
        return list(zip(poses, joints))
    if len(poses) == 1:
        return [(poses[0], None)]

    results: list[tuple[DatasetPose, Optional[list[float]]]] = []
    for pose in poses:
        single = await kinematics.joints_for_poses(
            model, [configured(pose)], tcp_offset=tcp_offset, mounting=mounting
        )
        results.append((pose, single[0] if single else None))
    return results


def _routine_models(dataset: GetDatasetResponse) -> dict[str, str]:
    """The motion group model each routine was written for, by motion group."""
    models: dict[str, str] = {}
    for routine in dataset.command_routines:
        motion_group = _routine_motion_group(routine)
        setup = routine.motion_group_setup
        if motion_group and setup is not None and setup.motion_group_model:
            models.setdefault(motion_group, str(setup.motion_group_model))
    return models


def _routine_mountings(dataset: GetDatasetResponse) -> dict[str, list[float]]:
    """The mounting each routine's robot was taught with, by motion group.

    A mounting that is the identity is left out: the robot's frame is then ``link_0``.
    """
    mountings: dict[str, list[float]] = {}
    for routine in dataset.command_routines:
        motion_group = _routine_motion_group(routine)
        setup = routine.motion_group_setup
        if not motion_group or setup is None or setup.mounting is None:
            continue
        mounting = list(WSPose.from_nova_pose(setup.mounting).pose)
        if any(abs(value) > _MOUNTING_TOLERANCE for value in mounting):
            mountings.setdefault(motion_group, mounting)
    return mountings


def tcp_offsets_for_dataset_poses(
    stage: Usd.Stage,
    dataset: GetDatasetResponse,
    frames: dict[str, PlacedFrame],
) -> dict[str, wb_v2_models.Pose]:
    """The TCP offset each pose was taught with, by pose identifier.

    The TCP the pose names, looked up on its robot's tools. Only when the robot has no
    such TCP does the offset of a routine that moves to the pose stand in. A pose
    without either is left out, since any other TCP would put the robot somewhere else.
    A dataset that states no TCP (NOVA 26.7 and 26.8) asks the routine first.
    """
    routine_offsets = _routine_tcp_offsets(dataset)
    offsets: dict[str, wb_v2_models.Pose] = {}
    for pose in dataset.poses:
        offset = _taught_tcp_offset(
            stage, pose, frames, routine_offsets.get(pose.dataset_pose)
        )
        if offset is not None:
            offsets[pose.dataset_pose] = offset
    return offsets


def _taught_tcp_offset(
    stage: Usd.Stage,
    pose: DatasetPose,
    frames: dict[str, PlacedFrame],
    routine_offset: Optional[wb_v2_models.Pose],
) -> Optional[wb_v2_models.Pose]:
    frame = frame_of_pose(pose, frames)
    if frame is None:
        return routine_offset
    if routine_offset is not None and not tcp_is_known(pose):
        return routine_offset
    return (
        named_tcp_offset(stage, frame.motion_group_prim_path, pose.tcp)
        or routine_offset
    )


def pose_tcp_name(prim: Usd.Prim) -> Optional[str]:
    """The NOVA name of the TCP a pose on the stage was taught with, if the stage says.

    The name stored on the pose wins; a ghost otherwise names the TCP it was cloned on.
    """
    stored = get_pose_tcp_name(prim)
    if stored:
        return stored
    return GhostObjectUtils.get_nova_tcp_name(prim) if is_ghost_object(prim) else None


def named_tcp_offset(
    stage: Usd.Stage, motion_group_prim_path: Optional[str], tcp_name: str
) -> Optional[wb_v2_models.Pose]:
    """The offset of the TCP called *tcp_name* on the robot, if it has one.

    NOVA names a TCP without the ``tcp_`` prefix its prim carries on the stage. The
    flange is a TCP of its own with no offset, so no tool stands in for it.
    """
    if tcp_name.lower() == FLANGE_TCP.lower():
        return WSPose(pose=list(_IDENTITY)).to_nova_pose()
    prim = stage.GetPrimAtPath(motion_group_prim_path or "")
    if not prim or not prim.IsValid():
        return None
    wanted = {tcp_name.lower(), f"tcp_{tcp_name}".lower()}
    flange = get_flange_from_motion_group_prim(prim)
    if flange is not None and flange.GetName().lower() in wanted:
        return WSPose(pose=list(_IDENTITY)).to_nova_pose()
    for tool in SchemaUtils.list_motion_group_tools(prim):
        for source in GhostObjectUtils.get_all_tcp_sources(tool):
            if source.name.lower() in wanted:
                return tcp_offset_of(source).to_nova_pose()
    return None


def tcp_offset_of(source: TCPSource) -> WSPose:
    """The TCP of *source* seen from the flange, the offset NOVA takes.

    ``GhostObjectUtils.get_all_tcp_sources`` stores the opposite: the flange seen from
    the TCP, so it is turned round here.
    """
    return WSPose(pose=relative_pose(list(source.value.pose), [0.0] * 6))


def matching_tcp(
    sources: list[TCPSource], offset: wb_v2_models.Pose
) -> Optional[TCPSource]:
    """The TCP of *sources* that sits at *offset* from the flange, if there is one."""
    wanted = list(WSPose.from_nova_pose(offset).pose)
    for source in sources:
        apart = relative_pose(list(tcp_offset_of(source).pose), wanted)
        if (
            max(abs(value) for value in apart[:3]) <= _TCP_POSITION_TOLERANCE_MM
            and rotvec_angle_between(apart[3:], [0.0, 0.0, 0.0])
            <= _TCP_ORIENTATION_TOLERANCE_RAD
        ):
            return source
    return None


def _first_tcp(tools: list[Usd.Prim]) -> Optional[tuple[Usd.Prim, TCPSource]]:
    """The first TCP of the first tool that has one, in path order."""
    for tool in tools:
        sources = sorted(
            GhostObjectUtils.get_all_tcp_sources(tool), key=lambda s: s.prim_path
        )
        if sources:
            return tool, sources[0]
    return None


def _routine_tcp_offsets(
    dataset: GetDatasetResponse,
) -> dict[str, wb_v2_models.Pose]:
    """The TCP offset of the first routine that moves to each pose, by pose identifier.

    A routine can move with a TCP the robot on this stage does not have by name.
    """
    offsets: dict[str, wb_v2_models.Pose] = {}
    for routine in dataset.command_routines:
        setup = routine.motion_group_setup
        if setup is None or setup.tcp_offset is None:
            continue
        for pose_id in _routine_pose_ids(routine):
            offsets.setdefault(pose_id, setup.tcp_offset)
    return offsets


def _routine_pose_ids(routine: wb_v2_models.CommandRoutine) -> list[str]:
    """Every pose a routine moves to: targeted directly, or solved for in its metadata."""
    ids = list(iter_local_pose_ids(routine.commands))
    for command in routine.commands:
        metadata = getattr(unwrap(command), "metadata", None)
        if metadata and metadata.get("dataset_pose"):
            ids.append(str(metadata["dataset_pose"]))
    return ids


def _routine_motion_group(routine: wb_v2_models.CommandRoutine) -> Optional[str]:
    """The motion group identifier a routine addresses, if it names one directly."""
    return getattr(unwrap(routine.motion_group), "id", None)


def _frame_controllers(
    stage: Usd.Stage, frames: list[Optional[PlacedFrame]]
) -> dict[str, Optional[str]]:
    """The controller of each robot on this stage that one of *frames* stands for."""
    controllers: dict[str, Optional[str]] = {}
    for frame in frames:
        if frame is None or not frame.motion_group or not frame.motion_group_prim_path:
            continue
        prim = stage.GetPrimAtPath(frame.motion_group_prim_path)
        if not prim or not prim.IsValid():
            continue
        config = get_motion_group_configuration_from_prim(prim)
        controllers[frame.motion_group] = (
            config.motion_stream_configuration.controller if config else None
        )
    return controllers


# -- stage construction ------------------------------------------------------


def _container_name(dataset: GetDatasetResponse) -> str:
    """Named after the dataset id and its version, such as ``welding_cell_v2``."""
    return f"{_usd_safe_name(dataset.dataset)}_v{dataset.revision}"


def _frame_prim_name(frame_id: str, pose_names: frozenset[str]) -> str:
    name = _usd_safe_name(frame_id)
    return f"{name}{_FRAME_SUFFIX}" if name in pose_names else name


def _pose_prim_names(dataset: GetDatasetResponse) -> frozenset[str]:
    return frozenset(
        prim_name_from_pose_id(pose.dataset_pose) for pose in dataset.poses
    )


def routine_custom_data(dataset: GetDatasetResponse) -> dict:
    """What the import container remembers of the routines. Routines have no prims,
    so this is what lets a later merge report one as added, removed or changed."""
    return {
        # A typed array, not a bare list: USD cannot infer the element type of an
        # empty one, and a dataset without routines is ordinary.
        "routine_names": Vt.StringArray(
            [r.name or r.command_routine for r in dataset.command_routines]
        ),
        "routine_fingerprints": {
            r.name or r.command_routine: routine_fingerprint(r)
            for r in dataset.command_routines
        },
    }


def _create_container(
    stage: Usd.Stage,
    root_path: str,
    dataset: GetDatasetResponse,
    *,
    cell: str,
    host: str,
    anchors: Optional[dict[str, str]] = None,
) -> str:
    path: str = omni.usd.get_stage_next_free_path(
        stage, f"{root_path}/{_container_name(dataset)}", False
    )
    UsdGeom.Xform.Define(stage, path)
    prim = stage.GetPrimAtPath(path)
    prim.SetCustomDataByKey(
        DATASET_CUSTOM_DATA,
        {
            # The slug is the dataset identity, so it is what a merge matches on.
            "dataset": dataset.dataset,
            "cell": cell,
            "host": host,
            "revision": dataset.revision,
            **routine_custom_data(dataset),
        },
    )
    if anchors is not None:
        record_frame_anchors(path, anchors, stage)
    return path


def rename_container_for_revision(
    stage: Usd.Stage, container_path: str, dataset: GetDatasetResponse
) -> str:
    """Rename the container of an import to the revision merged into it, so
    ``welding_cell_v1`` becomes ``welding_cell_v2``. Returns the new path.

    The groups the import owns on prims of the scene are named after the container's
    path, so they are renamed with it.
    """
    parent_path = container_path.rsplit("/", 1)[0]
    wanted = f"{parent_path}/{_container_name(dataset)}"
    if wanted == container_path:
        return container_path
    new_path: str = omni.usd.get_stage_next_free_path(stage, wanted, False)
    old_group = _import_group_name(container_path)
    new_group = _import_group_name(new_path)
    renames = [
        (path, f"{path.rsplit('/', 1)[0]}/{new_group}")
        for path in (
            prim.GetPath().pathString
            for prim in stage.Traverse()
            if prim.GetName() == old_group
        )
    ]
    renames.append((container_path, new_path))
    renamed = _rename_prims(stage, renames)
    return new_path if (container_path, new_path) in renamed else container_path


def drop_legacy_frame_prefix(
    stage: Usd.Stage, container_path: str, dataset: GetDatasetResponse
) -> list[tuple[str, str]]:
    """Rename the ``_frame__<frame>`` prims an older import built to the names an
    import gives frames now, so a merge finds them instead of building them again.

    Returns the renames made, old path to new path, in their order.
    """
    group = _import_group_name(container_path)
    anchored_prims = set((frame_anchors_of(container_path, stage) or {}).values())
    pose_names = _pose_prim_names(dataset)
    renames = []
    for prim in stage.Traverse():
        name = str(prim.GetName())
        if not name.startswith(_LEGACY_FRAME_PREFIX):
            continue
        path = prim.GetPath().pathString
        parent_path = prim.GetParent().GetPath().pathString
        owned = (
            path.startswith(f"{container_path}/")
            or f"/{group}/" in path
            or parent_path in anchored_prims
        )
        new_path = (
            f"{parent_path}/"
            f"{_frame_prim_name(name[len(_LEGACY_FRAME_PREFIX) :], pose_names)}"
        )
        if owned and not stage.GetPrimAtPath(new_path).IsValid():
            renames.append((path, new_path))
    # The deepest first, so the path of every prim still to rename stays valid.
    renames.sort(key=lambda rename: rename[0].count("/"), reverse=True)
    return _rename_prims(stage, renames)


def moved_path(path: str, renames: list[tuple[str, str]]) -> str:
    """Where *path* is after *renames*, applied in their order."""
    for old_path, new_path in renames:
        if path == old_path or path.startswith(f"{old_path}/"):
            path = new_path + path[len(old_path) :]
    return path


def _rename_prims(
    stage: Usd.Stage, renames: list[tuple[str, str]]
) -> list[tuple[str, str]]:
    """Move each prim, then repoint the paths the import recorded in custom data.
    Returns the renames that were made.

    The namespace editor repoints relationships and references, but custom data is
    plain text. A rename USD refuses, such as one of a prim from a referenced file,
    is logged and skipped: the merge itself is done by then.
    """
    if not renames:
        return []
    editor = Usd.NamespaceEditor(stage)
    renamed = []
    for old_path, new_path in renames:
        if editor.MovePrimAtPath(old_path, new_path) and editor.ApplyEdits():
            renamed.append((old_path, new_path))
        else:
            carb.log_warn(f"Dataset import: could not rename {old_path} to {new_path}.")
    for prim in stage.Traverse():
        for key in _RECORDED_PATH_KEYS:
            value = prim.GetCustomDataByKey(key)
            if not isinstance(value, str):
                continue
            moved = moved_path(value, renamed)
            if moved != value:
                prim.SetCustomDataByKey(key, moved)
    return renamed


def frame_prim_paths(
    dataset: GetDatasetResponse,
    resolved: dict[str, PlacedFrame],
    container_path: str,
) -> dict[str, str]:
    """Where each frame of *dataset* sits on the stage, parents before children.

    Nothing is created, so the import dialog can show the paths before importing. A
    frame placed on a prim keeps that prim's path, unless that prim is a robot: such a
    frame is built beside the robot. Every other frame becomes a child of
    its reference frame, or of the container if it has none.
    """
    by_id = {frame.frame: frame for frame in dataset.frames}
    pose_names = _pose_prim_names(dataset)
    paths: dict[str, str] = {}

    def place(frame_id: str, seen: frozenset[str] = frozenset()) -> str:
        if frame_id in paths:
            return paths[frame_id]
        match = resolved.get(frame_id)
        if match is not None and match.on_stage and match.prim_path:
            paths[frame_id] = (
                _beside_robot_frame_path(
                    container_path,
                    match.beside_path,
                    _frame_prim_name(frame_id, pose_names),
                )
                if match.beside_path is not None
                else _anchor_frame_path(
                    _frame_prim_name(frame_id, pose_names),
                    match.prim_path,
                    match.offset_from_prim,
                )
            )
            return paths[frame_id]
        frame = by_id.get(frame_id)
        # A cycle should not come out of the server, but must not hang the import.
        if frame is None or frame_id in seen:
            return container_path
        parent = (
            place(frame.reference_frame, seen | {frame_id})
            if frame.reference_frame
            else container_path
        )
        group = _import_group_path(container_path, parent)
        paths[frame_id] = f"{group}/{_frame_prim_name(frame_id, pose_names)}"
        return paths[frame_id]

    for frame in dataset.frames:
        place(frame.frame)
    return paths


def planned_frame_paths(
    stage: Usd.Stage,
    dataset: GetDatasetResponse,
    anchors: dict[str, str],
    root_path: str,
) -> dict[str, str]:
    """The prim path each frame would get if *dataset* were imported now."""
    container_path = omni.usd.get_stage_next_free_path(
        stage, f"{root_path}/{_container_name(dataset)}", False
    )
    resolved = _resolve_frames(stage, dataset, [], anchors)
    return frame_prim_paths(dataset, resolved, container_path)


def build_frame_hierarchy(
    stage: Usd.Stage,
    container_path: str,
    dataset: GetDatasetResponse,
    resolved: dict[str, PlacedFrame],
    *,
    update_existing: bool = False,
) -> dict[str, str]:
    """Recreate the dataset's frame chain as nested xforms. Returns frame -> prim path.

    Each frame becomes a child of its reference frame with its stored local pose, so moving a
    frame moves everything beneath it. A frame placed on a prim of this stage, such as a
    robot, is not recreated and keeps that prim's path.

    A frame on a robot is built beside it, where the robot's frame stands now. It does
    not follow the robot when the robot moves later.

    A frame that is already there keeps its pose, unless *update_existing* says the
    dataset's pose wins, as when a newer revision is merged. Then the poses beneath it
    move with it.
    """
    by_id = {frame.frame: frame for frame in dataset.frames}
    paths = frame_prim_paths(dataset, resolved, container_path)
    for frame_id, path in paths.items():
        match = resolved.get(frame_id)
        on_prim = match is not None and match.on_stage and bool(match.prim_path)
        beside_path = match.beside_path if on_prim and match is not None else None
        if beside_path is not None and match is not None:
            local = PrimUtils.pose_below(beside_path, match.world_pose, stage)
        elif on_prim and match is not None:
            local = list(match.offset_from_prim)
        else:
            local = list(WSPose.from_nova_pose(by_id[frame_id].pose).pose)
        if stage.GetPrimAtPath(path).IsValid():
            # The prim a frame is anchored on is the user's, never the dataset's.
            anchor = match.prim_path if on_prim and match is not None else None
            if update_existing and path != anchor:
                set_pose_if_moved(stage, path, local)
            continue
        _define_import_group(stage, path.rsplit("/", 1)[0])
        UsdGeom.Xform.Define(stage, path)
        PrimUtils.set_prim_pose(path, WSPose(pose=local), stage)
        if beside_path is not None:
            stage.GetPrimAtPath(path).SetCustomDataByKey(FRAME_BESIDE_STAMP, frame_id)
        if on_prim:
            # Only the offset of an anchored frame; the dataset keeps its definition.
            continue
        # A publish sends this frame from where it stands, so moving it moves the
        # poses in the dataset too.
        stage.GetPrimAtPath(path).SetCustomDataByKey(FRAME_BUILT_STAMP, frame_id)
    return paths


def set_pose_if_moved(stage: Usd.Stage, path: str, local: list[float]) -> None:
    """Set the local pose of *path* unless it already has it, so a rest causes no edit."""
    current = PrimUtils.get_prim_pose(
        prim_path=path, coordinate_system="local", stage=stage
    )
    if (
        max(abs(a - b) for a, b in zip(current.pose[:3], local[:3]))
        <= _OFFSET_TOLERANCE
        and rotvec_angle_between(list(current.pose[3:]), local[3:]) <= _OFFSET_TOLERANCE
    ):
        return
    PrimUtils.set_prim_pose(path, WSPose(pose=local), stage)


def _anchor_frame_path(
    frame_name: str, prim_path: str, offset_from_prim: list[float]
) -> str:
    """The prim a frame placed on this stage stands for.

    A frame that is not where its prim is, such as a robot's ``link_0`` or a mounting
    turned back, is a child of that prim carrying the offset.
    """
    if all(abs(value) <= _OFFSET_TOLERANCE for value in offset_from_prim):
        return prim_path
    return f"{prim_path}/{frame_name}"


def _beside_robot_frame_path(
    container_path: str, robot_parent_path: str, frame_name: str
) -> str:
    """The prim built beside a robot for a frame anchored on it or on a part of it."""
    group = _import_group_path(container_path, robot_parent_path)
    return f"{group}/{frame_name}"


def is_anchor_offset_of(prim: Usd.Prim, frame_id: str) -> bool:
    """Whether *prim* is the child that carries the offset of *frame_id* from the
    prim it is anchored on."""
    name = _usd_safe_name(frame_id)
    return str(prim.GetName()) in (
        name,
        f"{name}{_FRAME_SUFFIX}",
        f"{_LEGACY_FRAME_PREFIX}{name}",
    )


def dataset_pose_of_import_path(prim_path: str, dataset: str) -> Optional[str]:
    """The pose of *dataset* an import placed at *prim_path*, or None for a path no
    import of it made.

    Reads the names an import gives: a pose prim is named after its pose, and above it
    sits the container ``<dataset>_v<revision>`` or the group
    ``_import__<dataset>_v<revision>_<digest>`` the import owns on a prim of the scene.
    """
    *parents, name = prim_path.split("/")
    container = re.compile(
        rf"(?:{_IMPORT_GROUP_PREFIX})?{re.escape(_usd_safe_name(dataset))}_v\d+"
        r"(?:_[0-9a-f]{8})?"
    )
    if not name or not any(container.fullmatch(parent) for parent in parents):
        return None
    return pose_id_from_prim_name(name)


def is_import_group(prim: Usd.Prim) -> bool:
    """Whether *prim* is the group an import owns on a prim of the scene. It carries
    no transform, so what is in it stands where that prim stands."""
    return str(prim.GetName()).startswith(_IMPORT_GROUP_PREFIX)


def is_world_group(prim: Usd.Prim) -> bool:
    """Whether *prim* is the group an import puts the poses stored in the world in."""
    parent = prim.GetParent()
    return (
        str(prim.GetName()) == _WORLD_GROUP
        and bool(parent)
        and bool(parent.GetCustomDataByKey(DATASET_CUSTOM_DATA))
    )


def _frame_group(
    stage: Usd.Stage,
    container_path: str,
    pose: DatasetPose,
    frame: Optional[PlacedFrame],
    frame_paths: Optional[dict[str, str]] = None,
) -> str:
    """The xform a pose is created under.

    Prefers the prim built for the pose's frame, so the pose inherits the whole chain
    above it. Falls back to a world group for a pose that names no frame.
    """
    frame_id = frame_id_of(pose.frame)
    if frame_id:
        known = (frame_paths or {}).get(frame_id)
        if known:
            return _import_group(stage, container_path, known)
        if frame is not None:
            path = f"{container_path}/{_usd_safe_name(frame.frame)}"
            if not stage.GetPrimAtPath(path).IsValid():
                UsdGeom.Xform.Define(stage, path)
                PrimUtils.set_prim_pose(path, frame.world_pose, stage)
                stage.GetPrimAtPath(path).SetCustomDataByKey(
                    FRAME_BUILT_STAMP, frame.frame
                )
            return path

    path = f"{container_path}/{_WORLD_GROUP}"
    if not stage.GetPrimAtPath(path).IsValid():
        UsdGeom.Xform.Define(stage, path)
    return path


def _import_group_path(container_path: str, parent_path: str) -> str:
    """Where the import in *container_path* puts what it creates below *parent_path*.

    Inside its container, or in a frame it built, everything is the import's own. A prim
    of the scene, such as a robot or a fixture, can carry several imports, so each gets
    a group of its own there: poses and frames with the same identifier from two
    datasets then do not replace each other.
    """
    group = _import_group_name(container_path)
    if parent_path == container_path or parent_path.startswith(f"{container_path}/"):
        return parent_path
    if f"/{group}/" in f"{parent_path}/":
        return parent_path
    return f"{parent_path.rstrip('/')}/{group}"


def _import_group_name(container_path: str) -> str:
    """The name of the group the import in *container_path* owns on a prim of the scene.

    Two containers of the same name can sit under different parents, so the name also
    carries a digest of the whole path.
    """
    container_name = container_path.rsplit("/", 1)[-1]
    digest = hashlib.sha256(container_path.encode("utf-8")).hexdigest()[:8]
    return f"{_IMPORT_GROUP_PREFIX}{container_name}_{digest}"


def _import_group(stage: Usd.Stage, container_path: str, frame_path: str) -> str:
    """The prim the poses of this import in the frame at *frame_path* go under."""
    path = _import_group_path(container_path, frame_path)
    _define_import_group(stage, path)
    return path


def _define_import_group(stage: Usd.Stage, path: str) -> None:
    """Create the group an import owns on a prim of the scene, if *path* names one.

    What is in it moves with the prim it sits on. The group undoes everything of that
    prim's world transform but its position and rotation, such as a scale, a shear or a
    mirror, so a pose in it keeps the distance in millimetres the dataset gives it.
    Position and rotation are read as :meth:`PrimUtils.get_prim_pose` reads them, which
    is what the import places the poses against.
    """
    if not path.rsplit("/", 1)[-1].startswith(_IMPORT_GROUP_PREFIX):
        return
    if stage.GetPrimAtPath(path).IsValid():
        return
    group = UsdGeom.Xform.Define(stage, path)
    parent = group.GetPrim().GetParent()
    if not parent.IsA(UsdGeom.Xformable):
        return
    world = UsdGeom.Xformable(parent).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    )
    orthonormal = Gf.Matrix4d(world)
    orthonormal.Orthonormalize()
    # A mirrored prim stays mirrored when orthonormalized; ExtractRotation turns it
    # into the proper rotation get_prim_pose reports, which the group has to match.
    rigid = Gf.Matrix4d().SetTransform(
        orthonormal.ExtractRotation(), orthonormal.ExtractTranslation()
    )
    # USD composes row vectors: the group's world transform is local * world.
    local = rigid * world.GetInverse()
    if Gf.IsClose(local, Gf.Matrix4d(1.0), _RIGID_TOLERANCE):
        return
    group.AddTransformOp(UsdGeom.XformOp.PrecisionDouble).Set(local)


def _create_pose_prim(stage: Usd.Stage, parent_path: str, name: str) -> str:
    """Create a ``type=POSE`` xform named *name* under *parent_path*.

    The name is used as given rather than uniquified: it is the identity a pose is found
    by, so renaming it here would break the next import and the merge.
    """
    prim_path = f"{parent_path}/{name}"
    embed_gizmo(stage, prim_path)
    xform = UsdGeom.Xform.Get(stage, prim_path) or UsdGeom.Xform.Define(
        stage, prim_path
    )
    prim = xform.GetPrim()
    if not prim.HasAttribute("xformOp:translate"):
        xform.AddTranslateOp()
    if not prim.HasAttribute("xformOp:orient"):
        xform.AddOrientOp()
    prim.SetCustomDataByKey(POSE_CUSTOM_DATA_KEY, {"type": POSE_TYPE})
    return prim_path


def _stamp_pose(
    prim: Optional[Usd.Prim],
    pose: DatasetPose,
    frame: Optional[PlacedFrame],
    container_path: str,
) -> None:
    """Record what the next export needs to resolve this pose's frame again.

    Not a substitute for the format: the pose itself is fully described by the dataset.
    This only reconnects the prim to the robot it belongs to, which the stage layout cannot
    express because a taught pose lives beside its robot rather than under it.
    """
    if prim is None or not prim.IsValid():
        return
    # A pose in a robot's frame is created beside the robot, outside the container, so
    # the merge finds it by this stamp.
    prim.SetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA, container_path)
    # The prim name holds the identifier, so the name as taught is kept beside it. The
    # stamp is also what tells a current import from an older one, so it is set even
    # for a pose without a name.
    prim.SetCustomDataByKey(POSE_NAME_STAMP, pose.name or "")
    if frame is not None and frame.motion_group_prim_path:
        prim.SetCustomDataByKey(
            MOTION_GROUP_PRIM_PATH_KEY, frame.motion_group_prim_path
        )
    frame_id = frame_id_of(pose.frame)
    if frame_id:
        prim.SetCustomDataByKey(FRAME_STAMP, frame_id)


def read_import_stamps(prim: Usd.Prim) -> dict[str, object]:
    """The import stamps *prim* carries, by key."""
    stamps: dict[str, object] = {}
    for key in IMPORT_STAMPS:
        value = prim.GetCustomDataByKey(key)
        if value is not None:
            stamps[key] = value
    return stamps


def write_import_stamps(prim: Usd.Prim, stamps: dict[str, object]) -> None:
    """Give *prim* exactly *stamps*: an import stamp they do not name is cleared."""
    for key in IMPORT_STAMPS:
        if key in stamps:
            prim.SetCustomDataByKey(key, stamps[key])
        else:
            prim.ClearCustomDataByKey(key)


# -- geometry ----------------------------------------------------------------


def _local_pose(pose: DatasetPose) -> list[float]:
    return list(WSPose.from_nova_pose(pose.pose).pose)


def _usd_safe_name(name: Optional[str]) -> str:
    """A USD-legal prim name, falling back to "Pose" for an empty one."""
    return Tf.MakeValidIdentifier(name) if name else "Pose"


def find_import_to_replace(
    dataset: str,
    stage: Optional[Usd.Stage] = None,
    *,
    host: str,
    cell: str,
    parent_path: str,
) -> Optional[str]:
    """The container an import of *dataset* goes into, so its poses and frames
    overwrite the ones of the same name instead of being added a second time.

    An earlier import from the same instance first, then one of the same dataset id
    from another instance, then a container under *parent_path* named after the
    dataset with any version suffix, such as ``welding_cell_v3``, that holds
    imported poses; of several, the highest version.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        return None
    return (
        find_existing_import(dataset, stage, host=host, cell=cell)
        or find_existing_import(dataset, stage)
        or _versioned_container(stage, dataset, parent_path)
    )


def _versioned_container(
    stage: Usd.Stage, dataset: str, parent_path: str
) -> Optional[str]:
    parent = stage.GetPrimAtPath(parent_path)
    if not parent or not parent.IsValid() or not dataset:
        return None
    pattern = re.compile(rf"^{re.escape(_usd_safe_name(dataset))}_v(\d+)(?:_\d+)?$")
    versions = [
        (int(match.group(1)), child.GetPath().pathString)
        for child in parent.GetChildren()
        if (match := pattern.match(child.GetName())) and _holds_imported_poses(child)
    ]
    return max(versions)[1] if versions else None


def _holds_imported_poses(container: Usd.Prim) -> bool:
    """A prim that only has the name of an import is the user's own folder, and an
    import must not write into it."""
    return any(
        prim.GetCustomDataByKey(POSE_NAME_STAMP) is not None
        for prim in Usd.PrimRange(container)
    )


def imported_revision(
    container_path: str, stage: Optional[Usd.Stage] = None
) -> Optional[int]:
    """The dataset version the import container holds: the one its import recorded,
    else the one in its name; None when neither tells."""
    stage = stage or omni.usd.get_context().get_stage()
    container = stage.GetPrimAtPath(container_path) if stage else None
    if not container or not container.IsValid():
        return None
    recorded = (container.GetCustomDataByKey(DATASET_CUSTOM_DATA) or {}).get("revision")
    if recorded is not None:
        return int(recorded)
    named = re.search(r"_v(\d+)(?:_\d+)?$", container.GetName())
    return int(named.group(1)) if named else None


def find_existing_import(
    dataset: str,
    stage: Optional[Usd.Stage] = None,
    *,
    host: Optional[str] = None,
    cell: Optional[str] = None,
) -> Optional[str]:
    """The container of an earlier import of the same dataset, if there is one.

    Matched on the dataset slug, which is the identity that survives across revisions -
    importing revision 3 over an import of revision 1 has to find it. A slug is only
    unique within a cell, so an import also has to come from the *host* and *cell* given;
    leave them out to match the slug alone.
    """
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None or not dataset:
        return None
    for prim in stage.Traverse():
        data = prim.GetCustomDataByKey(DATASET_CUSTOM_DATA)
        if not data or data.get("dataset") != dataset:
            continue
        if host is not None and (data.get("host") or "") != host:
            continue
        if cell is not None and (data.get("cell") or "") != cell:
            continue
        return str(prim.GetPath())
    return None

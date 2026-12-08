"""Dataset frames: what a ``DatasetPose`` is expressed relative to.

Every prim that holds poses is a frame, so the dataset keeps the stage's grouping and a
pose moves with the prim it sits under. Frames are written in the same request as their
poses, so this module makes no network call. A frame's ``metadata`` carries the prim it
stands for, so an import can put the frame back on that prim.
"""

from __future__ import annotations

from collections.abc import Collection
from dataclasses import dataclass, replace
from typing import Optional

from wandelbots_api_client.v2.models import DatasetFrame

from wandelbots.omni.core.teaching_datasets.slugs import SlugAllocator, slugify
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.math import relative_pose

__all__ = [
    "FRAME_PREFIX",
    "IDENTITY_POSE",
    "MOTION_GROUP_KEY",
    "PRIM_PATH_KEY",
    "FrameBuilder",
    "FrameResolution",
    "PrimFrame",
    "frame_id_for_motion_group",
]

IDENTITY_POSE = WSPose(pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

#: The prim this frame stands for, such as the prim its poses sit under. The import
#: places the frame on that prim when the stage has it, and falls back otherwise, so a
#: dataset still imports into a scene laid out differently. The field exists thanks to
#: service-manager MR !2912.
PRIM_PATH_KEY = "isaacsim/prim_path"
#: The motion group a pose was taught on, in the pose's ``metadata``. A frame can hold
#: the poses of several robots, so the import reads it to build ghosts and solve joints.
MOTION_GROUP_KEY = "isaacsim/motion_group"
#: Stands in for a prim name that gives no identifier.
FRAME_PREFIX = "f"


def frame_id_for_motion_group(motion_group: str) -> str:
    """The frame identifier of a motion group's base, e.g. ``mg-0-ur10e-base``.

    Datasets published before every parent prim became a frame store a robot's poses
    in this frame, so the import still matches it to the robot.
    """
    if not motion_group or not motion_group.strip():
        raise ValueError("A motion group identifier is required to derive a frame id.")
    # Slugified as a whole rather than prefixed afterwards: "0@ur10e" is not a valid
    # slug on its own, and prefixing it twice would yield "mg-mg-0-ur10e-base".
    return slugify(f"mg-{motion_group}-base", prefix="mg")


@dataclass(frozen=True)
class PrimFrame:
    """A prim that holds poses, or one above such a prim, as it stands on the stage.
    Poses in millimetres.

    ``parent_frame_path`` is the frame above it, None if there is none, and
    ``parent_frame`` that frame itself, so a frame that holds no poses of its own is
    still exported to keep the stage's nesting. ``frame_id`` is the identifier the frame
    has to have, such as a robot's base frame, which the import finds the robot by.
    """

    prim_path: str
    name: str
    world_pose: WSPose
    parent_frame_path: Optional[str] = None
    frame_id: Optional[str] = None
    parent_frame: Optional["PrimFrame"] = None


def within_frames(
    prim_frame: Optional[PrimFrame], kept: Collection[str]
) -> Optional[PrimFrame]:
    """*prim_frame*, or the nearest frame above it whose prim path is in *kept*, hung
    from the nearest kept frame above that; None when none up the chain is kept,
    which is the world.

    A frame left out of an export is skipped, not lost: what sat in it is published
    in the next frame up, at the same place in the world.
    """
    frame = prim_frame
    while frame is not None and frame.prim_path not in kept:
        frame = frame.parent_frame
    if frame is None:
        return None
    parent = within_frames(frame.parent_frame, kept)
    return replace(
        frame,
        parent_frame=parent,
        parent_frame_path=parent.prim_path if parent is not None else None,
    )


@dataclass(frozen=True)
class FrameResolution:
    """Where a pose is stored, and where that frame sits in the world.

    ``frame`` None means the world frame; ``frame_world_pose`` is then the identity.
    """

    frame: Optional[str]
    frame_world_pose: WSPose


def _chain_paths(prim_frame: Optional[PrimFrame]) -> list[str]:
    """The prim paths of *prim_frame* and every frame above it."""
    paths = []
    while prim_frame is not None:
        paths.append(prim_frame.prim_path)
        prim_frame = prim_frame.parent_frame
    return paths


class FrameBuilder:
    """Collects one dataset frame per prim that holds exported poses.

    *dataset* is needed up front because ``DatasetFrame`` validates it on construction.
    A prim keeps the identifier *previous_frames* stored for it. A prim named like a
    frame of *previous_frames* that no prim of this export keeps takes its place. A
    robot's frame always gets the identifier the import matches it by, see
    :meth:`reserve`.
    """

    def __init__(
        self, dataset: str, previous_frames: Optional[list[DatasetFrame]] = None
    ) -> None:
        self._dataset = dataset
        self._slugs = SlugAllocator()
        self._bound: dict[str, str] = {}
        self._previous_ids: set[str] = set()
        self._exported_paths: set[str] = set()
        for frame in previous_frames or []:
            self._slugs.reserve(frame.frame)
            self._previous_ids.add(frame.frame)
            prim_path = (frame.metadata or {}).get(PRIM_PATH_KEY)
            if prim_path:
                self._bound.setdefault(str(prim_path), frame.frame)
        self._prims: dict[str, PrimFrame] = {}
        self._ids: dict[str, str] = {}
        self._required: dict[str, str] = {}

    def reserve(self, prim_frames: list[PrimFrame]) -> None:
        """Claim the identifiers the robot frames among *prim_frames* have to have.

        Called before the first :meth:`resolve`, so no other prim is given one of them
        first, whatever order the poses come in.
        """
        for prim_frame in prim_frames:
            self._exported_paths.update(_chain_paths(prim_frame))
            if prim_frame.frame_id:
                self._required.setdefault(prim_frame.frame_id, prim_frame.prim_path)
                self._slugs.reserve(prim_frame.frame_id)

    def claimant(self, frame_id: str) -> Optional[str]:
        """The robot prim that claimed *frame_id* in :meth:`reserve`, if any."""
        return self._required.get(frame_id)

    def resolve(self, prim_frame: Optional[PrimFrame]) -> FrameResolution:
        """The frame for a pose under *prim_frame*, registering it on first use."""
        if prim_frame is None:
            return FrameResolution(frame=None, frame_world_pose=IDENTITY_POSE)
        self._register(prim_frame)
        path = prim_frame.prim_path
        return FrameResolution(
            frame=self._ids[path], frame_world_pose=prim_frame.world_pose
        )

    def frames(self) -> list[DatasetFrame]:
        """The frames collected so far, for the creation request.

        A frame hangs from the frame of the nearest prim above it that holds poses, so
        the dataset keeps the stage's nesting.
        """
        return [self._frame(path) for path in self._ids]

    def _register(self, prim_frame: PrimFrame) -> None:
        """Register *prim_frame* and every frame above it, the topmost first."""
        chain: list[PrimFrame] = []
        current: Optional[PrimFrame] = prim_frame
        while current is not None and current.prim_path not in self._ids:
            chain.append(current)
            current = current.parent_frame
        for frame in reversed(chain):
            self._prims[frame.prim_path] = frame
            self._ids[frame.prim_path] = self._identifier_for(frame)

    def _identifier_for(self, prim_frame: PrimFrame) -> str:
        # A robot's frame is link_0 under the identifier the import reads that way. An
        # identifier the previous revision gave the robot prim may have been stored in
        # another convention, such as a converted program's base.
        if prim_frame.frame_id and self._is_free(prim_frame.frame_id, prim_frame):
            self._slugs.reserve(prim_frame.frame_id)
            return prim_frame.frame_id
        bound = self._bound.get(prim_frame.prim_path)
        if (
            bound is not None
            and not prim_frame.frame_id
            and self._is_free(bound, prim_frame)
        ):
            return bound
        named = slugify(prim_frame.name, prefix=FRAME_PREFIX)
        if self._replaceable(named, prim_frame):
            return named
        return self._slugs.allocate(prim_frame.name, prefix=FRAME_PREFIX)

    def _replaceable(self, frame_id: str, prim_frame: PrimFrame) -> bool:
        """Whether *prim_frame* may take the place of the previous frame *frame_id*:
        no prim of this export keeps that identifier."""
        if frame_id not in self._previous_ids or not self._is_free(
            frame_id, prim_frame
        ):
            return False
        # Before reserve() it is not known which prims this export has, so a frame
        # bound to any other prim is kept.
        return not any(
            identifier == frame_id
            and path != prim_frame.prim_path
            and (not self._exported_paths or path in self._exported_paths)
            for path, identifier in self._bound.items()
        )

    def _is_free(self, frame_id: str, prim_frame: PrimFrame) -> bool:
        """Whether no other prim of this export has or has claimed *frame_id*."""
        claimant = self._required.get(frame_id, prim_frame.prim_path)
        return claimant == prim_frame.prim_path and frame_id not in self._ids.values()

    def _frame(self, path: str) -> DatasetFrame:
        prim_frame = self._prims[path]
        parent = self._prims.get(prim_frame.parent_frame_path or "")
        if parent is not None:
            reference: Optional[str] = self._ids[parent.prim_path]
            pose = WSPose(
                pose=relative_pose(parent.world_pose.pose, prim_frame.world_pose.pose)
            )
        else:
            reference = None
            pose = prim_frame.world_pose
        return DatasetFrame(
            frame=self._ids[path],
            name=prim_frame.name,
            pose=pose.to_nova_pose(),
            reference_frame=reference,
            dataset=self._dataset,
            metadata={PRIM_PATH_KEY: path},
        )

"""Compare an incoming dataset against the poses already on the stage.

A pose matches on its dataset pose identifier, which the import stamps on the prim. A
pose without one, from an import made before the stamp existed, matches on
``(frame, name)``. A prim path is stage state and never an identity.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional

from wandelbots_api_client.v2.models import (
    CommandRoutine,
    DatasetPose,
    GetDatasetResponse,
    KinematicConfiguration,
)

from wandelbots.omni.core.teaching_datasets.anchoring import (
    configuration_of,
    frame_id_of,
    tcp_is_known,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.math import compose_pose, rotvec_angle_between

__all__ = [
    "content_fingerprint",
    "routine_fingerprint",
    "DiffKind",
    "ExistingPose",
    "PoseDiff",
    "RoutineDiff",
    "DatasetDiff",
    "POSITION_TOLERANCE_MM",
    "ORIENTATION_TOLERANCE_RAD",
    "diff_dataset",
    "pose_key",
]

# Comfortably above the sub-micrometre rounding the USD pose helpers apply.
POSITION_TOLERANCE_MM = 0.5
ORIENTATION_TOLERANCE_RAD = 0.01


class DiffKind(str, Enum):
    ADDED = "added"
    CHANGED = "changed"
    UNCHANGED = "unchanged"
    REMOVED = "removed"


@dataclass(frozen=True)
class ExistingPose:
    """A pose already on the stage. Compared by ``world_pose``, since older imports may
    sit under a different frame.
    """

    name: str
    frame: Optional[str]
    world_pose: WSPose
    prim_path: str = ""
    #: The identifier the pose was imported under; None for an older import.
    dataset_pose: Optional[str] = None
    #: The posture stored on the prim. Two postures can reach one TCP pose.
    kinematic_configuration: Optional[KinematicConfiguration] = None
    #: The TCP the pose was imported with; None for an import that did not store one.
    tcp: Optional[str] = None
    description: Optional[str] = None


@dataclass
class PoseDiff:
    kind: DiffKind
    name: str
    frame: Optional[str] = None
    incoming: Optional[DatasetPose] = None
    existing: Optional[ExistingPose] = None
    position_delta_mm: float = 0.0
    orientation_delta_rad: float = 0.0
    posture_changed: bool = False
    tcp_changed: bool = False
    description_changed: bool = False

    @property
    def pose_changed(self) -> bool:
        """The robot reaches the pose elsewhere or otherwise."""
        return (
            self.position_delta_mm > POSITION_TOLERANCE_MM
            or self.orientation_delta_rad > ORIENTATION_TOLERANCE_RAD
            or self.posture_changed
            or self.tcp_changed
        )

    @property
    def only_description_changed(self) -> bool:
        """The pose stands where it stood; only its text changed."""
        return (
            self.kind is DiffKind.CHANGED
            and self.description_changed
            and not self.pose_changed
        )

    @property
    def detail(self) -> str:
        """Short human-readable summary of what moved, for the merge dialog."""
        if self.kind is not DiffKind.CHANGED:
            return ""
        parts = []
        if self.position_delta_mm:
            parts.append(f"{self.position_delta_mm:.1f} mm")
        if self.orientation_delta_rad:
            parts.append(f"{self.orientation_delta_rad:.3f} rad")
        if self.posture_changed:
            parts.append("posture")
        if self.tcp_changed:
            parts.append("TCP")
        if self.description_changed:
            parts.append("description")
        return "  |  ".join(parts)


def _tcp_changed(existing: ExistingPose, incoming: DatasetPose) -> bool:
    """Whether the dataset teaches the pose with another TCP than the stage stored.

    A dataset that states no TCP has nothing to compare, and neither has a stage that
    stored none.
    """
    if existing.tcp is None or not tcp_is_known(incoming):
        return False
    return existing.tcp != incoming.tcp


@dataclass
class RoutineDiff:
    kind: DiffKind
    name: str


@dataclass
class DatasetDiff:
    poses: list[PoseDiff] = field(default_factory=list)
    routines: list[RoutineDiff] = field(default_factory=list)

    def of_kind(self, kind: DiffKind) -> list[PoseDiff]:
        return [diff for diff in self.poses if diff.kind is kind]

    @property
    def has_changes(self) -> bool:
        return any(diff.kind is not DiffKind.UNCHANGED for diff in self.poses) or any(
            diff.kind is not DiffKind.UNCHANGED for diff in self.routines
        )


def pose_key(name: Optional[str], frame: Optional[str]) -> tuple:
    """The identity a pose is matched on: its name within its reference frame."""
    return (frame or "", name or "")


def diff_dataset(
    dataset: GetDatasetResponse,
    existing_poses: list[ExistingPose],
    *,
    frame_world_poses: Optional[dict[str, WSPose]] = None,
    existing_routine_names: Optional[list[str]] = None,
    existing_routine_fingerprints: Optional[dict[str, str]] = None,
) -> DatasetDiff:
    """Compare *dataset* against what is on the stage.

    ``frame_world_poses`` maps a frame identifier to where that frame sits on
    this stage, so an incoming pose can be compared in world coordinates. A frame that is
    missing from the mapping means the incoming pose cannot be compared; it is
    reported as changed, so it replaces its old copy instead of standing beside it.
    ``existing_routine_fingerprints`` holds :func:`routine_fingerprint` of each routine
    the last import carried; a routine without one is only compared by name.
    """
    frames = frame_world_poses or {}
    by_id = {p.dataset_pose: p for p in existing_poses if p.dataset_pose}
    by_key = {
        pose_key(p.name, p.frame): p for p in existing_poses if not p.dataset_pose
    }
    matched: set[int] = set()
    diff = DatasetDiff()

    for incoming in dataset.poses:
        incoming_frame = frame_id_of(incoming.frame)
        existing = by_id.get(incoming.dataset_pose) or by_key.get(
            pose_key(incoming.name, incoming_frame)
        )
        if existing is None:
            diff.poses.append(
                PoseDiff(
                    kind=DiffKind.ADDED,
                    name=incoming.name or "",
                    frame=incoming_frame,
                    incoming=incoming,
                )
            )
            continue
        matched.add(id(existing))

        incoming_world = _incoming_world_pose(incoming, frames)
        if incoming_world is None:
            # The frame is unknown on this stage, so nothing can be compared; the
            # incoming pose replaces the old one rather than doubling it.
            diff.poses.append(
                PoseDiff(
                    kind=DiffKind.CHANGED,
                    name=incoming.name or "",
                    frame=incoming_frame,
                    incoming=incoming,
                    existing=existing,
                )
            )
            continue

        position_delta, orientation_delta = _pose_delta(
            incoming_world, existing.world_pose
        )
        posture_changed = existing.kinematic_configuration != configuration_of(
            incoming.kinematic_configuration
        )
        tcp_changed = _tcp_changed(existing, incoming)
        description_changed = (existing.description or None) != (
            incoming.description or None
        )
        pose_diff = PoseDiff(
            kind=DiffKind.UNCHANGED,
            name=incoming.name or "",
            frame=incoming_frame,
            incoming=incoming,
            existing=existing,
            position_delta_mm=position_delta,
            orientation_delta_rad=orientation_delta,
            posture_changed=posture_changed,
            tcp_changed=tcp_changed,
            description_changed=description_changed,
        )
        if pose_diff.pose_changed or description_changed:
            pose_diff.kind = DiffKind.CHANGED
        diff.poses.append(pose_diff)

    for existing in existing_poses:
        if id(existing) in matched:
            continue
        diff.poses.append(
            PoseDiff(
                kind=DiffKind.REMOVED,
                name=existing.name,
                frame=existing.frame,
                existing=existing,
            )
        )

    diff.routines = _routine_diffs(
        dataset, existing_routine_names or [], existing_routine_fingerprints or {}
    )
    return diff


def _routine_kind(
    routine: CommandRoutine,
    name: str,
    existing: set[str],
    fingerprints: dict[str, str],
) -> DiffKind:
    if name not in existing:
        return DiffKind.ADDED
    # Without a fingerprint from its import nothing says the routine on the stage
    # still is the one of the dataset, so it is offered as changed.
    if fingerprints.get(name) != routine_fingerprint(routine):
        return DiffKind.CHANGED
    return DiffKind.UNCHANGED


def _incoming_world_pose(
    pose: DatasetPose, frames: dict[str, WSPose]
) -> Optional[WSPose]:
    """Where an incoming pose lands on this stage, or ``None`` if its frame is unknown."""
    local = WSPose.from_nova_pose(pose.pose)
    frame_id = frame_id_of(pose.frame)
    if not frame_id:
        return local
    frame = frames.get(frame_id)
    if frame is None:
        return None
    return WSPose(pose=compose_pose(frame.pose, local.pose))


def _pose_delta(incoming: WSPose, existing: WSPose) -> tuple[float, float]:
    """Largest position difference in millimetres, and the angle between orientations."""
    position = max(abs(a - b) for a, b in zip(incoming.pose[:3], existing.pose[:3]))
    orientation = rotvec_angle_between(incoming.pose[3:], existing.pose[3:])
    return position, orientation


def routine_fingerprint(routine: CommandRoutine) -> str:
    """What a routine holds, without the timestamps the server sets on every save."""
    content = routine.to_dict()
    for stamp in ("created_at", "updated_at"):
        content.pop(stamp, None)
    return content_fingerprint(content)


def content_fingerprint(content: dict) -> str:
    """A short text that differs when the JSON *content* differs."""
    encoded = json.dumps(content, sort_keys=True, default=str).encode("utf-8")
    # Only tells two versions apart; nothing is secured by it.
    return hashlib.sha1(encoded, usedforsecurity=False).hexdigest()


def _routine_diffs(
    dataset: GetDatasetResponse,
    existing_names: list[str],
    existing_fingerprints: dict[str, str],
) -> list[RoutineDiff]:
    existing = set(existing_names)
    incoming_names = [r.name or r.command_routine for r in dataset.command_routines]
    diffs = [
        RoutineDiff(
            kind=_routine_kind(routine, name, existing, existing_fingerprints),
            name=name,
        )
        for routine, name in zip(dataset.command_routines, incoming_names)
    ]
    diffs.extend(
        RoutineDiff(kind=DiffKind.REMOVED, name=name)
        for name in existing_names
        if name not in set(incoming_names)
    )
    return diffs

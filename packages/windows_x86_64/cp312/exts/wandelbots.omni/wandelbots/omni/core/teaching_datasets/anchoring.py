"""The frame and the posture every dataset pose states.

A pose names its frame as ``world`` or as a frame of its dataset, and its posture as
``specified`` or ``unspecified``. The server reads nothing into a missing value, so the
extension's optional values are turned into these and back only here.
"""

from __future__ import annotations

from typing import Optional

from wandelbots_api_client.v2.models import (
    AnchoredKinematicConfiguration,
    DatasetFrameReference,
    DatasetPose,
    FrameReference,
    KinematicConfiguration,
    SpecifiedKinematicConfiguration,
    UnspecifiedKinematicConfiguration,
    WorldFrameReference,
)

__all__ = [
    "FLANGE_TCP",
    "UNKNOWN_TCP_KEY",
    "anchored_configuration",
    "configuration_of",
    "frame_id_of",
    "frame_reference",
    "tcp_is_known",
]

#: The TCP NOVA gives every motion group, with no offset from the flange. A pose
#: names it when nothing on the stage says which TCP the pose was taught with.
FLANGE_TCP = "Flange"

#: Metadata key of a pose whose dataset states no TCP, as is the case for every pose
#: of NOVA 26.7 and 26.8. The pose names the flange then only because the 26.9 model
#: needs a TCP, so it is a placeholder and not the choice of whoever taught the pose.
UNKNOWN_TCP_KEY = "isaacsim/tcp_unknown"

_WORLD = "world"
_DATASET_FRAME = "dataset_frame"
_SPECIFIED = "specified"
_UNSPECIFIED = "unspecified"


def tcp_is_known(pose: DatasetPose) -> bool:
    """Whether the dataset says which TCP *pose* was taught with."""
    return UNKNOWN_TCP_KEY not in (pose.metadata or {})


def frame_id_of(reference: Optional[FrameReference]) -> Optional[str]:
    """The dataset frame *reference* names, or None for the world."""
    inner = getattr(reference, "actual_instance", reference)
    if isinstance(inner, DatasetFrameReference):
        return str(inner.frame)
    return None


def frame_reference(frame_id: Optional[str]) -> FrameReference:
    """The reference to the dataset frame *frame_id*, or to the world without one."""
    if frame_id:
        return FrameReference(
            DatasetFrameReference(type=_DATASET_FRAME, frame=frame_id)
        )
    return FrameReference(WorldFrameReference(type=_WORLD))


def configuration_of(
    anchored: Optional[AnchoredKinematicConfiguration],
) -> Optional[KinematicConfiguration]:
    """The kinematic configuration *anchored* specifies, or None if it leaves the
    posture to the planner."""
    inner = getattr(anchored, "actual_instance", anchored)
    if not isinstance(inner, SpecifiedKinematicConfiguration):
        return None
    fields = inner.to_dict()
    fields.pop("type", None)
    return KinematicConfiguration.from_dict(fields)


def anchored_configuration(
    configuration: Optional[KinematicConfiguration],
) -> AnchoredKinematicConfiguration:
    """*configuration* as a posture a pose states, ``unspecified`` without one."""
    if configuration is None:
        return AnchoredKinematicConfiguration(
            UnspecifiedKinematicConfiguration(type=_UNSPECIFIED)
        )
    return AnchoredKinematicConfiguration(
        SpecifiedKinematicConfiguration.from_dict(
            {**configuration.to_dict(), "type": _SPECIFIED}
        )
    )

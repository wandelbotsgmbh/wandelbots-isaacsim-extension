"""Command routine models from the generated client, with the ``type`` tag put back.

The server discriminates ``Blending`` and ``CollisionFreeAlgorithm`` on ``type``, but the
generated models drop it on serialization and a post fails with 422
``union_tag_not_found``. The ``Tagged*`` subclasses add it in :meth:`to_dict`; remove them
once the client emits ``type`` itself.
"""

from __future__ import annotations

from typing import Any, Optional, overload

from wandelbots_api_client.v2.models import (
    Blending,
    IOExpression,
    IOValue,
    BlendingAuto,
    BlendingPosition,
    CollisionFreeAlgorithm,
    Command,
    CommandRoutine,
    DatasetPoseReference,
    DirectionConstraint,
    ExplicitPathMotionCommand,
    GeneratedPathMotionCommand,
    InlinePose,
    JointPositionReference,
    LimitsOverride,
    LocalPoseReference,
    MarkerCommand,
    MidpointInsertionAlgorithm,
    MotionGenerator,
    MotionGroupReference,
    MotionGroupSetup,
    MotionSettings,
    PathType,
    PathTypeCartesianPTP,
    PathTypeCircle,
    PathTypeCubicSpline,
    PathTypeJointPTP,
    PathTypeLine,
    PauseOnIOCommand,
    PoseRef,
    RRTConnectAlgorithm,
    SetIOCommand,
    WaitForIOCommand,
    WaitForTimeCommand,
)

__all__ = [
    "Blending",
    "IOExpression",
    "IOValue",
    "BlendingAuto",
    "BlendingPosition",
    "CollisionFreeAlgorithm",
    "Command",
    "CommandRoutine",
    "DatasetPoseReference",
    "DirectionConstraint",
    "ExplicitPathMotionCommand",
    "GeneratedPathMotionCommand",
    "InlinePose",
    "JointPositionReference",
    "LimitsOverride",
    "LocalPoseReference",
    "MarkerCommand",
    "MidpointInsertionAlgorithm",
    "MotionGenerator",
    "MotionGroupReference",
    "MotionGroupSetup",
    "MotionSettings",
    "PathType",
    "PathTypeCartesianPTP",
    "PathTypeCircle",
    "PathTypeCubicSpline",
    "PathTypeJointPTP",
    "PathTypeLine",
    "PauseOnIOCommand",
    "PoseRef",
    "RRTConnectAlgorithm",
    "SetIOCommand",
    "TaggedBlendingAuto",
    "TaggedBlendingPosition",
    "TaggedMidpointInsertionAlgorithm",
    "TaggedRRTConnectAlgorithm",
    "WaitForIOCommand",
    "WaitForTimeCommand",
    "backfill_blending_name",
    "blending_from_dict",
    "blending_to_dict",
    "is_motion_command",
    "iter_local_pose_ids",
    "limits_override_from_dict",
    "retag_algorithm",
    "retag_blending",
    "retag_routine",
    "unwrap",
]

# The `type` values the server discriminates each union member on. They are not derivable
# from the generated models, which is exactly the gap these subclasses fill.
BLENDING_AUTO_TAG = "blending_auto"
BLENDING_POSITION_TAG = "blending_position"
RRT_CONNECT_TAG = "rrt_connect"
MIDPOINT_INSERTION_TAG = "midpoint_insertion"

_MOTION_COMMAND_TYPE = "motion_command"


class TaggedBlendingAuto(BlendingAuto):
    """``BlendingAuto`` that serializes the ``type`` discriminator the server requires."""

    def to_dict(self) -> dict:
        return {**super().to_dict(), "type": BLENDING_AUTO_TAG}


class TaggedBlendingPosition(BlendingPosition):
    """``BlendingPosition`` that serializes the ``type`` discriminator."""

    def to_dict(self) -> dict:
        return {**super().to_dict(), "type": BLENDING_POSITION_TAG}


class TaggedRRTConnectAlgorithm(RRTConnectAlgorithm):
    """``RRTConnectAlgorithm`` that serializes the ``type`` discriminator."""

    def to_dict(self) -> dict:
        return {**super().to_dict(), "type": RRT_CONNECT_TAG}


class TaggedMidpointInsertionAlgorithm(MidpointInsertionAlgorithm):
    """``MidpointInsertionAlgorithm`` that serializes the ``type`` discriminator."""

    def to_dict(self) -> dict:
        return {**super().to_dict(), "type": MIDPOINT_INSERTION_TAG}


_TAGGED_BY_NAME: dict[str, type[TaggedBlendingAuto] | type[TaggedBlendingPosition]] = {
    "BlendingAuto": TaggedBlendingAuto,
    "BlendingPosition": TaggedBlendingPosition,
}

_BLENDING_POSITION_FIELDS = frozenset(BlendingPosition.model_fields) - {"blending_name"}


def unwrap(value: Any) -> Any:
    """The concrete model inside a generated ``oneOf`` wrapper, or *value* itself."""
    return getattr(value, "actual_instance", value)


@overload
def backfill_blending_name(blending: dict) -> dict: ...


@overload
def backfill_blending_name(blending: None) -> None: ...


@overload
def backfill_blending_name(blending: Optional[dict]) -> Optional[dict]: ...


def backfill_blending_name(blending: Optional[dict]) -> Optional[dict]:
    """Add the ``blending_name`` discriminator to a legacy blending dict.

    Blending settings the command routine planner persisted before the discriminator existed
    have no way to say which variant they are, so it is inferred from the fields
    present: only ``BlendingPosition`` has any of them, ``BlendingAuto`` only ever
    carries ``min_velocity_in_percent``.
    """
    if blending is None or "blending_name" in blending:
        return blending
    name = (
        "BlendingPosition"
        if _BLENDING_POSITION_FIELDS & blending.keys()
        else "BlendingAuto"
    )
    return {**blending, "blending_name": name}


def blending_from_dict(blending: Optional[dict]) -> Optional[Blending]:
    """Parse a persisted blending dict into a wire-ready ``Blending``.

    Tolerates the pre-discriminator form, and always yields a ``Tagged*`` variant so the
    result can be posted as-is.
    """
    if not blending:
        return None
    data = dict(backfill_blending_name(blending))
    # `type` is re-added on serialization; carrying an incoming one through would let a
    # stale value win over the tag the variant actually implies.
    data.pop("type", None)
    variant = _TAGGED_BY_NAME.get(data.get("blending_name", ""))
    if variant is None:
        raise ValueError(f"Unknown blending variant: {data.get('blending_name')!r}")
    return Blending(variant.model_validate(data))


def retag_blending(blending: Optional[Blending]) -> Optional[Blending]:
    """Re-wrap a blending that was *parsed* from a response so it can be sent again.

    Reading a dataset yields plain generated variants, which would serialize without
    ``type``. Routines carried over into a new revision therefore have to go through
    here or the republish is rejected.
    """
    if blending is None:
        return None
    inner = unwrap(blending)
    if isinstance(inner, (TaggedBlendingAuto, TaggedBlendingPosition)):
        return blending
    return blending_from_dict(inner.to_dict())


_TAGGED_ALGORITHMS: dict[
    str, type[TaggedRRTConnectAlgorithm] | type[TaggedMidpointInsertionAlgorithm]
] = {
    "RRTConnectAlgorithm": TaggedRRTConnectAlgorithm,
    "MidpointInsertionAlgorithm": TaggedMidpointInsertionAlgorithm,
}


def retag_algorithm(
    algorithm: Optional[CollisionFreeAlgorithm],
) -> Optional[CollisionFreeAlgorithm]:
    """Re-wrap a collision-free algorithm parsed from a response so it can be sent again."""
    if algorithm is None:
        return None
    inner = unwrap(algorithm)
    if isinstance(inner, (TaggedRRTConnectAlgorithm, TaggedMidpointInsertionAlgorithm)):
        return algorithm
    variant = _TAGGED_ALGORITHMS.get(getattr(inner, "algorithm_name", ""))
    if variant is None:
        raise ValueError(
            f"Unknown algorithm: {getattr(inner, 'algorithm_name', None)!r}"
        )
    # from_dict, not model_validate: to_dict flattens the oneOf ``step_size`` to a bare
    # number, which only from_dict wraps back into its model.
    retagged = variant.from_dict(inner.to_dict())
    if retagged is None:
        raise ValueError(f"Algorithm {inner!r} serialized to nothing")
    return CollisionFreeAlgorithm(retagged)


def retag_routine(routine: CommandRoutine) -> CommandRoutine:
    """Make a routine read back from the server postable again.

    Parsing drops the ``type`` discriminators (see the module docstring), so a routine
    carried into a new revision has to have them put back or the whole publish is
    rejected with a 422 that names a command rather than the carry-over. Mutates in
    place and returns the routine, because the models are the ones about to be sent.
    """
    if routine.default_motion_settings is not None:
        routine.default_motion_settings.blending = retag_blending(
            routine.default_motion_settings.blending
        )
    for wrapped in routine.commands:
        command = unwrap(wrapped)
        settings = getattr(command, "motion_settings", None)
        if settings is not None:
            settings.blending = retag_blending(settings.blending)
        generator = getattr(command, "generator", None)
        if generator is not None:
            generator.algorithm = retag_algorithm(generator.algorithm)
    return routine


def blending_to_dict(blending: Any) -> Optional[dict]:
    """The blending settings as the planner stores them, without the ``type`` tag."""
    inner = unwrap(blending)
    if not isinstance(inner, (BlendingAuto, BlendingPosition)):
        return None
    return {key: value for key, value in inner.to_dict().items() if key != "type"}


def limits_override_from_dict(limits: Optional[dict]) -> Optional[LimitsOverride]:
    """Parse a persisted limits-override dict."""
    if not limits:
        return None
    return LimitsOverride.model_validate(limits)


def is_motion_command(command: Any) -> bool:
    """Whether *command* is one of the two motion command variants."""
    return isinstance(
        unwrap(command), (ExplicitPathMotionCommand, GeneratedPathMotionCommand)
    )


def iter_local_pose_ids(commands: list) -> list[str]:
    """Every ``local_pose`` identifier referenced by *commands*, in order.

    Walks the intermediate poses too - a circle's ``via_pose`` and a cubic spline's
    ``via_points`` are ``PoseRef`` s just like the target. Used to verify that a routine
    only references poses that travel with it.
    """
    pose_ids: list[str] = []

    def collect(ref: Any) -> None:
        inner = unwrap(ref)
        if isinstance(inner, LocalPoseReference):
            pose_ids.append(inner.dataset_pose)

    for command in commands:
        motion = unwrap(command)
        if not is_motion_command(motion):
            continue
        collect(motion.target)
        path_type = unwrap(getattr(motion, "path_type", None))
        if isinstance(path_type, PathTypeCircle):
            collect(path_type.via_pose)
        elif isinstance(path_type, PathTypeCubicSpline):
            for via_point in path_type.via_points or []:
                collect(getattr(unwrap(via_point), "pose", via_point))
    return pose_ids

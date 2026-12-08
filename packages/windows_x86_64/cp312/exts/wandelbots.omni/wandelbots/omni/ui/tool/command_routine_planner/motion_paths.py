"""NOVA motion commands for every path variant the planner offers.

Shared by live planning (from pose items) and the skill export (from stored
pose configs), so both send the same request for the same settings.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    DirectionConstraintConfig,
    PathOptions,
)

# Resolves a pose prim path to its planning pose; None when the prim is gone.
ResolvePose = Callable[[str], wb_v2_models.Pose | None]


class PathBuildError(ValueError):
    """The pose lacks an input its path variant needs, or asks for an unknown variant."""


@dataclass(frozen=True)
class MotionTarget:
    """Everything one motion command needs to know about its target."""

    pose: wb_v2_models.Pose
    motion_type: str
    path_options: PathOptions
    joint_position: list[float] | None = None
    kinematic_configuration: wb_v2_models.KinematicConfiguration | None = None
    blending: wb_v2_models.MotionCommandBlending | None = None
    limits_override: wb_v2_models.LimitsOverride | None = None


def build_motion_command(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.MotionCommand:
    return wb_v2_models.MotionCommand(
        path=build_motion_path(target, resolve_pose),
        blending=target.blending,
        limits_override=target.limits_override,
    )


def build_motion_path(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.MotionCommandPath:
    builder = _PATH_BUILDERS.get(target.motion_type)
    if builder is None:
        raise PathBuildError(f"Unknown motion type '{target.motion_type}'.")
    return wb_v2_models.MotionCommandPath(builder(target, resolve_pose))


def _cartesian_ptp(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.PathCartesianPTP:
    return wb_v2_models.PathCartesianPTP(
        target_pose=target.pose,
        kinematic_configuration=(
            target.kinematic_configuration
            if target.path_options.pin_kinematic_branch
            else None
        ),
        path_definition_name="PathCartesianPTP",
    )


def _line(target: MotionTarget, resolve_pose: ResolvePose) -> wb_v2_models.PathLine:
    return wb_v2_models.PathLine(
        target_pose=target.pose, path_definition_name="PathLine"
    )


def _joint_ptp(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.PathJointPTP:
    if not target.joint_position:
        raise PathBuildError("The joint path needs a selected joint configuration.")
    return wb_v2_models.PathJointPTP(
        target_joint_position=target.joint_position,
        path_definition_name="PathJointPTP",
    )


def _circle(target: MotionTarget, resolve_pose: ResolvePose) -> wb_v2_models.PathCircle:
    via_path = target.path_options.via_pose_prim_path
    via_pose = resolve_pose(via_path) if via_path else None
    if via_pose is None:
        raise PathBuildError("The circle path needs a via pose that still exists.")
    return wb_v2_models.PathCircle(
        via_pose=via_pose,
        target_pose=target.pose,
        path_definition_name="PathCircle",
    )


def _control_path_parameters(options: PathOptions) -> list[float]:
    """The stored parameters, or an even spread when they do not match the control
    poses one to one: a few stored values mixed with filled-in ones could run
    backwards along the spline."""
    count = len(options.control_pose_prim_paths)
    if len(options.control_path_parameters) == count:
        return list(options.control_path_parameters)
    return [(index + 1) / (count + 1) for index in range(count)]


def _cubic_spline(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.PathCubicSpline:
    options = target.path_options
    if not options.control_pose_prim_paths:
        raise PathBuildError("The spline path needs at least one control pose.")
    path_parameters = _control_path_parameters(options)
    parameters = []
    for index, prim_path in enumerate(options.control_pose_prim_paths):
        pose = resolve_pose(prim_path)
        if pose is None:
            raise PathBuildError(f"Control pose {prim_path} no longer exists.")
        parameters.append(
            wb_v2_models.CubicSplineParameter(
                pose=pose, path_parameter=path_parameters[index]
            )
        )
    # The target closes the spline at parameter 1; the previous pose is the
    # implicit start at 0.
    parameters.append(
        wb_v2_models.CubicSplineParameter(pose=target.pose, path_parameter=1.0)
    )
    return wb_v2_models.PathCubicSpline(
        parameters=parameters, path_definition_name="PathCubicSpline"
    )


def _direction_constraint(options: PathOptions) -> wb_v2_models.DirectionConstraint:
    constraint = options.direction_constraint or DirectionConstraintConfig()
    return wb_v2_models.DirectionConstraint(
        world=list(constraint.world),
        tcp=list(constraint.tcp),
        tolerance=constraint.tolerance_deg,
        constraint_name="DirectionConstraint",
    )


def _constrained_cartesian_ptp(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.PathDirectionConstrainedCartesianPTP:
    options = target.path_options
    return wb_v2_models.PathDirectionConstrainedCartesianPTP(
        target_pose=wb_v2_models.ConstrainedPose(
            position=list(target.pose.position or [0.0, 0.0, 0.0]),
            orientation=options.constrained_orientation_deg or 0.0,
        ),
        constraint=_direction_constraint(options),
        # The API discriminator drops the "Path" prefix for the constrained variants.
        path_definition_name="DirectionConstrainedCartesianPTP",
    )


def _constrained_joint_ptp(
    target: MotionTarget, resolve_pose: ResolvePose
) -> wb_v2_models.PathDirectionConstrainedJointPTP:
    if not target.joint_position:
        raise PathBuildError(
            "The constrained joint path needs a selected joint configuration."
        )
    return wb_v2_models.PathDirectionConstrainedJointPTP(
        target_joint_position=target.joint_position,
        constraint=_direction_constraint(target.path_options),
        path_definition_name="DirectionConstrainedJointPTP",
    )


_PATH_BUILDERS = {
    "PathCartesianPTP": _cartesian_ptp,
    "PathLine": _line,
    "PathJointPTP": _joint_ptp,
    "PathCircle": _circle,
    "PathCubicSpline": _cubic_spline,
    "PathDirectionConstrainedCartesianPTP": _constrained_cartesian_ptp,
    "PathDirectionConstrainedJointPTP": _constrained_joint_ptp,
}

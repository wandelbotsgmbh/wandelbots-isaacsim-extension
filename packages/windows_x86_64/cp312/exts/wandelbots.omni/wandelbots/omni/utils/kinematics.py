import asyncio
import math
from dataclasses import dataclass, field

import carb
import numpy as np
import pydantic
import wandelbots_api_client.v2 as wb
import wandelbots_api_client.v2.models as wb_models
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.manipulators import MotionStreamConfiguration
from wandelbots.omni.utils.api import API_ERRORS, get_api_client_from_config
from wandelbots.omni.utils.math import matrix_to_pose, pose_to_matrix

REQUEST_ERRORS = (*API_ERRORS, pydantic.ValidationError)

FULL_TURN = 2.0 * math.pi
AXIS_RANGE_EXCEEDED = "FeedbackAxisRangeExceeded"

BRANCH_WORDS = {
    "FRONT": "Front",
    "BACK": "Back",
    "UP": "Up",
    "DOWN": "Down",
    "FLIP": "Flip",
    "NO_FLIP": "NoFlip",
}


@dataclass
class InverseKinematicsResult:
    joint_configs: list[list[float]] = field(default_factory=list)
    joint_limits: list[tuple[float, float]] = field(default_factory=list)
    kinematic_configurations: list[wb.models.KinematicConfiguration | None] = field(
        default_factory=list
    )


@dataclass
class ConfiguredJointPositionResult:
    joint_position: list[float] | None = None
    failure: str | None = None


# Last tcp pose (world-of-discourse: base-frame [x, y, z, rx, ry, rz]) for which IK
# succeeded, per motion group. Diagnostic aid only — lets a failed IK log how far the
# rejected pose was from one that recently worked.
_last_successful_pose: dict[tuple[str, str, str], list[float]] = {}

# Motion groups for which the solver self-consistency check (below) has already run
# once. Diagnostic aid only — avoids re-checking on every failed frame while dragging.
_solver_self_check_done: set[tuple[str, str, str]] = set()


def mounting_matrix(mounting: wb_models.Pose) -> np.ndarray:
    """The 4x4 matrix of a NOVA mounting ``Pose`` (mm, rotation vector)."""
    if mounting.position is None or mounting.orientation is None:
        raise ValueError("NOVA returned a mounting without position or orientation")
    return pose_to_matrix([*mounting.position, *mounting.orientation])


def base_pose_to_world(
    pose: list[float], mounting: wb_models.Pose | None
) -> list[float]:
    """*pose*, given in the robot's base frame, in the frame NOVA solves in.

    Poses in the scene are read relative to link_0, and link_0 is where the
    mounting ends: the scene already stands the robot on its mount. NOVA's IK
    and planning take poses in the frame the mounting starts from, so a base
    pose sent as it is lands the tool exactly the mounting away from its
    target. *mounting* is a NOVA ``Pose`` (mm, rotation vector); None means
    the two frames coincide.
    """
    if mounting is None:
        return [float(v) for v in pose]
    mount = mounting_matrix(mounting)
    return [float(v) for v in matrix_to_pose(mount @ pose_to_matrix(list(pose)))]


def _pose_delta(pose_a: list[float], pose_b: list[float]) -> tuple[float, float]:
    """Position delta (mm, L2) and orientation delta (rad, L2) between two [x,y,z,rx,ry,rz] poses."""
    position_delta = math.sqrt(
        sum((a - b) ** 2 for a, b in zip(pose_a[:3], pose_b[:3]))
    )
    orientation_delta = math.sqrt(
        sum((a - b) ** 2 for a, b in zip(pose_a[3:], pose_b[3:]))
    )
    return position_delta, orientation_delta


def joint_config_signs(
    config: list[float],
    joint_limits: list[tuple[float, float]] | None = None,
) -> str:
    """Signs of joints 1, 3, 5 (indices 0, 2, 4) as a compact string, e.g. '++-'.

    Fallback label for models without kinematic branch calculation. When
    joint_limits are supplied, comparison is made against the range midpoint
    (lower + upper) / 2 rather than 0.
    """

    def _midpoint(joint_idx: int) -> float:
        if not joint_limits or joint_idx >= len(joint_limits):
            return 0.0
        lower, upper = joint_limits[joint_idx]
        return (lower + upper) / 2.0

    return "".join(
        "+" if config[joint_idx] >= _midpoint(joint_idx) else "-"
        for joint_idx in [0, 2, 4]
        if joint_idx < len(config)
    )


def _enum_value(value: object) -> str:
    return str(getattr(value, "value", value))


def _branch_key(branch: wb.models.KinematicBranch) -> tuple[str, str, str]:
    return (
        _enum_value(branch.shoulder_branch),
        _enum_value(branch.elbow_branch),
        _enum_value(branch.wrist_branch),
    )


def axis_turns(
    configuration: wb.models.KinematicConfiguration | None,
) -> dict[int, int]:
    """Whole revolutions each axis window is offset from [-pi, pi], keyed by axis index."""
    if configuration is None or not configuration.axis_ranges:
        return {}
    turns: dict[int, int] = {}
    for axis_range in configuration.axis_ranges:
        lower = axis_range.range.lower_limit if axis_range.range else None
        if lower is None:
            continue
        turns[axis_range.axis] = round((lower + math.pi) / FULL_TURN)
    return turns


def kinematic_configuration_label(
    configuration: wb.models.KinematicConfiguration | None,
    fallback: str,
) -> str:
    """Human readable branch, e.g. 'Front Down NoFlip' or 'Front Down Flip J4 +1'."""
    if configuration is None or configuration.kinematic_branch is None:
        return fallback
    words = [
        BRANCH_WORDS.get(value, value.title())
        for value in _branch_key(configuration.kinematic_branch)
    ]
    words.extend(
        f"J{axis + 1} {turn:+d}"
        for axis, turn in sorted(axis_turns(configuration).items())
        if turn != 0
    )
    return " ".join(words)


def kinematic_configurations_match(
    first: wb.models.KinematicConfiguration | None,
    second: wb.models.KinematicConfiguration | None,
    include_turns: bool,
) -> bool:
    if first is None or second is None:
        return False
    if first.kinematic_branch is None or second.kinematic_branch is None:
        return False
    if _branch_key(first.kinematic_branch) != _branch_key(second.kinematic_branch):
        return False
    return not include_turns or axis_turns(first) == axis_turns(second)


def joint_values_match(
    first: list[float], second: list[float], tolerance: float = 1e-4
) -> bool:
    """Whether two joint vectors are equal within a per-joint tolerance in radians."""
    return len(first) == len(second) and all(
        abs(a - b) < tolerance for a, b in zip(first, second)
    )


def find_joint_values_index(
    joint_configs: list[list[float]],
    joint_values: list[float],
    tolerance: float = 1e-4,
) -> int | None:
    """Index of the solution equal to *joint_values* within a per-joint tolerance."""
    for index, config in enumerate(joint_configs):
        if joint_values_match(config, joint_values, tolerance):
            return index
    return None


def find_preferred_configuration_index(
    joint_configs: list[list[float]],
    kinematic_configurations: list[wb.models.KinematicConfiguration | None],
    preferred_joint_values: list[float] | None,
    preferred_configuration: wb.models.KinematicConfiguration | None,
) -> int | None:
    """Same branch and turns first, then same branch, then the exact joint vector."""
    if preferred_configuration is not None:
        for include_turns in (True, False):
            for index, configuration in enumerate(kinematic_configurations):
                if kinematic_configurations_match(
                    configuration, preferred_configuration, include_turns
                ):
                    return index
    if preferred_joint_values is None:
        return None
    return find_joint_values_index(joint_configs, preferred_joint_values)


def weighted_joint_distance(joints_a: list[float], joints_b: list[float]) -> float:
    """Weighted L2 distance with base joints counting exponentially more than wrist joints."""
    num_joints = len(joints_a)
    weights = [2 ** (num_joints - 1 - i) for i in range(num_joints)]
    return math.sqrt(
        sum(
            weight * (val_a - val_b) ** 2
            for weight, val_a, val_b in zip(weights, joints_a, joints_b)
        )
    )


def sort_joint_configs_by_proximity(
    joint_configs: list[list[float]],
    reference: list[float] | None,
) -> list[list[float]]:
    """Sort by weighted distance so base-joint deviations outweigh wrist deviations.

    Weight for joint i (0 = base): 2^(n-1-i), e.g. [32, 16, 8, 4, 2, 1] for 6-DOF.
    """
    if not reference or not joint_configs:
        return list(joint_configs)

    return sorted(
        joint_configs, key=lambda config: weighted_joint_distance(config, reference)
    )


def padded_kinematic_configurations(
    kinematic_configurations: list[wb.models.KinematicConfiguration | None] | None,
    count: int,
) -> list[wb.models.KinematicConfiguration | None]:
    """Configurations aligned to *count* solutions; missing entries become None."""
    configurations = list(kinematic_configurations or [])[:count]
    configurations.extend([None] * (count - len(configurations)))
    return configurations


def solution_label(
    index: int,
    joint_configs: list[list[float]],
    kinematic_configurations: list[wb.models.KinematicConfiguration | None],
    joint_limits: list[tuple[float, float]] | None = None,
) -> str:
    """Numbered label of one IK solution, e.g. '2 Front Down NoFlip'."""
    fallback = joint_config_signs(joint_configs[index], joint_limits)
    label = kinematic_configuration_label(kinematic_configurations[index], fallback)
    return f"{index + 1} {label}"


def kinematic_configurations_to_dicts(
    configurations: list[wb.models.KinematicConfiguration | None],
) -> list[dict | None]:
    return [
        configuration.to_dict() if configuration is not None else None
        for configuration in configurations
    ]


def kinematic_configurations_from_dicts(
    serialized: list[dict | None] | None,
) -> list[wb.models.KinematicConfiguration | None]:
    return [
        wb.models.KinematicConfiguration.from_dict(entry) if entry else None
        for entry in serialized or []
    ]


def sort_solutions_by_proximity(
    joint_configs: list[list[float]],
    kinematic_configurations: list[wb.models.KinematicConfiguration | None] | None,
    reference: list[float] | None,
) -> tuple[list[list[float]], list[wb.models.KinematicConfiguration | None]]:
    """Lockstep variant of sort_joint_configs_by_proximity keeping configurations aligned."""
    configurations = padded_kinematic_configurations(
        kinematic_configurations, len(joint_configs)
    )
    if not reference or not joint_configs:
        return list(joint_configs), configurations
    order = sorted(
        range(len(joint_configs)),
        key=lambda index: weighted_joint_distance(joint_configs[index], reference),
    )
    return [joint_configs[i] for i in order], [configurations[i] for i in order]


def format_error_feedback(result_inner: object) -> str:
    if result_inner is None:
        return (
            "Planning response did not match any known result schema "
            "(JointTrajectory or PlanTrajectoryFailedResponse). This may indicate a "
            "version mismatch between the installed wandelbots-api-client and the "
            "NOVA server."
        )
    feedback = getattr(result_inner, "error_feedback", None)
    if feedback is None:
        return f"{type(result_inner).__name__} response contained no error feedback: {result_inner!r}"

    actual = getattr(feedback, "actual_instance", feedback)
    name = getattr(actual, "error_feedback_name", None) or type(actual).__name__
    parts = [name]

    if hasattr(actual, "invalid_tcp_pose") and actual.invalid_tcp_pose:
        pose = actual.invalid_tcp_pose
        pos = list(pose.position) if pose.position else None
        parts.append(f"pose.position={pos}")
    if hasattr(actual, "joint_index") and actual.joint_index is not None:
        parts.append(f"joint_index={actual.joint_index}")

    return " | ".join(parts)


async def fetch_kinematic_configurations(
    kinematics_api: wb.KinematicsApi,
    cell: str,
    motion_group_model: str,
    joint_configs: list[list[float]],
) -> list[wb.models.KinematicConfiguration | None]:
    """Branch and turn per solution; None entries when the model has no branch calculation."""
    if not joint_configs:
        return []
    try:
        response = await kinematics_api.get_kinematic_configuration(
            cell=cell,
            get_kinematic_configuration_request=wb.models.GetKinematicConfigurationRequest(
                motion_group_model=motion_group_model,
                joint_positions=joint_configs,
            ),
        )
    except REQUEST_ERRORS as error:
        carb.log_verbose(
            f"Kinematic configurations unavailable for {motion_group_model}: {error}"
        )
        return [None] * len(joint_configs)
    configurations: list[wb.models.KinematicConfiguration | None] = list(
        response.kinematic_configurations or []
    )
    if len(configurations) != len(joint_configs):
        carb.log_warn(
            f"Kinematic configuration count {len(configurations)} does not match "
            f"{len(joint_configs)} IK solutions for {motion_group_model}"
        )
        return [None] * len(joint_configs)
    return configurations


async def _resolve_description(
    api_client: wb.ApiClient,
    stream_config: MotionStreamConfiguration,
    description: wb.models.MotionGroupDescription | None,
) -> wb.models.MotionGroupDescription:
    if description is not None:
        return description
    return await wb.MotionGroupApi(api_client).get_motion_group_description(
        cell=stream_config.cell,
        controller=stream_config.controller,
        motion_group=stream_config.motion_group,
    )


def _joint_position_limits(
    description: wb.models.MotionGroupDescription,
) -> list | None:
    operation_limits = getattr(description, "operation_limits", None)
    joint_limits = operation_limits.auto_limits if operation_limits else None
    return [joint.position for joint in joint_limits.joints] if joint_limits else None


def _limit_pairs(joint_position_limits: list | None) -> list[tuple[float, float]]:
    if not joint_position_limits:
        return []
    return [
        (
            limit.lower_limit if limit and limit.lower_limit is not None else 0.0,
            limit.upper_limit if limit and limit.upper_limit is not None else 0.0,
        )
        for limit in joint_position_limits
    ]


def _nova_tcp_offset(tcp_offset: WSPose | None) -> wb.models.Pose | None:
    # None means flange in the request; never call to_nova_pose() on a missing offset.
    return tcp_offset.to_nova_pose() if tcp_offset is not None else None


async def fetch_joint_configs_for_pose(
    stream_config: MotionStreamConfiguration,
    pose: WSPose,
    tcp_offset: WSPose | None,
    preferred_joint_values: list[float] | None = None,
    collision_setups: dict | None = None,
    description: wb.models.MotionGroupDescription | None = None,
    mounting_override: wb.models.Pose | None = None,
    diagnostics: bool = True,
) -> InverseKinematicsResult:
    """Batched IK for one pose.

    ``diagnostics=False`` skips the failure-analysis extras on an unsolved
    pose (unclamped retry, solver self-check, last-good-pose delta warning) —
    use it for high-frequency callers like the live IK tool, where an
    unreachable pose is an expected state, not an anomaly to investigate.
    """
    api_config = stream_config.get_api_configuration()

    async with get_api_client_from_config(api_config) as api_client:
        try:
            description = await _resolve_description(
                api_client, stream_config, description
            )
            # The description can be incomplete while the motion group is still
            # being configured (motion_group_model is None); IK cannot run then.
            if not getattr(description, "motion_group_model", None):
                carb.log_warn(
                    "IK skipped: motion group description not ready "
                    "(no motion_group_model). Try again in a moment."
                )
                return InverseKinematicsResult()

            joint_position_limits = _joint_position_limits(description)
            effective_mounting = (
                mounting_override
                if mounting_override is not None
                else description.mounting
            )

            world_pose = base_pose_to_world(pose.pose, effective_mounting)
            nova_pose = WSPose(pose=world_pose).to_nova_pose()
            nova_tcp_offset = _nova_tcp_offset(tcp_offset)

            # Without an explicit preference (e.g. no joint config picked yet for
            # this ghost pose), bias the IK solution toward the robot's current
            # joint position instead of leaving it unconstrained.
            reference_joint_position = preferred_joint_values
            if reference_joint_position is None:
                try:
                    current_state = await wb.MotionGroupApi(
                        api_client
                    ).get_current_motion_group_state(
                        cell=stream_config.cell,
                        controller=stream_config.controller,
                        motion_group=stream_config.motion_group,
                    )
                    reference_joint_position = list(current_state.joint_position)
                except API_ERRORS as state_error:
                    carb.log_verbose(
                        f"Could not fetch current motion group state for IK "
                        f"reference: {state_error}"
                    )

            ik_request = wb.models.InverseKinematicsRequest(
                motion_group_model=description.motion_group_model,
                joint_position_limits=joint_position_limits,
                tcp_poses=[nova_pose],
                tcp_offset=nova_tcp_offset,
                mounting=effective_mounting,
                collision_setups=collision_setups,
                reference_joint_position=reference_joint_position,
            )
            carb.log_info(
                f"IK request (cell={stream_config.cell}): {ik_request.to_dict()}"
            )

            kinematics_api = wb.KinematicsApi(api_client)
            response = await kinematics_api.inverse_kinematics(
                cell=stream_config.cell,
                inverse_kinematics_request=ik_request,
            )
            carb.log_info(f"IK response: {response.to_dict()}")

            joints = response.joints[0] if response.joints else []

            # Multi-seed fallback. The Generic IK solver is local and seeded from
            # reference_joint_position, so a poorly-conditioned seed — e.g. the arm
            # parked fully extended / near-singular — makes it miss solutions that
            # genuinely exist within limits. When the primary seed finds nothing,
            # retry with a spread of well-conditioned seeds derived from the joint
            # limits (mid-range, plus base-joint rotations to escape orientation-
            # dependent local minima). The retries run CONCURRENTLY (one request
            # of wall-clock, cheap enough for the live tool), and the solutions
            # of every succeeding seed are unioned so callers can offer distinct
            # IK branches instead of a single local answer.
            if not joints and joint_position_limits:
                midpoint = [
                    (limit.lower_limit + limit.upper_limit) / 2.0
                    if limit
                    and limit.lower_limit is not None
                    and limit.upper_limit is not None
                    else 0.0
                    for limit in joint_position_limits
                ]
                fallback_seeds = [midpoint]
                for base_angle in (-2.0, -1.0, 1.0, 2.0, 3.0):
                    seed = list(midpoint)
                    seed[0] = base_angle
                    fallback_seeds.append(seed)

                async def _retry_with_seed(
                    seed: list[float],
                ) -> wb_models.InverseKinematicsResponse:
                    return await wb.KinematicsApi(api_client).inverse_kinematics(
                        cell=stream_config.cell,
                        inverse_kinematics_request=wb.models.InverseKinematicsRequest(
                            motion_group_model=description.motion_group_model,
                            joint_position_limits=joint_position_limits,
                            tcp_poses=[nova_pose],
                            tcp_offset=nova_tcp_offset,
                            mounting=effective_mounting,
                            collision_setups=collision_setups,
                            reference_joint_position=seed,
                        ),
                    )

                retries = await asyncio.gather(
                    *(_retry_with_seed(seed) for seed in fallback_seeds),
                    return_exceptions=True,
                )
                merged: list[list[float]] = []
                seen: set[tuple] = set()
                for retry in retries:
                    if isinstance(retry, BaseException):
                        carb.log_verbose(f"IK fallback seed failed: {retry}")
                        continue
                    for solution in retry.joints[0] if retry.joints else []:
                        key = tuple(round(float(v), 3) for v in solution)
                        if key not in seen:
                            seen.add(key)
                            merged.append(list(solution))
                if merged:
                    carb.log_info(
                        "IK: primary seed found no solution; parallel multi-seed "
                        f"fallback found {len(merged)} distinct config(s)."
                    )
                    joints = merged

            mg_key = (
                stream_config.cell,
                stream_config.controller,
                stream_config.motion_group,
            )
            requested_pose = list(world_pose)
            if joints:
                _last_successful_pose[mg_key] = requested_pose
            elif diagnostics:
                last_good = _last_successful_pose.get(mg_key)
                if last_good is not None:
                    position_delta, orientation_delta = _pose_delta(
                        requested_pose, last_good
                    )
                    carb.log_warn(
                        "IK found no solution; delta from last successful pose for "
                        f"this motion group: position={position_delta:.1f}mm, "
                        f"orientation={orientation_delta:.3f}rad "
                        f"(last successful pose: {last_good})"
                    )

                # Diagnostic-only: does dropping the auto-mode joint limits change
                # the outcome? Never used for the returned result — just tells us
                # whether "unreachable" means "outside auto_limits" or "unreachable
                # regardless of limits".
                if joint_position_limits:
                    try:
                        unclamped_response = await wb.KinematicsApi(
                            api_client
                        ).inverse_kinematics(
                            cell=stream_config.cell,
                            inverse_kinematics_request=wb.models.InverseKinematicsRequest(
                                motion_group_model=ik_request.motion_group_model,
                                tcp_poses=ik_request.tcp_poses,
                                tcp_offset=ik_request.tcp_offset,
                                mounting=ik_request.mounting,
                                collision_setups=ik_request.collision_setups,
                                reference_joint_position=ik_request.reference_joint_position,
                            ),
                        )
                        if unclamped_response.joints and unclamped_response.joints[0]:
                            carb.log_warn(
                                "IK diagnostic: pose IS reachable without "
                                "joint_position_limits — auto_limits are likely why "
                                "the constrained request failed."
                            )
                        else:
                            carb.log_warn(
                                "IK diagnostic: pose has no solution even without "
                                "joint_position_limits — genuinely unreachable for "
                                "this motion group/TCP, not a limits issue."
                            )
                    except Exception as diag_error:
                        carb.log_verbose(
                            f"IK diagnostic (unclamped retry) failed: {diag_error}"
                        )

                # Diagnostic-only, one-shot per motion group: can the solver
                # reproduce the robot's OWN current flange pose? That pose is
                # reachable by definition (the robot is already there), so if this
                # fails too, IK is broken for this motion group/model regardless of
                # target — a backend/model-config issue, not a specific-pose one.
                if mg_key not in _solver_self_check_done:
                    _solver_self_check_done.add(mg_key)
                    try:
                        current_state_check = await wb.MotionGroupApi(
                            api_client
                        ).get_current_motion_group_state(
                            cell=stream_config.cell,
                            controller=stream_config.controller,
                            motion_group=stream_config.motion_group,
                        )
                        if current_state_check.flange_pose is not None:
                            self_check_response = await wb.KinematicsApi(
                                api_client
                            ).inverse_kinematics(
                                cell=stream_config.cell,
                                inverse_kinematics_request=wb.models.InverseKinematicsRequest(
                                    motion_group_model=ik_request.motion_group_model,
                                    tcp_poses=[current_state_check.flange_pose],
                                    tcp_offset=None,
                                    mounting=ik_request.mounting,
                                    reference_joint_position=list(
                                        current_state_check.joint_position
                                    ),
                                ),
                            )
                            if (
                                self_check_response.joints
                                and self_check_response.joints[0]
                            ):
                                carb.log_verbose(
                                    "IK diagnostic: solver reproduces the robot's "
                                    "own current flange pose — solver itself is "
                                    "functioning for this motion group."
                                )
                            else:
                                carb.log_error(
                                    "IK diagnostic: solver could NOT reproduce the "
                                    "robot's own current flange pose — IK appears "
                                    "broken for this motion group/model regardless "
                                    "of target, likely a backend kinematic-model "
                                    "issue rather than an unreachable pose."
                                )
                    except Exception as self_check_error:
                        carb.log_verbose(
                            f"IK diagnostic (self-consistency check) failed: {self_check_error}"
                        )

            configurations = await fetch_kinematic_configurations(
                kinematics_api,
                stream_config.cell,
                description.motion_group_model,
                joints,
            )
        except REQUEST_ERRORS as error:
            carb.log_warn(f"IK fetch failed: {error}")
            return InverseKinematicsResult()

    joints, configurations = sort_solutions_by_proximity(
        joints, configurations, reference_joint_position
    )
    return InverseKinematicsResult(
        joint_configs=joints,
        joint_limits=_limit_pairs(joint_position_limits),
        kinematic_configurations=configurations,
    )


#: What the step size field starts at. NOVA's own value, read from the API
#: model rather than copied in here.
DEFAULT_STEP_SIZE: float = wb_models.RRTConnectAlgorithm.model_fields[
    "max_step_size"
].default

#: Our own floor, not NOVA's: below this the search stops advancing.
MIN_STEP_SIZE: float = 0.01


def clamp_step_size(step_size: float | None) -> float | None:
    """The step size collision-free planning can use, None to leave it adaptive.

    inf and nan reach this from hand-edited configs and from float(), which
    reads "inf" and "1e309" as numbers. Neither can size a search step, so
    they fall back to adaptive rather than into a request or a saved config.
    """
    if step_size is None or not math.isfinite(step_size):
        return None
    return max(MIN_STEP_SIZE, step_size)


def rrt_connect_fields(max_iterations: int, step_size: float | None = None) -> dict:
    """Constructor fields for an RRT-Connect search.

    A *step_size* of None leaves the search to size its own steps. A value
    fixes the step, and the superseded ``adaptive_step_size`` and
    ``max_step_size`` are set to match it: the client serialises their
    defaults either way, so setting ``step_size`` alone would send an adaptive
    setting alongside the fixed one and leave the server free to pick either.

    Returned as fields rather than a finished model because a published command
    routine needs the tagged subclass that carries the ``type`` discriminator.
    """
    fields = {
        "max_iterations": max_iterations,
        "algorithm_name": "RRTConnectAlgorithm",
    }
    if step_size is not None:
        fields["step_size"] = wb_models.RRTConnectAlgorithmStepSize(step_size)
        fields["adaptive_step_size"] = False
        fields["max_step_size"] = step_size
    return fields


def build_collision_free_algorithm(
    max_iterations: int, step_size: float | None = None
) -> wb_models.CollisionFreeAlgorithm:
    """RRT-Connect settings for collision-free planning and for skill export."""
    return wb_models.CollisionFreeAlgorithm(
        wb_models.RRTConnectAlgorithm(**rrt_connect_fields(max_iterations, step_size))
    )


class Kinematics:
    """Batched kinematic queries for one cell. The caller owns *api_client*."""

    def __init__(self, api_client: wb.ApiClient, cell: str) -> None:
        self._api_client = api_client
        self._api = wb.KinematicsApi(api_client)
        self._cell = cell

    @property
    def api_client(self) -> wb.ApiClient:
        return self._api_client

    @property
    def cell(self) -> str:
        return self._cell

    async def configurations_for_joints(
        self, motion_group_model: str, joint_positions: list[list[float]]
    ) -> list[wb_models.KinematicConfiguration] | None:
        """Kinematic configuration per joint position, or None if the model has none.

        NOVA computes the branch only for 6-axis robots with a spherical or offset wrist
        and answers 422 for anything else, such as a 7-axis robot or one on a track.
        """
        if not joint_positions:
            return []
        request = wb_models.GetKinematicConfigurationRequest(
            motion_group_model=motion_group_model,
            joint_positions=joint_positions,
        )
        try:
            response = await self._api.get_kinematic_configuration(
                cell=self._cell, get_kinematic_configuration_request=request
            )
        except ApiException as exc:
            if exc.status == 422:
                carb.log_info(
                    f"Motion group model '{motion_group_model}' does not support "
                    "kinematic branch calculation; poses will not carry a kinematic "
                    "configuration."
                )
                return None
            raise
        return list(response.kinematic_configurations or [])

    async def joints_for_poses(
        self,
        motion_group_model: str,
        configured_poses: list[wb_models.ConfiguredPose],
        *,
        tcp_offset: wb_models.Pose | None = None,
        mounting: wb_models.Pose | None = None,
    ) -> list[list[float]] | None:
        """Joint values per configured pose, or None if they could not be resolved.

        An unreachable pose is logged, not raised: it is a problem with one pose, not
        a broken import.
        """
        if not configured_poses:
            return []
        request = wb_models.ConfiguredPoseInverseRequest(
            motion_group_model=motion_group_model,
            tcp_poses=configured_poses,
            tcp_offset=tcp_offset,
            mounting=mounting,
        )
        try:
            response = await self._api.configured_pose_inverse(
                cell=self._cell, configured_pose_inverse_request=request
            )
        except ApiException as exc:
            carb.log_warn(f"Inverse kinematics for taught poses failed: {exc}")
            return None

        resolved = getattr(response.response, "actual_instance", None)
        if isinstance(resolved, list):
            return [list(joints) for joints in resolved]

        carb.log_warn(
            "Inverse kinematics could not resolve the taught poses: "
            f"{getattr(resolved, 'feedbacks', resolved)}"
        )
        return None

    async def poses_for_joints(
        self,
        motion_group_model: str,
        joint_positions: list[list[float]],
        *,
        tcp_offset: wb_models.Pose | None = None,
        mounting: wb_models.Pose | None = None,
    ) -> list[WSPose] | None:
        """TCP pose per joint position, or None if forward kinematics failed."""
        if not joint_positions:
            return []
        request = wb_models.ForwardKinematicsRequest(
            motion_group_model=motion_group_model,
            joint_positions=joint_positions,
            tcp_offset=tcp_offset,
            mounting=mounting,
        )
        try:
            response = await self._api.forward_kinematics(
                cell=self._cell, forward_kinematics_request=request
            )
        except ApiException as exc:
            carb.log_warn(f"Forward kinematics failed: {exc}")
            return None
        return [WSPose.from_nova_pose(pose) for pose in (response.tcp_poses or [])]


def _feedback_names(failed_response: object) -> set[str]:
    names: set[str] = set()
    for feedback in getattr(failed_response, "feedbacks", None) or []:
        error_feedback = getattr(feedback, "error_feedback", None)
        actual = getattr(error_feedback, "actual_instance", error_feedback)
        name = getattr(actual, "error_feedback_name", None)
        if name:
            names.add(_enum_value(name))
    return names


def _unwrap_configured_pose_inverse(
    response: wb.models.ConfiguredPoseInverseResponse,
) -> ConfiguredJointPositionResult:
    actual = getattr(response.response, "actual_instance", response.response)
    if isinstance(actual, list):
        if actual and actual[0]:
            return ConfiguredJointPositionResult(joint_position=list(actual[0]))
        return ConfiguredJointPositionResult(failure="no joint position returned")
    feedbacks = getattr(actual, "feedbacks", None) or []
    failure = " | ".join(format_error_feedback(feedback) for feedback in feedbacks)
    return ConfiguredJointPositionResult(failure=failure or "no solution")


async def _configured_pose_inverse(
    kinematics_api: wb.KinematicsApi,
    cell: str,
    request: wb.models.ConfiguredPoseInverseRequest,
) -> tuple[ConfiguredJointPositionResult, set[str]]:
    response = await kinematics_api.configured_pose_inverse(
        cell=cell, configured_pose_inverse_request=request
    )
    actual = getattr(response.response, "actual_instance", response.response)
    return _unwrap_configured_pose_inverse(response), _feedback_names(actual)


async def resolve_configured_joint_position(
    stream_config: MotionStreamConfiguration,
    pose: WSPose,
    tcp_offset: WSPose | None,
    configuration: wb.models.KinematicConfiguration,
    collision_setups: dict | None = None,
    description: wb.models.MotionGroupDescription | None = None,
    mounting_override: wb.models.Pose | None = None,
) -> ConfiguredJointPositionResult:
    """Joint position of *pose* in the requested kinematic configuration.

    *pose* is relative to link_0 like every taught pose and is sent the way
    ``fetch_joint_configs_for_pose`` sends it: moved into the frame the
    mounting starts from, paired with that mounting. The stored turn windows
    are tried first; when they cannot be met at this pose the branch alone is
    requested so the robot still ends up in the chosen arm shape.
    """
    api_config = stream_config.get_api_configuration()

    async with get_api_client_from_config(api_config) as api_client:
        try:
            description = await _resolve_description(
                api_client, stream_config, description
            )
            if not getattr(description, "motion_group_model", None):
                return ConfiguredJointPositionResult(
                    failure="motion group description not ready"
                )
            kinematics_api = wb.KinematicsApi(api_client)
            effective_mounting = (
                mounting_override
                if mounting_override is not None
                else description.mounting
            )
            nova_pose = WSPose(
                pose=base_pose_to_world(pose.pose, effective_mounting)
            ).to_nova_pose()

            def _request(
                requested: wb.models.KinematicConfiguration,
            ) -> wb.models.ConfiguredPoseInverseRequest:
                return wb.models.ConfiguredPoseInverseRequest(
                    motion_group_model=description.motion_group_model,
                    tcp_poses=[
                        wb.models.ConfiguredPose(
                            pose=nova_pose,
                            kinematic_configuration=requested,
                        )
                    ],
                    tcp_offset=_nova_tcp_offset(tcp_offset),
                    mounting=effective_mounting,
                    joint_position_limits=_joint_position_limits(description),
                    collision_setups=collision_setups,
                )

            result, feedback_names = await _configured_pose_inverse(
                kinematics_api, stream_config.cell, _request(configuration)
            )
            if AXIS_RANGE_EXCEEDED in feedback_names and configuration.axis_ranges:
                branch_only = wb.models.KinematicConfiguration(
                    kinematic_branch=configuration.kinematic_branch
                )
                result, _ = await _configured_pose_inverse(
                    kinematics_api, stream_config.cell, _request(branch_only)
                )
        except REQUEST_ERRORS as error:
            carb.log_warn(f"Configured pose inverse failed: {error}")
            return ConfiguredJointPositionResult(failure=str(error))
    return result

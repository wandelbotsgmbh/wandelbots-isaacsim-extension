from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Callable, TypeGuard

import carb
import wandelbots_api_client.v2 as wb
import wandelbots_api_client.v2.models as wb_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.manipulators import MotionStreamConfiguration
from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config
from wandelbots.omni.utils.kinematics import (
    format_error_feedback,
)


# The planning endpoint takes whole motion commands, not bare path definitions.
MotionCommand = wb_models.MotionCommand


@dataclass(frozen=True)
class PlanSuccess:
    joint_trajectory: wb_models.JointTrajectory
    # Joint configurations the collision-free planner inserted between the
    # user's poses to route around obstacles. None for motion-type planning.
    via_joint_positions: list[list[float]] | None = None


@dataclass(frozen=True)
class PlanFailure:
    error: str
    # The configuration the planner reported as violating, else the last
    # reachable waypoint before the error. Drives the red robot ghost.
    failed_joint_position: list[float] | None = None
    # Waypoints from the start joint position up to the error.
    partial_joint_positions: list[list[float]] | None = None
    error_location_on_trajectory: float | None = None
    segment_index: int | None = None


PlanResult = PlanSuccess | PlanFailure


async def get_motion_group_pose(
    motion_stream_config: MotionStreamConfiguration,
    tcp_offset: wb_models.TcpOffset,
) -> tuple[WSPose, list[float | int]]:
    async with motion_stream_config.get_api_client() as api:
        motion_group_description = await wb.MotionGroupApi(
            api
        ).get_motion_group_description(
            cell=motion_stream_config.cell,
            controller=motion_stream_config.controller,
            motion_group=motion_stream_config.motion_group,
        )

        motion_group_state = await wb.MotionGroupApi(
            api
        ).get_current_motion_group_state(
            cell=motion_stream_config.cell,
            controller=motion_stream_config.controller,
            motion_group=motion_stream_config.motion_group,
        )

        motion_group_pose = (
            await wb.KinematicsApi(api).forward_kinematics(
                cell=motion_stream_config.cell,
                forward_kinematics_request=wb_models.ForwardKinematicsRequest(
                    motion_group_model=motion_group_description.motion_group_model,
                    joint_positions=[motion_group_state.joint_position],
                    tcp_offset=tcp_offset.pose,
                    mounting=motion_group_description.mounting,
                ),
            )
        ).tcp_poses[0]

        position = motion_group_pose.position
        orientation = motion_group_pose.orientation
        if position is None or orientation is None:
            raise ValueError(
                "Forward kinematics returned a pose without position or orientation"
            )

        return WSPose(
            pose=[*position[:3], *orientation[:3]]
        ), motion_group_state.joint_position


async def get_tcp_offset_by_name(
    motion_stream_config: MotionStreamConfiguration, tcp_name: str
) -> wb_models.TcpOffset | None:
    async with get_api_client_from_config(
        motion_stream_config.get_api_configuration()
    ) as api:
        motion_group_description = await wb.MotionGroupApi(
            api
        ).get_motion_group_description(
            cell=motion_stream_config.cell,
            controller=motion_stream_config.controller,
            motion_group=motion_stream_config.motion_group,
        )

        for tcp_id, tcp_offset in (motion_group_description.tcps or {}).items():
            if tcp_id == tcp_name:
                return tcp_offset
    return None


async def pose_to_joint_positions(
    motion_stream_configuration: MotionStreamConfiguration,
    tcp_offset: wb_models.TcpOffset,
    target_pose: WSPose,
) -> list[list[list[float | int]]]:
    async with get_api_client_from_config(
        motion_stream_configuration.get_api_configuration()
    ) as api:
        motion_group_description: wb_models.MotionGroupDescription = (
            await wb.MotionGroupApi(api).get_motion_group_description(
                cell=motion_stream_configuration.cell,
                controller=motion_stream_configuration.controller,
                motion_group=motion_stream_configuration.motion_group,
            )
        )

        global_limits = motion_group_description.operation_limits.auto_limits
        motion_group_setup = wb_models.MotionGroupSetup(
            motion_group_model=motion_group_description.motion_group_model,
            tcp_offset=tcp_offset.pose,
            cycle_time=8,
            global_limits=global_limits,
        )

        joint_limits = (global_limits.joints or []) if global_limits else []
        position_limits = [joint.position for joint in joint_limits if joint.position]

        kinematics_api = wb.KinematicsApi(api)
        inverse_kinematic_request = wb_models.InverseKinematicsRequest(
            tcp_poses=[target_pose.to_nova_pose()],
            motion_group_model=motion_group_setup.motion_group_model,
            tcp_offset=motion_group_setup.tcp_offset,
            mounting=motion_group_setup.mounting,
            # A joint without a position limit would shift the limits that follow
            # onto the wrong joints, so send none at all rather than a short list.
            joint_position_limits=position_limits
            if len(position_limits) == len(joint_limits)
            else None,
        )
        return (
            await kinematics_api.inverse_kinematics(
                cell=motion_stream_configuration.cell,
                inverse_kinematics_request=inverse_kinematic_request,
            )
        ).joints


async def get_operation_limits(
    motion_stream_configuration: MotionStreamConfiguration,
) -> wb_models.OperationLimits:
    async with get_api_client_from_config(
        motion_stream_configuration.get_api_configuration()
    ) as api:
        motion_group_description: wb_models.MotionGroupDescription = (
            await wb.MotionGroupApi(api).get_motion_group_description(
                cell=motion_stream_configuration.cell,
                controller=motion_stream_configuration.controller,
                motion_group=motion_stream_configuration.motion_group,
            )
        )
        return motion_group_description.operation_limits


async def plan_motion_group_move_to(
    motion_stream_configuration: MotionStreamConfiguration,
    tcp_offset: wb_models.TcpOffset,
    start_joints: list[float | int],
    global_limits: wb_models.LimitSet,
    motion_commands: list[MotionCommand],
    cycle_time: int = 8,
    mounting_override: wb_models.Pose | None = None,
) -> wb_models.JointTrajectory:
    carb.log_verbose("Planning path...")

    stream_config = motion_stream_configuration
    async with get_api_client_from_config(stream_config.get_api_configuration()) as api:
        motion_group_description: wb_models.MotionGroupDescription = (
            await wb.MotionGroupApi(api).get_motion_group_description(
                cell=stream_config.cell,
                controller=stream_config.controller,
                motion_group=stream_config.motion_group,
            )
        )

        planning_api = wb.TrajectoryPlanningApi(api)
        motion_group_setup = wb_models.MotionGroupSetup(
            motion_group_model=motion_group_description.motion_group_model,
            tcp_offset=tcp_offset.pose,
            cycle_time=cycle_time,
            global_limits=global_limits,
            mounting=(
                mounting_override
                if mounting_override is not None
                else motion_group_description.mounting
            ),
        )
        carb.log_info(f"Planning from {start_joints} to ...")
        for motion_command in motion_commands:
            carb.log_info(f" - {motion_command}")

        planning_response_raw = (
            await planning_api.plan_trajectory_without_preload_content(
                cell=stream_config.cell,
                plan_trajectory_request=wb_models.PlanTrajectoryRequest(
                    start_joint_position=start_joints,
                    motion_commands=motion_commands,
                    motion_group_setup=motion_group_setup,
                ),
            )
        )
        data = await planning_response_raw.json()
        if "error_feedback" in data["response"]:
            carb.log_warn("Planning failed")
            carb.log_warn(data["response"]["error_feedback"])
            raise RuntimeError(data["response"]["error_feedback"])

        carb.log_info("Received planning response")
        if planning_response_raw.status != 200:
            carb.log_warn(f"Planning failed: {planning_response_raw.status} - {data}")
            raise RuntimeError("Planning failed, see log for more info.")
        joint_trajectory = wb_models.JointTrajectory.from_dict(data["response"])
        if joint_trajectory is None:
            raise RuntimeError("Planning response held no joint trajectory.")
        return joint_trajectory


async def create_joint_p2p_command_from_pose(
    motion_stream_configuration: MotionStreamConfiguration,
    tcp: str,
    target_pose: WSPose,
) -> MotionCommand | None:
    tcp_offset = await get_tcp_offset_by_name(motion_stream_configuration, tcp)
    if tcp_offset is None:
        carb.log_error(f"Could not find TCP {tcp} on the motion group")
        return None

    target_joint_positions = await pose_to_joint_positions(
        motion_stream_configuration,
        tcp_offset=tcp_offset,
        target_pose=target_pose,
    )

    if len(target_joint_positions[0]) == 0:
        carb.log_error(f"Could not find joint solution for target pose {target_pose}")
        return None

    return wb_models.MotionCommand(
        path=wb_models.MotionCommandPath(
            wb_models.PathJointPTP(
                target_joint_position=target_joint_positions[0][0],
                path_definition_name="PathJointPTP",
            )
        )
    )


_REQUEST_TIMEOUT = 120.0


def _load_response_dict(raw_json: bytes | str) -> dict[str, object] | None:
    try:
        data = json.loads(raw_json)
    except (json.JSONDecodeError, TypeError):
        return None

    response = data.get("response") if isinstance(data, dict) else None
    return response if isinstance(response, dict) else None


def _parse_error_from_raw(raw_json: bytes | str) -> str | None:
    response = _load_response_dict(raw_json)
    if response is None:
        return None

    if response.get("joint_positions"):
        return None

    error_feedback = response.get("error_feedback")
    if isinstance(error_feedback, dict):
        name = error_feedback.get("error_feedback_name", "UnknownError")
        parts = [name]
        if "invalid_tcp_pose" in error_feedback:
            parts.append(f"pose={error_feedback['invalid_tcp_pose']}")
        if "joint_index" in error_feedback:
            parts.append(f"joint_index={error_feedback['joint_index']}")
        if "joint_position" in error_feedback:
            parts.append(f"joint_position={error_feedback['joint_position']}")
        return " | ".join(parts)

    error_feedback_name = response.get("error_feedback_name")
    if isinstance(error_feedback_name, str):
        return error_feedback_name
    return "Planning failed (unknown error)"


# Feedback fields that carry the violating joint configuration, in order of
# preference: collision / joint limit, then singularity.
_FEEDBACK_JOINT_FIELDS = ("joint_position", "singular_joint_position")


def _is_joint_vector(value: object) -> TypeGuard[list[float]]:
    if not isinstance(value, list) or not value:
        return False
    return all(isinstance(v, (int, float)) for v in value)


def _is_waypoint_list(value: object) -> TypeGuard[list[list[float]]]:
    if not isinstance(value, list) or not value:
        return False
    return all(_is_joint_vector(waypoint) for waypoint in value)


def _error_location(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _field(source: object, name: str) -> object:
    """One field of a failed response, whether it arrived typed or as raw JSON.

    Both carry the same field names; only the way to reach them differs. Reading
    them through here keeps one set of shape rules for both paths.
    """
    if isinstance(source, dict):
        return source.get(name)
    return getattr(source, name, None)


def _feedback_joint_position(response: object) -> list[float] | None:
    feedback = _field(response, "error_feedback")
    # A typed feedback is a oneOf wrapper; the fields sit one level down.
    feedback = getattr(feedback, "actual_instance", feedback)
    for field_name in _FEEDBACK_JOINT_FIELDS:
        value = _field(feedback, field_name)
        if _is_joint_vector(value):
            return list(value)
    return None


def _partial_joint_positions(response: object) -> list[list[float]] | None:
    joint_trajectory = _field(response, "joint_trajectory")
    waypoints = _field(joint_trajectory, "joint_positions")
    return list(waypoints) if _is_waypoint_list(waypoints) else None


def joint_position_from_failed_response(response: object) -> list[float] | None:
    """Joint configuration to show for a failed plan.

    Prefers the violating configuration the feedback reports (collision, joint
    limit, singularity) and falls back to the last reachable waypoint.
    """
    joint_position = _feedback_joint_position(response)
    if joint_position is not None:
        return joint_position
    partial = _partial_joint_positions(response)
    return list(partial[-1]) if partial else None


def _plan_failure(response: object, error: str) -> PlanFailure:
    return PlanFailure(
        error=error,
        failed_joint_position=joint_position_from_failed_response(response),
        partial_joint_positions=_partial_joint_positions(response),
        error_location_on_trajectory=_error_location(
            _field(response, "error_location_on_trajectory")
        ),
    )


def plan_failure_from_response(result_inner: object) -> PlanFailure:
    """Build a PlanFailure from a typed PlanTrajectoryFailedResponse."""
    return _plan_failure(result_inner, format_error_feedback(result_inner))


def plan_failure_from_raw(raw_json: bytes | str) -> PlanFailure | None:
    """Build a PlanFailure from a raw plan-trajectory response body."""
    error = _parse_error_from_raw(raw_json)
    if error is None:
        return None
    return _plan_failure(_load_response_dict(raw_json) or {}, error)


async def _call_plan_trajectory(
    planning_api: wb.TrajectoryPlanningApi,
    cell: str,
    request: wb_models.PlanTrajectoryRequest,
) -> PlanResult:
    try:
        response = await planning_api.plan_trajectory(
            cell=cell,
            plan_trajectory_request=request,
            _request_timeout=_REQUEST_TIMEOUT,
        )
    except Exception as deser_exc:
        carb.log_warn(
            f"Failed to deserialize planning response ({type(deser_exc).__name__}): "
            f"{deser_exc}. Retrying with raw response parsing to recover error details. "
            "This may indicate a version mismatch between the installed "
            "wandelbots-api-client and the NOVA server."
        )
        raw_response = await planning_api.plan_trajectory_without_preload_content(
            cell=cell,
            plan_trajectory_request=request,
            _request_timeout=_REQUEST_TIMEOUT,
        )
        raw_body = await raw_response.read()
        failure = plan_failure_from_raw(raw_body)
        if failure is not None:
            return failure
        carb.log_warn(
            f"Raw planning response contained no recognizable error "
            f"(status={raw_response.status}): {raw_body[:2000]!r}"
        )
        raise deser_exc

    result_inner = response.response.actual_instance
    if isinstance(result_inner, wb_models.JointTrajectory):
        return PlanSuccess(joint_trajectory=result_inner)
    carb.log_warn(
        f"Planning request did not succeed. Result type: "
        f"{type(result_inner).__name__}, value: {result_inner!r}"
    )
    return plan_failure_from_response(result_inner)


def _plan_request(
    motion_group_setup: wb_models.MotionGroupSetup,
    start_joint_position: list[float],
    motion_commands: list[wb_models.MotionCommand],
) -> wb_models.PlanTrajectoryRequest:
    return wb_models.PlanTrajectoryRequest(
        motion_group_setup=motion_group_setup,
        start_joint_position=start_joint_position,
        motion_commands=motion_commands,
    )


async def plan_trajectory(
    api_configuration: ApiConfiguration,
    cell: str,
    controller: str,
    motion_group: str,
    motion_commands: list[wb_models.MotionCommand],
    start_joint_position: list[float],
    tcp_name: str | None = None,
    status_fn: Callable[[str], None] | None = None,
) -> PlanResult:
    """Plan one request with the robot's own limits and no payload."""
    from wandelbots.omni.core.planning_setup import (
        build_motion_group_setup,
        fetch_motion_group_context,
    )

    if status_fn:
        status_fn("Fetching motion group description...")

    async with get_api_client_from_config(api_configuration) as api_client:
        ctx = await fetch_motion_group_context(
            api_client,
            cell=cell,
            controller=controller,
            motion_group=motion_group,
            tcp_name=tcp_name,
        )
        mg_setup = build_motion_group_setup(
            ctx.description, ctx.tcp_offset, mounting=ctx.mounting
        )
        request = _plan_request(mg_setup, start_joint_position, motion_commands)
        carb.log_info(
            f"plan_trajectory: {len(motion_commands)} commands, "
            f"start_joints={start_joint_position}"
        )

        if status_fn:
            status_fn(
                f"Planning trajectory with {len(motion_commands)} motion commands..."
            )

        planning_api = wb.TrajectoryPlanningApi(api_client)
        return await _call_plan_trajectory(planning_api, cell, request)


async def get_current_joint_position(
    api_configuration: ApiConfiguration,
    cell: str,
    controller: str,
    motion_group: str,
) -> list[float]:
    """Where the robot stands right now, in joint space."""
    async with get_api_client_from_config(api_configuration) as api_client:
        state = await wb.MotionGroupApi(api_client).get_current_motion_group_state(
            cell=cell,
            controller=controller,
            motion_group=motion_group,
        )
        return list(state.joint_position)


async def check_plannable_from_current_state(
    api_configuration: ApiConfiguration,
    cell: str,
    controller: str,
    motion_group: str,
    target_joint_position: list[float],
    tcp_name: str | None = None,
) -> PlanResult:
    """Ask NOVA whether a point-to-point move to the target can be planned.

    A joint PTP to an already solved configuration, so a failure is about the
    move itself - the joint limits or the velocity/acceleration profile - and
    not about a path the caller never asked for. A cartesian probe can fail on
    the way while the target is perfectly fine, which would be a misleading
    answer to "can the robot go here".

    Collision setups are not attached: plan-trajectory ignores them, so this is
    a kinematic check, not a collision check.
    """
    start_joint_position = await get_current_joint_position(
        api_configuration, cell, controller, motion_group
    )
    command = wb_models.MotionCommand(
        path=wb_models.MotionCommandPath(
            wb_models.PathJointPTP(
                target_joint_position=target_joint_position,
                path_definition_name="PathJointPTP",
            )
        )
    )
    return await plan_trajectory(
        api_configuration,
        cell=cell,
        controller=controller,
        motion_group=motion_group,
        motion_commands=[command],
        start_joint_position=start_joint_position,
        tcp_name=tcp_name,
    )

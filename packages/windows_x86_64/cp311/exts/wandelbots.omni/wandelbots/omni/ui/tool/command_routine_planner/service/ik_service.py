"""IK service methods for the command routine planner."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
from typing import Callable

import carb
import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config
from wandelbots.omni.utils.kinematics import fetch_kinematic_configurations

from wandelbots.omni.core.planning_setup import (
    API_ERRORS,
    REQUEST_TIMEOUT,
    MotionGroupContext,
    fetch_motion_group_context,
)

# Requests one batch keeps open at a time, so a long pose list does not flood
# the instance.
IK_BATCH_CONCURRENCY = 8


@dataclass
class IKResult:
    """Empty joint_configs without an error means the pose is unreachable;
    an error means IK could not be computed."""

    joint_configs: list[list[float]]
    error: str | None = None
    kinematic_configurations: list[wb_v2_models.KinematicConfiguration | None] = field(
        default_factory=list
    )


async def _ik_result(
    ik_api: wb_v2.KinematicsApi,
    cell: str,
    model_name: str,
    response: wb_v2_models.InverseKinematicsResponse,
) -> IKResult:
    joints = response.joints[0] if response.joints else []
    return IKResult(
        joint_configs=joints,
        kinematic_configurations=await fetch_kinematic_configurations(
            ik_api, cell, model_name, joints
        ),
    )


async def _solve_pose(
    ik_api: wb_v2.KinematicsApi,
    cell: str,
    context: MotionGroupContext,
    pose: WSPose,
) -> IKResult:
    # Targets are world-frame poses; context.mounting is the base's current
    # world pose, which NOVA composes for targets and static colliders alike.
    ik_request = wb_v2_models.InverseKinematicsRequest(
        motion_group_model=context.model_name,
        tcp_poses=[pose.to_nova_pose()],
        tcp_offset=context.tcp_offset,
        mounting=context.mounting,
        joint_position_limits=context.joint_position_limits,
        collision_setups=context.collision_setups,
    )
    response = await ik_api.inverse_kinematics(
        cell=cell,
        inverse_kinematics_request=ik_request,
        _request_timeout=REQUEST_TIMEOUT,
    )
    return await _ik_result(ik_api, cell, context.model_name, response)


async def _solve_pose_or_report(
    ik_api: wb_v2.KinematicsApi,
    cell: str,
    context: MotionGroupContext,
    pose: WSPose,
    index: int,
) -> IKResult:
    try:
        return await _solve_pose(ik_api, cell, context, pose)
    except API_ERRORS as exc:
        carb.log_verbose(f"fetch_ik_batch[{index}]: failed - {exc}")
        return IKResult(joint_configs=[], error=str(exc))


class IKService:
    """Inverse kinematics operations for the command routine planner."""

    async def fetch_ik(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        pose: WSPose,
        tcp_name: str | None = None,
        collision_setup_name: str | None = None,
        collision_setups: dict | None = None,
        motion_group_prim_path: str | None = None,
    ) -> IKResult:
        """Compute inverse kinematics for a single pose."""
        async with get_api_client_from_config(api_configuration) as api_client:
            context = await _fetch_ik_context(
                api_client,
                cell,
                controller,
                motion_group,
                tcp_name,
                collision_setup_name,
                collision_setups,
                motion_group_prim_path,
            )
            result = await _solve_pose(
                wb_v2.KinematicsApi(api_client), cell, context, pose
            )
            carb.log_verbose(f"fetch_ik: got {len(result.joint_configs)} config(s)")
            return result

    async def fetch_ik_batch(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        poses: list[WSPose],
        tcp_name: str | None = None,
        collision_setup_name: str | None = None,
        on_result: Callable[[int, IKResult], None] | None = None,
        collision_setups: dict | None = None,
        motion_group_prim_path: str | None = None,
    ) -> list[IKResult]:
        """Compute IK for multiple poses concurrently.

        Fetches the motion group description and collision setup once, then
        runs up to IK_BATCH_CONCURRENCY requests at a time. Calls
        *on_result(index, result)* as each completes so the caller can update
        the UI incrementally.
        """
        async with get_api_client_from_config(api_configuration) as api_client:
            context = await _fetch_ik_context(
                api_client,
                cell,
                controller,
                motion_group,
                tcp_name,
                collision_setup_name,
                collision_setups,
                motion_group_prim_path,
            )
            ik_api = wb_v2.KinematicsApi(api_client)
            carb.log_verbose(
                f"fetch_ik_batch: {len(poses)} poses, tcp={tcp_name}, "
                f"model={context.model_name}, "
                f"has_collision={context.collision_setups is not None}"
            )
            semaphore = asyncio.Semaphore(IK_BATCH_CONCURRENCY)
            results: list[IKResult | None] = [None] * len(poses)

            async def solve(index: int, pose: WSPose) -> None:
                async with semaphore:
                    result = await _solve_pose_or_report(
                        ik_api, cell, context, pose, index
                    )
                # Stored first, so a failing UI callback cannot lose the result.
                results[index] = result
                if on_result:
                    on_result(index, result)

            outcomes = await asyncio.gather(
                *(solve(index, pose) for index, pose in enumerate(poses)),
                return_exceptions=True,
            )
            return [
                _batch_result(index, results[index], outcome)
                for index, outcome in enumerate(outcomes)
            ]


async def _fetch_ik_context(
    api_client: wb_v2.ApiClient,
    cell: str,
    controller: str,
    motion_group: str,
    tcp_name: str | None,
    collision_setup_name: str | None,
    collision_setups: dict | None,
    motion_group_prim_path: str | None,
) -> MotionGroupContext:
    return await fetch_motion_group_context(
        api_client,
        cell=cell,
        controller=controller,
        motion_group=motion_group,
        tcp_name=tcp_name,
        collision_setup_name=collision_setup_name,
        collision_setups=collision_setups,
        include_joint_limits=True,
        motion_group_prim_path=motion_group_prim_path,
        # IK filtered by no scene would offer postures that collide.
        require_collision_setup=True,
    )


def _batch_result(
    index: int, result: IKResult | None, outcome: BaseException | None
) -> IKResult:
    """The pose's result; a task that raised is logged with its index and,
    when it raised before a result, reported as an error."""
    if isinstance(outcome, BaseException):
        carb.log_warn(f"IK batch task {index} failed: {outcome!r}")
    if result is not None:
        return result
    return IKResult(joint_configs=[], error=f"IK task failed: {outcome!r}")

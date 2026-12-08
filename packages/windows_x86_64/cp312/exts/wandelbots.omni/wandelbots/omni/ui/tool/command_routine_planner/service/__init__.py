"""IK and robot moves of the Command Routine Planner.

Import :class:`CommandRoutinePlannerService` from this package, not from
the sub-modules. Routines are planned and run by NOVA's command routines
service, see ``routine_service``.
"""

from __future__ import annotations

import json
from typing import Any

import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config

from .execution_service import ExecutionService
from wandelbots.omni.core.planning_setup import (
    MotionGroupContext,
    build_global_limits,
    fetch_motion_group_context,
)
from .ik_service import IKResult, IKService
from wandelbots.omni.ui.tool.command_routine_planner.joint_torques import (
    RigidBody,
    bodies_from_dynamic_models,
)


#: DH parameters and link bodies by instance host and robot model; they never
#: change while an instance runs.
_DYNAMICS: dict[tuple[str, str], tuple[list, list[RigidBody]]] = {}
#: Robots the instance has no dynamic model for, with what it answered.
_NO_DYNAMICS: dict[tuple[str, str], Exception] = {}
_NOT_FOUND = 404


async def _dynamic_models(api_client: Any, motion_group_model: str) -> list:
    """The robot's dynamic model, one entry per link.

    Read raw: NOVA 26.9 sends the JSON as application/octet-stream, which the
    generated client refuses to deserialize. Raises ApiException for a failed
    request and ValueError for a body that is not the model.
    """
    response = await wb_v2.MotionGroupModelsApi(
        api_client
    ).get_motion_group_dynamic_model_without_preload_content(motion_group_model)
    body = await response.read()
    if response.status != 200:
        raise ApiException(status=response.status, reason=body.decode(errors="replace"))
    entries = json.loads(body)
    if not isinstance(entries, list):
        raise ValueError("the dynamic model is not a list of links")
    return [wb_v2_models.DynamicModel.from_dict(entry) for entry in entries]


def _is_definite_no(error: Exception) -> bool:
    """True when the instance answered that it has no usable model for the robot."""
    if isinstance(error, ApiException):
        return bool(error.status == _NOT_FOUND)
    return isinstance(error, ValueError)


class CommandRoutinePlannerService(IKService, ExecutionService):
    """IK and execution services behind one object."""

    async def joint_dynamics(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
    ) -> tuple[list, list[RigidBody]]:
        """The DH parameters and the links' masses and inertias of the motion group,
        which the torque estimate needs. Raises ApiException or ValueError on an
        instance that has no dynamic model for the robot."""
        async with get_api_client_from_config(api_configuration) as api_client:
            description = await wb_v2.MotionGroupApi(
                api_client
            ).get_motion_group_description(
                cell=cell, controller=controller, motion_group=motion_group
            )
            key = (api_configuration.host, description.motion_group_model)
            if key in _NO_DYNAMICS:
                raise _NO_DYNAMICS[key]
            if key not in _DYNAMICS:
                try:
                    models = await _dynamic_models(
                        api_client, description.motion_group_model
                    )
                except (ApiException, ValueError) as error:
                    # Asked once per robot: every redraw of a plan would ask again.
                    # A failure that may pass (timeout, 401, 503) is not remembered.
                    if _is_definite_no(error):
                        _NO_DYNAMICS[key] = error
                    raise
                _DYNAMICS[key] = (
                    list(description.dh_parameters or []),
                    bodies_from_dynamic_models(models),
                )
            return _DYNAMICS[key]

    async def get_motion_group_model(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
    ) -> str | None:
        """Fetch the motion group model name from the motion group description."""

        async with get_api_client_from_config(api_configuration) as api_client:
            ctx = await fetch_motion_group_context(
                api_client,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
            )
            return ctx.model_name

    async def get_tcp_offset(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        tcp_name: str,
    ) -> wb_v2_models.Pose | None:
        """Resolve TCP offset pose from the motion group description."""

        async with get_api_client_from_config(api_configuration) as api_client:
            ctx = await fetch_motion_group_context(
                api_client,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                tcp_name=tcp_name,
            )
            return ctx.tcp_offset

    async def fetch_tcp_names(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
    ) -> list[str]:
        """Fetch available TCP names for a motion group."""
        async with get_api_client_from_config(api_configuration) as api_client:
            mg_api = wb_v2.MotionGroupApi(api_client)
            description = await mg_api.get_motion_group_description(
                cell=cell,
                controller=controller,
                motion_group=motion_group,
            )
            return list(description.tcps.keys()) if description.tcps else []

    async def fetch_motion_group_models(
        self,
        api_configuration: ApiConfiguration,
    ) -> list[str]:
        """Fetch available motion group model names from the API."""
        async with get_api_client_from_config(api_configuration) as api_client:
            models_api = wb_v2.MotionGroupModelsApi(api_client)
            return await models_api.get_motion_group_models()


_service = CommandRoutinePlannerService()


def get_command_routine_planner_service() -> CommandRoutinePlannerService:
    return _service


__all__ = [
    "ExecutionService",
    "IKResult",
    "IKService",
    "MotionGroupContext",
    "CommandRoutinePlannerService",
    "build_global_limits",
    "fetch_motion_group_context",
    "get_command_routine_planner_service",
]

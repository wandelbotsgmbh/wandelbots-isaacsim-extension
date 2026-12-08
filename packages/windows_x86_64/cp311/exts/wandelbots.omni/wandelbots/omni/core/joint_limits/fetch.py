"""Reading the joint limits of a motion group from NOVA."""

from __future__ import annotations

from typing import Optional, Sequence

from wandelbots_api_client.v2.api import MotionGroupApi

from wandelbots.omni.core.joint_limits.limits import (
    JointLimit,
    joint_limits_from_description,
)
from wandelbots.omni.manipulators.motion_stream_configuration import (
    MotionStreamConfiguration,
)
from wandelbots.omni.utils.api import get_api_client_from_config

__all__ = ["fetch_joint_limits"]


async def fetch_joint_limits(
    config: MotionStreamConfiguration, joint_names: Sequence[str]
) -> Optional[list[JointLimit]]:
    """The limits of the motion group *config* points at, one per joint name.

    None when NOVA states no limits that fit the joints.
    """
    async with get_api_client_from_config(
        await config.get_api_configuration_async()
    ) as api:
        description = await MotionGroupApi(api).get_motion_group_description(
            cell=config.cell,
            controller=config.controller,
            motion_group=config.motion_group,
        )
    return joint_limits_from_description(description, joint_names)

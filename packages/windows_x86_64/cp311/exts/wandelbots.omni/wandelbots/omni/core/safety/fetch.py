"""Reading the safety zones of a motion group from NOVA."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import carb
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.api.controller_api import ControllerApi
from wandelbots_api_client.v2.api.motion_group_api import MotionGroupApi
from wandelbots_api_client.v2.api.virtual_controller_api import VirtualControllerApi
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.core.safety.controller_zones import (
    fetch_virtual_controller_zones,
)
from wandelbots.omni.core.safety.zones import (
    SafetyZone,
    merge_virtual_controller_zones,
    zones_from_description,
)
from wandelbots.omni.manipulators.motion_stream_configuration import (
    MotionStreamConfiguration,
)
from wandelbots.omni.utils.api import get_api_client_from_config

__all__ = ["SafetyZoneSet", "fetch_safety_zones"]


@dataclass(frozen=True)
class SafetyZoneSet:
    """The zones of one motion group and the mounting they are expressed against."""

    zones: list[SafetyZone] = field(default_factory=list)
    mounting: Optional[wb_v2_models.Pose] = None


async def fetch_safety_zones(config: MotionStreamConfiguration) -> SafetyZoneSet:
    """The zones of the motion group *config* points at.

    Name and flags come from the virtual controller endpoint, which a physical
    controller does not have; its zones are listed without them. That endpoint
    is asked even when the description has no zone, because it alone lists the
    monitoring zones.
    """
    async with get_api_client_from_config(
        await config.get_api_configuration_async()
    ) as api:
        description = await MotionGroupApi(api).get_motion_group_description(
            cell=config.cell,
            controller=config.controller,
            motion_group=config.motion_group,
        )
        zones = zones_from_description(description.safety_zones)
        controller_zones = await fetch_virtual_controller_zones(
            VirtualControllerApi(api), config.cell, config.controller
        )
        if controller_zones is not None:
            zones = merge_virtual_controller_zones(
                zones,
                controller_zones,
                motion_group=config.motion_group,
                coordinate_systems=await _coordinate_systems(
                    ControllerApi(api), config, controller_zones
                ),
            )
    return SafetyZoneSet(zones=zones, mounting=description.mounting)


async def _coordinate_systems(
    controller_api: ControllerApi,
    config: MotionStreamConfiguration,
    controller_zones: list[wb_v2_models.SafetyZone],
) -> dict[str, wb_v2_models.CoordinateSystem]:
    """The controller's coordinate systems, read only when a zone needs one."""
    if not any(zone.uid_ref_cs for zone in controller_zones):
        return {}
    try:
        systems = await controller_api.list_coordinate_systems(
            cell=config.cell, controller=config.controller
        )
    except ApiException as exc:
        carb.log_warn(
            f"Could not read the coordinate systems of '{config.controller}', "
            f"zones in a user frame stay unplaced ({exc.status})."
        )
        return {}
    return {system.coordinate_system: system for system in systems}

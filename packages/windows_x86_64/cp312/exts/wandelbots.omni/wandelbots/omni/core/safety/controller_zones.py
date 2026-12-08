"""The zones a virtual controller reports itself.

Kept apart from ``fetch`` so the cell load can use it without importing the
motion stream configuration, which imports the cell load back.
"""

from __future__ import annotations

import asyncio
from typing import Optional

import carb
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.api.virtual_controller_api import VirtualControllerApi
from wandelbots_api_client.v2.exceptions import ApiException

__all__ = ["fetch_virtual_controller_zones", "fetch_zones_to_count"]


async def fetch_virtual_controller_zones(
    virtual_controller_api: VirtualControllerApi, cell: str, controller: str
) -> Optional[list[wb_v2_models.SafetyZone]]:
    """The zones a virtual controller reports, None for a physical controller."""
    try:
        response = await virtual_controller_api.get_virtual_controller_safety_zones(
            cell=cell, controller=controller
        )
    except ApiException as exc:
        carb.log_info(
            f"No safety zone details for '{controller}', it is not a virtual "
            f"controller ({exc.status})."
        )
        return None
    return list(response.safety_zones or [])


async def fetch_zones_to_count(
    virtual_controller_api: VirtualControllerApi,
    description: wb_v2_models.ControllerDescription,
    cell: str,
    controller: str,
    timeout_s: float,
) -> Optional[list[wb_v2_models.SafetyZone]]:
    """The zone list of a controller that supports zones, for counting them.

    The description of a motion group leaves out the monitoring zones, so a robot
    with one restricted zone in its description can have more. Only a virtual
    controller reports them; for any other this is None.
    """
    if not description.supports_safety_zones:
        return None
    try:
        return await asyncio.wait_for(
            fetch_virtual_controller_zones(virtual_controller_api, cell, controller),
            timeout=timeout_s,
        )
    except asyncio.TimeoutError:
        carb.log_warn(
            f"Timed out reading the safety zones of {controller}; only the zones "
            "of its description are counted."
        )
        return None

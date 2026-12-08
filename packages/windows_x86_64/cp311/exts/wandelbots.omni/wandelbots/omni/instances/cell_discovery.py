"""An instance's version probe and its cell, controller and motion-group tree.

The probe is nova-sim-sdk's. The tree still comes from the NOVA API client,
because it carries what the SDK's discovery does not: each motion group's
safety zones and each controller's description.
"""

import asyncio
import json
from typing import Optional

import carb
import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models
from packaging.version import InvalidVersion, Version
from wandelbots_api_client.v2.api.cell_api import CellApi
from wandelbots_api_client.v2.api.controller_api import ControllerApi
from wandelbots_api_client.v2.api.motion_group_api import MotionGroupApi
from wandelbots_api_client.v2.api.virtual_controller_api import VirtualControllerApi

from wandelbots.omni.core.safety.controller_zones import fetch_zones_to_count
from wandelbots.omni.core.safety.zones import count_motion_group_zones
from wandelbots.omni.instances.models import (
    NOVACellData,
    NOVACloudInstance,
    NOVAControllerData,
    NOVAInstance,
    NOVAMotionGroupData,
)
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.session import session
from wandelbots.omni.utils.api import API_ERRORS, get_api_client

# Cell-data fetches fan out per controller and per motion group. Each SDK call is
# bounded so one slow/half-dead controller cannot stall an instance's whole cell
# load (the client otherwise defaults to a 300 s per-request timeout).
_CELL_CALL_TIMEOUT_S = 10.0


async def probe_instance(instance: NOVAInstance, token: Optional[str]) -> bool:
    """Ask *instance* for its version and record it and whether it answered.
    It counts as reachable only once it answered with a version."""
    instance.version = await probe_instance_version(instance, token)
    instance.is_reachable = instance.version is not None
    instance.is_probed = True
    return instance.is_reachable


async def probe_instance_version(
    instance: NOVAInstance, token: Optional[str]
) -> Optional[Version]:
    """The NOVA version *instance* reports, or None when it does not answer
    within nova-sim-sdk's probe timeout (3 s) or refuses the request."""
    carb.log_verbose(f"Fetching the version of {instance.host}...")
    try:
        reported = await session().probe_version(
            instance.host, instance.is_secure_connection, token
        )
    except NovaSdkError as error:
        carb.log_warn(f"Instance {instance.host} treated as unreachable: {error}")
        return None
    try:
        return Version(reported)
    except InvalidVersion:
        carb.log_warn(
            f"Instance {instance.host} reported '{reported}', which is no version; "
            "treating it as unreachable."
        )
        return None


async def fetch_cells(
    instance: NOVAInstance, token: Optional[str]
) -> list[NOVACellData]:
    """Probe *instance* and read its cells; empty when it is stopped or does
    not answer."""
    if (
        isinstance(instance, NOVACloudInstance)
        and instance.status
        and instance.status.lower() != "running"
    ):
        carb.log_warn(
            f"Instance {instance.display_name} is not running (status: {instance.status}). Skipping cell fetching."
        )
        return []
    if not await probe_instance(instance, token):
        return []
    api_client = get_api_client(
        host=instance.host, secure=instance.is_secure_connection, token=token
    )
    try:
        cell_names = await _fetch_cells(api_client)
        return await _fetch_cells_data(api_client, cell_names)
    finally:
        await api_client.close()


def _concise_api_error(e: BaseException) -> str:
    """Short message from an SDK error, avoiding a full HTTP-header dump."""
    msg = str(e)
    body = getattr(e, "body", None)
    if body:
        try:
            parsed = json.loads(body)
            msg = parsed.get("message", msg)
        except (json.JSONDecodeError, TypeError):
            pass
    return msg


async def _fetch_cells(api_client: wb_v2.ApiClient) -> list[str]:
    try:
        carb.log_verbose("Fetching cells from instance...")
        cell_api = CellApi(api_client=api_client)
        cells = await asyncio.wait_for(
            cell_api.list_cells(), timeout=_CELL_CALL_TIMEOUT_S
        )
        return cells
    except API_ERRORS as e:
        # Check if it's a network connectivity issue
        error_msg = str(e).lower()
        if any(
            keyword in error_msg
            for keyword in [
                "connection",
                "network",
                "refused",
                "timeout",
                "unreachable",
            ]
        ):
            carb.log_warn(f"Network connection error fetching cells: {e}")
        else:
            carb.log_warn(f"Error fetching cells: {e}")
        return []


async def _fetch_cells_data(
    api_client: wb_v2.ApiClient, cell_names: list[str]
) -> list[NOVACellData]:
    tasks = [_fetch_single_cell_data(api_client, cell_name) for cell_name in cell_names]
    results = await asyncio.gather(*tasks, return_exceptions=True)

    # Filter out failed results
    valid_results: list[NOVACellData] = []
    for result in results:
        if isinstance(result, BaseException):
            carb.log_warn(f"Failed to fetch cell data: {result}")
        elif result is not None:
            valid_results.append(result)

    return valid_results


async def _fetch_single_cell_data(
    api_client: wb_v2.ApiClient, cell_name: str
) -> Optional[NOVACellData]:
    try:
        controller_api = ControllerApi(api_client=api_client)
        motion_group_api = MotionGroupApi(api_client=api_client)
        virtual_controller_api = VirtualControllerApi(api_client=api_client)
        controller_names = await asyncio.wait_for(
            controller_api.list_robot_controllers(cell=cell_name),
            timeout=_CELL_CALL_TIMEOUT_S,
        )

        # Fan the per-controller descriptions out concurrently. This was a
        # serial loop of 1 + C + C*M round-trips per cell, which dominated the
        # time to populate the panel on a reachable instance.
        results = await asyncio.gather(
            *(
                _fetch_controller_data(
                    controller_api,
                    motion_group_api,
                    virtual_controller_api,
                    cell_name,
                    controller_name,
                )
                for controller_name in controller_names
            ),
            return_exceptions=True,
        )

        controllers_data: list[NOVAControllerData] = []
        for controller_name, result in zip(controller_names, results):
            if isinstance(result, BaseException):
                carb.log_warn(
                    f"Error fetching data for controller {controller_name} "
                    f"in cell {cell_name}: {_concise_api_error(result)}"
                )
            elif result is not None:
                controllers_data.append(result)

        return NOVACellData(name=cell_name, controllers=controllers_data)

    except Exception as e:
        carb.log_warn(f"Error fetching data for cell {cell_name}: {e}")
        return None


async def _fetch_controller_data(
    controller_api: ControllerApi,
    motion_group_api: MotionGroupApi,
    virtual_controller_api: VirtualControllerApi,
    cell_name: str,
    controller_name: str,
) -> Optional[NOVAControllerData]:
    controller_desc: wb_v2_models.ControllerDescription = await asyncio.wait_for(
        controller_api.get_controller_description(
            cell=cell_name, controller=controller_name
        ),
        timeout=_CELL_CALL_TIMEOUT_S,
    )

    # Fan the motion-group descriptions out concurrently too. No
    # return_exceptions here: a failure propagates and drops this whole
    # controller (matching the original serial behaviour), where the caller's
    # gather logs and skips it.
    mg_names = controller_desc.connected_motion_groups
    mg_descs: list[wb_v2_models.MotionGroupDescription] = await asyncio.gather(
        *(
            asyncio.wait_for(
                motion_group_api.get_motion_group_description(
                    cell=cell_name,
                    controller=controller_name,
                    motion_group=mg_name,
                ),
                timeout=_CELL_CALL_TIMEOUT_S,
            )
            for mg_name in mg_names
        )
    )

    controller_zones = await fetch_zones_to_count(
        virtual_controller_api,
        controller_desc,
        cell_name,
        controller_name,
        _CELL_CALL_TIMEOUT_S,
    )
    motion_groups = [
        NOVAMotionGroupData(
            name=mg_name,
            motion_group_model_name=mg_desc.motion_group_model,
            safety_zone_count=count_motion_group_zones(
                mg_desc, controller_zones, mg_name
            ),
        )
        for mg_name, mg_desc in zip(mg_names, mg_descs)
    ]

    return NOVAControllerData(
        name=controller_name,
        cell_name=cell_name,
        description=controller_desc,
        motion_groups=motion_groups,
    )

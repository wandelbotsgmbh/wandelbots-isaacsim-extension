"""The I/O signals a cell offers, read once rather than streamed.

A command stores only the signal name, never the controller: which controller runs it
is decided at execution time by the motion group. A controller passed here is a
browsing choice, not part of the command.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config


class IOValueType(Enum):
    BOOL = (0,)
    FLOAT = (1,)
    INTEGER = (2,)


_VALUE_TYPES = {
    wb_v2_models.IOValueType.IO_VALUE_BOOLEAN: IOValueType.BOOL,
    wb_v2_models.IOValueType.IO_VALUE_ANALOG_INTEGER: IOValueType.INTEGER,
    wb_v2_models.IOValueType.IO_VALUE_ANALOG_FLOAT: IOValueType.FLOAT,
}


def value_type_of(api_value_type: wb_v2_models.IOValueType) -> IOValueType | None:
    return _VALUE_TYPES.get(api_value_type)


@dataclass(frozen=True)
class IOEntry:
    """One signal a controller or fieldbus offers."""

    io: str
    name: str
    group: str | None
    is_output: bool
    value_type: IOValueType

    @property
    def label(self) -> str:
        """What a picker shows: the identifier, plus the human name if it differs."""
        if self.name and self.name != self.io:
            return f"{self.io}  ({self.name})"
        return self.io


async def list_controllers(
    api_configuration: ApiConfiguration,
    cell: str,
    request_timeout: float | None = None,
) -> list[str]:
    async with get_api_client_from_config(api_configuration) as api_client:
        controllers = await wb_v2.ControllerApi(api_client).list_robot_controllers(
            cell=cell, _request_timeout=request_timeout
        )
        return list(controllers or [])


async def list_io_entries(
    api_configuration: ApiConfiguration,
    cell: str,
    origin: str,
    controller: str | None = None,
    request_timeout: float | None = None,
) -> list[IOEntry]:
    """The signals of one controller, or of the cell's fieldbus services.

    A fieldbus belongs to the cell rather than to a robot, so the origin decides
    whether a controller is needed at all. A controller origin without a controller
    has no signals.
    """
    descriptions: list[wb_v2_models.IODescription] | list[wb_v2_models.BusIODescription]
    async with get_api_client_from_config(api_configuration) as api_client:
        if origin == wb_v2_models.IOOrigin.BUS_IO:
            descriptions = await wb_v2.BUSInputsOutputsApi(
                api_client
            ).list_bus_io_descriptions(cell=cell, _request_timeout=request_timeout)
        elif controller is None:
            return []
        else:
            descriptions = await wb_v2.ControllerInputsOutputsApi(
                api_client
            ).list_io_descriptions(
                cell=cell, controller=controller, _request_timeout=request_timeout
            )
    return [_entry(description) for description in descriptions or []]


def _entry(
    description: wb_v2_models.IODescription | wb_v2_models.BusIODescription,
) -> IOEntry:
    """One description, controller or fieldbus. A bus description has no group.

    A type the API adds later is offered as boolean, the editor every signal has.
    """
    return IOEntry(
        io=description.io,
        name=description.name or description.io,
        group=getattr(description, "group", None),
        is_output=description.direction == wb_v2_models.IODirection.IO_TYPE_OUTPUT,
        value_type=value_type_of(description.value_type) or IOValueType.BOOL,
    )

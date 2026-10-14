"""
This is the implementation of the OGN node defined in OgnWriteBusIO.ogn
"""

import asyncio

import carb
import omni.timeline
import usdrt.Sdf
from omni.graph.action_core import get_interface
from omni.kit.async_engine import run_coroutine
from wandelbots.omni.io.bus_io_stream_service import (
    BusIOValue,
    get_bus_io_stream_service,
)
from wandelbots_api_client.v2.models.io_value_type import IOValueType
from wandelbots_api_client.v2.models.io_value import (
    IOBooleanValue,
    IOIntegerValue,
    IOFloatValue,
)
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    get_motion_group_service,
)
from wandelbots.omni.ogn.OgnWriteBusIODatabase import OgnWriteBusIODatabase

timeline = omni.timeline.get_timeline_interface()


class OgnWriteBusIOState:
    def __init__(self):
        self.robot_prim: usdrt.Sdf.Path | None = None
        self.robot_config: MotionGroupConfiguration | None = None
        self.io_id: str | None = None
        self.io_value_type: IOValueType | None = None

    def set_metadata(self, robot_prim: list[usdrt.Sdf.Path], io_id: str) -> None:
        if len(robot_prim) == 0:
            raise ValueError("Robot prim is not set")
        if io_id is None:
            raise ValueError("Bus IO is None")
        self.io_id = io_id
        self.robot_prim = robot_prim[0]
        motion_group_service = get_motion_group_service()
        self.robot_config = motion_group_service.get_motion_group_configuration(
            self.robot_prim.pathString
        )
        if self.robot_config is None:
            raise ValueError(
                f"No robot configuration found for {self.robot_prim}. Make sure to create a robot for the selected prim"
            )
        if not self.robot_config.enabled:
            carb.log_verbose(
                f"Motion group for {self.robot_prim} is disabled. Skipping IO query."
            )
            return
        self.api_configuration = (
            self.robot_config.motion_stream_configuration.get_api_configuration()
        )

        self.io_value_type = None
        self.io_value_type = asyncio.get_event_loop().run_until_complete(
            get_bus_io_stream_service().get_io_type(
                self.api_configuration,
                self.robot_config.motion_stream_configuration.cell,
                self.io_id,
            )
        )

    def reset(self):
        self.io_sub = None
        self.robot_prim = None
        self.io_id = None

    @property
    def enabled(self) -> bool:
        return self.robot_config is not None and self.robot_config.enabled


def get_input_value(db: OgnWriteBusIODatabase, value_type: IOValueType) -> BusIOValue:
    if value_type == IOValueType.IO_VALUE_BOOLEAN:
        return IOBooleanValue(
            io=db.inputs.io_id, value=db.inputs.value_bool, value_type="boolean"
        )
    if value_type == IOValueType.IO_VALUE_ANALOG_INTEGER:
        return IOIntegerValue(
            io=db.inputs.io_id, value=str(db.inputs.value_int), value_type="integer"
        )
    if value_type == IOValueType.IO_VALUE_ANALOG_FLOAT:
        return IOFloatValue(
            io=db.inputs.io_id, value=db.inputs.value_float, value_type="float"
        )
    raise ValueError(f"{value_type} Bus IO value type is not supported")


def set_output_value(db: OgnWriteBusIODatabase, value: BusIOValue) -> None:
    if isinstance(value, IOBooleanValue):
        db.outputs.value_bool = value.value
        return
    if isinstance(value, IOIntegerValue):
        db.outputs.value_int = int(value.value)
        return
    if isinstance(value, IOFloatValue):
        db.outputs.value_float = value.value
        return
    raise ValueError(f"{type(value)}={value} Bus IO value type is not supported")


class OgnWriteBusIO:
    """
    Write a Bus IO value to a cell.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnWriteBusIOState()

    @staticmethod
    def compute(db: OgnWriteBusIODatabase) -> bool:
        """Compute the outputs from the current input"""
        state: OgnWriteBusIOState = db.per_instance_state

        if not timeline.is_playing():
            state.reset()
            return False

        if len(db.inputs.robot) == 0:
            db.log_error("Robot root prim not defined")
            return False

        try:
            if db.inputs.robot[0] != state.robot_prim or db.inputs.io_id != state.io_id:
                state.set_metadata(db.inputs.robot, db.inputs.io_id)

            if not get_interface().get_execution_enabled("inputs:exec_in"):
                return False

            if not state.enabled:
                return False

            # set_metadata fills all three in before it enables the motion group.
            if (
                state.io_value_type is None
                or state.io_id is None
                or state.robot_config is None
            ):
                return False

            input_value = get_input_value(db, state.io_value_type)
            if input_value is None:
                return False

            # Fire-and-forget: awaiting the HTTP round trip here blocked the
            # render/sim thread every graph tick. The outputs are set from
            # input_value, not the response, so only errors matter -- handled
            # inside the task, where compute()'s try/except cannot reach.
            api_configuration = state.api_configuration
            cell = state.robot_config.motion_stream_configuration.cell
            io_id = state.io_id

            async def _write_io_value():
                try:
                    await get_bus_io_stream_service().set_io_value(
                        api_configuration,
                        cell,
                        io_id,
                        input_value,
                    )
                except Exception as error:
                    carb.log_error(f"Failed to write bus IO value for {io_id}: {error}")

            run_coroutine(_write_io_value())
            set_output_value(db, input_value)
            get_interface().set_execution_enabled("outputs:exec_out")
        except Exception as error:
            db.log_error(str(error))
            return False

        return True

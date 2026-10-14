"""
This is the implementation of the OGN node defined in OgnReadIO.ogn
"""

# Array or tuple values are accessed as numpy arrays so you probably need this import
import asyncio

import carb
import omni.timeline
import usdrt.Sdf
from omni.graph.action_core import get_interface
from wandelbots.omni.io import (
    IOValue,
    Subscription,
    get_io_stream_service,
)
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    get_motion_group_service,
)
from wandelbots.omni.ogn.OgnReadIODatabase import OgnReadIODatabase
import weakref
from wandelbots_api_client.v2.exceptions import NotFoundException

timeline = omni.timeline.get_timeline_interface()


class OgnReadIOState:
    def __init__(self):
        self.robot_prim: usdrt.Sdf.Path | None = None
        self.robot_configuration: MotionGroupConfiguration | None = None
        self.io_id: str | None = None
        self.io_value: IOValue | None = None
        self.io_sub: Subscription | None = None

    def on_init(self, ios: dict[str, IOValue]) -> None:
        if self.io_id is None:
            return
        self.io_value = ios.get(self.io_id)

    def on_change(self, io: str, new_value: IOValue) -> None:
        self.io_value = new_value

    def set_metadata(self, robot_prim: list[usdrt.Sdf.Path], io_id: str) -> None:
        if len(robot_prim) == 0:
            raise ValueError("Robot prim is not set")
        if io_id is None:
            raise ValueError("IO is None")
        self.io_id = io_id
        self.robot_prim = robot_prim[0]
        motion_group_service = get_motion_group_service()
        self.robot_configuration = motion_group_service.get_motion_group_configuration(
            self.robot_prim.pathString
        )
        if self.robot_configuration is None:
            raise ValueError(
                f"No robot configuration found for {self.robot_prim}. Make sure to create a robot for the selected prim"
            )
        if not self.robot_configuration.enabled:
            carb.log_verbose(
                f"Motion group for {self.robot_prim} is disabled. Skipping IO subscription."
            )
            return
        self.api_configuration = (
            self.robot_configuration.motion_stream_configuration.get_api_configuration()
        )

        # The default argument keeps the proxy out of the closure, so the
        # subscription never holds the state alive.
        def on_change(
            io: str, value: IOValue, weak_self: OgnReadIOState = weakref.proxy(self)
        ) -> None:
            weak_self.on_change(io, value)

        def on_init(
            ios: dict[str, IOValue], weak_self: OgnReadIOState = weakref.proxy(self)
        ) -> None:
            weak_self.on_init(ios)

        self.io_sub = asyncio.get_event_loop().run_until_complete(
            get_io_stream_service().subscribe(
                self.api_configuration,
                self.robot_configuration.motion_stream_configuration.cell,
                self.robot_configuration.motion_stream_configuration.controller,
                [self.io_id],
                on_change=on_change,
                on_init=on_init,
            )
        )

    def reset(self):
        self.io_sub = None
        self.robot_prim = None
        self.io_id = None


class OgnReadIO:
    """
    Read an IO value from a controller.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnReadIOState()

    @staticmethod
    def release(node):
        try:
            state: OgnReadIOState = OgnReadIODatabase.per_instance_internal_state(node)
            state.io_sub = None
        except Exception as ex:
            carb.log_error(f"OgnReadIO release failed. {ex}")

    @staticmethod
    def compute(db: OgnReadIODatabase) -> bool:
        """Compute the outputs from the current input"""
        state: OgnReadIOState = db.per_instance_state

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

            read_value = state.io_value
            if read_value is None:
                db.log_warn(f"{state.io_id} value is None")
                return False

            if isinstance(read_value, bool):
                db.outputs.value_bool = read_value
            if isinstance(read_value, int):
                db.outputs.value_int = read_value
            if isinstance(read_value, float):
                db.outputs.value_float = read_value
            get_interface().set_execution_enabled("outputs:exec_out")
        except NotFoundException:
            db.log_warn(f"{state.robot_prim} {state.io_id} not found")
            return False
        except ValueError as error:
            db.log_warn(str(error))  # Most likely due to missing robot configuration
            return False
        except Exception as error:
            db.log_error(str(error))
            return False

        return True

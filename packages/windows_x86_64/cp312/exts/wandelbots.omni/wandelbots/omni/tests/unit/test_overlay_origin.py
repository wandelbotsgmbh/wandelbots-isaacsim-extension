"""Where an I/O command's signal is read from has to survive export and import.

A signal on a fieldbus and a signal on a robot controller are different sets with
different names. A command that does not say which one it means is looked up on the
controller, where a bus name does not exist -- and nothing happens, with no error.
"""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.core.teaching_datasets.routine_builder import overlay_command
from wandelbots.omni.core.teaching_datasets.routine_import import overlay_from_command
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    PauseOnIOCommandConfig,
    SetIOCommandConfig,
    WaitForIOCommandConfig,
)


def _round_trip(config):
    command = overlay_command(config)
    return overlay_from_command(command.actual_instance, 0)


class TestOverlayOrigin(omni.kit.test.AsyncTestCase):
    async def test_set_io_keeps_a_bus_origin(self):
        overlay = _round_trip(
            SetIOCommandConfig(io="bus_out_1", value=True, io_origin="BUS_IO")
        )
        self.assertEqual(overlay.fields["io_origin"], "BUS_IO")

    async def test_wait_for_io_keeps_a_bus_origin(self):
        # The origin rides on the condition here, not on the command itself.
        overlay = _round_trip(
            WaitForIOCommandConfig(io="bus_in_1", value=True, io_origin="BUS_IO")
        )
        self.assertEqual(overlay.fields["io_origin"], "BUS_IO")

    async def test_pause_on_io_keeps_a_bus_origin(self):
        overlay = _round_trip(
            PauseOnIOCommandConfig(io="bus_in_1", value=True, io_origin="BUS_IO")
        )
        self.assertEqual(overlay.fields["io_origin"], "BUS_IO")

    async def test_the_controller_origin_is_the_default(self):
        overlay = _round_trip(WaitForIOCommandConfig(io="10#0001", value=True))
        self.assertEqual(overlay.fields["io_origin"], "CONTROLLER")

    async def test_the_origin_reaches_the_exported_condition(self):
        command = overlay_command(
            WaitForIOCommandConfig(io="bus_in_1", value=True, io_origin="BUS_IO")
        )
        condition = command.actual_instance.condition.actual_instance
        self.assertEqual(condition.io_origin, "BUS_IO")

    async def test_the_origin_is_a_plain_string_not_an_enum_repr(self):
        # str(IOOrigin.BUS_IO) is "IOOrigin.BUS_IO", which the field rejects on the
        # way back out.
        overlay = _round_trip(
            SetIOCommandConfig(io="bus_out_1", value=True, io_origin="BUS_IO")
        )
        self.assertIsInstance(overlay.fields["io_origin"], str)
        self.assertNotIn(".", overlay.fields["io_origin"])

    async def test_the_signal_and_value_survive_alongside_the_origin(self):
        overlay = _round_trip(
            SetIOCommandConfig(io="10012#0003", value=True, io_origin="CONTROLLER")
        )
        self.assertEqual(overlay.fields["io"], "10012#0003")
        self.assertIs(overlay.fields["value"], True)

"""Where along the motion an IO command fires has to survive export and import."""

from __future__ import annotations

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.core.teaching_datasets.routine_builder import overlay_command
from wandelbots.omni.core.teaching_datasets.routine_import import overlay_from_command
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    IOTriggerConfig,
    PauseOnIOCommandConfig,
    SetIOCommandConfig,
    WaitForIOCommandConfig,
)

_DISTANCE = IOTriggerConfig(kind="distance", value=25.0, reference="previous")
_TIME = IOTriggerConfig(kind="time", value=0.5, reference="next")
_PATH_FRACTION = IOTriggerConfig(kind="path_fraction", value=0.25)


def _exported_at(config):
    """The ``at`` trigger of the exported command, unwrapped."""
    at = overlay_command(config).actual_instance.at
    return at.actual_instance if at is not None else None


def _imported_trigger(command: wb_v2_models.Command):
    return overlay_from_command(command.actual_instance, 0).fields["trigger"]


def _command_with_at(at: dict) -> wb_v2_models.Command:
    return wb_v2_models.Command.from_dict(
        {
            "type": "set_io",
            "io_value": {
                "value_type": "boolean",
                "io": "digital_out[0]",
                "value": True,
            },
            "io_origin": "CONTROLLER",
            "at": at,
        }
    )


class TestIoTriggerOnExport(omni.kit.test.AsyncTestCase):
    async def test_set_io_carries_a_distance_trigger(self):
        at = _exported_at(
            SetIOCommandConfig(io="digital_out[0]", value=True, trigger=_DISTANCE)
        )

        self.assertIsInstance(at, wb_v2_models.DistanceTrigger)
        self.assertEqual(("distance", 25.0), (at.type, at.millimeters))
        self.assertEqual(wb_v2_models.AtReference.PREVIOUS, at.reference)

    async def test_wait_for_io_carries_a_time_trigger(self):
        at = _exported_at(
            WaitForIOCommandConfig(io="digital_in[0]", value=True, trigger=_TIME)
        )

        self.assertIsInstance(at, wb_v2_models.TimeTrigger)
        self.assertEqual(("time", 0.5), (at.type, at.seconds))
        self.assertEqual(wb_v2_models.AtReference.NEXT, at.reference)

    async def test_pause_on_io_carries_a_path_fraction_trigger(self):
        at = _exported_at(
            PauseOnIOCommandConfig(
                io="digital_in[0]", value=True, trigger=_PATH_FRACTION
            )
        )

        self.assertIsInstance(at, wb_v2_models.PathFractionTrigger)
        self.assertEqual(("path_fraction", 0.25), (at.type, at.value))

    async def test_a_command_without_a_trigger_has_no_at(self):
        self.assertIsNone(
            _exported_at(SetIOCommandConfig(io="digital_out[0]", value=True))
        )

    async def test_the_trigger_reaches_the_wire(self):
        command = overlay_command(
            SetIOCommandConfig(io="digital_out[0]", value=True, trigger=_DISTANCE)
        )

        self.assertEqual(
            {"type": "distance", "millimeters": 25.0, "reference": "previous"},
            command.to_dict()["at"],
        )


class TestIoTriggerOnImport(omni.kit.test.AsyncTestCase):
    async def test_a_distance_trigger_comes_back(self):
        trigger = _imported_trigger(
            _command_with_at(
                {"type": "distance", "millimeters": 25.0, "reference": "previous"}
            )
        )

        self.assertEqual(_DISTANCE, IOTriggerConfig(**trigger))

    async def test_a_time_trigger_comes_back(self):
        trigger = _imported_trigger(
            _command_with_at({"type": "time", "seconds": 0.5, "reference": "next"})
        )

        self.assertEqual(_TIME, IOTriggerConfig(**trigger))

    async def test_a_path_fraction_trigger_comes_back(self):
        trigger = _imported_trigger(
            _command_with_at({"type": "path_fraction", "value": 0.25})
        )

        self.assertEqual(_PATH_FRACTION, IOTriggerConfig(**trigger))

    async def test_a_command_without_at_has_no_trigger(self):
        command = overlay_command(SetIOCommandConfig(io="digital_out[0]", value=True))

        self.assertIsNone(_imported_trigger(command))

    async def test_every_io_command_keeps_its_trigger_through_a_round_trip(self):
        configs = [
            SetIOCommandConfig(io="digital_out[0]", value=True, trigger=_DISTANCE),
            WaitForIOCommandConfig(io="digital_in[0]", value=True, trigger=_TIME),
            PauseOnIOCommandConfig(
                io="digital_in[1]", value=True, trigger=_PATH_FRACTION
            ),
        ]

        for config in configs:
            overlay = overlay_from_command(overlay_command(config).actual_instance, 0)
            imported = CommandRoutinePlannerConfig(
                name="Weld", commands=[overlay.config_fields()]
            )
            self.assertEqual(config.trigger, imported.commands[0].trigger)

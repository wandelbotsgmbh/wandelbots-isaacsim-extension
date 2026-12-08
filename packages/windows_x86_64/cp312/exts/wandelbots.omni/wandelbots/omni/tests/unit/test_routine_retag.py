"""Unit tests for re-tagging a command routine read back from the dataset service."""

from __future__ import annotations

import copy

import omni.kit.test
from wandelbots_api_client.v2.models import CommandRoutine

from wandelbots.omni.core.teaching_datasets.routine_models import (
    retag_routine,
    unwrap,
)
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    COMMAND_ROUTINE_COLLISION_FREE,
)


def _read_back(payload: dict) -> CommandRoutine:
    """Parse *payload* the way a dataset read hands it back: tags dropped on the way."""
    routine = CommandRoutine.from_dict(copy.deepcopy(payload))
    return CommandRoutine.from_json(routine.to_json())


def _algorithm(routine: CommandRoutine, index: int) -> dict:
    command = unwrap(routine.commands[index])
    return unwrap(command.generator.algorithm).to_dict()


class TestRoutineRetag(omni.kit.test.AsyncTestCase):
    async def test_each_algorithm_gets_its_tag_back(self):
        routine = retag_routine(_read_back(COMMAND_ROUTINE_COLLISION_FREE))

        self.assertEqual(_algorithm(routine, 0)["type"], "rrt_connect")
        self.assertEqual(_algorithm(routine, 1)["type"], "midpoint_insertion")

    async def test_a_fixed_step_size_survives(self):
        payload = copy.deepcopy(COMMAND_ROUTINE_COLLISION_FREE)
        algorithm = payload["commands"][0]["generator"]["algorithm"]
        algorithm.update(step_size=0.05, adaptive_step_size=False, max_step_size=0.05)

        routine = retag_routine(_read_back(payload))

        self.assertAlmostEqual(_algorithm(routine, 0)["step_size"], 0.05)

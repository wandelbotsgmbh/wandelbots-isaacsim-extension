"""Which routines of the previous revision a publish carries over."""

from unittest.mock import patch

import omni.kit.test
from wandelbots_api_client.v2.models import CommandRoutine, GetDatasetResponse

from wandelbots.omni.core.teaching_datasets import publish as publish_module
from wandelbots.omni.core.teaching_datasets.errors import TeachingContractError
from wandelbots.omni.core.teaching_datasets.publish import carried_routines
from wandelbots.omni.core.teaching_datasets.validation import pose_reference_problem
from wandelbots.omni.tests.unit.test_fixtures_teaching import DATASET


def _routine(identifier: str) -> CommandRoutine:
    return CommandRoutine.from_dict(
        {
            "command_routine": identifier,
            "dataset": DATASET,
            "name": identifier.replace("-", " ").title(),
            "commands": [{"type": "wait_for_time", "duration_ms": 10}],
        }
    )


def _previous(*identifiers: str) -> GetDatasetResponse:
    return GetDatasetResponse(
        dataset=DATASET,
        name="Welding cell",
        revision=3,
        created_at="2026-11-17T10:00:00Z",
        updated_at="2026-11-17T10:00:00Z",
        poses=[],
        frames=[],
        command_routines=[_routine(identifier) for identifier in identifiers],
    )


class TestCarriedRoutines(omni.kit.test.AsyncTestCase):
    async def test_a_republished_routine_is_not_carried_twice(self):
        carried = carried_routines(
            _previous("weld-seam", "pick"), replaced={"weld-seam"}
        )

        self.assertEqual(["pick"], [routine.command_routine for routine in carried])

    async def test_the_dropped_routines_are_not_carried(self):
        carried = carried_routines(
            _previous("weld-seam", "pick", "place"),
            replaced=set(),
            drop_routines={"weld-seam", "pick"},
        )

        self.assertEqual(["place"], [routine.command_routine for routine in carried])

    async def test_a_routine_that_cannot_be_sent_back_is_named(self):
        unknown = ValueError("Unknown blending variant: 'BlendingSpline'")

        with patch.object(publish_module, "retag_routine", side_effect=unknown):
            with self.assertRaises(TeachingContractError) as raised:
                carried_routines(_previous("weld-seam"), replaced=set())

        self.assertIn("Weld Seam", str(raised.exception))
        self.assertIn("BlendingSpline", str(raised.exception))

    async def test_a_routine_left_out_is_not_checked(self):
        unknown = ValueError("Unknown blending variant: 'BlendingSpline'")

        with patch.object(publish_module, "retag_routine", side_effect=unknown):
            carried = carried_routines(
                _previous("weld-seam"), replaced=set(), drop_routines={"weld-seam"}
            )

        self.assertEqual([], carried)


def _routine_to(pose_id: str) -> CommandRoutine:
    return CommandRoutine.from_dict(
        {
            "command_routine": "weld",
            "motion_group_setup": {"motion_group_model": "m", "cycle_time": 4},
            "start_joint_position": [0.0] * 6,
            "commands": [
                {
                    "type": "motion_command",
                    "target": {"type": "local_pose", "dataset_pose": pose_id},
                    "path_type": {"path_definition_name": "PathLine"},
                }
            ],
        }
    )


class TestPoseReferenceProblem(omni.kit.test.AsyncTestCase):
    """A stored revision whose routine names a missing pose is reported, not raised."""

    async def test_a_routine_to_a_missing_pose_is_named(self):
        dataset = _previous().model_copy(
            update={"command_routines": [_routine_to("gone")]}
        )

        self.assertIn("weld -> gone", pose_reference_problem(dataset))

    async def test_a_revision_without_references_has_no_problem(self):
        self.assertIsNone(pose_reference_problem(_previous("weld-seam")))

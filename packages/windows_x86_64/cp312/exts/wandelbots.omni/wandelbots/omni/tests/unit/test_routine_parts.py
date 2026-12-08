"""How far a routine of several parts is while one of them runs."""

import omni.kit.test

from types import SimpleNamespace

from wandelbots.omni.ui.tool.command_routine_planner.routine_parts import (
    last_location,
    overall_progress,
    part_label,
    starting_where,
    stitched_commands,
    stitched_trajectory,
)


def _plan(start: float, times, locations):
    return SimpleNamespace(
        joint_trajectory=SimpleNamespace(
            joint_positions=[[start], [start + 0.5]], times=times, locations=locations
        )
    )


class TestOverallProgress(omni.kit.test.AsyncTestCase):
    async def test_one_part_reports_its_own_progress(self):
        self.assertEqual(0.25, overall_progress(0, 0.25, [4.0]))

    async def test_a_later_part_counts_the_parts_before_it(self):
        progress = overall_progress(1, 0.5, [2.0, 2.0])

        self.assertAlmostEqual(0.75, progress)

    async def test_a_later_part_that_has_not_moved_yet_sits_at_its_start(self):
        progress = overall_progress(1, None, [1.0, 3.0])

        self.assertAlmostEqual(0.25, progress)

    async def test_nothing_is_shown_before_the_first_part_moves(self):
        self.assertIsNone(overall_progress(0, None, [1.0, 3.0]))

    async def test_the_parts_become_one_trajectory(self):
        stitched = stitched_trajectory(
            [_plan(0.0, [0.0, 1.0], [0.0, 1.0]), _plan(0.5, [0.0, 2.0], [0.0, 1.0])]
        )

        self.assertEqual([[0.0], [0.5], [1.0]], stitched.joint_positions)
        self.assertEqual([0.0, 1.0, 3.0], stitched.times)
        self.assertEqual([0.0, 1.0, 2.0], stitched.locations)

    async def test_a_part_without_times_leaves_the_whole_trajectory_without(self):
        stitched = stitched_trajectory(
            [_plan(0.0, [0.0, 1.0], [0.0, 1.0]), _plan(0.5, None, [])]
        )

        self.assertEqual([[0.0], [0.5], [1.0]], stitched.joint_positions)
        self.assertEqual([], stitched.times)
        self.assertEqual([], stitched.locations)

    async def test_only_a_routine_of_parts_names_the_part(self):
        self.assertEqual("", part_label(0, 1))
        self.assertEqual("Part 2 of 3: ", part_label(1, 3))


class _Routine:
    """Stands for the routine model: only the copy with an update is used."""

    def __init__(self, start_joint_position=None):
        self.start_joint_position = start_joint_position

    def model_copy(self, update):
        return _Routine(**{"start_joint_position": None, **update})


class TestStartingWhere(omni.kit.test.AsyncTestCase):
    async def test_the_copy_starts_at_the_last_joints_of_the_plan(self):
        routine = _Routine([9.0])

        copy = starting_where(routine, _plan(1.0, [0.0, 1.0], [0.0, 1.0]))

        self.assertEqual([1.5], copy.start_joint_position)
        self.assertEqual([9.0], routine.start_joint_position)
        self.assertIsNot(routine, copy)


class TestStitchedCommands(omni.kit.test.AsyncTestCase):
    async def test_the_commands_of_every_part_follow_in_order(self):
        plans = [
            SimpleNamespace(commands=["a", "b"]),
            SimpleNamespace(commands=["c"]),
        ]

        self.assertEqual(["a", "b", "c"], stitched_commands(plans).commands)

    async def test_a_plan_without_commands_adds_none(self):
        plans = [SimpleNamespace(), SimpleNamespace(commands=None), _plan(0, [], [])]

        self.assertEqual([], stitched_commands(plans).commands)


class TestLastLocation(omni.kit.test.AsyncTestCase):
    async def test_it_is_the_last_location_of_the_trajectory(self):
        self.assertEqual(2.0, last_location(_plan(0.0, [0.0, 1.0], [0.5, 2.0])))

    async def test_it_is_zero_without_locations(self):
        self.assertEqual(0.0, last_location(_plan(0.0, [0.0, 1.0], [])))
        self.assertEqual(0.0, last_location(SimpleNamespace()))


class TestSinglePartTrajectory(omni.kit.test.AsyncTestCase):
    async def test_one_plan_passes_its_trajectory_through(self):
        plan = _plan(0.0, [0.0, 1.0], [0.0, 1.0])

        self.assertIs(plan.joint_trajectory, stitched_trajectory([plan]))


class TestOverallProgressClamp(omni.kit.test.AsyncTestCase):
    async def test_a_progress_above_one_is_clamped(self):
        self.assertEqual(1.0, overall_progress(1, 1.5, [2.0, 2.0]))

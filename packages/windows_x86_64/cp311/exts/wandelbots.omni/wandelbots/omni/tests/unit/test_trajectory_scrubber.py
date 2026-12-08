"""The slider along the planned path."""

from __future__ import annotations

from types import SimpleNamespace

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.widgets.trajectory_scrubber import (
    TrajectoryScrubber,
    joints_at,
    time_at_distance,
)

_TIMES = [0.0, 1.0, 3.0]
_JOINTS = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0]]
#: (seconds, mm travelled): from 1 s to 2 s the tool stands still while the axes turn.
_PATH = [(0.0, 0.0), (1.0, 100.0), (2.0, 100.0), (3.0, 300.0)]


def _sliders(widget: ui.Widget) -> list[ui.FloatSlider]:
    found = [widget] if isinstance(widget, ui.FloatSlider) else []
    for child in ui.Inspector.get_children(widget):
        found.extend(_sliders(child))
    return found


class _FloatAssertions(omni.kit.test.AsyncTestCase):
    def assertJointsAlmostEqual(self, expected, actual):
        self.assertEqual(len(expected), len(actual), actual)
        for want, got in zip(expected, actual):
            self.assertAlmostEqual(want, got, places=6)


class TestJointsAt(_FloatAssertions):
    async def test_a_moment_between_two_samples_lies_between_them(self):
        self.assertJointsAlmostEqual([0.5, 1.0], joints_at(_TIMES, _JOINTS, 0.5))
        self.assertJointsAlmostEqual([2.0, 2.0], joints_at(_TIMES, _JOINTS, 2.0))

    async def test_a_sample_moment_gives_that_sample(self):
        self.assertJointsAlmostEqual([1.0, 2.0], joints_at(_TIMES, _JOINTS, 1.0))

    async def test_moments_outside_the_motion_hold_its_ends(self):
        self.assertJointsAlmostEqual([0.0, 0.0], joints_at(_TIMES, _JOINTS, -1.0))
        self.assertJointsAlmostEqual([3.0, 2.0], joints_at(_TIMES, _JOINTS, 9.0))

    async def test_no_samples_give_no_joints(self):
        self.assertEqual([], joints_at([], [], 1.0))

    async def test_fewer_joint_rows_than_times_are_refused(self):
        with self.assertRaises(ValueError):
            joints_at(_TIMES, _JOINTS[:2], 2.0)

    async def test_two_samples_at_one_moment_give_the_later_one(self):
        times = [0.0, 1.0, 1.0, 2.0]
        joints = [[0.0], [1.0], [5.0], [6.0]]

        self.assertJointsAlmostEqual([5.0], joints_at(times, joints, 1.0))
        self.assertJointsAlmostEqual([5.5], joints_at(times, joints, 1.5))


class TestTimeAtDistance(omni.kit.test.AsyncTestCase):
    async def test_a_length_between_two_samples_lies_between_their_moments(self):
        self.assertAlmostEqual(0.5, time_at_distance(_PATH, 50.0))
        self.assertAlmostEqual(2.5, time_at_distance(_PATH, 200.0))

    async def test_a_stop_of_the_tool_gives_its_first_moment(self):
        self.assertAlmostEqual(1.0, time_at_distance(_PATH, 100.0))

    async def test_lengths_outside_the_path_hold_its_ends(self):
        self.assertAlmostEqual(0.0, time_at_distance(_PATH, -5.0))
        self.assertAlmostEqual(3.0, time_at_distance(_PATH, 999.0))

    async def test_no_path_gives_the_start(self):
        self.assertAlmostEqual(0.0, time_at_distance([], 10.0))

    async def test_a_stop_at_the_start_is_passed_over_for_any_distance_beyond_it(self):
        path = [(0.0, 0.0), (1.0, 0.0), (2.0, 100.0)]

        self.assertAlmostEqual(0.0, time_at_distance(path, 0.0))
        self.assertAlmostEqual(1.5, time_at_distance(path, 50.0))


class TestTrajectoryScrubber(_FloatAssertions):
    async def setUp(self):
        self._scrubbed: list[list[float]] = []
        self._moved: list[list[float]] = []
        self._scrubber = TrajectoryScrubber(
            on_scrub=self._scrubbed.append, on_move_robot=self._moved.append
        )
        self._window = ui.Window("TestTrajectoryScrubber", width=400, height=100)
        with self._window.frame:
            with ui.VStack():
                self._scrubber.build()

    async def tearDown(self):
        self._window.destroy()

    async def _settle(self):
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()

    def _plan(self) -> None:
        self._scrubber.set_trajectory(
            SimpleNamespace(times=_TIMES, joint_positions=_JOINTS)
        )
        self._scrubber.set_path(_PATH)

    async def test_a_plan_and_its_path_bring_the_slider_and_no_ghost(self):
        self._plan()
        await self._settle()

        (slider,) = _sliders(self._window.frame)
        self.assertEqual(0, slider.precision)
        self.assertEqual(300.0, self._scrubber.path_length)
        self.assertEqual([], self._scrubbed)

    async def test_a_plan_without_its_path_shows_no_slider_yet(self):
        self._scrubber.set_trajectory(
            SimpleNamespace(times=_TIMES, joint_positions=_JOINTS)
        )
        await self._settle()

        self.assertEqual([], _sliders(self._window.frame))

    async def test_dragging_shows_the_robot_where_the_tool_got_that_far(self):
        self._plan()

        self._scrubber.scrub_to(50.0)
        self._scrubber.scrub_to(200.0)

        # 200 mm is reached at 2.5 s, between the samples at 1 s and 3 s.
        self.assertEqual(2, len(self._scrubbed))
        self.assertJointsAlmostEqual([0.5, 1.0], self._scrubbed[0])
        self.assertJointsAlmostEqual([2.5, 2.0], self._scrubbed[1])

    async def test_a_robot_that_can_be_placed_follows_the_slider_not_the_ghost(self):
        self._plan()
        self._scrubber.set_robot_movable(True)

        self._scrubber.scrub_to(50.0)

        self.assertEqual(1, len(self._moved))
        self.assertJointsAlmostEqual([0.5, 1.0], self._moved[0])
        self.assertEqual([], self._scrubbed)

    async def test_a_robot_that_cannot_be_placed_gets_the_ghost(self):
        self._plan()
        self._scrubber.set_robot_movable(True)
        self._scrubber.set_robot_movable(False)

        self._scrubber.scrub_to(100.0)

        self.assertFalse(self._scrubber.moves_robot)
        self.assertEqual(1, len(self._scrubbed))
        self.assertJointsAlmostEqual([1.0, 2.0], self._scrubbed[0])
        self.assertEqual([], self._moved)

    async def test_without_a_plan_there_is_no_slider(self):
        self._plan()
        await self._settle()

        self._scrubber.set_trajectory(None)
        await self._settle()

        self.assertEqual([], _sliders(self._window.frame))

    async def test_a_path_that_does_not_start_at_zero_counts_from_its_start(self):
        self._scrubber.set_trajectory(
            SimpleNamespace(times=[0.0, 1.0], joint_positions=[[0.0], [4.0]])
        )
        self._scrubber.set_path([(0.0, 40.0), (1.0, 140.0)])

        self._scrubber.scrub_to(90.0)

        self.assertAlmostEqual(100.0, self._scrubber.path_length)
        self.assertJointsAlmostEqual([2.0], self._scrubbed[0])

    async def test_a_path_the_tool_barely_travels_shows_no_slider(self):
        self._scrubber.set_trajectory(
            SimpleNamespace(times=_TIMES, joint_positions=_JOINTS)
        )
        self._scrubber.set_path([(0.0, 0.0), (1.0, 0.0), (3.0, 0.2)])
        await self._settle()

        self.assertEqual([], _sliders(self._window.frame))

    async def test_without_a_path_there_is_no_slider_and_dragging_moves_nothing(self):
        self._plan()
        await self._settle()

        self._scrubber.set_path(None)
        self._scrubber.scrub_to(50.0)
        await self._settle()

        self.assertEqual([], _sliders(self._window.frame))
        self.assertEqual([], self._scrubbed)
        self.assertEqual([], self._moved)

    async def test_a_robot_that_can_be_placed_but_has_no_callback_gets_the_ghost(self):
        scrubbed: list[list[float]] = []
        scrubber = TrajectoryScrubber(on_scrub=scrubbed.append)
        scrubber.set_trajectory(SimpleNamespace(times=_TIMES, joint_positions=_JOINTS))
        scrubber.set_path(_PATH)
        scrubber.set_robot_movable(True)

        scrubber.scrub_to(100.0)

        self.assertFalse(scrubber.moves_robot)
        self.assertEqual(1, len(scrubbed))

    async def test_the_tooltip_follows_whether_the_robot_can_be_placed(self):
        self._plan()
        await self._settle()
        (slider,) = _sliders(self._window.frame)
        ghost_tooltip = slider.tooltip

        self._scrubber.set_robot_movable(True)

        self.assertNotEqual(ghost_tooltip, slider.tooltip)

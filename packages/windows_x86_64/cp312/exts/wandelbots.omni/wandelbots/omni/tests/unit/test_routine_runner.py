"""Plan and Execute through NOVA's command routines service, with the service faked."""

import asyncio
from contextlib import asynccontextmanager
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.app
import omni.kit.test
import omni.usd
from pxr import Gf, UsdGeom

import wandelbots.omni.ui.tool.command_routine_planner.routine_runner as runner_module
from wandelbots.omni.ui.tool.command_routine_planner.routine_runner import (
    RoutineRunner,
    any_routine_running,
    collision_free_motions,
    planning_status,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_service import (
    RoutineServiceError,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    PoseConfig,
    CommandRoutinePlannerConfig,
)

_TRAJECTORY = SimpleNamespace(joint_positions=[[0.0] * 6, [0.1] * 6])
_PLAN = SimpleNamespace(joint_trajectory=_TRAJECTORY)


def _part_plan(start: float):
    """A planned part from *start* to *start* + 0.5 on every joint."""
    return SimpleNamespace(
        joint_trajectory=SimpleNamespace(
            joint_positions=[[start] * 6, [start + 0.5] * 6],
            times=[0.0, 1.0],
            locations=[0.0, 1.0],
        ),
        commands=[],
    )


def _run(state, index=None, error=None):
    return SimpleNamespace(
        run="run-1", state=state, current_command_index=index, error=error
    )


async def _settle(updates: int = 6) -> None:
    for _ in range(updates):
        await omni.kit.app.get_app().next_update_async()


async def _wait_until(condition, timeout: float = 5.0) -> None:
    """Update Kit until *condition* holds, so a test waits for the event it needs
    and not for a count of updates."""
    deadline = asyncio.get_running_loop().time() + timeout
    while not condition():
        if asyncio.get_running_loop().time() >= deadline:
            raise AssertionError("the condition did not come true in time")
        await omni.kit.app.get_app().next_update_async()


class TestRoutineRunner(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.api_config = SimpleNamespace(host="nova-a")
        self.stream_params = ("cell", "kuka", "0@kuka")
        self.place = AsyncMock()
        self.placers_opened = 0

        @asynccontextmanager
        async def virtual_robot_placer(*_args):
            self.placers_opened += 1
            yield self.place

        # Where the controller reports the robot: a placement and a run move it.
        self.robot_at = [0.0] * 6
        self.service = SimpleNamespace(
            set_virtual_joint_position=AsyncMock(side_effect=self._place_robot),
            is_virtual_controller=AsyncMock(return_value=True),
            virtual_robot_placer=virtual_robot_placer,
            select_virtual_tcp=AsyncMock(),
            current_tcp=AsyncMock(return_value=None),
        )
        self.timeline = MagicMock()
        self.timeline.is_playing.return_value = False
        self.config = CommandRoutinePlannerConfig(
            name="Weld", commands=[PoseConfig(prim_path="/World/p0")]
        )
        self.planned = []
        self.notifications = []
        self.fetch_missing_iks = AsyncMock(return_value=[])
        self.runner = RoutineRunner(
            get_config=lambda: self.config,
            get_api_configuration=lambda: self.api_config,
            get_stream_parameters=lambda: self.stream_params,
            on_planned=self.planned.append,
            on_changed=lambda: None,
            fetch_missing_iks=self.fetch_missing_iks,
        )
        self.patches = [
            patch.object(runner_module, "routines_api_available", lambda: True),
            patch.object(
                runner_module,
                "resolved_routines_for",
                AsyncMock(return_value=["resolved"]),
            ),
            patch.object(runner_module.nm, "post_notification", self._notify),
            patch.object(
                runner_module,
                "get_command_routine_planner_service",
                lambda: self.service,
            ),
            patch.object(
                runner_module,
                "get_current_joint_position",
                AsyncMock(side_effect=lambda *_args: list(self.robot_at)),
            ),
            patch.object(
                runner_module.omni.timeline,
                "get_timeline_interface",
                lambda: self.timeline,
            ),
            # A test that ends with a run still going stops it on destroy.
            patch.object(runner_module, "stop_run", AsyncMock()),
        ]
        for item in self.patches:
            item.start()

    async def tearDown(self):
        self.runner.destroy()
        await _settle(2)
        for item in self.patches:
            item.stop()

    async def _place_robot(self, **placement) -> None:
        self.robot_at = list(placement["joint_position"])

    async def _run_to_the_end(self, *request):
        """A started run that completes with the robot at the end of its plan."""
        self.robot_at = list(request[3].joint_trajectory.joint_positions[-1])
        return _run("COMPLETED", 3)

    def _notify(self, text, **_kwargs):
        self.notifications.append(text)

    async def _plan(self, plan=_PLAN):
        mock = AsyncMock(return_value=plan)
        with patch.object(runner_module, "plan_routine", mock):
            self.runner.plan()
            await _settle()
        return mock

    async def test_planning_reports_its_steps_and_leaves_no_progress_behind(self):
        steps: list[float] = []

        def record_progress() -> None:
            if self.runner.progress is not None and (
                not steps or steps[-1] != self.runner.progress
            ):
                steps.append(self.runner.progress)

        self.runner.destroy()
        self.runner = RoutineRunner(
            get_config=lambda: self.config,
            get_api_configuration=lambda: self.api_config,
            get_stream_parameters=lambda: ("cell", "kuka", "0@kuka"),
            on_planned=self.planned.append,
            on_changed=record_progress,
            fetch_missing_iks=self.fetch_missing_iks,
        )

        await self._plan()

        self.assertEqual([0.4, 0.6], steps)
        self.assertIsNone(self.runner.progress)

    async def test_plan_draws_what_nova_planned(self):
        mock = await self._plan()

        self.assertEqual(self.planned, [_TRAJECTORY])
        # The resolved routine goes to the controller of the selected motion group.
        self.assertEqual(mock.call_args.args[1:], ("cell", "resolved", "kuka"))
        self.assertTrue(self.runner.can_execute())
        self.assertEqual(self.runner.status_kind, "success")

    async def test_moving_a_via_pose_turns_execute_off(self):
        stage = omni.usd.get_context().get_stage()
        via = UsdGeom.Xform.Define(stage, "/World/via")
        self.config = self.config.model_copy(deep=True)
        self.config.poses[0].path_options.via_pose_prim_path = "/World/via"
        await self._plan()
        self.assertTrue(self.runner.can_execute())

        via.AddTranslateOp().Set(Gf.Vec3d(0.1, 0.0, 0.0))

        self.assertFalse(self.runner.can_execute())

    async def test_moving_the_robot_turns_execute_off(self):
        stage = omni.usd.get_context().get_stage()
        robot = UsdGeom.Xform.Define(stage, "/World/robot")
        self.config = self.config.model_copy(update={"robot_prim_path": "/World/robot"})
        await self._plan()
        self.assertTrue(self.runner.can_execute())

        robot.AddTranslateOp().Set(Gf.Vec3d(0.5, 0.0, 0.0))

        self.assertFalse(self.runner.can_execute())

    async def test_an_edit_while_the_controller_is_checked_drops_the_plan(self):
        async def edit_while_asked(*_args):
            self.config = self.config.model_copy(update={"cycle_time": 12})
            return True

        self.service.is_virtual_controller.side_effect = edit_while_asked

        await self._plan()

        self.assertEqual([], self.planned)
        self.assertFalse(self.runner.can_execute())

    async def test_plan_fetches_the_missing_iks_first(self):
        await self._plan()

        self.fetch_missing_iks.assert_awaited_once()
        self.assertEqual(self.planned, [_TRAJECTORY])

    async def test_an_ik_error_ends_planning_with_a_message(self):
        self.fetch_missing_iks.side_effect = RuntimeError("controller gone")

        mock = await self._plan()

        mock.assert_not_called()
        self.assertIn("controller gone", self.notifications[-1])
        self.assertFalse(self.runner.busy)

    async def test_a_pose_without_ik_solution_is_not_planned(self):
        self.fetch_missing_iks.return_value = ["Pose_2"]

        mock = await self._plan()

        mock.assert_not_called()
        self.assertIn("Pose_2", self.notifications[0])
        self.assertFalse(self.runner.can_execute())

    async def test_the_posture_the_plan_selects_keeps_execute_on(self):
        def select_planned_posture(_trajectory):
            # What showing a plan does for a pose whose posture the planner picks.
            self.config = self.config.model_copy(deep=True)
            self.config.poses[0].selected_config_idx = 1

        self.runner.destroy()
        self.runner = RoutineRunner(
            get_config=lambda: self.config,
            get_api_configuration=lambda: self.api_config,
            get_stream_parameters=lambda: ("cell", "kuka", "0@kuka"),
            on_planned=select_planned_posture,
            on_changed=lambda: None,
            fetch_missing_iks=self.fetch_missing_iks,
        )

        await self._plan()

        self.assertTrue(self.runner.can_execute())

    async def test_a_change_after_planning_switches_execute_off(self):
        await self._plan()
        self.config = self.config.model_copy(update={"name": "Changed"})
        self.assertFalse(self.runner.can_execute())

    async def test_a_plan_keeps_the_generated_path_into_each_pose(self):
        self.config = CommandRoutinePlannerConfig(
            name="Weld",
            commands=[
                PoseConfig(prim_path="/World/p0"),
                PoseConfig(prim_path="/World/p1"),
            ],
        )
        steps = [{"path": {"target_joint_position": [0.5] * 6}}, {"path": {}}]
        plan = SimpleNamespace(
            joint_trajectory=_TRAJECTORY,
            commands=[{"command": {"type": "motion_command"}, "generated_path": steps}],
        )

        await self._plan(plan)

        self.assertEqual(steps, self.runner.generated_path_into(1))
        self.assertEqual([], self.runner.generated_path_into(0))

    async def test_a_change_after_planning_drops_the_generated_path(self):
        self.config = CommandRoutinePlannerConfig(
            name="Weld",
            commands=[
                PoseConfig(prim_path="/World/p0"),
                PoseConfig(prim_path="/World/p1"),
            ],
        )
        plan = SimpleNamespace(
            joint_trajectory=_TRAJECTORY,
            commands=[
                {"command": {"type": "motion_command"}, "generated_path": [{}, {}]}
            ],
        )
        await self._plan(plan)

        self.config = self.config.model_copy(update={"name": "Changed"})

        self.assertEqual([], self.runner.generated_path_into(1))

    async def _plan_parts(self):
        first, second = MagicMock(), MagicMock()
        first.tcp, second.tcp = "flange", "gripper"
        chained = MagicMock()
        second.model_copy.return_value = chained
        plans = [_part_plan(0.0), _part_plan(0.5)]
        mock = AsyncMock(side_effect=plans)
        with (
            patch.object(
                runner_module,
                "resolved_routines_for",
                AsyncMock(return_value=[first, second]),
            ),
            patch.object(runner_module, "plan_routine", mock),
        ):
            self.runner.plan()
            await _settle()
        return mock, first, second, chained, plans

    async def test_a_part_starts_where_the_plan_before_it_ends(self):
        mock, first, second, chained, _plans = await self._plan_parts()

        self.assertEqual([first, chained], [c.args[2] for c in mock.call_args_list])
        second.model_copy.assert_called_once_with(
            update={"start_joint_position": [0.5] * 6}
        )

    async def test_the_parts_are_shown_as_one_trajectory(self):
        await self._plan_parts()

        (shown,) = self.planned
        self.assertEqual([[0.0] * 6, [0.5] * 6, [1.0] * 6], shown.joint_positions)
        self.assertEqual([0.0, 1.0, 2.0], shown.times)
        self.assertTrue(self.runner.can_execute())

    async def test_execute_runs_the_parts_one_after_another(self):
        _mock, _first, _second, _chained, plans = await self._plan_parts()

        start = await self._execute()

        self.assertEqual(plans, [c.args[3] for c in start.call_args_list])
        self.assertEqual(self.runner.status, "Run completed.")

    async def test_each_part_runs_with_its_tcp_selected_on_a_virtual_robot(self):
        await self._plan_parts()
        happened: list[str] = []
        self.service.select_virtual_tcp.side_effect = lambda *args: happened.append(
            f"select {args[4]}"
        )

        async def run_part(*request):
            happened.append("run")
            return await self._run_to_the_end(*request)

        await self._execute(AsyncMock(side_effect=run_part))

        self.assertEqual(["select flange", "run", "select gripper", "run"], happened)
        self.assertEqual(
            (self.api_config, "cell", "kuka", "0@kuka"),
            self.service.select_virtual_tcp.await_args.args[:4],
        )

    async def test_the_tcp_the_virtual_robot_had_is_given_back_after_the_run(self):
        self.service.current_tcp.return_value = "pendant"
        await self._plan_parts()

        await self._execute()

        selected = [
            call.args[4] for call in self.service.select_virtual_tcp.await_args_list
        ]
        self.assertEqual(["flange", "gripper", "pendant"], selected)

    async def test_a_real_robot_gets_no_tcp_selected(self):
        self.service.is_virtual_controller.return_value = False
        await self._plan_parts()

        await self._execute()

        self.service.select_virtual_tcp.assert_not_called()

    async def test_a_part_runs_when_its_tcp_cannot_be_selected(self):
        await self._plan_parts()
        self.service.select_virtual_tcp.side_effect = RuntimeError("404 Not Found")

        start = await self._execute()

        self.assertEqual(2, start.call_count)
        self.assertEqual(self.runner.status, "Run completed.")

    async def test_a_virtual_robot_off_the_next_part_s_start_is_placed_there(self):
        await self._plan_parts()
        # The run completes, but the controller still reports the old joints.
        stays = AsyncMock(return_value=_run("COMPLETED", 3))

        with patch.object(runner_module, "PLACE_TIMEOUT_S", 0.0):
            start = await self._execute(stays)

        self.assertEqual(2, start.call_count)
        placed = [
            call.kwargs["joint_position"]
            for call in self.service.set_virtual_joint_position.await_args_list
        ]
        self.assertEqual([[0.0] * 6, [0.5] * 6], placed)
        self.assertEqual(self.runner.status, "Run completed.")

    async def test_a_real_robot_off_the_next_part_s_start_ends_the_routine(self):
        self.service.is_virtual_controller.return_value = False
        await self._plan_parts()
        stays = AsyncMock(return_value=_run("COMPLETED", 3))

        with patch.object(runner_module, "PLACE_TIMEOUT_S", 0.0):
            start = await self._execute(stays)

        self.assertEqual(1, start.call_count)
        self.service.set_virtual_joint_position.assert_not_called()
        self.assertIn("Part 2 of 2", self.runner.status)
        self.assertIn("not at the start", self.runner.status)

    async def test_a_routine_edited_between_its_parts_runs_no_further(self):
        await self._plan_parts()

        async def edited_meanwhile(*request):
            self.config = self.config.model_copy(update={"name": "Changed"})
            return await self._run_to_the_end(*request)

        start = await self._execute(AsyncMock(side_effect=edited_meanwhile))

        self.assertEqual(1, start.call_count)
        self.assertIn("changed while it ran", self.runner.status)

    async def test_a_stop_that_comes_as_a_part_ends_starts_no_further_part(self):
        await self._plan_parts()
        start = AsyncMock(return_value=_run("RUNNING", 0))

        async def complete_as_stop_lands(*_args):
            self.runner.stop()
            self.robot_at = [0.5] * 6
            return _run("COMPLETED", 3)

        with (
            patch.object(runner_module, "start_run", start),
            patch.object(runner_module, "get_run", complete_as_stop_lands),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _wait_until(lambda: not self.runner.busy)

        self.assertEqual(1, start.call_count)
        self.assertEqual("Execution stopped before part 2 started.", self.runner.status)
        self.assertEqual("warning", self.runner.status_kind)

    async def test_a_stop_after_the_last_part_leaves_it_completed(self):
        await self._plan()
        start = AsyncMock(return_value=_run("RUNNING", 0))

        async def complete_as_stop_lands(*_args):
            self.runner.stop()
            return _run("COMPLETED", 3)

        with (
            patch.object(runner_module, "start_run", start),
            patch.object(runner_module, "get_run", complete_as_stop_lands),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _wait_until(lambda: not self.runner.busy)

        self.assertEqual("Run completed.", self.runner.status)

    async def test_a_part_that_does_not_complete_ends_the_routine(self):
        await self._plan_parts()

        start = await self._execute(AsyncMock(return_value=_run("STOPPED", 1)))

        self.assertEqual(1, start.call_count)
        self.assertEqual("Part 1 of 2: Run stopped.", self.runner.status)

    async def test_a_refused_plan_names_the_command(self):
        failure = AsyncMock(side_effect=RoutineServiceError("unreachable", 2))
        with patch.object(runner_module, "plan_routine", failure):
            self.runner.plan()
            await _settle()
        self.assertEqual(self.planned, [])
        self.assertIn("at command 3", self.notifications[0])
        self.assertEqual(self.runner.status_kind, "warning")
        self.assertFalse(self.runner.can_execute())

    async def test_execute_runs_the_plan_until_it_completes(self):
        await self._plan()
        start = AsyncMock(return_value=_run("PREPARING"))
        poll = AsyncMock(side_effect=[_run("RUNNING", 1), _run("COMPLETED", 3)])
        with (
            patch.object(runner_module, "start_run", start),
            patch.object(runner_module, "get_run", poll),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _wait_until(lambda: not self.runner.busy)

        self.assertEqual(start.call_args.args[2], "kuka")
        self.assertIs(start.call_args.args[3], _PLAN)
        self.assertFalse(self.runner.running)
        self.assertEqual(self.runner.status, "Run completed.")
        self.assertEqual(self.runner.status_kind, "success")

    async def _execute(self, start=None):
        start = start or AsyncMock(side_effect=self._run_to_the_end)
        with (
            patch.object(runner_module, "start_run", start),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _wait_until(lambda: not self.runner.busy)
        return start

    async def test_execute_places_the_robot_at_the_plan_start_first(self):
        await self._plan()

        start = await self._execute()

        self.service.set_virtual_joint_position.assert_awaited_once_with(
            api_configuration=self.api_config,
            cell="cell",
            controller="kuka",
            motion_group="0@kuka",
            joint_position=[0.0] * 6,
        )
        start.assert_awaited_once()

    async def test_a_robot_that_does_not_arrive_starts_no_run(self):
        await self._plan()
        with (
            patch.object(
                runner_module,
                "get_current_joint_position",
                AsyncMock(return_value=[0.5] * 6),
            ),
            patch.object(runner_module, "PLACE_TIMEOUT_S", 0.0),
        ):
            start = await self._execute()

        start.assert_not_called()
        self.assertIn("did not report the start joints", self.notifications[-1])

    async def test_plan_stops_a_playing_timeline(self):
        self.timeline.is_playing.return_value = True

        await self._plan()

        self.timeline.stop.assert_called_once()

    async def test_plan_leaves_the_timeline_playing_under_another_card_s_run(self):
        class RunningElsewhere(RoutineRunner):
            running = property(lambda _self: True)

        other_card = RunningElsewhere(
            get_config=lambda: self.config,
            get_api_configuration=lambda: self.api_config,
            get_stream_parameters=lambda: self.stream_params,
            on_planned=lambda _plan: None,
            on_changed=lambda: None,
            fetch_missing_iks=self.fetch_missing_iks,
        )
        self.timeline.is_playing.return_value = True
        try:
            await self._plan()
        finally:
            other_card.destroy()

        self.timeline.stop.assert_not_called()

    async def test_plan_leaves_a_stopped_timeline_alone(self):
        await self._plan()

        self.timeline.stop.assert_not_called()

    async def test_execute_plays_a_stopped_timeline(self):
        await self._plan()

        await self._execute()

        self.timeline.play.assert_called_once()

    async def test_execute_leaves_a_playing_timeline_alone(self):
        await self._plan()
        self.timeline.is_playing.return_value = True

        await self._execute()

        self.timeline.play.assert_not_called()

    async def test_a_failed_move_to_the_start_starts_no_run(self):
        await self._plan()
        self.service.set_virtual_joint_position.side_effect = RuntimeError(
            "not a virtual controller"
        )

        start = await self._execute()

        start.assert_not_called()
        self.assertIn("not a virtual controller", self.notifications[-1])

    async def test_the_status_counts_the_seconds_while_nova_plans(self):
        statuses: list[str] = []
        self.runner.destroy()
        self.runner = RoutineRunner(
            get_config=lambda: self.config,
            get_api_configuration=lambda: self.api_config,
            get_stream_parameters=lambda: ("cell", "kuka", "0@kuka"),
            on_planned=self.planned.append,
            on_changed=lambda: statuses.append(self.runner.status),
            fetch_missing_iks=self.fetch_missing_iks,
        )

        async def slow_plan(*_args):
            await asyncio.sleep(0.1)
            return _PLAN

        with (
            patch.object(runner_module, "plan_routine", slow_plan),
            patch.object(runner_module, "PLAN_TICK_S", 0.02),
        ):
            self.runner.plan()
            await asyncio.sleep(0.3)
            await _settle()

        # Set when the request goes out, and again on every tick while it waits.
        self.assertGreater(statuses.count("Planning on NOVA ... 0 s"), 1)
        self.assertEqual(self.planned, [_TRAJECTORY])

    async def _place_after_planning(self, *joints):
        await self._plan()
        for joint_values in joints:
            self.runner.place_robot(joint_values)
        await _settle()

    def _placed(self) -> list[list[float]]:
        return [call.args[0] for call in self.place.await_args_list]

    async def test_slider_moves_place_only_the_latest_joints_while_one_is_out(self):
        released = asyncio.Event()

        async def slow_place(_joints):
            await released.wait()

        self.place.side_effect = slow_place
        await self._place_after_planning([0.1] * 6)
        for value in (0.2, 0.3):
            self.runner.place_robot([value] * 6)

        released.set()
        await _wait_until(lambda: len(self._placed()) == 2)

        self.assertEqual([[0.1] * 6, [0.3] * 6], self._placed())
        # One client and one mode check for the whole drag.
        self.assertEqual(1, self.placers_opened)
        self.timeline.play.assert_called_once()

    async def test_a_robot_on_a_physical_controller_is_never_placed(self):
        self.service.is_virtual_controller.return_value = False

        await self._place_after_planning([0.1] * 6)

        self.assertFalse(self.runner.robot_placeable)
        self.assertEqual([], self._placed())

    async def test_a_failed_placement_is_reported_and_ends_the_robot_moves(self):
        self.place.side_effect = RuntimeError("refused")

        await self._place_after_planning([0.1] * 6)
        self.runner.place_robot([0.2] * 6)
        await _settle()

        self.assertFalse(self.runner.robot_placeable)
        self.assertEqual([[0.1] * 6], self._placed())
        self.assertIn("refused", self.notifications[-1])

    async def test_a_plan_for_a_routine_changed_meanwhile_is_not_shown(self):
        async def plan_while_edited(*_args):
            # The user edits the routine while NOVA plans it.
            self.config = self.config.model_copy(update={"name": "Edited"})
            return _PLAN

        with patch.object(runner_module, "plan_routine", plan_while_edited):
            self.runner.plan()
            await _settle()

        self.assertEqual([], self.planned)
        self.assertFalse(self.runner.can_execute())
        self.assertIn("changed while NOVA planned", self.runner.status)

    async def test_a_plan_asked_for_while_nova_plans_follows_it(self):
        released = asyncio.Event()
        requests = []

        async def slow_plan(*_args):
            requests.append(self.config.name)
            if len(requests) == 1:
                await released.wait()
            return _PLAN

        with patch.object(runner_module, "plan_routine", slow_plan):
            self.runner.plan()
            await _settle()
            self.config = self.config.model_copy(update={"name": "Edited"})
            self.runner.plan()
            released.set()
            await _wait_until(lambda: bool(self.planned) and not self.runner.busy)

        # The first plan is for the old routine and dropped; the second is shown.
        self.assertEqual(["Weld", "Edited"], requests)
        self.assertEqual([_TRAJECTORY], self.planned)
        self.assertTrue(self.runner.can_execute())

    async def test_a_real_robot_is_not_placed_but_has_to_stand_at_the_start(self):
        self.service.is_virtual_controller.return_value = False
        await self._plan()

        start = await self._execute()

        self.service.set_virtual_joint_position.assert_not_called()
        start.assert_awaited_once()

    async def test_a_real_robot_away_from_the_start_starts_no_run(self):
        self.service.is_virtual_controller.return_value = False
        await self._plan()
        with patch.object(
            runner_module,
            "get_current_joint_position",
            AsyncMock(return_value=[0.5] * 6),
        ):
            start = await self._execute()

        self.service.set_virtual_joint_position.assert_not_called()
        start.assert_not_called()
        self.assertIn("not at the start", self.notifications[-1])

    async def test_whether_a_robot_is_virtual_is_asked_per_instance(self):
        await self._plan()
        self.assertTrue(self.runner.robot_placeable)

        # Another instance with a controller of the same name, a real one there.
        self.api_config = SimpleNamespace(host="nova-b")
        self.service.is_virtual_controller.return_value = False
        await self._plan()

        self.assertFalse(self.runner.robot_placeable)
        self.assertEqual(2, self.service.is_virtual_controller.await_count)

    async def _execute_polled(self, polls, *, retries=2, until_ended=True):
        """Execute with *polls* as what each poll of the run answers or raises. A run
        that stays open is given a moment instead of waited for."""
        await self._plan()
        with (
            patch.object(
                runner_module,
                "start_run",
                AsyncMock(return_value=_run("RUNNING", 0)),
            ),
            patch.object(runner_module, "get_run", polls),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
            patch.object(runner_module, "POLL_RETRIES", retries),
        ):
            self.runner.execute()
            if until_ended:
                await _wait_until(lambda: not self.runner.busy)
            else:
                await _settle(30)

    async def test_a_paused_run_says_so(self):
        answers = iter([_run("PAUSED", 1)])
        never = asyncio.Event()

        async def paused_then_quiet(*_args):
            for answer in answers:
                return answer
            await never.wait()

        await self._execute_polled(paused_then_quiet, until_ended=False)

        self.assertTrue(self.runner.running)
        self.assertEqual("Paused at command 2 ...", self.runner.status)

    async def test_an_unanswered_poll_is_asked_again(self):
        unanswered = RoutineServiceError("timeout", retryable=True)

        await self._execute_polled(
            AsyncMock(side_effect=[unanswered, unanswered, _run("COMPLETED", 3)])
        )

        self.assertEqual("Run completed.", self.runner.status)
        self.assertFalse(self.runner.running)

    async def test_a_run_whose_progress_is_lost_can_still_be_stopped(self):
        await self._execute_polled(
            AsyncMock(side_effect=RoutineServiceError("timeout", retryable=True))
        )
        self.assertTrue(self.runner.running)
        self.assertIn("may still be running", self.notifications[-1])
        # The selection moved on; the stop still goes where the run was started.
        self.stream_params = ("other-cell", "kuka", "0@kuka")
        stop = AsyncMock()

        with patch.object(runner_module, "stop_run", stop):
            self.runner.stop()
            await _settle()

        stop.assert_awaited_once_with(self.api_config, "cell", "kuka", "run-1")
        self.assertFalse(self.runner.running)

    async def test_closing_the_card_stops_its_run(self):
        never = asyncio.Event()

        async def poll_until_closed(*_args):
            await never.wait()

        stop = AsyncMock()
        await self._plan()
        with (
            patch.object(
                runner_module, "start_run", AsyncMock(return_value=_run("RUNNING", 0))
            ),
            patch.object(runner_module, "get_run", poll_until_closed),
            patch.object(runner_module, "stop_run", stop),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _settle()
            self.assertTrue(self.runner.running)

            self.runner.destroy()
            await _settle()

        stop.assert_awaited_once_with(self.api_config, "cell", "kuka", "run-1")

    async def test_a_refused_poll_keeps_the_run_stoppable(self):
        await self._execute_polled(
            AsyncMock(
                side_effect=RoutineServiceError("Internal Server Error", status=500)
            )
        )

        self.assertTrue(self.runner.running)
        self.assertIn("may still be running", self.notifications[-1])

    async def _stop_lost_run(self, stop_error: RoutineServiceError) -> None:
        await self._execute_polled(
            AsyncMock(side_effect=RoutineServiceError("timeout", retryable=True))
        )
        with patch.object(runner_module, "stop_run", AsyncMock(side_effect=stop_error)):
            self.runner.stop()
            await _settle()

    async def test_a_lost_run_nova_no_longer_knows_is_let_go(self):
        await self._stop_lost_run(RoutineServiceError("Not Found", status=404))

        self.assertFalse(self.runner.running)
        self.assertTrue(self.runner.can_plan())

    async def test_a_refused_stop_of_a_followed_run_is_shown(self):
        never = asyncio.Event()

        async def poll_until_closed(*_args):
            await never.wait()

        await self._plan()
        with (
            patch.object(
                runner_module, "start_run", AsyncMock(return_value=_run("RUNNING", 0))
            ),
            patch.object(runner_module, "get_run", poll_until_closed),
            patch.object(
                runner_module,
                "stop_run",
                AsyncMock(side_effect=RoutineServiceError("Conflict", status=409)),
            ),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _settle()
            self.runner.stop()
            await _settle()

            self.assertTrue(self.runner.running)
            self.assertIn("Stopping failed", self.notifications[-1])

    async def test_a_stop_that_got_no_answer_keeps_the_run(self):
        await self._stop_lost_run(RoutineServiceError("timeout", retryable=True))

        self.assertTrue(self.runner.running)

    async def test_a_run_started_after_its_card_closed_is_stopped(self):
        started = asyncio.Event()
        answer = asyncio.Event()

        async def start_slowly(*_args):
            started.set()
            await answer.wait()
            return _run("RUNNING", 0)

        stopped = asyncio.Event()
        stop = AsyncMock(side_effect=lambda *_args: stopped.set())
        await self._plan()
        with (
            patch.object(runner_module, "start_run", start_slowly),
            patch.object(runner_module, "stop_run", stop),
        ):
            self.runner.execute()
            await started.wait()
            self.runner.destroy()
            answer.set()
            await asyncio.wait_for(stopped.wait(), timeout=5)

        stop.assert_awaited_once_with(self.api_config, "cell", "kuka", "run-1")

    async def test_stop_while_the_run_starts_calls_the_start_off(self):
        started = asyncio.Event()
        answer = asyncio.Event()
        stopped = asyncio.Event()

        async def start_slowly(*_args):
            started.set()
            await answer.wait()
            return _run("RUNNING", 0)

        stop = AsyncMock(side_effect=lambda *_args: stopped.set())
        await self._plan()
        with (
            patch.object(runner_module, "start_run", start_slowly),
            patch.object(runner_module, "stop_run", stop),
        ):
            self.runner.execute()
            await started.wait()
            self.runner.stop()
            answer.set()
            # NOVA started the run anyway: it is stopped once it is known.
            await asyncio.wait_for(stopped.wait(), timeout=5)
            await _settle()

        self.assertFalse(self.runner.running)
        self.assertIn("stopped before the run started", self.runner.status)

    async def test_a_start_without_answer_warns_that_the_run_may_go_on(self):
        await self._plan()
        with patch.object(
            runner_module,
            "start_run",
            AsyncMock(side_effect=RoutineServiceError("timeout", retryable=True)),
        ):
            self.runner.execute()
            await _settle()

        self.assertIn("may have started", self.notifications[-1])

    async def test_a_change_of_the_view_after_planning_keeps_execute_on(self):
        await self._plan()
        self.config = self.config.model_copy(
            update={
                "collapsed": True,
                "poses_collapsed": True,
                "trajectory_color": [0.1, 0.2, 0.3, 1.0],
                "velocity_coloring": not self.config.velocity_coloring,
                "live_update": not self.config.live_update,
            }
        )
        self.assertTrue(self.runner.can_execute())

    def _card_running_on(self, controller: str, host: str = "nova-a") -> RoutineRunner:
        class RunningElsewhere(RoutineRunner):
            running = property(lambda _self: True)

        return RunningElsewhere(
            get_config=lambda: self.config,
            get_api_configuration=lambda: SimpleNamespace(host=host),
            get_stream_parameters=lambda: ("cell", controller, f"0@{controller}"),
            on_planned=lambda _plan: None,
            on_changed=lambda: None,
        )

    async def test_another_card_s_run_on_the_controller_keeps_the_robot(self):
        await self._plan()
        self.assertTrue(self.runner.can_execute())
        other_card = self._card_running_on("kuka")
        try:
            self.assertFalse(self.runner.can_execute())
            self.runner.place_robot([0.5] * 6)
            await _settle()
        finally:
            other_card.destroy()

        self.assertEqual([], self._placed())

    async def test_a_controller_of_the_same_name_on_another_instance_is_another(self):
        await self._plan()
        other_card = self._card_running_on("kuka", host="nova-b")
        try:
            self.assertTrue(self.runner.can_execute())
        finally:
            other_card.destroy()

    async def test_a_run_on_another_controller_leaves_execute_on(self):
        await self._plan()
        other_card = self._card_running_on("fanuc")
        try:
            self.assertTrue(self.runner.can_execute())
        finally:
            other_card.destroy()

    async def test_a_run_counts_as_running_while_it_starts(self):
        started = asyncio.Event()
        answer = asyncio.Event()

        async def start_slowly(*_args):
            started.set()
            await answer.wait()
            return _run("COMPLETED", 0)

        await self._plan()
        with patch.object(runner_module, "start_run", start_slowly):
            self.runner.execute()
            await started.wait()
            self.assertFalse(self.runner.running)
            self.assertTrue(any_routine_running())
            answer.set()
            await _settle()

        self.assertFalse(any_routine_running())

    async def test_execute_drops_a_slider_step_still_waiting(self):
        await self._plan()

        self.runner.place_robot([0.5] * 6)
        await self._execute()

        self.assertEqual([], self._placed())
        self.service.set_virtual_joint_position.assert_awaited_once()

    async def test_a_failed_run_is_reported(self):
        await self._plan()
        error = SimpleNamespace(message="e-stop", command_index=0)
        with (
            patch.object(
                runner_module, "start_run", AsyncMock(return_value=_run("PREPARING"))
            ),
            patch.object(
                runner_module,
                "get_run",
                AsyncMock(return_value=_run("FAILED", 0, error)),
            ),
            patch.object(runner_module, "POLL_INTERVAL_S", 0.0),
        ):
            self.runner.execute()
            await _wait_until(lambda: not self.runner.busy)
        self.assertIn("e-stop", self.notifications[-1])
        self.assertIn("at command 1", self.notifications[-1])


class TestPlanningStatus(omni.kit.test.AsyncTestCase):
    def _config(self, collision_setup):
        return CommandRoutinePlannerConfig(
            name="Weld",
            collision_setup=collision_setup,
            commands=[
                PoseConfig(prim_path="/World/p0"),
                PoseConfig(prim_path="/World/p1"),
                PoseConfig(prim_path="/World/p2", collision_check=False),
                PoseConfig(prim_path="/World/p3"),
            ],
        )

    async def test_motions_after_the_start_that_keep_the_check_are_collision_free(
        self,
    ):
        self.assertEqual(2, collision_free_motions(self._config("cell")))

    async def test_without_a_collision_setup_no_motion_is_collision_free(self):
        self.assertEqual(0, collision_free_motions(self._config(None)))

    async def test_the_status_names_the_seconds_and_the_collision_free_motions(self):
        self.assertEqual("Planning on NOVA ... 4 s", planning_status(4, 0))
        self.assertEqual(
            "Planning on NOVA ... 4 s (1 collision-free motion)", planning_status(4, 1)
        )
        self.assertEqual(
            "Planning on NOVA ... 0 s (3 collision-free motions)",
            planning_status(0, 3),
        )

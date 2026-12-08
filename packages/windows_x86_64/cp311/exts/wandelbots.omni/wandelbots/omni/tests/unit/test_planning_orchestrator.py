"""Unit tests for PlanningOrchestrator."""

from __future__ import annotations

import asyncio
import contextlib
from unittest.mock import AsyncMock, MagicMock, patch

from wandelbots_api_client.v2.exceptions import ApiException

import omni.kit.test
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures import (
    SAMPLE_JOINT_CONFIGS,
    make_mock_api_configuration,
)
from wandelbots.omni.ui.tool.command_routine_planner.events import (
    CommandRoutinePlannerEvents,
)
from wandelbots.omni.ui.tool.command_routine_planner.planning_orchestrator import (
    PlanningOrchestrator,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseItem,
    PoseModel,
)

_ORCHESTRATOR = "wandelbots.omni.ui.tool.command_routine_planner.planning_orchestrator"


def _close_coro_side_effect(coro):
    """Close the coroutine to suppress 'was never awaited' warnings."""
    coro.close()
    return MagicMock()


def _trajectory(sample_count: int) -> wb_v2_models.JointTrajectory:
    return wb_v2_models.JointTrajectory(
        joint_positions=SAMPLE_JOINT_CONFIGS[:sample_count],
        locations=[float(i) for i in range(sample_count)],
        times=[float(i) for i in range(sample_count)],
    )


class TestPlanningOrchestrator(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.pose_model = PoseModel()
        self.api_config = make_mock_api_configuration()
        self.on_plan_complete = MagicMock()
        self.events = CommandRoutinePlannerEvents()
        self.events.plan_complete.connect(self.on_plan_complete)

    async def tearDown(self):
        pass

    def _create_orchestrator(
        self,
        collision_setup: str | None = None,
        settings: dict | None = None,
        get_mg_prim_path=lambda: "/World/robot",
    ) -> PlanningOrchestrator:
        all_settings = {"tcp_velocity": 500.0, "tcp_acceleration": 2000.0}
        all_settings.update(settings or {})
        return PlanningOrchestrator(
            pose_model=self.pose_model,
            get_api_config=lambda: self.api_config,
            get_stream_params=lambda: ("cell", "ur10e", "0@ur10e"),
            get_mg_prim_path=get_mg_prim_path,
            get_selected_tcp=lambda: "tcp_flange",
            get_settings=lambda: all_settings,
            events=self.events,
        )

    def _add_poses_to_model(self, count: int = 3) -> list[PoseItem]:
        items = []
        for i in range(count):
            item = self.pose_model.add_pose(
                f"/World/p{i}",
                f"Pose_{i}",
                WSPose(pose=[100.0 * i, 200.0, 300.0, 0.0, 3.14, 0.0]),
            )
            item.joint_configs = [SAMPLE_JOINT_CONFIGS[0]]
            item.selected_config_idx = 0
            items.append(item)
        return items

    # -- Initial state ---------------------------------------------------------

    async def test_initial_state(self):
        orch = self._create_orchestrator()
        self.assertFalse(orch.trajectory_planned)
        self.assertIsNone(orch.planned_joint_trajectory)
        self.assertIsNone(orch.trajectory_name)

    async def test_adopt_plan_takes_the_trajectory_nova_planned(self):
        orch = self._create_orchestrator()
        trajectory = _trajectory(3)

        orch.adopt_plan(trajectory)

        self.assertTrue(orch.trajectory_planned)
        self.assertIs(orch.planned_joint_trajectory, trajectory)
        self.assertFalse(orch.trajectory_stale)
        self.on_plan_complete.assert_called_once_with(trajectory)

    # -- invalidate() ----------------------------------------------------------

    async def test_invalidate_keeps_trajectory_but_marks_stale(self):
        # By default invalidate() must NOT delete the planned trajectory; it keeps
        # the curve/result and only marks it stale so the user still sees the last
        # result until they re-plan. (Per-pose reachable/planned state is cleared.)
        orch = self._create_orchestrator()
        orch._trajectory_planned = True
        trajectory = MagicMock()
        orch._planned_joint_trajectory = trajectory
        items = self._add_poses_to_model(2)
        items[0].reachable = True
        items[1].planned = True

        orch.invalidate()

        self.assertTrue(orch.trajectory_planned)
        self.assertEqual(orch.planned_joint_trajectory, trajectory)
        self.assertTrue(orch.trajectory_stale)
        for item in items:
            self.assertIsNone(item.reachable)
            self.assertIsNone(item.planned)

    async def test_invalidate_with_remove_visualization_clears_trajectory(self):
        orch = self._create_orchestrator()
        orch._trajectory_planned = True
        orch._planned_joint_trajectory = MagicMock()
        items = self._add_poses_to_model(2)
        items[0].reachable = True
        items[1].planned = True

        orch.invalidate(remove_visualization=True)

        self.assertFalse(orch.trajectory_planned)
        self.assertIsNone(orch.planned_joint_trajectory)
        self.assertFalse(orch.trajectory_stale)
        for item in items:
            self.assertIsNone(item.reachable)
            self.assertIsNone(item.planned)

    async def test_invalidate_does_nothing_when_not_planned(self):
        orch = self._create_orchestrator()
        items = self._add_poses_to_model(2)
        items[0].reachable = True

        orch.invalidate()

        # Still clears reachable state on poses
        self.assertIsNone(items[0].reachable)

    async def test_invalidate_emits_plan_invalidated(self):
        on_invalidated = MagicMock()
        self.events.plan_invalidated.connect(on_invalidated)
        orch = self._create_orchestrator()

        orch.invalidate()

        on_invalidated.assert_called_once()

    # -- render helpers --------------------------------------------------------

    @contextlib.contextmanager
    def _render_patches(self, service, builder, started: list | None = None):
        """Patch the render path: run on this loop, use the given FK service and
        curve builder, and draw without a USD stage. Tasks the orchestrator starts
        are appended to ``started`` when a list is given."""

        def start(render):
            task = asyncio.ensure_future(render)
            if started is not None:
                started.append(task)
            return task

        no_stage = MagicMock()
        no_stage.get_stage.return_value = None
        if not isinstance(service.joint_dynamics, AsyncMock):
            # An instance without a dynamic model: the curve comes without torques.
            service.joint_dynamics = AsyncMock(side_effect=ApiException(status=404))
        with (
            patch(f"{_ORCHESTRATOR}.run_coroutine", side_effect=start),
            patch(
                f"{_ORCHESTRATOR}.get_command_routine_planner_service",
                return_value=service,
            ),
            patch(f"{_ORCHESTRATOR}.get_trajectory_builder", return_value=builder),
            patch(f"{_ORCHESTRATOR}.omni.usd.get_context", return_value=no_stage),
        ):
            yield

    # -- set_planned() ---------------------------------------------------------

    async def test_set_planned(self):
        orch = self._create_orchestrator()
        orch.set_planned(True)
        self.assertTrue(orch.trajectory_planned)
        orch.set_planned(False)
        self.assertFalse(orch.trajectory_planned)

    # -- restore_trajectory() --------------------------------------------------

    async def test_restore_trajectory(self):
        orch = self._create_orchestrator()
        trajectory = MagicMock()

        orch.restore_trajectory(trajectory)

        self.assertTrue(orch.trajectory_planned)
        self.assertEqual(orch.planned_joint_trajectory, trajectory)
        self.assertIsNone(orch.planned_via_joint_positions)

    async def test_restore_trajectory_keeps_via_points(self):
        orch = self._create_orchestrator()

        orch.restore_trajectory(
            MagicMock(), via_joint_positions=[SAMPLE_JOINT_CONFIGS[1]]
        )

        self.assertEqual(orch.planned_via_joint_positions, [SAMPLE_JOINT_CONFIGS[1]])

    async def test_invalidate_with_remove_visualization_clears_via_points(self):
        orch = self._create_orchestrator()
        orch.restore_trajectory(
            MagicMock(), via_joint_positions=[SAMPLE_JOINT_CONFIGS[1]]
        )

        orch.invalidate(remove_visualization=True)

        self.assertIsNone(orch.planned_via_joint_positions)

    # -- via-point markers -----------------------------------------------------

    def _restored_orchestrator(self, via_joint_positions) -> PlanningOrchestrator:
        orch = self._create_orchestrator()
        orch.set_skill_name("my skill")
        orch.restore_trajectory(_trajectory(3), via_joint_positions=via_joint_positions)
        return orch

    async def test_visualize_trajectory_marks_via_points(self):
        orch = self._restored_orchestrator([SAMPLE_JOINT_CONFIGS[1]])
        curve_poses = [[0.0] * 6, [100.0] * 6, [200.0] * 6]
        via_poses = [[100.0, 0.0, 300.0, 0.0, 0.0, 0.0]]
        service = MagicMock()
        service.forward_kinematics = AsyncMock(side_effect=[curve_poses, via_poses])
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            drawn = await orch.visualize_trajectory([0.5, 0.5, 0.5])

        self.assertTrue(drawn)
        builder.create_marker.assert_called_once()
        name, marker = builder.create_marker.call_args.args
        self.assertEqual(name, "my_skill_trajectory")
        self.assertEqual(marker.prim.type, "sphere")
        self.assertEqual(marker.poses, via_poses)

    async def test_visualize_trajectory_without_via_points_adds_no_markers(self):
        orch = self._restored_orchestrator(None)
        service = MagicMock()
        service.forward_kinematics = AsyncMock(
            return_value=[[0.0] * 6, [100.0] * 6, [200.0] * 6]
        )
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))

        builder.create_marker.assert_not_called()
        # Markers of an earlier collision-free plan must not outlive it.
        builder.hide_markers.assert_called_once_with("my_skill_trajectory")
        service.forward_kinematics.assert_awaited_once()

    def _blocking_service(self, release: asyncio.Event) -> MagicMock:
        """Forward kinematics that waits for *release* on its first call only."""
        calls = []

        async def forward_kinematics(**_kwargs):
            calls.append(True)
            if len(calls) == 1:
                await release.wait()
            return [[0.0] * 6, [100.0] * 6, [200.0] * 6]

        service = MagicMock()
        service.forward_kinematics = forward_kinematics
        return service

    async def test_a_second_visualize_supersedes_the_first_and_builds_once(self):
        orch = self._restored_orchestrator(None)
        service = self._blocking_service(asyncio.Event())
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            first = asyncio.ensure_future(orch.visualize_trajectory([0.5, 0.5, 0.5]))
            await asyncio.sleep(0)
            second = asyncio.ensure_future(orch.visualize_trajectory([0.5, 0.5, 0.5]))
            third = asyncio.ensure_future(orch.visualize_trajectory([0.5, 0.5, 0.5]))
            results = await asyncio.wait_for(
                asyncio.gather(first, second, third), timeout=5
            )

        self.assertEqual([False, False, True], results)
        builder.create_trajectory_async.assert_awaited_once()

    async def test_a_cancelled_caller_of_visualize_is_cancelled(self):
        orch = self._restored_orchestrator(None)
        service = self._blocking_service(asyncio.Event())
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            caller = asyncio.ensure_future(orch.visualize_trajectory([0.5, 0.5, 0.5]))
            await asyncio.sleep(0)
            caller.cancel()

            with self.assertRaises(asyncio.CancelledError):
                await caller
        builder.create_trajectory_async.assert_not_awaited()

    async def test_replan_rewrites_the_curve_in_place(self):
        """The curve is hidden and rewritten, never removed and defined again:
        that faults PhysX on the GPU while the scene is alive."""
        orch = self._restored_orchestrator(None)
        service = MagicMock()
        service.forward_kinematics = AsyncMock(
            return_value=[[0.0] * 6, [100.0] * 6, [200.0] * 6]
        )
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))
            orch.invalidate(remove_visualization=True)
            orch.restore_trajectory(_trajectory(3))
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))

        builder.set_trajectory_visible.assert_called_once_with(
            "my_skill_trajectory", False
        )
        builder.remove_trajectory.assert_not_called()
        self.assertEqual(builder.create_trajectory_async.await_count, 2)

    async def _drawn(self, builder: MagicMock) -> PlanningOrchestrator:
        orch = self._restored_orchestrator(None)
        service = MagicMock()
        service.forward_kinematics = AsyncMock(
            return_value=[[0.0] * 6, [100.0] * 6, [200.0] * 6]
        )
        builder.create_trajectory_async = AsyncMock()
        with self._render_patches(service, builder):
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))
        return orch

    async def test_a_renamed_routine_hides_its_old_curve_and_lets_it_go(self):
        builder = MagicMock()
        orch = await self._drawn(builder)

        with self._render_patches(MagicMock(), builder):
            orch.set_skill_name("Seam")
            builder.set_trajectory_visible.assert_called_once_with(
                "my_skill_trajectory", False
            )
            # A new routine may take the old name; closing this card leaves it alone.
            orch.destroy()

        builder.set_trajectory_visible.assert_called_once()
        builder.remove_trajectory.assert_not_called()

    async def test_closing_the_card_hides_its_curve_but_keeps_the_prim(self):
        # A card is also closed to be rebuilt, while PhysX may run on the GPU.
        builder = MagicMock()
        orch = await self._drawn(builder)

        with self._render_patches(MagicMock(), builder):
            orch.destroy()

        builder.set_trajectory_visible.assert_called_once_with(
            "my_skill_trajectory", False
        )
        builder.remove_trajectory.assert_not_called()

    async def test_new_parent_prim_removes_the_old_curve_first(self):
        robot = {"path": "/World/robot_a"}
        orch = self._create_orchestrator(get_mg_prim_path=lambda: robot["path"])
        orch.set_skill_name("my skill")
        orch.restore_trajectory(_trajectory(3))
        service = MagicMock()
        service.forward_kinematics = AsyncMock(
            return_value=[[0.0] * 6, [100.0] * 6, [200.0] * 6]
        )
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))
            robot["path"] = "/World/robot_b"
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))

        builder.remove_trajectory.assert_called_once_with("my_skill_trajectory")
        parents = [
            call.args[0].parent_prim_path
            for call in builder.create_trajectory_async.await_args_list
        ]
        self.assertEqual(parents, ["/World/robot_a", "/World/robot_b"])

    async def test_marker_failure_keeps_curve_visualized(self):
        orch = self._restored_orchestrator([SAMPLE_JOINT_CONFIGS[1]])
        service = MagicMock()
        service.forward_kinematics = AsyncMock(
            side_effect=[[[0.0] * 6, [100.0] * 6, [200.0] * 6], ValueError("fk down")]
        )
        builder = MagicMock()
        builder.create_trajectory_async = AsyncMock()

        with self._render_patches(service, builder):
            self.assertTrue(await orch.visualize_trajectory([0.5, 0.5, 0.5]))

        builder.create_marker.assert_not_called()

    # -- set_skill_name() ------------------------------------------------------

    async def test_set_skill_name(self):
        orch = self._create_orchestrator()
        orch.set_skill_name("my_skill")
        self.assertEqual(orch._skill_name, "my_skill")

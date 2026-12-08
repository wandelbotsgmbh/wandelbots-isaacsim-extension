"""Unit tests for IKManager."""

from __future__ import annotations

import asyncio

from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.test
import omni.usd
from pxr import UsdGeom
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures import (
    SAMPLE_JOINT_CONFIGS,
    make_kinematic_configuration,
    make_mock_api_configuration,
)
from wandelbots.omni.ui.tool.command_routine_planner.events import (
    CommandRoutinePlannerEvents,
)
from wandelbots.omni.ui.tool.command_routine_planner.ik_manager import IKManager
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseItem,
    PoseModel,
)
from wandelbots.omni.ui.tool.command_routine_planner.service.ik_service import IKResult
from wandelbots.omni.utils.teaching import GhostObjectUtils


def _close_coro_side_effect(coro):
    """Close the coroutine to suppress 'was never awaited' warnings."""
    coro.close()
    return MagicMock()


class _TaskRecorder:
    """Stands in for run_coroutine: closes the coroutine and keeps the fake task."""

    def __init__(self) -> None:
        self.tasks: list[MagicMock] = []

    def __call__(self, coro):
        self.tasks.append(_close_coro_side_effect(coro))
        return self.tasks[-1]


class TestIKManager(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.pose_model = PoseModel()
        self.api_config = make_mock_api_configuration()
        self.callbacks = {
            "on_ik_progress": MagicMock(),
            "on_ik_complete": MagicMock(),
            "on_reachability_complete": MagicMock(),
        }
        self.events = CommandRoutinePlannerEvents()
        self.events.ik_progress.connect(self.callbacks["on_ik_progress"])
        self.events.ik_complete.connect(self.callbacks["on_ik_complete"])
        self.events.reachability_complete.connect(
            self.callbacks["on_reachability_complete"]
        )

    async def tearDown(self):
        pass

    def _create_manager(self, stream_params=("cell", "ur10e", "0@ur10e")) -> IKManager:
        return IKManager(
            pose_model=self.pose_model,
            get_api_config=lambda: self.api_config,
            get_stream_params=lambda: stream_params,
            get_selected_tcp=lambda: "tcp_flange",
            get_collision_setup=lambda: None,
            events=self.events,
        )

    def _add_pose(self, idx: int = 0) -> PoseItem:
        return self.pose_model.add_pose(
            f"/World/p{idx}",
            f"Pose_{idx}",
            WSPose(pose=[100.0 * idx, 200.0, 300.0, 0.0, 3.14, 0.0]),
        )

    # -- Initial state ---------------------------------------------------------

    async def test_initial_state(self):
        mgr = self._create_manager()
        self.assertEqual(mgr.ik_pending_count, 0)

    # -- fetch_ik_for_pose -----------------------------------------------------

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_fetch_ik_increments_pending_count(self, mock_run_coroutine):
        mock_run_coroutine.side_effect = _close_coro_side_effect
        mgr = self._create_manager()
        item = self._add_pose()

        mgr.fetch_ik_for_pose(item)

        self.assertEqual(mgr.ik_pending_count, 1)
        self.callbacks["on_ik_progress"].assert_called()
        mock_run_coroutine.assert_called_once()

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_fetch_ik_skips_without_stream_params(self, mock_run_coroutine):
        mgr = self._create_manager(stream_params=None)
        item = self._add_pose()

        mgr.fetch_ik_for_pose(item)

        mock_run_coroutine.assert_not_called()
        self.assertEqual(mgr.ik_pending_count, 0)

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_a_command_that_is_no_motion_gets_no_ik(self, mock_run_coroutine):
        mgr = self._create_manager()
        item = self.pose_model.add_command("set_io", {"io": "grip", "value": True})

        mgr.fetch_ik_for_pose(item)

        mock_run_coroutine.assert_not_called()
        self.assertEqual(mgr.ik_pending_count, 0)

    # -- refresh_ik_for_pose ---------------------------------------------------

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_refresh_ik_clears_configs_and_refetches(self, mock_run_coroutine):
        mock_run_coroutine.side_effect = _close_coro_side_effect
        mgr = self._create_manager()
        item = self._add_pose()
        item.joint_configs = [SAMPLE_JOINT_CONFIGS[0]]
        item.selected_config_idx = 1

        mgr.refresh_ik_for_pose(item)

        self.assertEqual(item.joint_configs, [])
        self.assertEqual(item.selected_config_idx, 0)
        mock_run_coroutine.assert_called_once()

    # -- refresh_all_ik --------------------------------------------------------

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_refresh_all_ik_sets_loading_state(self, mock_run_coroutine):
        mock_run_coroutine.side_effect = _close_coro_side_effect
        mgr = self._create_manager()
        items = [self._add_pose(i) for i in range(3)]

        mgr.refresh_all_ik()

        for item in items:
            self.assertTrue(item.ik_loading)
            self.assertEqual(item.joint_configs, [])
        self.assertEqual(mgr.ik_pending_count, 3)

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_refresh_all_ik_cancels_previous_task(self, mock_run_coroutine):
        recorder = _TaskRecorder()
        mock_run_coroutine.side_effect = recorder
        mgr = self._create_manager()
        item = self._add_pose(0)
        mgr.fetch_ik_for_pose(item)
        mgr.refresh_all_ik()

        mgr.refresh_all_ik()

        single_fetch, first_batch, second_batch = recorder.tasks
        single_fetch.cancel.assert_called_once()
        first_batch.cancel.assert_called_once()
        second_batch.cancel.assert_not_called()

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_refresh_all_ik_does_nothing_without_params(self, mock_run_coroutine):
        mgr = self._create_manager(stream_params=None)
        self._add_pose(0)

        mgr.refresh_all_ik()

        mock_run_coroutine.assert_not_called()

    # -- check_reachability ----------------------------------------------------

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_check_reachability_starts_task(self, mock_run_coroutine):
        mock_run_coroutine.side_effect = _close_coro_side_effect
        mgr = self._create_manager()
        self._add_pose(0)

        mgr.check_reachability()

        mock_run_coroutine.assert_called_once()

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_check_reachability_does_nothing_for_empty_poses(
        self, mock_run_coroutine
    ):
        mgr = self._create_manager()
        # No poses added

        mgr.check_reachability()

        mock_run_coroutine.assert_not_called()

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_check_reachability_cancels_previous(self, mock_run_coroutine):
        recorder = _TaskRecorder()
        mock_run_coroutine.side_effect = recorder
        mgr = self._create_manager()
        self._add_pose(0)
        mgr.check_reachability()

        mgr.check_reachability()

        recorder.tasks[0].cancel.assert_called_once()

    # -- destroy ---------------------------------------------------------------

    @patch("wandelbots.omni.ui.tool.command_routine_planner.ik_manager.run_coroutine")
    async def test_destroy_cancels_all_tasks(self, mock_run_coroutine):
        recorder = _TaskRecorder()
        mock_run_coroutine.side_effect = recorder
        mgr = self._create_manager()
        first, second = self._add_pose(0), self._add_pose(1)
        mgr.fetch_ik_for_pose(first)
        mgr.check_reachability()
        mgr.fetch_ik_for_pose(second)

        mgr.destroy()

        for task in recorder.tasks:
            task.cancel.assert_called_once()

    # -- fetch_ik_for_pose (async) ---------------------------------------------

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_do_fetch_ik_updates_item_on_success(self, mock_get_service):
        mock_service = AsyncMock()
        mock_get_service.return_value = mock_service
        mock_service.fetch_ik.return_value = IKResult(
            joint_configs=[SAMPLE_JOINT_CONFIGS[0], SAMPLE_JOINT_CONFIGS[1]]
        )

        mgr = self._create_manager()
        item = self._add_pose()

        await mgr.fetch_ik_for_pose(item)

        self.assertEqual(len(item.joint_configs), 2)
        self.assertEqual(item.selected_config_idx, 0)
        self.assertFalse(item.ik_loading)
        self.assertEqual(mgr.ik_pending_count, 0)
        self.callbacks["on_ik_complete"].assert_called_once_with(item)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_do_fetch_ik_handles_exception(self, mock_get_service):
        mock_service = AsyncMock()
        mock_get_service.return_value = mock_service
        mock_service.fetch_ik.side_effect = ApiException(status=500, reason="Error")

        mgr = self._create_manager()
        item = self._add_pose()

        await mgr.fetch_ik_for_pose(item)

        self.assertEqual(item.joint_configs, [])
        self.assertFalse(item.ik_loading)
        self.assertEqual(mgr.ik_pending_count, 0)
        self.callbacks["on_ik_complete"].assert_called_once_with(item)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_moved_pose_reselects_the_stored_branch_not_the_stored_joints(
        self, mock_get_service
    ):
        """After a pose edit the stored joint vector is stale, but the stored
        kinematic branch still picks the arm shape among the new solutions."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        item = self._add_pose()
        prim = UsdGeom.Xform.Define(stage, item.prim_path).GetPrim()
        back_branch = make_kinematic_configuration("BACK", "UP", "FLIP")
        # The old solution's joint vector equals the NEW first solution, which
        # is exactly the trap: matching joints would pick index 0 again.
        GhostObjectUtils.set_preferred_joint_values(
            prim, SAMPLE_JOINT_CONFIGS[0], back_branch
        )
        mock_service = AsyncMock()
        mock_get_service.return_value = mock_service
        mock_service.fetch_ik.return_value = IKResult(
            joint_configs=[SAMPLE_JOINT_CONFIGS[0], SAMPLE_JOINT_CONFIGS[1]],
            kinematic_configurations=[
                make_kinematic_configuration("FRONT", "UP", "NO_FLIP"),
                back_branch,
            ],
        )
        mgr = self._create_manager()
        try:
            await mgr.fetch_ik_for_pose(
                item, apply_preferred=True, keep_joint_values=False
            )
            self.assertEqual(item.selected_config_idx, 1)

            await mgr.fetch_ik_for_pose(item, apply_preferred=False)
            self.assertEqual(item.selected_config_idx, 0)
        finally:
            await omni.usd.get_context().new_stage_async()

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_a_programming_error_is_raised_not_reported(self, mock_get_service):
        mock_service = AsyncMock()
        mock_get_service.return_value = mock_service
        mock_service.fetch_ik.side_effect = TypeError("bad argument")
        mgr = self._create_manager()
        item = self._add_pose()

        with self.assertRaises(TypeError):
            await mgr.fetch_ik_for_pose(item)
        self.assertFalse(item.ik_loading)
        self.assertEqual(mgr.ik_pending_count, 0)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_a_second_fetch_of_a_pose_replaces_the_first(self, mock_get_service):
        """An older, slower answer must not overwrite the newer one."""
        never_answered = asyncio.Event()
        answers = [None, IKResult(joint_configs=[SAMPLE_JOINT_CONFIGS[1]])]

        async def fetch_ik(**_kwargs):
            answer = answers.pop(0)
            if answer is None:
                await never_answered.wait()
            return answer

        mock_get_service.return_value = MagicMock(fetch_ik=fetch_ik)
        mgr = self._create_manager()
        item = self._add_pose()
        first = mgr.fetch_ik_for_pose(item)
        await asyncio.sleep(0)

        await mgr.fetch_ik_for_pose(item)

        with self.assertRaises(asyncio.CancelledError):
            await first
        self.assertEqual(item.joint_configs, [SAMPLE_JOINT_CONFIGS[1]])
        self.assertFalse(item.ik_loading)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_a_failed_batch_leaves_the_count_of_other_fetches(
        self, mock_get_service
    ):
        never_answered = asyncio.Event()

        async def fetch_ik(**_kwargs):
            await never_answered.wait()

        async def fetch_ik_batch(**_kwargs):
            raise ApiException(status=503, reason="Unavailable")

        mock_get_service.return_value = MagicMock(
            fetch_ik=fetch_ik, fetch_ik_batch=fetch_ik_batch
        )
        mgr = self._create_manager()
        solved, waiting = self._add_pose(0), self._add_pose(1)
        solved.joint_configs = [SAMPLE_JOINT_CONFIGS[0]]
        unsolved_item = self._add_pose(2)
        try:
            mgr.fetch_ik_for_pose(waiting)
            waiting.joint_configs = [SAMPLE_JOINT_CONFIGS[0]]

            unsolved = await mgr.fetch_missing_iks()

            self.assertEqual(unsolved, [unsolved_item.name_model.get_value_as_string()])
            self.assertEqual(mgr.ik_pending_count, 1)
        finally:
            mgr.destroy()

    # -- check_reachability (async) --------------------------------------------

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_fetch_missing_iks_keeps_poses_that_have_solutions(
        self, mock_get_service
    ):
        solved, missing, unreachable = (self._add_pose(i) for i in range(3))
        solved.joint_configs = [SAMPLE_JOINT_CONFIGS[1]]
        solved.selected_config_idx = 0
        requested = []

        async def fetch_ik_batch(**kwargs):
            requested.extend(kwargs["poses"])
            on_result = kwargs["on_result"]
            on_result(0, IKResult(joint_configs=[SAMPLE_JOINT_CONFIGS[0]]))
            on_result(1, IKResult(joint_configs=[]))

        mock_get_service.return_value = MagicMock(fetch_ik_batch=fetch_ik_batch)

        unsolved = await self._create_manager().fetch_missing_iks()

        self.assertEqual(requested, [missing.pose, unreachable.pose])
        self.assertEqual(solved.joint_configs, [SAMPLE_JOINT_CONFIGS[1]])
        self.assertEqual(missing.joint_configs, [SAMPLE_JOINT_CONFIGS[0]])
        self.assertEqual(unsolved, ["Pose_2"])

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_a_new_batch_cancels_the_one_still_running(self, mock_get_service):
        """A cancelled batch must not forget the batch that replaced it, or the next
        refresh lets two batches write results at once."""
        self._add_pose(0)
        started = asyncio.Queue()
        cancelled = asyncio.Queue()

        async def fetch_ik_batch(**_kwargs):
            started.put_nowait(True)
            try:
                await asyncio.Event().wait()
            except asyncio.CancelledError:
                cancelled.put_nowait(True)
                raise

        mock_get_service.return_value = MagicMock(fetch_ik_batch=fetch_ik_batch)
        manager = self._create_manager()
        try:
            for batch in range(3):
                manager.refresh_all_ik()
                await asyncio.wait_for(started.get(), timeout=5)
                if batch:
                    # The batch before this one was cancelled.
                    await asyncio.wait_for(cancelled.get(), timeout=5)

            self.assertTrue(cancelled.empty())
        finally:
            manager.destroy()

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_do_check_reachability_sets_reachable_flags(self, mock_get_service):
        mock_service = AsyncMock()
        mock_get_service.return_value = mock_service

        items = [self._add_pose(i) for i in range(3)]

        # Simulate on_result callback during fetch_ik_batch
        async def mock_fetch_ik_batch(**kwargs):
            on_result = kwargs.get("on_result")
            results = [
                IKResult(joint_configs=[SAMPLE_JOINT_CONFIGS[0]]),  # reachable
                IKResult(joint_configs=[]),  # unreachable
                IKResult(joint_configs=[SAMPLE_JOINT_CONFIGS[1]]),  # reachable
            ]
            for idx, result in enumerate(results):
                if on_result:
                    on_result(idx, result)
            return results

        mock_service.fetch_ik_batch = mock_fetch_ik_batch

        mgr = self._create_manager()
        await mgr.check_reachability()

        self.assertTrue(items[0].reachable)
        self.assertFalse(items[1].reachable)
        self.assertTrue(items[2].reachable)
        self.callbacks["on_reachability_complete"].assert_called_once_with(2, 1)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.ik_manager.get_command_routine_planner_service"
    )
    async def test_reachability_groups_poses_by_tcp_and_collision_setup(
        self, mock_get_service
    ):
        """One IK batch per (TCP, collision setup); a pose with its own scene is
        checked against that scene."""
        mock_service = AsyncMock()
        mock_get_service.return_value = mock_service
        items = [self._add_pose(i) for i in range(3)]
        items[1].collision_setup = "narrow"
        items[2].tcp_name = "tcp_gripper"
        batches: list[tuple[str | None, str | None, int]] = []

        async def mock_fetch_ik_batch(**kwargs):
            batches.append(
                (
                    kwargs["tcp_name"],
                    kwargs["collision_setup_name"],
                    len(kwargs["poses"]),
                )
            )
            results = [IKResult(joint_configs=[SAMPLE_JOINT_CONFIGS[0]])] * len(
                kwargs["poses"]
            )
            for idx, result in enumerate(results):
                kwargs["on_result"](idx, result)
            return results

        mock_service.fetch_ik_batch = mock_fetch_ik_batch

        await self._create_manager().check_reachability()

        self.assertEqual(
            batches,
            [
                ("tcp_flange", None, 1),
                ("tcp_flange", "narrow", 1),
                ("tcp_gripper", None, 1),
            ],
        )
        self.assertTrue(all(item.reachable for item in items))

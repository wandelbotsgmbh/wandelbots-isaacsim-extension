"""Unit tests for GhostTeachingOverlay when its ghost is deleted mid-request."""

import asyncio
import contextlib
from types import SimpleNamespace
from unittest import mock

import omni.kit.app
import omni.kit.test
import omni.usd
from pxr import UsdGeom

import wandelbots.usd as wb_schema  # type: ignore
import wandelbots.omni.ui.overlay as overlay
import wandelbots.omni.ui.overlay.ghost_teaching.ghost_teaching_overlay as overlay_module
from wandelbots.omni.datatypes import GhostObject, WSPose
from wandelbots.omni.utils.kinematics import InverseKinematicsResult
from wandelbots.omni.utils.pose_prim import mark_as_pose_marker
from wandelbots.omni.utils.teaching import GhostObjectUtils

GHOST = "/World/Ghost"
POSE = "/World/ReloadTestPose"
# The overlay keeps collider meshes per robot path for its whole life, so the
# fake meshes of this test must never sit under a path a real scene uses.
ROBOT = "/World/GhostTeachingOverlayTestRobot"
GHOST_POSE = WSPose(pose=[500.0, 0.0, 500.0, 0.0, 3.14, 0.0])
SOLUTION = InverseKinematicsResult(
    joint_configs=[[0.0, -1.57, 1.57, 0.0, 1.57, 0.0]], joint_limits=[]
)
STALE_SOLUTION = InverseKinematicsResult(
    joint_configs=[[0.5, -1.0, 1.0, 0.5, 1.0, 0.5]], joint_limits=[]
)
MOTION_GROUP_DESCRIPTION = SimpleNamespace(
    tcps={
        "partial": SimpleNamespace(
            pose=SimpleNamespace(position=None, orientation=[0.0, 0.0, 0.0])
        ),
        "complete": SimpleNamespace(
            pose=SimpleNamespace(position=[0.0, 0.0, 100.0], orientation=[0.0] * 3)
        ),
    },
    operation_limits=SimpleNamespace(auto_limits=True),
)


async def _no_api_configuration():
    return None


class _FakeMotionGroupApi:
    def __init__(self, _api_client):
        pass

    async def get_motion_group_description(self, **_kwargs):
        return MOTION_GROUP_DESCRIPTION


@contextlib.asynccontextmanager
async def _fake_api_client(_api_configuration):
    yield None


class _FakeColliderMesh:
    """Stands in for MotionGroupMesh, which loads the robot's link meshes."""

    def __init__(self, **_kwargs):
        self.visible = False
        self.color = None
        self.filled = False
        self.joint_count = 6
        self._link_meshes: list = []
        self.motion_group_configuration = SimpleNamespace(
            motion_stream_configuration=SimpleNamespace(
                cell="cell",
                controller="controller",
                motion_group="0@controller",
                get_api_configuration=lambda: None,
                get_api_configuration_async=_no_api_configuration,
            )
        )

    async def load_meshes(self) -> None:
        return None

    def set_joint_values(self, _joint_values) -> None:
        return None


class TestGhostTeachingOverlayDeletionDuringLoad(omni.kit.test.AsyncTestCase):
    """The load and every pose update await NOVA; a deletion in that time
    reaches the overlay as a hierarchy change."""

    async def setUp(self):
        # The extension's own overlay: a load only runs on an overlay that is
        # attached to a viewport, and a second overlay built here would share
        # the patched calls with it.
        self.overlay = overlay.get_overlay_registry().get_overlay(
            overlay.GHOST_TEACHING_OVERLAY_NAME
        )
        if self.overlay is None:
            self.skipTest("the ghost teaching overlay is not attached to a viewport")

        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, "/World")
        robot_prim = UsdGeom.Xform.Define(self.stage, ROBOT).GetPrim()
        UsdGeom.Mesh.Define(self.stage, GHOST).GetPrim().ApplyAPI(
            wb_schema.GhostObjectAPI
        )
        # The new stage's OPENED and selection events arrive on later
        # updates; let them pass, or they reset the selection under the load
        # this test sets up.
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

        # The load blocks in the connection check until the test lets it go;
        # connection_started tells the test the load is inside that await.
        self.connection_started = asyncio.get_event_loop().create_future()
        self.connection_check = asyncio.get_event_loop().create_future()

        async def check_connection():
            if not self.connection_started.done():
                self.connection_started.set_result(None)
            await self.connection_check

        # Every inverse kinematics request waits until the test answers it.
        self.ik_requests: list[asyncio.Future] = []

        async def fetch_joint_configs_for_pose(**_kwargs):
            request = asyncio.get_event_loop().create_future()
            self.ik_requests.append(request)
            return await request

        # The watcher reports pose changes through this callback.
        self.pose_changed_fns: list = []

        def create_pose_watcher(ghost_object_prim, pose_changed_fn):
            self.pose_changed_fns.append(pose_changed_fn)
            return SimpleNamespace(current_pose=GHOST_POSE, is_valid=True)

        self._joint_configs_changed_fn = self.overlay.joint_configs_changed_fn
        self.overlay.joint_configs_changed_fn = None
        self._patches = [
            mock.patch.object(
                GhostObjectUtils,
                "get_linked_motion_group_to_ghost_object_prim",
                return_value=robot_prim,
            ),
            # The ghost teaching toolbar reacts to the same selection and
            # reads this too.
            mock.patch.object(
                GhostObjectUtils,
                "get_ghost_object_from_prim",
                return_value=GhostObject(
                    name="Ghost",
                    prim_path=GHOST,
                    robot_prim_path=ROBOT,
                    pose=GHOST_POSE,
                ),
            ),
            mock.patch.object(
                GhostObjectUtils,
                "get_ghost_object_tcp_offset",
                return_value=WSPose(pose=[0.0] * 6),
            ),
            mock.patch.object(
                overlay_module,
                "create_pose_prim_watcher",
                side_effect=create_pose_watcher,
            ),
            mock.patch.object(
                overlay_module,
                "get_motion_group_configuration_from_prim",
                return_value=SimpleNamespace(check_connection=check_connection),
            ),
            mock.patch.object(overlay_module, "MotionGroupMesh", _FakeColliderMesh),
            mock.patch.object(
                overlay_module, "get_api_client_from_config", new=_fake_api_client
            ),
            mock.patch.object(overlay_module.wb, "MotionGroupApi", _FakeMotionGroupApi),
            mock.patch.object(
                overlay_module,
                "fetch_joint_configs_for_pose",
                side_effect=fetch_joint_configs_for_pose,
            ),
            mock.patch.object(
                overlay_module,
                "get_motion_group_current_joint_positions",
                return_value=None,
            ),
        ]
        for patch in self._patches:
            patch.start()

    async def tearDown(self):
        for patch in self._patches:
            patch.stop()
        self.overlay.joint_configs_changed_fn = self._joint_configs_changed_fn
        if not self.connection_check.done():
            self.connection_check.set_result(None)
        for request in self.ik_requests:
            if not request.done():
                request.cancel()
        await omni.usd.get_context().new_stage_async()

    async def _wait_until(self, condition, updates: int = 30) -> None:
        for _ in range(updates):
            if condition():
                return
            await omni.kit.app.get_app().next_update_async()
        self.fail("the overlay did not reach the expected state")

    def _select_ghost(self) -> None:
        omni.usd.get_context().get_selection().set_selected_prim_paths([GHOST], True)

    async def test_deleting_the_selected_ghost_cancels_the_load(self):
        self._select_ghost()
        await self._wait_until(lambda: self.connection_started.done())
        self.assertTrue(self.overlay.is_loading)

        self.stage.RemovePrim(GHOST)

        await self._wait_until(lambda: not self.overlay.is_loading)
        self.assertEqual(self.overlay.cached_joints, [])

    async def _load_the_ghost(self) -> None:
        self.connection_check.set_result(None)
        self._select_ghost()
        await self._wait_until(lambda: len(self.ik_requests) == 1)
        self.ik_requests[0].set_result(SOLUTION)
        await self._wait_until(lambda: not self.overlay.is_loading)
        self.assertEqual(self.overlay.cached_joints, SOLUTION.joint_configs)

    async def test_an_incomplete_tcp_pose_is_skipped(self):
        await self._load_the_ghost()

        await self.overlay.update_tcp_offset("partial")

        self.assertEqual(len(self.ik_requests), 1)

    async def test_a_tcp_change_runs_one_pose_update(self):
        await self._load_the_ghost()

        update = asyncio.ensure_future(self.overlay.update_tcp_offset("complete"))
        await self._wait_until(lambda: len(self.ik_requests) == 2)
        self.ik_requests[1].set_result(SOLUTION)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

        self.assertTrue(update.done())
        self.assertEqual(len(self.ik_requests), 2)

    async def test_an_unreachable_pose_clears_the_solutions(self):
        await self._load_the_ghost()
        reported: list[InverseKinematicsResult] = []
        self.overlay.joint_configs_changed_fn = reported.append

        # The ghost is dragged out of reach: the next answer has no solution.
        self.pose_changed_fns[0](GHOST_POSE)
        await self._wait_until(lambda: len(self.ik_requests) == 2)
        self.ik_requests[1].set_result(InverseKinematicsResult())
        await self._wait_until(lambda: self.overlay.cached_joints == [])

        self.assertEqual([], reported[-1].joint_configs)

    async def test_a_pose_update_answered_after_deletion_is_dropped(self):
        await self._load_the_ghost()

        # The ghost is dragged: the watcher starts a request of its own.
        self.pose_changed_fns[0](GHOST_POSE)
        await self._wait_until(lambda: len(self.ik_requests) == 2)

        self.stage.RemovePrim(GHOST)
        await self._wait_until(lambda: self.overlay.cached_joints == [])
        # The selection drops the deleted path a few updates later, which
        # resets the overlay again and would hide a stale result.
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()

        self.ik_requests[1].set_result(SOLUTION)
        for _ in range(5):
            await asyncio.sleep(0)
        self.assertEqual(self.overlay.cached_joints, [])

    async def test_an_answer_before_the_hierarchy_change_is_dropped(self):
        await self._load_the_ghost()
        self.pose_changed_fns[0](GHOST_POSE)
        await self._wait_until(lambda: len(self.ik_requests) == 2)

        # No app update in between: the overlay has not heard of the
        # deletion yet and still holds the ghost as its selection.
        self.stage.RemovePrim(GHOST)
        self.ik_requests[1].set_result(STALE_SOLUTION)
        for _ in range(5):
            await asyncio.sleep(0)

        self.assertNotEqual(self.overlay.cached_joints, STALE_SOLUTION.joint_configs)


class TestGhostTeachingOverlayReload(omni.kit.test.AsyncTestCase):
    """A pose selected before it had a robot is loaded again on request."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, "/World")
        mark_as_pose_marker(UsdGeom.Xform.Define(stage, POSE).GetPrim())
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.overlay = overlay_module.GhostTeachingOverlay("ReloadTestOverlay")

    async def tearDown(self):
        self.overlay = None
        omni.usd.get_context().get_selection().clear_selected_prim_paths()
        await omni.usd.get_context().new_stage_async()

    async def _select(self, prim_paths: list[str]) -> None:
        omni.usd.get_context().get_selection().set_selected_prim_paths(prim_paths, True)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def test_reload_loads_the_selected_pose_again(self):
        await self._select([POSE])

        with mock.patch.object(
            self.overlay, "load_scene_models", new=mock.AsyncMock()
        ) as load:
            self.overlay.reload_selected_pose()
            await omni.kit.app.get_app().next_update_async()
            load.assert_awaited_once()

    async def test_reload_without_a_selected_pose_loads_nothing(self):
        await self._select([])

        with mock.patch.object(
            self.overlay, "load_scene_models", new=mock.AsyncMock()
        ) as load:
            self.overlay.reload_selected_pose()
            await omni.kit.app.get_app().next_update_async()
            load.assert_not_awaited()

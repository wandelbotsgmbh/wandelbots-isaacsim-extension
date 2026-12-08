"""Move To places the virtual robot, but never under a run NOVA executes."""

import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import omni.kit.app
import omni.kit.test

import wandelbots.omni.ui.tool.command_routine_planner.robot_mover as mover_module
from wandelbots.omni.ui.tool.command_routine_planner.robot_mover import RobotMover


async def _until(condition, timeout: float = 5.0) -> None:
    deadline = asyncio.get_running_loop().time() + timeout
    while not condition():
        if asyncio.get_running_loop().time() >= deadline:
            raise AssertionError("the condition did not come true in time")
        await omni.kit.app.get_app().next_update_async()


class TestRobotMover(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.service = SimpleNamespace(set_virtual_joint_position=AsyncMock())
        self.notifications: list[str] = []
        self.running_controllers: list[tuple[str, str, str]] = []
        self.mover = RobotMover(
            get_api_configuration=lambda: SimpleNamespace(host="nova-a"),
            get_stream_parameters=lambda: ("cell", "kuka", "0@kuka"),
        )
        self.patches = [
            patch.object(
                mover_module,
                "get_command_routine_planner_service",
                lambda: self.service,
            ),
            patch.object(
                mover_module,
                "any_routine_running",
                lambda controller: controller in self.running_controllers,
            ),
            patch.object(mover_module, "play_timeline", lambda: None),
            patch.object(
                mover_module.nm,
                "post_notification",
                lambda text, **_kwargs: self.notifications.append(text),
            ),
        ]
        for item in self.patches:
            item.start()

    async def tearDown(self):
        self.mover.destroy()
        for item in self.patches:
            item.stop()

    async def test_the_robot_is_placed_when_nothing_runs(self):
        self.mover.go_to([0.1] * 6)
        await _until(lambda: self.service.set_virtual_joint_position.await_count)

        self.service.set_virtual_joint_position.assert_awaited_once()

    async def test_a_run_on_the_motion_group_s_controller_refuses_the_move(self):
        self.running_controllers.append(("nova-a", "cell", "kuka"))

        self.mover.go_to([0.1] * 6)
        await _until(lambda: self.notifications)

        self.service.set_virtual_joint_position.assert_not_called()
        self.assertEqual(1, len(self.notifications))
        self.assertIn("running", self.notifications[0])

    async def test_a_run_on_another_controller_does_not_refuse_the_move(self):
        self.running_controllers.append(("nova-a", "cell", "fanuc"))

        self.mover.go_to([0.1] * 6)
        await _until(lambda: self.service.set_virtual_joint_position.await_count)

        self.service.set_virtual_joint_position.assert_awaited_once()

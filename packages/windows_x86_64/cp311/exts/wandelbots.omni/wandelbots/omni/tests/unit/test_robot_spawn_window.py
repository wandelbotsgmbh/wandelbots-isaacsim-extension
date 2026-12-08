"""The robot spawn dialog builds its widgets."""

import omni.kit.app
import omni.kit.test

from wandelbots.omni.ui.create_context_menu.robot.robot_spawn_window import (
    RobotSpawnWindow,
)


class TestRobotSpawnWindow(omni.kit.test.AsyncTestCase):
    async def test_the_dialog_builds(self):
        dialog = RobotSpawnWindow()
        try:
            # Widgets are laid out on the next app update; a build error surfaces here.
            await omni.kit.app.get_app().next_update_async()
            self.assertEqual(dialog.window.title, "Select and insert robot model")
        finally:
            dialog.window.visible = False

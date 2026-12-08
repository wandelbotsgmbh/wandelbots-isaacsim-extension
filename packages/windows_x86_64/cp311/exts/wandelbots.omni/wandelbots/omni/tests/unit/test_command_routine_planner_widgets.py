"""Construction tests for the command routine planner window and skill widget.

They build the real omni.ui layout so a broken row, style or missing name in a
build() method fails here instead of blanking the planner in Isaac Sim.
"""

from __future__ import annotations

import omni.kit.app
import omni.kit.test
import omni.ui as ui
from pxr import Sdf

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_widget import (
    CommandRoutinePlannerWidget,
    poses_moved_by,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_window import (
    CommandRoutinePlannerWindow,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.execution_time_chip import (
    CHIP_PADDING,
)


def _all_widgets(root: ui.Widget):
    yield root
    for child in ui.Inspector.get_children(root):
        yield from _all_widgets(child)


class TestCommandRoutinePlannerWidgetBuild(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window(
            "TestCommandRoutinePlannerWidget", width=720, height=600
        )
        self._deleted: list[CommandRoutinePlannerWidget] = []

    async def tearDown(self):
        self._window.destroy()

    def _build_widget(self) -> CommandRoutinePlannerWidget:
        widget = CommandRoutinePlannerWidget(
            name="skill",
            on_delete=self._deleted.append,
            on_selection_changed=lambda widget, item: None,
        )
        with self._window.frame:
            frame = ui.Frame(height=0)
        widget.build(frame)
        return widget

    async def test_build_without_motion_group(self):
        widget = self._build_widget()
        await omni.kit.app.get_app().next_update_async()

        trees = [
            w for w in _all_widgets(self._window.frame) if isinstance(w, ui.TreeView)
        ]
        self.assertEqual(1, len(trees))
        widget.destroy()

    async def test_the_execution_time_ends_where_the_command_rows_end(self):
        widget = self._build_widget()
        widget.execution_time_chip.show(1.0)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

        def widgets(root):
            yield root
            for child in ui.Inspector.get_children(root):
                yield from widgets(child)

        (tree,) = [w for w in widgets(self._window.frame) if isinstance(w, ui.TreeView)]
        (time_label,) = [
            w
            for w in widgets(self._window.frame)
            if isinstance(w, ui.Label) and w.text == "1.00 sec"
        ]
        rows_end = tree.screen_position_x + tree.computed_width
        # The chip ends its padding after its text.
        chip_end = (
            time_label.screen_position_x + time_label.computed_width + CHIP_PADDING
        )
        self.assertGreater(rows_end, 0)
        self.assertAlmostEqual(rows_end, chip_end, delta=1.0)
        widget.destroy()

    async def test_refresh_all_without_motion_group_is_a_no_op(self):
        widget = self._build_widget()
        await omni.kit.app.get_app().next_update_async()
        widget.refresh_all()
        await omni.kit.app.get_app().next_update_async()

        self.assertEqual([], widget.pose_model.items)
        self.assertFalse(widget.routine_active())
        widget.destroy()


class TestPosesMovedBy(omni.kit.test.AsyncTestCase):
    """Which listed poses a stage edit moved, so the controller reads them again."""

    _POSES = ["/World/fixture/p0", "/World/p1"]

    async def test_a_transform_of_the_pose_arrives_as_a_property_path(self):
        moved = poses_moved_by([Sdf.Path("/World/p1.xformOp:translate")], self._POSES)

        self.assertEqual(["/World/p1"], moved)

    async def test_moving_a_prim_above_a_pose_moves_the_pose(self):
        moved = poses_moved_by(
            [Sdf.Path("/World/fixture.xformOp:translate")], self._POSES
        )

        self.assertEqual(["/World/fixture/p0"], moved)

    async def test_a_new_description_moves_no_pose(self):
        moved = poses_moved_by(
            [Sdf.Path("/World/p1.wandelbots:nova:pose:description")], self._POSES
        )

        self.assertEqual([], moved)

    async def test_the_transform_order_of_a_prim_above_still_counts(self):
        moved = poses_moved_by([Sdf.Path("/World/fixture.xformOpOrder")], self._POSES)

        self.assertEqual(["/World/fixture/p0"], moved)

    async def test_an_edit_elsewhere_moves_no_pose(self):
        moved = poses_moved_by(
            [Sdf.Path("/World/fixture_2.xformOp:translate"), Sdf.Path("/World/p")],
            self._POSES,
        )

        self.assertEqual([], moved)


class TestCommandRoutinePlannerWindowBuild(omni.kit.test.AsyncTestCase):
    async def test_window_builds_header_and_empty_state(self):
        window = CommandRoutinePlannerWindow()
        try:
            self.assertIsNotNone(window.window)
            await omni.kit.app.get_app().next_update_async()
        finally:
            window.destroy()

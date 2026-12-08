"""Tests for the pose tree's column layout."""

from __future__ import annotations

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    COMMAND_ICONS,
    POSE_ICON,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    MOTION_TYPE_WIDTH,
    POSE_COLUMN_GAP,
    POSE_ICON_SIZE,
    POSE_NAME_STYLE,
)

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.command_routine_planner.cells import (
    JOINT_CONFIG_COLUMN_MAX_WIDTH,
    JOINT_CONFIG_COLUMN_MIN_WIDTH,
    joint_config_column_width,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    SELECTED_COLOR,
    STRIPE_COLOR,
    PoseDelegate,
    PoseItem,
    PoseModel,
    pose_tree_column_widths,
    pose_tree_min_column_widths,
)

from .test_fixtures import make_kinematic_configuration


def _item(configurations=None) -> PoseItem:
    item = PoseItem("/World/pose", "pose", WSPose(pose=[0.0] * 6))
    item.set_ik_solutions([[1.0, 0.0, -1.0, 0.0, 1.0, 0.0]], configurations)
    return item


def _widgets(widget: ui.Widget):
    yield widget
    for child in ui.Inspector.get_children(widget):
        yield from _widgets(child)


class TestCommandRows(omni.kit.test.AsyncTestCase):
    """The first row and every second one after it are dark; commands that are no
    motion look like the poses but for their icon."""

    async def setUp(self):
        self._window = ui.Window("TestCommandRows", width=600, height=300)

    async def tearDown(self):
        self._window.destroy()

    async def _show(
        self,
        row_count: int,
        selected_row: int | None = None,
        edit_mode: bool = False,
    ) -> None:
        """A pose, a Set I/O and a Wait for time, the first *row_count* of them."""
        model = PoseModel()
        rows = [
            lambda: model.add_pose("/World/pose", "pose", WSPose(pose=[0.0] * 6)),
            lambda: model.add_command("set_io", {"io": "grip", "value": True}),
            lambda: model.add_command("wait_for_time", {"duration_ms": 500}),
        ]
        for add_row in rows[:row_count]:
            add_row()
        delegate = PoseDelegate(
            visibility_fn=lambda _item: None,
            remove_fn=lambda _item: None,
            copy_fn=lambda _item: None,
            move_up_fn=lambda _item: None,
            move_down_fn=lambda _item: None,
        )
        delegate.edit_mode = edit_mode
        if selected_row is not None:
            delegate.selected_item = model.items[selected_row]
        with self._window.frame:
            ui.TreeView(
                model,
                delegate=delegate,
                root_visible=False,
                header_visible=False,
                column_widths=pose_tree_column_widths(model.items),
            )
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    def _stripes(self, color: int = STRIPE_COLOR) -> int:
        """Rectangles of *color* drawn; a tinted row draws one per column."""
        return sum(
            1
            for widget in _widgets(self._window.frame)
            if isinstance(widget, ui.Rectangle)
            and widget.style
            and widget.style.get("background_color") == color
        )

    async def test_poses_and_commands_line_up_their_icons_and_names(self):
        await self._show(3)

        icon_x = {
            widget.source_url.rsplit("/", 1)[-1]: widget.screen_position_x
            for widget in _widgets(self._window.frame)
            if isinstance(widget, ui.Image)
        }
        name_x = {
            widget.text: widget.screen_position_x
            for widget in _widgets(self._window.frame)
            if isinstance(widget, ui.Label)
        }
        pose_icon = icon_x[POSE_ICON]
        # Laid out for real: the name sits right of its icon.
        self.assertGreater(name_x["pose"], pose_icon + POSE_ICON_SIZE)
        self.assertAlmostEqual(pose_icon, icon_x[COMMAND_ICONS["set_io"]], delta=0.5)
        self.assertAlmostEqual(
            pose_icon, icon_x[COMMAND_ICONS["wait_for_time"]], delta=0.5
        )
        self.assertAlmostEqual(name_x["pose"], name_x["Set I/O"], delta=0.5)
        self.assertAlmostEqual(name_x["pose"], name_x["Wait for time"], delta=0.5)

    async def test_poses_and_commands_start_their_type_column_at_one_line(self):
        await self._show(3)

        label_x = {
            widget.text: widget.screen_position_x
            for widget in _widgets(self._window.frame)
            if isinstance(widget, ui.Label)
        }
        self.assertAlmostEqual(label_x["START"], label_x["500 ms"], delta=0.5)

    async def test_poses_and_commands_line_up_their_edit_buttons(self):
        await self._show(3, edit_mode=True)

        buttons_by_row: dict[float, list[float]] = {}
        for widget in _widgets(self._window.frame):
            if isinstance(widget, ui.Button) and widget.enabled:
                buttons_by_row.setdefault(widget.screen_position_y, []).append(
                    widget.screen_position_x
                )
        pose_row, set_io_row, wait_row = (
            sorted(buttons_by_row[y]) for y in sorted(buttons_by_row)
        )
        # Up or down is off on the first and last row, so the remove button is the
        # one every row has: the rightmost.
        self.assertAlmostEqual(pose_row[-1], set_io_row[-1], delta=0.5)
        self.assertAlmostEqual(pose_row[-1], wait_row[-1], delta=0.5)

    async def test_a_selected_dark_row_shows_the_selection_instead(self):
        await self._show(3)
        dark_rows = self._stripes()

        await self._show(3, selected_row=0)

        self.assertEqual(dark_rows // 2, self._stripes())
        self.assertEqual(dark_rows // 2, self._stripes(SELECTED_COLOR))

    async def test_the_first_row_and_every_second_after_it_are_dark(self):
        await self._show(1)
        first_row = self._stripes()
        await self._show(2)
        two_rows = self._stripes()
        await self._show(3)
        three_rows = self._stripes()

        self.assertGreater(first_row, 0)
        self.assertEqual(first_row, two_rows)
        self.assertEqual(2 * first_row, three_rows)

    async def test_commands_wear_the_pose_name_colour_and_their_own_icon(self):
        await self._show(3)

        labels = {
            widget.text: widget.style.get("color")
            for widget in _widgets(self._window.frame)
            if isinstance(widget, ui.Label) and widget.style
        }
        self.assertEqual(POSE_NAME_STYLE["color"], labels["Set I/O"])
        self.assertEqual(POSE_NAME_STYLE["color"], labels["Wait for time"])
        icons = {
            widget.source_url.rsplit("/", 1)[-1]
            for widget in _widgets(self._window.frame)
            if isinstance(widget, ui.Image)
        }
        self.assertLessEqual(
            {POSE_ICON, COMMAND_ICONS["set_io"], COMMAND_ICONS["wait_for_time"]},
            icons,
        )


class TestPoseTreeColumnWidths(omni.kit.test.AsyncTestCase):
    async def test_sign_labels_keep_the_minimum_width(self):
        self.assertEqual(joint_config_column_width([]), JOINT_CONFIG_COLUMN_MIN_WIDTH)
        self.assertEqual(
            joint_config_column_width([_item()]), JOINT_CONFIG_COLUMN_MIN_WIDTH
        )

    async def test_branch_labels_widen_the_column_to_the_longest(self):
        short = _item([make_kinematic_configuration("BACK", "UP", "FLIP")])
        long = _item([make_kinematic_configuration("FRONT", "DOWN", turns={3: 1})])

        self.assertGreater(
            joint_config_column_width([short]), JOINT_CONFIG_COLUMN_MIN_WIDTH
        )
        self.assertGreater(
            joint_config_column_width([long]), joint_config_column_width([short])
        )
        self.assertEqual(
            joint_config_column_width([short, long]), joint_config_column_width([long])
        )

    async def test_the_column_stops_growing_at_the_maximum(self):
        every_axis_turned = _item(
            [
                make_kinematic_configuration(
                    "FRONT", "DOWN", turns={i: 1 for i in range(6)}
                )
            ]
        )
        self.assertEqual(
            joint_config_column_width([every_axis_turned]),
            JOINT_CONFIG_COLUMN_MAX_WIDTH,
        )

    async def test_tree_columns_end_with_the_fitted_pixel_column(self):
        items = [_item([make_kinematic_configuration("BACK", "UP", "FLIP")])]
        widths = pose_tree_column_widths(items)
        # Name, type, joint configuration.
        self.assertEqual(len(widths), 3)
        # The column keeps the design's gap in front of its label.
        self.assertEqual(
            widths[2].value, POSE_COLUMN_GAP + joint_config_column_width(items)
        )

    async def test_the_type_column_stretches_with_the_panel(self):
        widths = pose_tree_column_widths([])

        self.assertIsInstance(widths[1], ui.Fraction)

    async def test_the_type_column_keeps_room_for_the_motion_type(self):
        minimum = pose_tree_min_column_widths([])

        self.assertEqual(minimum[1].value, POSE_COLUMN_GAP + MOTION_TYPE_WIDTH)
        self.assertEqual(len(minimum), len(pose_tree_column_widths([])))

    async def test_the_model_reports_one_value_model_per_column(self):
        # The TreeView only builds the columns the model reports; a width
        # without a value model is a column that never appears.
        self.assertEqual(
            PoseModel().get_item_value_model_count(), len(pose_tree_column_widths([]))
        )

"""Widget-construction tests for MotionProfilePanel: catch the class of bug
where build()/update() raises inside real omni.ui (a wrong enum path, a
missing attribute), which a pure-function test of motion_profile.py cannot.
"""

from __future__ import annotations

import asyncio
import importlib

import carb.settings
import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.preferences.settings_registry import constraint_for
from wandelbots.omni.ui.wb_theme import TOOLTIP_FONT_SIZE
from wandelbots.omni.ui.tool.command_routine_planner.motion_profile import MotionProfile
from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_profile_panel import (
    CARB_PLOT_HEIGHT,
    DEFAULT_PLOT_HEIGHT,
    GRIP_IDENTIFIER,
    JOINT_COLORS,
    MAX_PLOT_HEIGHT,
    MIN_PLOT_HEIGHT,
    MotionProfilePanel,
    cursor_text,
    value_range,
)


def _widgets(widget: ui.Widget, visible_only: bool = False):
    """*widget* and everything below it; with *visible_only*, skipping what is hidden."""
    if visible_only and not widget.visible:
        return
    yield widget
    for child in ui.Inspector.get_children(widget):
        yield from _widgets(child, visible_only)


def _build_panel(window: ui.Window) -> MotionProfilePanel:
    panel = MotionProfilePanel()
    with window.frame:
        panel.build()
    return panel


class TestMotionProfilePanel(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("test_motion_profile_panel", width=300, height=500)

    async def tearDown(self):
        self._window.destroy()

    async def test_the_limits_are_named_above_their_plots(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0), (1.0, 100.0), (2.0, 300.0)],
                velocity=[(0.5, 100.0), (1.5, 200.0)],
                acceleration=[(1.0, 100.0)],
                velocity_limit=1500.0,
                acceleration_limit=800.0,
            )
        )

        texts = self._visible_texts()
        self.assertIn("limit 1500 mm/s", texts)
        self.assertIn("limit 800 mm/s^2", texts)

    async def test_without_limits_no_limit_is_named(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0), (1.0, 100.0)],
                velocity=[(0.5, 100.0)],
                acceleration=[],
            )
        )

        self.assertFalse(
            any(text.startswith("limit") for text in self._visible_texts())
        )

    async def test_update_handles_flat_and_single_point_series(self):
        # Constant velocity and zero acceleration give flat series with no
        # extent; the value range must still be non-degenerate.
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0)],
                velocity=[(0.5, 100.0), (1.5, 100.0), (2.5, 100.0)],
                acceleration=[(1.0, 0.0), (2.0, 0.0)],
                acceleration_limit=800.0,
            )
        )

        # The velocity axis spans 0 to above 100, the acceleration one +/- the limit.
        texts = self._visible_texts()
        self.assertIn("105", texts)
        self.assertIn("-880", texts)
        self.assertIn("880", texts)

    async def test_update_none_clears_the_plots(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0), (1.0, 100.0)],
                velocity=[(0.5, 100.0)],
                acceleration=[],
                velocity_limit=1500.0,
            )
        )
        self.assertIn("limit 1500 mm/s", self._visible_texts())

        panel.update(None)

        self.assertFalse(
            any(text.startswith("limit") for text in self._visible_texts())
        )

    async def test_segment_boundaries_draw_a_line_each_inside_the_plotted_span(self):
        panel = _build_panel(self._window)
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0), (1.0, 100.0), (2.0, 300.0), (3.0, 400.0)],
                velocity=[(0.5, 100.0), (1.5, 200.0), (2.5, 100.0)],
                acceleration=[(1.0, 100.0), (2.0, -100.0)],
                segment_boundaries=[1.0, 2.0, 3.0],
            )
        )
        # The velocity samples span 0.5 s to 2.5 s; 3.0 s lies outside it.
        self.assertEqual(panel.boundary_line_count, 2)

        panel.update(None)
        self.assertEqual(panel.boundary_line_count, 0)

    async def test_a_rebuilt_panel_keeps_its_plan_and_stays_open(self):
        # The card is built again when a routine is added or deleted.
        panel = _build_panel(self._window)
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0), (1.0, 100.0), (2.0, 300.0), (3.0, 400.0)],
                velocity=[(0.5, 100.0), (1.5, 200.0), (2.5, 100.0)],
                acceleration=[(1.0, 100.0), (2.0, -100.0)],
                segment_boundaries=[1.0, 2.0, 3.0],
            )
        )
        panel.collapsed = False

        with self._window.frame:
            panel.build()

        self.assertFalse(panel.collapsed)
        self.assertEqual(panel.boundary_line_count, 2)
        self.assertIn("3.00", self._visible_texts())

    async def test_a_plan_pushed_before_build_is_drawn_by_it(self):
        panel = MotionProfilePanel()
        panel.update(
            MotionProfile(
                distance=[(0.0, 0.0), (1.0, 100.0)],
                velocity=[(0.5, 100.0)],
                acceleration=[],
                velocity_limit=1500.0,
            )
        )

        with self._window.frame:
            panel.build()
        panel.collapsed = False

        self.assertIn("limit 1500 mm/s", self._visible_texts())

    async def test_an_unknown_view_is_refused(self):
        panel = _build_panel(self._window)

        with self.assertRaises(ValueError):
            panel.show_view("Torques")

        self.assertEqual("Cartesian", panel.view)

    async def test_collapsed_property_round_trips(self):
        panel = _build_panel(self._window)
        self.assertTrue(panel.collapsed)
        panel.collapsed = False
        self.assertFalse(panel.collapsed)

    def _plot_titles(self) -> list[str]:
        """Titles of the plots that are on screen."""

        return [
            w.text
            for w in _widgets(self._window.frame, visible_only=True)
            if isinstance(w, ui.Label) and "[" in w.text
        ]

    def _profile_with_joints(self, joint_count: int) -> MotionProfile:
        positions = [
            [(0.0, 10.0 * joint), (1.0, 10.0 * joint + 5.0)]
            for joint in range(joint_count)
        ]
        return MotionProfile(
            distance=[(0.0, 0.0), (1.0, 100.0)],
            velocity=[(0.5, 100.0)],
            acceleration=[],
            joint_positions=positions,
            joint_velocities=[[(0.5, 5.0)] for _ in range(joint_count)],
        )

    async def test_the_tabs_switch_between_cartesian_and_joint_plots(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.update(self._profile_with_joints(6))
        self.assertEqual(
            ["Distance [mm]", "Velocity [mm/s]", "Acceleration [mm/s^2]"],
            self._plot_titles(),
        )

        panel.show_view("Joints")

        self.assertEqual("Joints", panel.view)
        self.assertEqual(
            [
                "Joint Positions [deg]",
                "Joint Velocities [deg/s]",
                "Joint Accelerations [deg/s^2]",
                "Joint Torques [Nm], estimated",
            ],
            self._plot_titles(),
        )
        self.assertEqual(6, panel.shown_joint_count)

    async def _legend_labels(self) -> list[str]:
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        return [
            title
            for title in self._visible_texts()
            if len(title) == 2 and title.startswith("J")
        ]

    def _visible_texts(self) -> list[str]:
        return [
            w.text
            for w in _widgets(self._window.frame, visible_only=True)
            if isinstance(w, ui.Label)
        ]

    async def test_the_legend_lists_the_joints_of_the_plan(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.show_view("Joints")
        self.assertEqual([], await self._legend_labels())

        panel.update(self._profile_with_joints(6))
        self.assertEqual(
            ["J1", "J2", "J3", "J4", "J5", "J6"], await self._legend_labels()
        )

        panel.update(self._profile_with_joints(7))
        self.assertEqual(7, len(await self._legend_labels()))
        self.assertEqual(7, panel.legend_joint_count)

    async def test_a_hidden_joint_is_left_out_until_shown_again(self):
        panel = _build_panel(self._window)
        panel.update(self._profile_with_joints(6))

        panel.set_joint_shown(2, False)
        self.assertEqual([0, 1, 3, 4, 5], panel.shown_joints)

        panel.set_joint_shown(2, True)
        self.assertEqual([0, 1, 2, 3, 4, 5], panel.shown_joints)

    async def test_a_joint_the_robot_does_not_have_cannot_be_hidden(self):
        panel = _build_panel(self._window)
        panel.update(self._profile_with_joints(6))

        panel.set_joint_shown(len(JOINT_COLORS), False)
        panel.set_joint_shown(-1, False)

        self.assertEqual(6, panel.shown_joint_count)

    async def test_a_hidden_joint_stays_hidden_in_the_next_plan(self):
        panel = _build_panel(self._window)
        panel.set_joint_shown(0, False)

        panel.update(self._profile_with_joints(6))

        self.assertEqual([1, 2, 3, 4, 5], panel.shown_joints)

    async def test_joints_beyond_the_colours_are_left_out(self):
        panel = _build_panel(self._window)

        panel.update(self._profile_with_joints(9))

        self.assertEqual(len(JOINT_COLORS), panel.shown_joint_count)

    async def test_a_profile_without_joints_clears_the_joint_plots(self):
        panel = _build_panel(self._window)
        panel.update(self._profile_with_joints(6))

        panel.update(None)

        self.assertEqual(0, panel.shown_joint_count)

    async def test_value_range_pads_but_keeps_non_negative_axis_at_zero(self):
        low, high = value_range([0.0, 100.0, 300.0])
        self.assertAlmostEqual(low, 0.0)
        self.assertAlmostEqual(high, 315.0)

    async def test_value_range_pads_symmetrically_for_signed_values(self):
        low, high = value_range([-800.0, 800.0])
        self.assertAlmostEqual(low, -880.0)
        self.assertAlmostEqual(high, 880.0)

    async def test_the_range_always_holds_zero(self):
        # A joint that stays between 40 and 90 degrees.
        low, high = value_range([40.0, 90.0])
        self.assertAlmostEqual(low, 0.0)
        self.assertGreater(high, 90.0)
        low, high = value_range([-90.0, -40.0])
        self.assertLess(low, -90.0)
        self.assertAlmostEqual(high, 0.0)

    async def test_value_range_without_values_is_not_degenerate(self):
        low, high = value_range([])

        self.assertLess(low, high)

    async def test_value_range_never_degenerate(self):
        low, high = value_range([100.0, 100.0])
        self.assertLess(low, 100.0)
        self.assertGreater(high, 100.0)
        low, high = value_range([0.0])
        self.assertAlmostEqual(low, 0.0)
        self.assertAlmostEqual(high, 1.0)


class TestDataCursor(omni.kit.test.AsyncTestCase):
    """Holding the button on a plot reads the time and the values under it."""

    async def test_the_readout_box_holds_one_line_per_joint(self):
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
            "omni.kit.ui_test", True
        )
        ui_test = importlib.import_module("omni.kit.ui_test")
        window = ui.Window("TestReadoutLines", width=500, height=1200)
        try:
            panel = _build_panel(window)
            panel.collapsed = False
            # Short readings at the start, long ones further on: the texts grow
            # while the pointer moves, which kept the first, narrow widths.
            torques = [[(0.0, 1.1 * j), (1.0, -3516.0 * j)] for j in range(6)]
            panel.update(
                MotionProfile(
                    distance=[(0.0, 0.0), (1.0, 100.0)],
                    velocity=[(0.5, 100.0)],
                    acceleration=[],
                    joint_positions=torques,
                    joint_velocities=torques,
                    joint_accelerations=torques,
                    joint_torques=torques,
                )
            )
            await ui_test.wait_n_updates(5)
            # A short reading first, as when the Cartesian tab was read before.
            await self._hold_on(ui_test, "TestReadoutLines", 1)
            panel.show_view("Joints")
            await ui_test.wait_n_updates(5)
            torque = self._cursors(ui_test, "TestReadoutLines")[-1]

            await ui_test.emulate_mouse_move(torque.center)
            await ui_test.input.emulate_mouse(
                ui_test.input.MouseEventType.LEFT_BUTTON_DOWN
            )
            await ui_test.wait_n_updates(3)
            first_width = self._line_width(panel, "J5")
            # Along the plot with the button held, as a reading is taken.
            for step in range(1, 6):
                await ui_test.emulate_mouse_move(
                    torque.center + ui_test.Vec2(15 * step, 0)
                )
                await ui_test.wait_n_updates(1)
            await ui_test.wait_n_updates(2)
            box = panel.readout_box
            labels = [w for w in _widgets(box) if isinstance(w, ui.Label)]
            line_heights = [label.computed_height for label in labels]
            widest = max(label.computed_width for label in labels)
            size = (box.computed_width, box.computed_height)
            await ui_test.input.emulate_mouse(
                ui_test.input.MouseEventType.LEFT_BUTTON_UP
            )
            await ui_test.wait_n_updates(2)

            # t plus six joints, each on one line, all inside the box.
            self.assertEqual(7, len(labels))
            # A line whose text grew is measured again.
            self.assertGreater(self._line_width_in(labels, "J5"), first_width)
            self.assertTrue(all(0 < h < 2 * TOOLTIP_FONT_SIZE for h in line_heights))
            self.assertGreaterEqual(size[1], sum(line_heights))
            self.assertGreaterEqual(size[0], widest)
        finally:
            window.destroy()
            await ui_test.emulate_mouse_move(ui_test.Vec2(0, 0))
            await asyncio.sleep(0.6)

    @staticmethod
    def _line_width_in(labels: list, prefix: str) -> float:
        return next(lbl.computed_width for lbl in labels if lbl.text.startswith(prefix))

    def _line_width(self, panel, prefix: str) -> float:
        labels = [w for w in _widgets(panel.readout_box) if isinstance(w, ui.Label)]
        return self._line_width_in(labels, prefix)

    @staticmethod
    def _cursors(ui_test, window_name: str) -> list:
        """The cursor layers of the plots on show."""
        return [
            plot
            for plot in ui_test.find_all(f"{window_name}//Frame/**/Plot[*]")
            if "Tooltip" in (plot.widget.style or {}) and plot.widget.visible
        ]

    async def _hold_on(self, ui_test, window_name: str, index: int) -> None:
        """Press and release on the cursor layer *index* of the plots on show."""
        cursor = self._cursors(ui_test, window_name)[index]
        await ui_test.emulate_mouse_move(cursor.center)
        await ui_test.input.emulate_mouse(ui_test.input.MouseEventType.LEFT_BUTTON_DOWN)
        await ui_test.wait_n_updates(3)
        await ui_test.input.emulate_mouse(ui_test.input.MouseEventType.LEFT_BUTTON_UP)
        await ui_test.wait_n_updates(3)

    async def test_the_nearest_sample_of_every_series_is_read(self):
        series = [(0.0, 1.0), (1.0, 2.5), (2.0, 3.0)]

        text = cursor_text([("J1", series), ("J2", [(1.1, -40.0)])], 1.2, "Nm")

        self.assertEqual("t = 1.20 s\nJ1  2.5 Nm\nJ2  -40.0 Nm", text)

    async def test_a_time_outside_a_series_reads_its_nearest_end(self):
        series = [(1.0, 10.0), (2.0, 20.0)]

        self.assertEqual("t = 0.00 s\n10.0 Nm", cursor_text([("", series)], 0.0, "Nm"))
        self.assertEqual("t = 9.00 s\n20.0 Nm", cursor_text([("", series)], 9.0, "Nm"))

    async def test_a_series_without_samples_is_not_read(self):
        text = cursor_text([("J1", []), ("J2", [(0.0, 3.0)])], 0.0, "Nm")

        self.assertEqual("t = 0.00 s\nJ2  3.0 Nm", text)
        self.assertEqual("t = 0.00 s", cursor_text([], 0.0, "Nm"))

    async def test_a_time_half_way_between_samples_reads_the_earlier_one(self):
        series = [(0.0, 1.0), (2.0, 5.0)]

        self.assertEqual("t = 1.00 s\n1.0 Nm", cursor_text([("", series)], 1.0, "Nm"))

    async def test_holding_the_button_on_the_velocity_plot_reads_its_value(self):
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
            "omni.kit.ui_test", True
        )
        ui_test = importlib.import_module("omni.kit.ui_test")
        window = ui.Window("TestDataCursor", width=400, height=900)
        try:
            panel = _build_panel(window)
            panel.collapsed = False
            panel.update(
                MotionProfile(
                    distance=[(0.0, 0.0), (2.0, 300.0)],
                    velocity=[(0.0, 100.0), (1.0, 250.0), (2.0, 100.0)],
                    acceleration=[],
                )
            )
            await ui_test.wait_n_updates(5)
            velocity = self._cursors(ui_test, "TestDataCursor")[1]

            # omni.ui reports pointer moves only while a button is held.
            await ui_test.emulate_mouse_move(velocity.center)
            await ui_test.input.emulate_mouse(
                ui_test.input.MouseEventType.LEFT_BUTTON_DOWN
            )
            await ui_test.wait_n_updates(3)
            held = panel.readout
            box = panel.readout_box
            held_size = (box.computed_width, box.computed_height)
            await ui_test.input.emulate_mouse(
                ui_test.input.MouseEventType.LEFT_BUTTON_UP
            )
            await ui_test.wait_n_updates(2)

            self.assertEqual("t = 1.00 s\n250 mm/s", held)
            # The box fits both lines, which a tooltip measured once did not.
            self.assertGreater(held_size[0], 40)
            self.assertGreater(held_size[1], 30)
            self.assertEqual("", panel.readout)
        finally:
            window.destroy()
            # Off every widget, and longer than a double click lasts: a press in the
            # next test would otherwise count as the second click of this one.
            await ui_test.emulate_mouse_move(ui_test.Vec2(0, 0))
            await asyncio.sleep(0.6)


class TestPlotHeight(omni.kit.test.AsyncTestCase):
    """The grip under the plots resizes them, and the height outlives the panel."""

    async def setUp(self):
        # Enabled here rather than under [[test]], as the planner window test does.
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
            "omni.kit.ui_test", True
        )
        self._ui_test = importlib.import_module("omni.kit.ui_test")
        self._settings = carb.settings.get_settings()
        self._stored = self._settings.get_as_int(CARB_PLOT_HEIGHT)
        self._settings.set_int(CARB_PLOT_HEIGHT, DEFAULT_PLOT_HEIGHT)
        self._window = ui.Window("TestPlotHeight", width=400, height=900)

    async def tearDown(self):
        self._window.destroy()
        self._settings.set_int(CARB_PLOT_HEIGHT, self._stored or DEFAULT_PLOT_HEIGHT)

    def _found(self, wanted) -> list:
        """The widgets *wanted* accepts, found by walking them: the query of the
        ui_test that Kit 107 ships does not reach the grip or the axis label."""
        return [
            self._ui_test.WidgetRef(widget, "", self._window)
            for widget in _widgets(self._window.frame)
            if wanted(widget)
        ]

    def _grip(self) -> list:
        return self._found(
            lambda widget: getattr(widget, "identifier", None) == GRIP_IDENTIFIER
        )

    async def test_the_grip_sits_below_the_time_axis(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        await self._ui_test.wait_n_updates(5)
        (grip,) = self._grip()
        (axis,) = self._found(
            lambda widget: isinstance(widget, ui.Label) and widget.text == "Time (s)"
        )

        self.assertGreater(grip.center.y, axis.center.y)

    async def test_the_joint_plots_share_the_drag_among_four(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        panel.show_view("Joints")
        await self._ui_test.wait_n_updates(5)
        (grip,) = self._grip()

        await self._ui_test.emulate_mouse_drag_and_drop(
            grip.center, grip.center + self._ui_test.Vec2(0, 60)
        )
        await self._ui_test.wait_n_updates(3)

        # Position, velocity, acceleration and torque share the 60 pixels.
        self.assertAlmostEqual(DEFAULT_PLOT_HEIGHT + 15, panel.plot_height, delta=2)

    async def test_dragging_the_grip_shares_the_distance_among_the_plots(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        await self._ui_test.wait_n_updates(5)
        (grip,) = self._grip()

        await self._ui_test.emulate_mouse_drag_and_drop(
            grip.center, grip.center + self._ui_test.Vec2(0, 60)
        )
        await self._ui_test.wait_n_updates(3)

        # Three cartesian plots share the 60 pixels.
        self.assertAlmostEqual(DEFAULT_PLOT_HEIGHT + 20, panel.plot_height, delta=2)
        self.assertEqual(panel.plot_height, self._settings.get_as_int(CARB_PLOT_HEIGHT))

    async def test_a_new_panel_starts_at_the_stored_height(self):
        self._settings.set_int(CARB_PLOT_HEIGHT, 150)

        self.assertEqual(150, MotionProfilePanel().plot_height)

    async def test_a_stored_height_out_of_range_is_kept_inside_it(self):
        self._settings.set_int(CARB_PLOT_HEIGHT, 5000)

        self.assertEqual(MAX_PLOT_HEIGHT, MotionProfilePanel().plot_height)

    async def test_a_stored_height_below_the_range_is_kept_inside_it(self):
        self._settings.set_int(CARB_PLOT_HEIGHT, 1)

        self.assertEqual(MIN_PLOT_HEIGHT, MotionProfilePanel().plot_height)

    async def test_dragging_the_grip_up_stops_at_the_least_height(self):
        panel = _build_panel(self._window)
        panel.collapsed = False
        await self._ui_test.wait_n_updates(5)
        (grip,) = self._grip()

        await self._ui_test.emulate_mouse_drag_and_drop(
            grip.center, grip.center - self._ui_test.Vec2(0, 400)
        )
        await self._ui_test.wait_n_updates(3)

        self.assertEqual(MIN_PLOT_HEIGHT, panel.plot_height)
        self.assertEqual(MIN_PLOT_HEIGHT, self._settings.get_as_int(CARB_PLOT_HEIGHT))

    async def test_the_preferences_page_offers_the_same_range(self):
        constraint = constraint_for(CARB_PLOT_HEIGHT)

        self.assertEqual(
            (MIN_PLOT_HEIGHT, MAX_PLOT_HEIGHT),
            (constraint.minimum, constraint.maximum),
        )

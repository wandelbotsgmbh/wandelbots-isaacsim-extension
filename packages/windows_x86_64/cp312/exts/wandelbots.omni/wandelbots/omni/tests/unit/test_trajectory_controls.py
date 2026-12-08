"""The Plan, Execute and Export row of a routine, its status and the run's progress."""

from __future__ import annotations

from types import SimpleNamespace

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.routine_runner import (
    run_progress,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.trajectory_controls import (
    ACTION_STYLE,
    DANGER_STYLE,
    TrajectoryControls,
)


def _widgets(widget: ui.Widget):
    yield widget
    for child in ui.Inspector.get_children(widget):
        yield from _widgets(child)


class TestRunProgress(omni.kit.test.AsyncTestCase):
    async def test_the_progress_is_the_location_along_the_trajectory(self):
        self.assertEqual(0.5, run_progress(SimpleNamespace(current_location=1.5), 3.0))

    async def test_no_progress_before_the_robot_moves(self):
        self.assertIsNone(run_progress(SimpleNamespace(current_location=None), 3.0))
        self.assertIsNone(run_progress(SimpleNamespace(current_location=1.0), 0.0))

    async def test_the_progress_stays_between_none_and_all(self):
        self.assertEqual(1.0, run_progress(SimpleNamespace(current_location=3.2), 3.0))
        self.assertEqual(0.0, run_progress(SimpleNamespace(current_location=-0.1), 3.0))


class TestTrajectoryControls(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestTrajectoryControls", width=500, height=200)
        self.calls: list[str] = []
        self._controls = self._controls_with_export(True)
        await self._build(self._controls)

    def _controls_with_export(self, with_export: bool) -> TrajectoryControls:
        return TrajectoryControls(
            on_plan=lambda: self.calls.append("plan"),
            on_execute=lambda: self.calls.append("execute"),
            on_stop=lambda: self.calls.append("stop"),
            on_export=(lambda: self.calls.append("export")) if with_export else None,
        )

    async def _build(self, controls: TrajectoryControls) -> None:
        with self._window.frame:
            with ui.VStack():
                controls.build()
        await omni.kit.app.get_app().next_update_async()

    def _button(self, text: str) -> ui.Button:
        (button,) = [
            w
            for w in _widgets(self._window.frame)
            if isinstance(w, ui.Button) and w.text == text
        ]
        return button

    async def tearDown(self):
        self._window.destroy()

    def _images(self) -> list[ui.Image]:
        return [w for w in _widgets(self._window.frame) if isinstance(w, ui.Image)]

    async def test_export_sits_beside_plan_and_execute(self):
        rows = [
            [
                child.text
                for child in ui.Inspector.get_children(w)
                if isinstance(child, ui.Button)
            ]
            for w in _widgets(self._window.frame)
            if isinstance(w, ui.HStack)
        ]
        self.assertIn(["Plan", "Execute", "Export"], rows)

    async def test_plan_execute_and_export_look_alike(self):
        buttons = [w for w in _widgets(self._window.frame) if isinstance(w, ui.Button)]

        self.assertEqual(
            {"Plan": ACTION_STYLE, "Execute": ACTION_STYLE, "Export": ACTION_STYLE},
            {button.text: button.style for button in buttons},
        )

    async def test_the_leading_widget_shares_the_row_with_the_buttons(self):
        with self._window.frame:
            with ui.VStack():
                self._controls.build(leading_widget_fn=lambda: ui.Label("the slider"))
        await omni.kit.app.get_app().next_update_async()

        def holds(row: ui.Widget, kind: type, text: str) -> bool:
            return any(isinstance(w, kind) and w.text == text for w in _widgets(row))

        # The controls stack their rows in a VStack, so only a shared row is an
        # HStack holding both.
        self.assertTrue(
            any(
                holds(w, ui.Label, "the slider") and holds(w, ui.Button, "Plan")
                for w in _widgets(self._window.frame)
                if isinstance(w, ui.HStack)
            )
        )

    async def test_the_same_status_again_keeps_its_box(self):
        state = (True, True, False, "Run completed.", True, "success")
        self._controls.set_run_state(*state)
        await omni.kit.app.get_app().next_update_async()
        (icon,) = self._images()

        self._controls.set_run_state(*state)
        await omni.kit.app.get_app().next_update_async()

        # The same icon widget, so it does not reload and blink.
        self.assertEqual([icon], self._images())

    def _labels(self) -> list[str]:
        return [w.text for w in _widgets(self._window.frame) if isinstance(w, ui.Label)]

    async def test_a_new_text_of_the_same_kind_keeps_the_box(self):
        self._controls.set_run_state(True, True, False, "Planning ... 1 s", True)
        await omni.kit.app.get_app().next_update_async()
        (icon,) = self._images()

        self._controls.set_run_state(True, True, False, "Planning ... 2 s", True)
        await omni.kit.app.get_app().next_update_async()

        self.assertEqual([icon], self._images())
        self.assertIn("Planning ... 2 s", self._labels())

    async def test_a_new_kind_replaces_the_box(self):
        self._controls.set_run_state(True, True, False, "Planning ...", True)
        await omni.kit.app.get_app().next_update_async()
        (icon,) = self._images()

        self._controls.set_run_state(
            True, True, False, "Planned on NOVA.", True, "success"
        )
        await omni.kit.app.get_app().next_update_async()

        self.assertNotEqual([icon], self._images())
        self.assertIn("Planned on NOVA.", self._labels())

    async def test_a_running_routine_turns_execute_into_stop(self):
        self._controls.set_run_state(True, True, True, "", True)

        stop = self._button("Stop")
        self.assertEqual(DANGER_STYLE, stop.style)
        self.assertTrue(stop.enabled)

        self._controls.set_run_state(True, True, False, "", True)
        self.assertEqual(ACTION_STYLE, self._button("Execute").style)

    async def test_the_button_calls_stop_while_running_and_execute_otherwise(self):
        self._controls.set_run_state(True, True, False, "", True)
        self._button("Execute").call_clicked_fn()
        self._controls.set_run_state(True, True, True, "", True)
        self._button("Stop").call_clicked_fn()

        self.assertEqual(["execute", "stop"], self.calls)

    async def test_plan_is_off_while_running_or_when_it_cannot_plan(self):
        self._controls.set_run_state(True, False, False, "", True)
        self.assertTrue(self._button("Plan").enabled)

        self._controls.set_run_state(True, False, True, "", True)
        self.assertFalse(self._button("Plan").enabled)

        self._controls.set_run_state(False, False, False, "", True)
        self.assertFalse(self._button("Plan").enabled)

    async def test_execute_is_on_only_when_it_can_execute_or_stop(self):
        self._controls.set_run_state(True, False, False, "", True)
        self.assertFalse(self._button("Execute").enabled)

        self._controls.set_run_state(True, True, False, "", True)
        self.assertTrue(self._button("Execute").enabled)

    async def test_plan_calls_its_callback(self):
        self._controls.set_run_state(True, False, False, "", True)

        self._button("Plan").call_clicked_fn()

        self.assertEqual(["plan"], self.calls)

    async def test_export_follows_the_flag_set_before_and_after_the_build(self):
        self.assertFalse(self._button("Export").enabled)

        self._controls.set_export_enabled(True)
        self.assertTrue(self._button("Export").enabled)
        self._button("Export").call_clicked_fn()
        self.assertEqual(["export"], self.calls)

        before = self._controls_with_export(True)
        before.set_export_enabled(True)
        self._window.frame.clear()
        await self._build(before)
        self.assertTrue(self._button("Export").enabled)

    async def test_no_export_button_without_an_export_callback(self):
        self._window.frame.clear()
        controls = self._controls_with_export(False)

        await self._build(controls)
        controls.set_export_enabled(True)

        texts = [
            w.text for w in _widgets(self._window.frame) if isinstance(w, ui.Button)
        ]
        self.assertEqual(["Plan", "Execute"], texts)

    async def test_an_empty_status_leaves_no_box(self):
        self._controls.set_run_state(
            True, True, False, "Run completed.", True, "success"
        )
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual(1, len(self._images()))

        self._controls.set_run_state(True, True, False, "", True)
        await omni.kit.app.get_app().next_update_async()

        self.assertEqual([], self._images())
        self.assertNotIn("Run completed.", self._labels())

    async def test_a_status_after_a_cleared_one_is_shown(self):
        self._controls.set_run_state(True, True, False, "First.", True)
        self._controls.set_run_state(True, True, False, "", True)
        self._controls.set_run_state(True, True, False, "Second.", True)
        await omni.kit.app.get_app().next_update_async()

        self.assertIn("Second.", self._labels())
        self.assertNotIn("First.", self._labels())
        self.assertEqual(1, len(self._images()))

    async def test_the_same_text_of_another_kind_is_shown_again(self):
        self._controls.set_run_state(True, True, False, "Done.", True, "info")
        await omni.kit.app.get_app().next_update_async()
        (icon,) = self._images()

        self._controls.set_run_state(True, True, False, "Done.", True, "warning")
        await omni.kit.app.get_app().next_update_async()

        self.assertNotEqual([icon], self._images())
        self.assertIn("Done.", self._labels())

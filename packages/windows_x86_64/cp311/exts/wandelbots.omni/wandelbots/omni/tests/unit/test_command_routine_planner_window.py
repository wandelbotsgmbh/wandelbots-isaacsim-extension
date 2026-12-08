"""The routine window: its name, and the routines stored in the stage."""

import importlib
from unittest.mock import patch

import omni.kit.app
import omni.kit.test
import omni.kit.undo
import omni.ui as ui
import omni.usd
from pxr import Usd, UsdGeom

from wandelbots.omni.tests.unit.test_fixtures import count_undo_steps
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    read_routine,
    routine_prims,
    write_routine,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    MarkerCommandConfig,
    PoseConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_widget import (
    CommandRoutinePlannerWidget,
)
import wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_window as window_module
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_window import (
    CommandRoutinePlannerWindow,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.routine_name_editor import (
    RoutineNameEditor,
)


_WELD = "/World/CommandRoutines/Weld_seam"


def _label_texts(widget: ui.Widget) -> list[str]:
    found = [widget.text] if isinstance(widget, ui.Label) else []
    for child in ui.Inspector.get_children(widget):
        found.extend(_label_texts(child))
    return found


class TestCommandRoutinePlannerWindow(omni.kit.test.AsyncTestCase):
    async def test_the_window_is_named_command_routine_planner(self):
        window = CommandRoutinePlannerWindow()
        try:
            # Widgets are laid out on the next app update; a build error surfaces here.
            await omni.kit.app.get_app().next_update_async()
            self.assertEqual(window.window.title, "Command Routine Planner")
            texts = _label_texts(window.window.frame)
            self.assertIn("Command Routine Planner", texts)
            self.assertNotIn("Trajectory Planner", texts)
        finally:
            window.destroy()


class TestCreateRoutineButton(omni.kit.test.AsyncTestCase):
    async def test_create_waits_for_a_name(self):
        window = CommandRoutinePlannerWindow()
        try:
            await omni.kit.app.get_app().next_update_async()
            self.assertFalse(window.create_enabled)

            window.name_model.set_value("   ")
            self.assertFalse(window.create_enabled)

            window.name_model.set_value("Weld seam")
            self.assertTrue(window.create_enabled)
        finally:
            window.destroy()


class TestRoutineNameFieldKeys(omni.kit.test.AsyncTestCase):
    """Enter in the name field creates the routine; leaving the field does not.

    omni.ui ends the edit the same way for both, so the keys are pressed for real.
    """

    async def setUp(self):
        # Enabled and imported here, not declared under [[test]]: Kit 107.3 already
        # depends on it and rejects the declaration, the others do not load it, and
        # OmniGraph imports this package at extension startup.
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
            "omni.kit.ui_test", True
        )
        self._ui_test = importlib.import_module("omni.kit.ui_test")

        # A routine is stored in the stage, so there has to be one.
        await omni.usd.get_context().new_stage_async()
        self._window = CommandRoutinePlannerWindow()
        self._window.window.visible = True
        await self._ui_test.wait_n_updates(5)
        self._field = self._ui_test.find_all(
            "Command Routine Planner//Frame/**/StringField[*]"
        )[0]

    async def tearDown(self):
        self._window.destroy()

    async def test_enter_creates_the_routine(self):
        await self._field.input("Weld seam")
        await self._ui_test.wait_n_updates(3)

        self.assertEqual(
            [widget.name for widget in self._window.routine_widgets], ["Weld seam"]
        )

    async def test_clicking_elsewhere_creates_no_routine(self):
        await self._field.double_click()
        await self._ui_test.emulate_char_press("Weld seam")
        window = self._ui_test.find("Command Routine Planner")
        empty_spot = window.position + self._ui_test.Vec2(20, window.size.y - 20)
        await self._ui_test.emulate_mouse_move_and_click(empty_spot)
        await self._ui_test.wait_n_updates(3)

        self.assertEqual(self._window.routine_widgets, [])
        self.assertEqual(self._window.name_model.get_value_as_string(), "Weld seam")


class TestStageRoutines(omni.kit.test.AsyncTestCase):
    """The window shows the routines stored in the stage and keeps them in line."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self._stage = omni.usd.get_context().get_stage()
        self._stage.SetDefaultPrim(self._stage.DefinePrim("/World", "Xform"))
        self._window: CommandRoutinePlannerWindow | None = None

    async def tearDown(self):
        if self._window is not None:
            self._window.destroy()
        await omni.usd.get_context().new_stage_async()

    async def _open_window(self):
        self._window = CommandRoutinePlannerWindow()
        await self._settle()

    async def _settle(self):
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()

    async def _sync(self):
        self._window.sync_with_stage()
        await self._settle()

    def _names(self) -> list[str]:
        return [widget.name for widget in self._window.routine_widgets]

    def _stored_names(self) -> list[str]:
        return [read_routine(prim).name for prim in routine_prims(self._stage)]

    async def test_a_routine_of_version_290_opens_from_the_nova_scope(self):
        old = "/WandelbotsNova/CommandRoutines/Weld_seam"
        write_routine(None, old, CommandRoutinePlannerConfig(name="Weld seam"))

        await self._open_window()
        await self._sync()

        self.assertEqual(["Weld seam"], self._names())
        self.assertFalse(self._stage.GetPrimAtPath(old))
        self.assertTrue(
            self._stage.GetPrimAtPath("/WandelbotsNOVA/CommandRoutines/Weld_seam")
        )

    async def test_an_undone_move_out_of_the_old_scope_stays_undone(self):
        old = "/WandelbotsNova/CommandRoutines/Weld_seam"
        write_routine(None, old, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()

        omni.kit.undo.undo()
        await self._sync()
        await self._sync()

        self.assertTrue(self._stage.GetPrimAtPath(old))
        (widget,) = self._window.routine_widgets
        self.assertEqual(old, self._window.routine_path(widget))

    async def test_a_new_routine_the_stage_refused_is_stored_once_it_can_be(self):
        await self._open_window()
        self._window.name_model.set_value("Weld seam")
        self._window.create_routine()
        (widget,) = self._window.routine_widgets
        refused = CommandRoutinePlannerConfig(name="Weld seam", tcp_name="tcp_grip")
        warnings: list[str] = []
        with (
            patch.object(widget, "to_config", return_value=refused),
            patch.object(
                window_module.nm,
                "post_notification",
                lambda text, **_kwargs: warnings.append(text),
            ),
        ):
            await self._settle()
            await self._sync()
        self.assertEqual(1, len(warnings))
        self.assertEqual([], self._stored_names())

        await self._sync()

        self.assertEqual(["Weld seam"], self._stored_names())
        self.assertEqual(["Weld seam"], self._names())

    async def _create_a_routine_the_stage_refuses(self, warnings: list[str]):
        """A new card whose TCP the stage has no prim for; returns the patches that
        keep it refused, for the test to end."""
        await self._open_window()
        self._window.name_model.set_value("Weld seam")
        self._window.create_routine()
        (widget,) = self._window.routine_widgets
        refused = CommandRoutinePlannerConfig(name="Weld seam", tcp_name="tcp_grip")
        patches = (
            patch.object(widget, "to_config", return_value=refused),
            patch.object(
                window_module.nm,
                "post_notification",
                lambda text, **_kwargs: warnings.append(text),
            ),
        )
        for patcher in patches:
            patcher.start()
            self.addCleanup(patcher.stop)
        await self._settle()
        return widget

    async def test_renaming_a_refused_new_routine_writes_and_warns_nothing(self):
        warnings: list[str] = []
        widget = await self._create_a_routine_the_stage_refuses(warnings)

        widget.rename("Seam left")
        await self._settle()

        self.assertEqual(1, len(warnings))
        self.assertEqual([], self._stored_names())

    async def test_a_closed_refused_new_routine_is_not_tried_again(self):
        warnings: list[str] = []
        widget = await self._create_a_routine_the_stage_refuses(warnings)

        self._window.delete_routine(widget)
        await self._sync()
        await self._sync()

        self.assertEqual(1, len(warnings))
        self.assertEqual([], self._stored_names())
        self.assertEqual([], self._names())

    async def test_a_routine_stored_in_the_stage_opens(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))

        await self._open_window()

        self.assertEqual(["Weld seam"], self._names())
        (widget,) = self._window.routine_widgets
        self.assertEqual(_WELD, self._window.routine_path(widget))
        # Stored, but not planned without a robot: Export stays off.
        self.assertFalse(self._window.is_exportable(widget))

    async def test_opening_the_window_plans_no_routine(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        planned: list[str] = []
        with patch.object(
            CommandRoutinePlannerWidget,
            "plan",
            lambda widget: planned.append(widget.name),
        ):
            await self._open_window()
            self._window.window.visible = True
            await self._settle()
            await self._sync()

        self.assertEqual([], planned)

    async def test_a_created_routine_is_stored_in_the_stage(self):
        await self._open_window()

        self._window.name_model.set_value("Weld seam")
        self._window.create_routine()
        await self._settle()

        self.assertEqual(["Weld seam"], self._stored_names())

    async def test_a_rename_moves_the_routine_s_prim(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        (widget,) = self._window.routine_widgets

        widget.rename("Seam left")

        renamed = "/World/CommandRoutines/Seam_left"
        self.assertEqual(renamed, self._window.routine_path(widget))
        self.assertFalse(self._stage.GetPrimAtPath(_WELD))
        config = read_routine(self._stage.GetPrimAtPath(renamed))
        self.assertEqual("Seam left", config.name)
        self.assertEqual(["Weld seam"], config.former_names)

    async def test_a_deleted_routine_comes_back_with_undo(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        (widget,) = self._window.routine_widgets

        self._window.delete_routine(widget)
        await self._settle()
        self.assertEqual([], self._stored_names())
        self.assertEqual([], self._names())

        omni.kit.undo.undo()
        await self._sync()

        self.assertEqual(["Weld seam"], self._names())

    async def test_a_change_on_the_stage_shows_in_the_card(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()

        write_routine(_WELD, _WELD, CommandRoutinePlannerConfig(name="Seam left"))
        await self._sync()

        self.assertEqual(["Seam left"], self._names())

    async def test_a_card_whose_routine_runs_is_rebuilt_only_after_the_run(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        (running_card,) = self._window.routine_widgets

        with patch.object(
            CommandRoutinePlannerWidget, "routine_active", return_value=True
        ):
            write_routine(_WELD, _WELD, CommandRoutinePlannerConfig(name="Seam left"))
            await self._sync()
            # Rebuilding would end the run: the card stays as it is.
            self.assertEqual([running_card], self._window.routine_widgets)

        await self._sync()

        self.assertEqual(["Seam left"], self._names())

    async def test_a_collapsed_card_is_not_stored(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        (widget,) = self._window.routine_widgets
        steps = count_undo_steps()
        collapsed = widget.to_config().model_copy(update={"collapsed": True})

        with patch.object(widget, "to_config", return_value=collapsed):
            await self._sync()

        self.assertFalse(read_routine(self._stage.GetPrimAtPath(_WELD)).collapsed)
        self.assertEqual(steps, count_undo_steps())

    async def test_a_posture_picked_by_hand_is_an_undo_step(self):
        widget, steps = await self._open_routine_with_one_pose()
        picked = self._with_posture(widget, [0.1] * 6)

        with (
            patch.object(widget, "to_config", return_value=picked),
            patch.object(widget, "take_user_edit", return_value=True),
        ):
            await self._sync()

        self.assertEqual(steps + 1, count_undo_steps())

    async def test_a_posture_the_planner_works_out_is_no_undo_step(self):
        widget, steps = await self._open_routine_with_one_pose()
        derived = self._with_posture(widget, [0.1] * 6)

        with (
            patch.object(widget, "to_config", return_value=derived),
            patch.object(widget, "take_user_edit", return_value=False),
        ):
            await self._sync()

        self.assertEqual(steps, count_undo_steps())

    async def _open_routine_with_one_pose(self):
        for path in ("/World/poses", "/World/poses/home"):
            UsdGeom.Xform.Define(self._stage, path)
        write_routine(
            None,
            _WELD,
            CommandRoutinePlannerConfig(
                name="Weld seam",
                commands=[PoseConfig(prim_path="/World/poses/home")],
            ),
        )
        await self._open_window()
        (widget,) = self._window.routine_widgets
        return widget, count_undo_steps()

    @staticmethod
    def _with_posture(widget, posture: list[float]) -> CommandRoutinePlannerConfig:
        config = widget.to_config()
        pose = config.commands[0].model_copy(
            update={"selected_joint_config": posture, "joint_configs": [posture]}
        )
        return config.model_copy(update={"commands": [pose]})

    async def test_an_edit_in_the_card_is_an_undo_step(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        (widget,) = self._window.routine_widgets
        steps = count_undo_steps()
        edited = widget.to_config().model_copy(update={"cycle_time": 12})

        with patch.object(widget, "to_config", return_value=edited):
            await self._sync()

        self.assertEqual(12, read_routine(self._stage.GetPrimAtPath(_WELD)).cycle_time)
        self.assertEqual(steps + 1, count_undo_steps())

    async def _sync_an_edit_the_stage_cannot_hold(self, tcp_name: str, sweeps: int):
        """Sync a card whose TCP the stage has no prim for; returns the warnings."""
        (widget,) = self._window.routine_widgets
        edited = widget.to_config().model_copy(update={"tcp_name": tcp_name})
        warnings: list[str] = []
        with (
            patch.object(widget, "to_config", return_value=edited),
            patch.object(
                window_module.nm,
                "post_notification",
                lambda text, **_kwargs: warnings.append(text),
            ),
        ):
            for _ in range(sweeps):
                await self._sync()
        return warnings

    async def test_an_edit_the_stage_cannot_hold_is_reported_once(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()

        warnings = await self._sync_an_edit_the_stage_cannot_hold("tcp_grip", 3)

        self.assertEqual(1, len(warnings))
        self.assertIn("is not saved in the stage", warnings[0])
        self.assertIsNone(read_routine(self._stage.GetPrimAtPath(_WELD)).tcp_name)

    async def test_the_next_edit_is_written_again(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        await self._sync_an_edit_the_stage_cannot_hold("tcp_grip", 2)

        warnings = await self._sync_an_edit_the_stage_cannot_hold("tcp_other", 2)

        self.assertEqual(1, len(warnings))
        self.assertIn("tcp_other", warnings[0])

    async def test_a_hidden_window_syncs_once_it_is_shown(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        self.assertFalse(self._window.window.visible)
        (widget,) = self._window.routine_widgets
        edited = widget.to_config().model_copy(update={"cycle_time": 12})

        with patch.object(widget, "to_config", return_value=edited):
            # Every frame would sweep a shown window now.
            with patch.object(window_module, "SYNC_INTERVAL_S", 0.0):
                await self._settle()
            self.assertNotEqual(
                12, read_routine(self._stage.GetPrimAtPath(_WELD)).cycle_time
            )

            self._window.window.visible = True
            await self._settle()

        self.assertEqual(12, read_routine(self._stage.GetPrimAtPath(_WELD)).cycle_time)

    def _store_routine_without_its_robot(self) -> None:
        for path in ("/World/poses", "/World/poses/home", "/World/poses/weld"):
            UsdGeom.Xform.Define(self._stage, path)
        config = CommandRoutinePlannerConfig(
            name="Weld seam",
            commands=[
                PoseConfig(prim_path="/World/poses/home"),
                MarkerCommandConfig(name="arrived"),
                PoseConfig(prim_path="/World/poses/weld"),
            ],
        )
        write_routine(None, _WELD, config)

    async def test_a_routine_without_its_motion_group_keeps_its_commands(self):
        self._store_routine_without_its_robot()
        await self._open_window()
        (widget,) = self._window.routine_widgets
        shown = widget.to_config()
        self.assertEqual(
            ["motion_command", "marker", "motion_command"],
            [command.type for command in shown.commands],
        )

        # An edit, such as picking the motion group, writes the card to the prim.
        edited = shown.model_copy(update={"cycle_time": 12})
        with patch.object(widget, "to_config", return_value=edited):
            await self._sync()

        stored = read_routine(self._stage.GetPrimAtPath(_WELD))
        self.assertEqual(12, stored.cycle_time)
        self.assertEqual(3, len(stored.commands))

    async def test_a_command_whose_pose_is_missing_stays_and_comes_back(self):
        self._store_routine_without_its_robot()
        self._stage.RemovePrim("/World/poses/weld")
        await self._open_window()
        (widget,) = self._window.routine_widgets
        self.assertEqual(2, len(widget.pose_model.items))
        # No row, but still part of the routine the card writes.
        self.assertEqual(
            ["/World/poses/home", "/World/poses/weld"],
            [pose.prim_path for pose in widget.to_config().poses],
        )

        UsdGeom.Xform.Define(self._stage, "/World/poses/weld")
        await self._sync()
        await self._settle()

        (widget,) = self._window.routine_widgets
        self.assertEqual(3, len(widget.pose_model.items))
        stored = read_routine(self._stage.GetPrimAtPath(_WELD))
        self.assertEqual(3, len(stored.commands))

    async def test_a_sweep_builds_the_config_of_a_card_once(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        await self._open_window()
        (widget,) = self._window.routine_widgets

        with widget.one_config_per_sweep():
            in_sweep = widget.to_config()
            self.assertIs(in_sweep, widget.to_config())

        self.assertIsNot(in_sweep, widget.to_config())

    async def test_opening_a_routine_writes_nothing(self):
        write_routine(None, _WELD, CommandRoutinePlannerConfig(name="Weld seam"))
        stored = self._routine_attributes()
        await self._open_window()

        for _ in range(3):
            await self._sync()

        self.assertEqual(stored, self._routine_attributes())

    def _routine_attributes(self) -> dict[tuple[str, str], object]:
        prim = self._stage.GetPrimAtPath(_WELD)
        return {
            (str(child.GetPath()), attribute.GetName()): attribute.Get()
            for child in Usd.PrimRange(prim)
            for attribute in child.GetAttributes()
        }


class TestRoutineNameEditor(omni.kit.test.AsyncTestCase):
    """The routine's name in its card header turns into a field to rename it."""

    async def setUp(self):
        self._renamed: list[str] = []
        self._window = ui.Window("TestRoutineNameEditor", width=300, height=100)
        self._editor = RoutineNameEditor("Weld seam", self._renamed.append)
        with self._window.frame:
            with ui.HStack():
                self._editor.build()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self._window.destroy()

    async def test_a_click_opens_the_field_and_leaving_it_renames(self):
        self._editor.start_editing()
        self.assertTrue(self._editor.is_editing)

        self._editor.finish_editing("Seam left")

        self.assertFalse(self._editor.is_editing)
        self.assertEqual(["Seam left"], self._renamed)

    async def test_leaving_a_field_that_is_not_open_renames_nothing(self):
        self._editor.finish_editing("Seam left")

        self.assertEqual([], self._renamed)


def _widgets_of(widget: ui.Widget, kind: type) -> list:
    found = [widget] if isinstance(widget, kind) else []
    for child in ui.Inspector.get_children(widget):
        found.extend(_widgets_of(child, kind))
    return found


def _right_edge(widget: ui.Widget) -> float:
    return widget.screen_position_x + widget.computed_width


class TestWindowAlignment(omni.kit.test.AsyncTestCase):
    """The refresh button, Create Routine and the routine cards end at one line."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self._window = CommandRoutinePlannerWindow()
        self._window.window.visible = True
        # Docked, the test app squeezes the window below a card's own width.
        self._window.window.undock()
        await omni.kit.app.get_app().next_update_async()
        self._window.window.width = 860
        self._window.name_model.set_value("Weld seam")
        self._window.create_routine()
        for _ in range(6):
            await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self._window.destroy()
        await omni.usd.get_context().new_stage_async()

    def _edges(self) -> dict[str, float]:
        frame = self._window.window.frame
        buttons = _widgets_of(frame, ui.Button)
        refresh = next(b for b in buttons if "refresh" in (b.image_url or ""))
        create = next(b for b in buttons if b.text == "Create Routine")
        routine_list = next(
            f for f in _widgets_of(frame, ui.ScrollingFrame) if f.name == "routine_list"
        )
        card = _widgets_of(routine_list, ui.Rectangle)[0]
        return {
            "refresh": _right_edge(refresh),
            "create": _right_edge(create),
            "card": _right_edge(card),
        }

    async def test_the_header_the_create_row_and_the_cards_end_at_one_line(self):
        edges = self._edges()

        self.assertAlmostEqual(edges["card"], edges["create"], delta=0.5)
        self.assertAlmostEqual(edges["card"], edges["refresh"], delta=0.5)

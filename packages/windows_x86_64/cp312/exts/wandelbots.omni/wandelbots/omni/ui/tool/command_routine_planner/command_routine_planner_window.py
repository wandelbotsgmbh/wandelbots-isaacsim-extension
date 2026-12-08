"""Command Routine Planner window - container for independent routine widgets."""

from __future__ import annotations

import weakref
from contextlib import ExitStack
from dataclasses import dataclass, field
from typing import Callable

import carb
import carb.events
import omni.kit.app
import omni.kit.menu.utils
import omni.kit.notification_manager as nm
import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
import omni.usd
from pxr import Usd

from wandelbots.omni.ui.menu_layout import MENU_ROOT
from wandelbots.omni.ui.tool.tabbed_tool_window import add_toggle_menu_item
from wandelbots.omni.ui.wb_theme import (
    HEADER_LABEL_STYLE,
    SPACING_MD,
    SPACING_SM,
    TOOLTIP_STYLE,
    build_tooltip,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CARD_GAP,
    CONTROL_HEIGHT,
    LARGE_BUTTON_HEIGHT,
    LARGE_PRIMARY_BUTTON_STYLE,
    SCROLLING_FRAME_RIGHT_INSET,
    WINDOW_SIDE_PADDING,
)
from wandelbots.omni.ui.utils import defer_call, enter_is_down, weak_cb
from wandelbots.omni.ui.widgets.icon_button import IconButton
from wandelbots.omni.ui.widgets.placeholder_field import placeholder_field
from wandelbots.omni.ui.tool.command_routine_planner.pose_context_menu import (
    register_trajectory_pose_context_menu,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import PoseItem
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_widget import (
    CommandRoutinePlannerWidget,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    config_fingerprint,
    edit_fingerprint,
    move_routines_into_nova_scope,
    new_routine_path,
    read_routine,
    renamed_routine_path,
    routine_prims,
    stored_fingerprint,
    write_derived,
    write_routine,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_values import (
    RoutineWriteError,
)

#: The window title's row, as tall as the title's text.
_TITLE_ROW_HEIGHT = 20

#: How often the routines and their prims are brought in line. Edits in the cards and
#: dialogs raise no event of their own, so a sweep is what notices them.
SYNC_INTERVAL_S = 0.5


def report_not_saved(routine_name: str, error: RoutineWriteError) -> None:
    """Say that the stage does not hold the card's state: the Dataset Exchange and
    a saved stage would miss the change."""
    message = (
        f"Routine '{routine_name}' is not saved in the stage: {error} The card "
        "keeps the change, but the Dataset Exchange and the saved stage do not."
    )
    carb.log_warn(message)
    nm.post_notification(message, duration=8.0, status=nm.NotificationStatus.WARNING)


@dataclass
class _Synced:
    """What a routine's prim and its card held when they last agreed."""

    prim: str
    card: str
    #: The card as the user last edited it, without what the planner works out.
    card_edit: str


class CommandRoutinePlannerWindow:
    """Main window hosting multiple independent routine widgets."""

    _singleton: "CommandRoutinePlannerWindow | None" = None

    def __init__(self) -> None:
        if CommandRoutinePlannerWindow._singleton is not None:
            CommandRoutinePlannerWindow._singleton.destroy()
        CommandRoutinePlannerWindow._singleton = self

        self._widgets: list[CommandRoutinePlannerWidget] = []
        # A second click on Create Routine before the deferred rebuild has run must
        # not create a second routine.
        self._adding_widget = False
        self._widgets_frame: ui.Frame | None = None
        self._name_field_model: ui.SimpleStringModel | None = None
        self._create_button: ui.Button | None = None
        self._pending_ignore_prim_path: str | None = None
        #: The routine prim each card stands for.
        self._routine_paths: dict[CommandRoutinePlannerWidget, str] = {}
        self._synced: dict[CommandRoutinePlannerWidget, _Synced] = {}
        # A card takes part in the sync only once it has built: before that
        # to_config() returns a half-restored routine that matches nothing.
        self._unsettled: set[CommandRoutinePlannerWidget] = set()
        #: The card of each new routine the stage refused, as it was refused.
        self._refused_creates: dict[CommandRoutinePlannerWidget, str] = {}
        self._since_sync_s = 0.0

        self._window = ui.Window(
            "Command Routine Planner",
            width=720,
            height=600,
            flags=ui.WINDOW_FLAGS_NO_SCROLLBAR,
        )
        self._window.visible = False
        self._window.deferred_dock_in(
            "Property", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE
        )
        self._window.set_visibility_changed_fn(self._on_visibility_changed)
        self._build_ui()

        self._stage_event_sub = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(weak_cb(self, "_on_stage_event"))
        )

        self._update_sub = (
            omni.kit.app.get_app()
            .get_update_event_stream()
            .create_subscription_to_pop(weak_cb(self, "_on_update"))
        )
        # The stage may already be open, after an extension reload for example.
        defer_call(weak_cb(self, "_open_stage_routines"))

    def destroy(self) -> None:
        self._stage_event_sub = None
        self._update_sub = None
        # The visibility callback is unset below, so it would never lift this.
        self._set_ghost_overlay_suppressed(False)
        for w in self._widgets:
            w.hide_preview()
            w.destroy()
        self._widgets.clear()
        if self._window:
            self._window.set_visibility_changed_fn(None)
            self._window.visible = False
        self._window = None
        if CommandRoutinePlannerWindow._singleton is self:
            CommandRoutinePlannerWindow._singleton = None

    def __del__(self) -> None:
        self.destroy()

    @property
    def window(self) -> ui.Window:
        return self._window

    def _on_visibility_changed(self, visible: bool) -> None:
        if not visible:
            # The last edit before closing would wait for the window to open again.
            self.sync_with_stage()
            for w in self._widgets:
                w.hide_preview()
        for w in self._widgets:
            w.set_visible(visible)
        if visible:
            self.sync_with_stage()
        # The menu tick (ticked_fn) is only re-evaluated on a menu refresh, so
        # closing the window via its title-bar X would leave the tick stale.
        omni.kit.menu.utils.refresh_menu_items(MENU_ROOT)
        # While the planner is open it shows its own preview overlay; suppress the
        # ghost-teaching overlay so the two don't render simultaneously.
        self._set_ghost_overlay_suppressed(visible)

    @staticmethod
    def _set_ghost_overlay_suppressed(suppressed: bool) -> None:
        from wandelbots.omni.ui.overlay import (
            GHOST_TEACHING_OVERLAY_NAME,
            GhostTeachingOverlay,
            get_overlay_registry,
        )

        overlay = get_overlay_registry().get_overlay(GHOST_TEACHING_OVERLAY_NAME)
        if isinstance(overlay, GhostTeachingOverlay):
            overlay.set_suppressed(suppressed)

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type == int(omni.usd.StageEventType.OPENED):
            self._reset()
            self._open_stage_routines()
        elif event.type == int(omni.usd.StageEventType.CLOSED):
            self._reset()
        elif event.type == int(omni.usd.StageEventType.SELECTION_CHANGED):
            self._on_stage_selection_changed()

    def _on_update(self, event: carb.events.IEvent) -> None:
        # Nothing can be edited in a hidden window; showing it syncs once.
        if not self._window.visible:
            return
        self._since_sync_s += float(event.payload.get("dt", 0.0))
        if self._since_sync_s < SYNC_INTERVAL_S:
            return
        self._since_sync_s = 0.0
        with ExitStack() as sweep:
            for widget in self._widgets:
                sweep.enter_context(widget.one_config_per_sweep())
            self.sync_with_stage()
            self.refresh_export_buttons()

    def _reset(self) -> None:
        for w in self._widgets:
            w.destroy()
        self._widgets.clear()
        self._unsettled.clear()
        self._refused_creates.clear()
        self._routine_paths.clear()
        self._synced.clear()
        self._rebuild_widgets()

    # -- UI ----------------------------------------------------------------

    def _build_ui(self) -> None:
        with self._window.frame:
            with ui.ZStack(style=TOOLTIP_STYLE):
                ui.Rectangle(
                    style={"background_color": NOVAColor.BACKGROUND_ELEVATION_1.color}
                )
                with ui.VStack(spacing=0):
                    self._build_header()
                    self._content_frame = ui.Frame()
        self._rebuild_content()

    def _build_header(self) -> None:
        with ui.VStack(height=0, spacing=0):
            ui.Spacer(height=SPACING_MD)
            with ui.HStack(height=_TITLE_ROW_HEIGHT, spacing=0):
                ui.Spacer(width=WINDOW_SIDE_PADDING + SPACING_SM)
                ui.Label(
                    "Command Routine Planner",
                    style=HEADER_LABEL_STYLE,
                    alignment=ui.Alignment.LEFT_CENTER,
                )
                ui.Spacer()
                with ui.VStack(width=0):
                    ui.Spacer()
                    IconButton(
                        icon="refresh.svg",
                        tooltip=(
                            "Refetch the robots, TCPs, collision setups and limits of "
                            "every routine and redraw the trajectories."
                        ),
                        clicked_fn=weak_cb(self, "_on_refresh_all"),
                    )
                    ui.Spacer()
                ui.Spacer(width=WINDOW_SIDE_PADDING)

    def _rebuild_content(self) -> None:
        if self._content_frame is None:
            return
        self._content_frame.clear()
        self._name_field_model = ui.SimpleStringModel()
        self._name_field_model.add_value_changed_fn(
            lambda _model, ws=weakref.ref(self): (
                ws()._update_create_button() if ws() else None
            )
        )
        self._name_field_model.add_end_edit_fn(
            lambda _model, ws=weakref.ref(self): (
                ws()._on_name_field_left() if ws() else None
            )
        )
        with self._content_frame:
            with ui.VStack(spacing=0):
                # The name row keeps a padding of its own above and below, then
                # the window's gap to the routines follows.
                ui.Spacer(height=CARD_GAP + SPACING_MD)
                self._build_create_row()
                ui.Spacer(height=SPACING_MD + CARD_GAP)
                with ui.ScrollingFrame(
                    height=ui.Fraction(1),
                    # Kit paints its own grey here, which hides the window
                    # stripe beside the routine cards.
                    name="routine_list",
                    style={
                        "ScrollingFrame::routine_list": {
                            "background_color": NOVAColor.BACKGROUND_ELEVATION_1.color
                        }
                    },
                    vertical_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                    horizontal_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                ):
                    # The window background stays visible beside the cards, and
                    # the cards end where the name row and the header end.
                    with ui.HStack(height=0):
                        ui.Spacer(width=WINDOW_SIDE_PADDING)
                        self._widgets_frame = ui.Frame(height=0)
                        ui.Spacer(
                            width=WINDOW_SIDE_PADDING - SCROLLING_FRAME_RIGHT_INSET
                        )
                    self._rebuild_widgets_only()
                ui.Spacer(height=SPACING_MD)

    def _build_name_field(self) -> None:
        if self._name_field_model is None:
            return
        with ui.VStack():
            ui.Spacer()
            placeholder_field(
                self._name_field_model,
                "Name the Routine...",
                height=CONTROL_HEIGHT,
            )
            ui.Spacer()

    def _on_name_field_left(self) -> None:
        # Only Enter creates: clicking elsewhere also ends the edit.
        if enter_is_down():
            self.create_routine()

    def _build_create_row(self) -> None:
        with ui.HStack(height=LARGE_BUTTON_HEIGHT, spacing=0):
            ui.Spacer(width=WINDOW_SIDE_PADDING)
            with ui.HStack(spacing=SPACING_MD):
                self._build_name_field()
                self._create_button = ui.Button(
                    "Create Routine",
                    width=0,
                    height=LARGE_BUTTON_HEIGHT,
                    enabled=self.create_enabled,
                    tooltip_fn=lambda: build_tooltip(
                        "Add a new routine with the name in the field."
                    ),
                    clicked_fn=lambda ws=weakref.ref(self): (
                        ws().create_routine() if ws() else None
                    ),
                    style=LARGE_PRIMARY_BUTTON_STYLE,
                )
            ui.Spacer(width=WINDOW_SIDE_PADDING)

    @property
    def name_model(self) -> ui.SimpleStringModel | None:
        return self._name_field_model

    @property
    def create_enabled(self) -> bool:
        return self._typed_name() != ""

    def _typed_name(self) -> str:
        if self._name_field_model is None:
            return ""
        name: str = self._name_field_model.get_value_as_string()
        return name.strip()

    def _update_create_button(self) -> None:
        if self._create_button is not None:
            self._create_button.enabled = self.create_enabled

    # -- Widget management -------------------------------------------------

    def create_routine(self) -> None:
        # Cleared in _rebuild_widgets once the deferred rebuild runs.
        name = self._typed_name()
        stage = omni.usd.get_context().get_stage()
        if self._adding_widget or not name or stage is None:
            return
        self._adding_widget = True
        if self._name_field_model is not None:
            self._name_field_model.set_value("")
        prim_path = new_routine_path(stage, name, set(self._routine_paths.values()))
        widget = self._new_widget(name)
        widget.set_visible(self._window.visible)
        self._widgets.append(widget)
        self._place_routine(widget, prim_path)
        self._unsettled.add(widget)
        defer_call(self._rebuild_widgets)
        defer_call(weak_cb(self, "_settle", widget, True))

    def delete_routine(self, widget: CommandRoutinePlannerWidget) -> None:
        """Delete the routine from the stage; undo brings it back."""
        prim_path = self._routine_paths.get(widget)
        self._close_widget(widget)
        if prim_path is None:
            return
        stage = omni.usd.get_context().get_stage()
        if stage is not None and stage.GetPrimAtPath(prim_path):
            write_routine(prim_path, None, None)
            nm.post_notification(
                f"Deleted routine '{widget.name}'. Undo restores it.",
                duration=4.0,
                status=nm.NotificationStatus.INFO,
            )

    def _close_widget(self, widget: CommandRoutinePlannerWidget) -> None:
        self._routine_paths.pop(widget, None)
        self._synced.pop(widget, None)
        self._unsettled.discard(widget)
        self._refused_creates.pop(widget, None)
        widget.destroy()
        self._widgets = [w for w in self._widgets if w is not widget]
        defer_call(self._rebuild_widgets)

    def _rebuild_widgets(self) -> None:
        # Release the create guard now that the (deferred) rebuild has run, so the
        # next genuine "Create Routine" works.
        self._adding_widget = False
        self._rebuild_widgets_only()

    def _rebuild_widgets_only(self) -> None:
        if self._widgets_frame is None:
            return
        self._widgets_frame.clear()
        with self._widgets_frame:
            with ui.VStack(spacing=0, height=0):
                for index, widget in enumerate(self._widgets):
                    if index > 0:
                        ui.Spacer(height=CARD_GAP)
                    frame = ui.Frame(height=0)
                    widget.build(frame)

    # -- Routines on the stage -------------------------------------------------

    @classmethod
    def current(cls) -> "CommandRoutinePlannerWindow | None":
        """The window, once the extension has created it."""
        return cls._singleton

    @classmethod
    def get_live_configs(cls) -> list[CommandRoutinePlannerConfig] | None:
        """Return current widget configs if the window is alive, else None."""
        instance = cls._singleton
        if instance and instance._widgets:
            try:
                return [w.to_config() for w in instance._widgets]
            except ValueError:
                # A card that is half rebuilt fails the config's validation.
                return None
        return None

    @property
    def routine_widgets(self) -> list[CommandRoutinePlannerWidget]:
        return list(self._widgets)

    def routine_path(self, widget: CommandRoutinePlannerWidget) -> str | None:
        """The prim *widget*'s routine is stored at."""
        return self._routine_paths.get(widget)

    def is_exportable(self, widget: CommandRoutinePlannerWidget) -> bool:
        """Planned, and stored as shown: what the export reads is the prim."""
        synced = self._synced.get(widget)
        return (
            widget not in self._unsettled
            and synced is not None
            and widget.is_planned
            and synced.card == config_fingerprint(widget.to_config())
        )

    def refresh_export_buttons(self) -> None:
        for widget in self._widgets:
            widget.set_export_enabled(self.is_exportable(widget))
            widget.refresh_run_controls()

    def _open_stage_routines(self) -> None:
        stage = omni.usd.get_context().get_stage()
        # Once per opened stage, not on every sync: a sync would move the routines
        # again right after the user has undone the move.
        move_routines_into_nova_scope(stage)
        open_paths = set(self._routine_paths.values())
        for prim in routine_prims(stage):
            prim_path = prim.GetPath().pathString
            if prim_path not in open_paths:
                self._open_routine(prim_path)

    def _open_routine(
        self, prim_path: str, *, index: int | None = None
    ) -> CommandRoutinePlannerWidget | None:
        """A card for the routine at *prim_path*, at *index* among the cards. It is
        not planned: the curve shows once the user plans it."""
        stage = omni.usd.get_context().get_stage()
        config = read_routine(stage.GetPrimAtPath(prim_path)) if stage else None
        if config is None:
            return None
        widget = self._new_widget(config.name)
        widget.apply_config(config)
        widget.set_visible(self._window.visible)
        position = len(self._widgets) if index is None else index
        self._widgets.insert(position, widget)
        self._place_routine(widget, prim_path)
        self._unsettled.add(widget)
        defer_call(self._rebuild_widgets)
        defer_call(weak_cb(self, "_settle", widget, False))
        return widget

    def _settle(self, widget: CommandRoutinePlannerWidget, create: bool) -> None:
        """The card has built: from now on it and its prim are kept in line."""
        self._unsettled.discard(widget)
        prim_path = self._routine_paths.get(widget)
        if widget not in self._widgets or prim_path is None:
            return
        if create and not self._create_prim(widget, prim_path):
            return
        self._mark_synced(widget, prim_path)

    def _create_prim(self, widget: CommandRoutinePlannerWidget, prim_path: str) -> bool:
        """Write the new routine's prim. A card the stage refuses is reported once
        and tried again when it has changed."""
        config = widget.to_config()
        card = config_fingerprint(config)
        if self._refused_creates.get(widget) == card:
            return False
        try:
            write_routine(None, prim_path, config)
        except RoutineWriteError as exc:
            self._refused_creates[widget] = card
            report_not_saved(widget.name, exc)
            return False
        self._refused_creates.pop(widget, None)
        return True

    def _place_routine(
        self, widget: CommandRoutinePlannerWidget, prim_path: str
    ) -> None:
        self._routine_paths[widget] = prim_path
        widget.set_routine_path(prim_path)

    def _mark_synced(
        self,
        widget: CommandRoutinePlannerWidget,
        prim_path: str,
        config: CommandRoutinePlannerConfig | None = None,
    ) -> None:
        """Remember the prim and the card as agreeing; *config* is the card's, when
        the caller has it already."""
        stage = omni.usd.get_context().get_stage()
        config = config or widget.to_config()
        self._synced[widget] = _Synced(
            prim=stored_fingerprint(stage.GetPrimAtPath(prim_path)) if stage else "",
            card=config_fingerprint(config),
            card_edit=edit_fingerprint(config),
        )

    def sync_with_stage(self) -> None:
        """Write what changed in a card to its prim, and follow what changed on
        the stage: an undo, another user, a routine added or deleted elsewhere."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        on_stage = {prim.GetPath().pathString: prim for prim in routine_prims(stage)}
        for widget in list(self._widgets):
            if widget in self._unsettled:
                continue
            prim_path = self._routine_paths[widget]
            if widget in self._refused_creates:
                if self._create_prim(widget, prim_path):
                    self._mark_synced(widget, prim_path)
                continue
            if widget not in self._synced:
                continue
            prim = on_stage.get(prim_path)
            if prim is None:
                self._close_widget(widget)
                continue
            self._sync_widget(widget, prim_path, prim)
        open_paths = set(self._routine_paths.values())
        for prim_path in on_stage:
            if prim_path not in open_paths:
                self._open_routine(prim_path)

    def _sync_widget(
        self, widget: CommandRoutinePlannerWidget, prim_path: str, prim: Usd.Prim
    ) -> None:
        synced = self._synced[widget]
        if stored_fingerprint(prim) != synced.prim:
            if widget.routine_active():
                # Rebuilding the card would end its plan or run; it catches up on the
                # first sweep after.
                return
            # Changed on the stage: the card shows the prim again.
            index = self._widgets.index(widget)
            self._close_widget(widget)
            self._open_routine(prim_path, index=index)
            return
        config = widget.to_config()
        user_edit = widget.take_user_edit()
        if config_fingerprint(config) != synced.card:
            try:
                if user_edit or edit_fingerprint(config) != synced.card_edit:
                    write_routine(prim_path, prim_path, config)
                else:
                    write_derived(prim_path, config)
            except RoutineWriteError as exc:
                report_not_saved(widget.name, exc)
            # Also after a failed write: the card is written again once it changes,
            # not on every sweep.
            self._mark_synced(widget, prim_path, config)
        if widget.missing_poses_are_back() and not widget.routine_active():
            # The prim holds their commands; the card gets their rows from it.
            index = self._widgets.index(widget)
            self._close_widget(widget)
            self._open_routine(prim_path, index=index)

    def _new_widget(self, name: str) -> CommandRoutinePlannerWidget:
        """Create a widget wired with the standard window callbacks."""
        return CommandRoutinePlannerWidget(
            name=name,
            on_delete=weak_cb(self, "delete_routine"),
            on_selection_changed=weak_cb(self, "_on_widget_selection_changed"),
            on_export=weak_cb(self, "_on_export_clicked"),
            on_renamed=weak_cb(self, "_on_widget_renamed"),
        )

    def _on_widget_renamed(
        self, widget: CommandRoutinePlannerWidget, former_name: str
    ) -> None:
        """Rename the routine's prim with it; the edit is written with the name."""
        prim_path = self._routine_paths.get(widget)
        stage = omni.usd.get_context().get_stage()
        if prim_path is None or stage is None or widget in self._unsettled:
            return
        if widget in self._refused_creates:
            # There is no prim to rename yet; the next sync writes it with the name.
            return
        new_path = renamed_routine_path(stage, prim_path, widget.name)
        try:
            write_routine(prim_path, new_path, widget.to_config())
        except RoutineWriteError as exc:
            report_not_saved(widget.name, exc)
            return
        self._place_routine(widget, new_path)
        self._mark_synced(widget, new_path)

    # -- Export ------------------------------------------------------------------

    def _on_export_clicked(self, widget: CommandRoutinePlannerWidget) -> None:
        prim_path = self._routine_paths.get(widget)
        if prim_path is None or not self.is_exportable(widget):
            return
        # Imported here: the Dataset Exchange package imports planner
        # helpers, so a module-level import would form a cycle.
        from wandelbots.omni.ui.tool.dataset_manager.dataset_manager_window import (
            export_routine_with_dataset_exchange,
        )

        export_routine_with_dataset_exchange(prim_path)

    def _on_refresh_all(self) -> None:
        for widget in self._widgets:
            widget.refresh_all()

    # -- Selection sync ----------------------------------------------------

    def _on_stage_selection_changed(self) -> None:
        selected = omni.usd.get_context().get_selection().get_selected_prim_paths()
        if not selected:
            return
        prim_path = selected[0]
        if prim_path == self._pending_ignore_prim_path:
            self._pending_ignore_prim_path = None
            return
        for widget in self._widgets:
            if widget.select_by_prim_path(prim_path):
                return

    def _on_widget_selection_changed(
        self, widget: CommandRoutinePlannerWidget, item: PoseItem | None
    ) -> None:
        self._pending_ignore_prim_path = item.prim_path if item else None
        for w in self._widgets:
            if w is not widget:
                w.clear_selection()


# -- Registration ----------------------------------------------------------


@dataclass
class CommandRoutinePlannerSubscription:
    window: CommandRoutinePlannerWindow | None = None
    menu_subscriptions: list = field(default_factory=list)
    context_menu_sub: object = None

    def __del__(self):
        if self.window:
            self.window.destroy()
            self.window = None
        if self.menu_subscriptions:
            omni.kit.menu.utils.remove_menu_items(self.menu_subscriptions, MENU_ROOT)


def register_command_routine_planner_window():
    planner_window = CommandRoutinePlannerWindow()
    context_menu_sub = register_trajectory_pose_context_menu()

    def toggle_visibility():
        planner_window.window.visible = not planner_window.window.visible

    def _is_visible(
        window_ref: Callable[[], CommandRoutinePlannerWindow | None] = weakref.ref(
            planner_window
        ),
    ) -> bool:
        window_instance = window_ref()
        # The menu asks after the window was destroyed too, when it has no ui.Window.
        window = window_instance.window if window_instance else None
        return bool(window and window.visible)

    return CommandRoutinePlannerSubscription(
        window=planner_window,
        menu_subscriptions=add_toggle_menu_item(
            "Command Routine Planner",
            "toggle_command_routine_planner_window",
            toggle_visibility,
            _is_visible,
        ),
        context_menu_sub=context_menu_sub,
    )

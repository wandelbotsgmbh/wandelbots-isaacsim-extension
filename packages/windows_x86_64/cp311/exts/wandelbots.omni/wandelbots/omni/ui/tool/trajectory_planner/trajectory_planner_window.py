"""Trajectory Planner window - container for independent trajectory planner widgets."""

from __future__ import annotations

import weakref
from dataclasses import dataclass, field
from typing import Callable

import carb
import carb.events
import omni.kit.actions.core
import omni.kit.menu.utils
import omni.kit.notification_manager as nm
import omni.ui as ui
import omni.usd

from wandelbots.omni.constants import EXTENSION_ID, EXTENSION_WINDOW_MENU_ROOT
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import TOOLTIP_STYLE, TOOLTIP_RESET, build_tooltip
from wandelbots.omni.ui.utils import defer_call, get_icon, weak_cb
from wandelbots.omni.ui.tool.trajectory_planner.import_skill_dialog import (
    ImportSkillDialog,
)
from wandelbots.omni.ui.tool.trajectory_planner.pose_context_menu import (
    register_trajectory_pose_context_menu,
)
from wandelbots.omni.ui.tool.trajectory_planner.pose_tree_widget import PoseItem
from wandelbots.omni.ui.tool.trajectory_planner.trajectory_planner_widget import (
    TrajectoryPlannerWidget,
)
from wandelbots.omni.ui.tool.trajectory_planner.trajectory_planner_store import (
    TrajectoryPlannerConfig,
    get_trajectory_planner_store,
)

WINDOW_MENU_ROOT = "Tools"


class TrajectoryPlannerWindow:
    """Main window hosting multiple independent trajectory planner widgets."""

    _singleton: "TrajectoryPlannerWindow | None" = None

    def __init__(self) -> None:
        if TrajectoryPlannerWindow._singleton is not None:
            try:
                TrajectoryPlannerWindow._singleton.destroy()
            except Exception as exc:
                carb.log_warn(
                    f"Failed to destroy previous TrajectoryPlannerWindow: {exc}"
                )
        TrajectoryPlannerWindow._singleton = self

        self._widgets: list[TrajectoryPlannerWidget] = []
        # Guard against a double "Create Skill": clicking the button blurs the name
        # field, which fires the field's end-edit callback in addition to the
        # button's click — both call _add_widget(). With the sim running the faster
        # event loop lets both run before the deferred rebuild, creating two skills.
        self._adding_widget = False
        self._widgets_frame: ui.Frame | None = None
        self._name_field_model: ui.SimpleStringModel | None = None
        self._name_placeholder: ui.Label | None = None
        self._pending_ignore_prim_path: str | None = None
        self._import_dialog: ImportSkillDialog | None = None

        self._window = ui.Window(
            "Trajectory Planner",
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
            .create_subscription_to_pop(
                lambda event, ws=weakref.ref(self): (
                    ws()._on_stage_event(event) if ws() else None
                )
            )
        )

        # Start empty — trajectory plans are not loaded automatically (neither on
        # window open nor on stage open); the user imports them via Load.

    def destroy(self) -> None:
        self._save_to_store()
        self._stage_event_sub = None
        for w in self._widgets:
            w.destroy()
        self._widgets.clear()
        if self._window:
            self._window.set_visibility_changed_fn(None)
            self._window.visible = False
        self._window = None
        if TrajectoryPlannerWindow._singleton is self:
            TrajectoryPlannerWindow._singleton = None

    def __del__(self) -> None:
        self.destroy()

    @property
    def window(self) -> ui.Window:
        return self._window

    def _on_visibility_changed(self, visible: bool) -> None:
        if not visible:
            self._save_to_store()
            for w in self._widgets:
                w._preview.hide()
        for w in self._widgets:
            w.set_visible(visible)
        # The menu tick (ticked_fn) is only re-evaluated on a menu refresh, so
        # closing the window via its title-bar X would leave the tick stale.
        omni.kit.menu.utils.refresh_menu_items(WINDOW_MENU_ROOT)
        # While the planner is open it shows its own preview overlay; suppress the
        # ghost-teaching overlay so the two don't render simultaneously.
        self._set_ghost_overlay_suppressed(visible)

    @staticmethod
    def _set_ghost_overlay_suppressed(suppressed: bool) -> None:
        try:
            from wandelbots.omni.ui.overlay import (
                GHOST_TEACHING_OVERLAY_NAME,
                GhostTeachingOverlay,
                get_overlay_registry,
            )

            overlay = get_overlay_registry().get_overlay(GHOST_TEACHING_OVERLAY_NAME)
            if isinstance(overlay, GhostTeachingOverlay):
                overlay.set_suppressed(suppressed)
        except Exception as exc:
            carb.log_warn(f"Failed to toggle ghost overlay suppression: {exc}")

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type == int(omni.usd.StageEventType.OPENED):
            self._reset()
        elif event.type == int(omni.usd.StageEventType.CLOSED):
            self._reset()
        elif event.type == int(omni.usd.StageEventType.SELECTION_CHANGED):
            self._on_stage_selection_changed()

    def _reset(self) -> None:
        # Opening/closing a stage clears the planner; trajectory plans are NOT
        # loaded automatically — the user imports them explicitly via Load.
        for w in self._widgets:
            w.destroy()
        self._widgets.clear()
        self._rebuild_widgets()

    # -- UI ----------------------------------------------------------------

    def _build_ui(self) -> None:
        with self._window.frame:
            with ui.VStack(spacing=0, style=TOOLTIP_STYLE):
                self._content_frame = ui.Frame()
        self._rebuild_content()

    def _rebuild_content(self) -> None:
        if self._content_frame is None:
            return
        self._content_frame.clear()
        is_empty = len(self._widgets) == 0
        self._name_field_model = ui.SimpleStringModel()
        with self._content_frame:
            with ui.VStack(spacing=0):
                if is_empty:
                    ui.Spacer()
                else:
                    with ui.ScrollingFrame(
                        height=ui.Fraction(1),
                        vertical_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,  # The spacing stays so ON/NEEDED has the same effect
                        horizontal_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                    ):
                        self._widgets_frame = ui.Frame(height=0)
                        self._rebuild_widgets_only()
                    ui.Spacer(height=4)
                if is_empty:
                    self._build_create_section_empty()
                    ui.Spacer()
                else:
                    self._build_create_section_inline()
                    ui.Spacer(height=4)

    def _build_name_field(self) -> None:
        if self._name_field_model is None:
            return
        with ui.ZStack():
            ui.Rectangle(
                style={
                    "background_color": NOVAColor.BACKGROUND_PAPER_DARK.color,
                    "border_radius": 4,
                },
            )
            with ui.VStack():
                ui.Spacer()
                ui.StringField(
                    self._name_field_model,
                    height=18,
                    style={
                        "background_color": 0x00000000,
                        "font_size": 14,
                        "color": NOVAColor.TEXT_PRIMARY.color,
                        "margin_width": 4,
                    },
                )
                ui.Spacer()
            self._name_placeholder = ui.Label(
                "Name the skill ...",
                style={
                    "color": 0xFF666666,
                    "margin_width": 8,
                    "font_size": 14,
                },
                alignment=ui.Alignment.LEFT_CENTER,
            )
        self._name_field_model.add_value_changed_fn(
            lambda m, ws=weakref.ref(self): (
                setattr(
                    ws()._name_placeholder,
                    "visible",
                    m.get_value_as_string() == "",
                )
                if ws() and ws()._name_placeholder
                else None
            )
        )
        self._name_field_model.add_end_edit_fn(
            lambda m, ws=weakref.ref(self): (
                ws()._add_widget() if ws() and m.get_value_as_string().strip() else None
            )
        )

    def _build_create_section_empty(self) -> None:
        with ui.HStack():
            ui.Spacer(width=ui.Fraction(1))
            with ui.VStack(spacing=8, height=0, width=ui.Fraction(4)):
                with ui.ZStack(height=0):
                    ui.Rectangle(
                        style={
                            "background_color": NOVAColor.COLLAPSIBLE_SECTION_BODY.color,
                            "border_radius": 8,
                        },
                    )
                    with ui.VStack(spacing=8, height=0):
                        ui.Spacer(height=8)
                        with ui.HStack(height=24):
                            ui.Spacer(width=12)
                            self._build_name_field()
                            ui.Spacer(width=12)
                        with ui.HStack(height=24):
                            ui.Spacer(width=12)
                            ui.Button(
                                "Create Skill",
                                height=24,
                                tooltip_fn=lambda: build_tooltip(
                                    "Add a new trajectory planner skill."
                                ),
                                clicked_fn=lambda ws=weakref.ref(self): (
                                    ws()._add_widget() if ws() else None
                                ),
                                style={
                                    "Button": {
                                        "background_color": NOVAColor.PRIMARY_MAIN.color,
                                        "font_size": 14,
                                        "border_radius": 4,
                                    },
                                    "Button:hovered": {
                                        "background_color": NOVAColor.PRIMARY_DARK.color,
                                    },
                                    **TOOLTIP_RESET,
                                },
                            )
                            ui.Spacer(width=12)
                        with ui.HStack(height=24):
                            ui.Spacer(width=12)
                            ui.Button(
                                "Load from Nova",
                                height=24,
                                tooltip_fn=lambda: build_tooltip(
                                    "Load a skill stored on the Nova backend by name."
                                ),
                                clicked_fn=lambda ws=weakref.ref(self): (
                                    ws()._on_load_clicked() if ws() else None
                                ),
                                style={
                                    "Button": {
                                        "background_color": 0xFF292929,
                                        "font_size": 14,
                                        "border_radius": 4,
                                    },
                                    "Button:hovered": {
                                        "background_color": NOVAColor.BUTTON_HOVER.color,
                                    },
                                    **TOOLTIP_RESET,
                                },
                            )
                            ui.Spacer(width=12)
                        ui.Spacer(height=8)
            ui.Spacer(width=ui.Fraction(1))

    def _build_create_section_inline(self) -> None:
        with ui.ZStack(height=40):
            ui.Rectangle(
                style={
                    "background_color": NOVAColor.COLLAPSIBLE_SECTION_BODY.color,
                    "border_radius": 4,
                },
            )
            with ui.VStack():
                ui.Spacer()
                with ui.HStack(height=24, spacing=8):
                    ui.Spacer(width=8)
                    self._build_name_field()
                    ui.Button(
                        "Create Skill",
                        width=140,
                        height=24,
                        tooltip_fn=lambda: build_tooltip(
                            "Add a new trajectory planner skill."
                        ),
                        clicked_fn=lambda ws=weakref.ref(self): (
                            ws()._add_widget() if ws() else None
                        ),
                        style={
                            "Button": {
                                "background_color": NOVAColor.PRIMARY_MAIN.color,
                                "font_size": 14,
                                "margin": 0,
                            },
                            "Button:hovered": {
                                "background_color": NOVAColor.PRIMARY_LIGHT.color,
                            },
                            **TOOLTIP_RESET,
                        },
                    )
                    ui.Button(
                        "Load",
                        width=80,
                        height=24,
                        tooltip_fn=lambda: build_tooltip(
                            "Load a skill stored on the Nova backend by name."
                        ),
                        clicked_fn=lambda ws=weakref.ref(self): (
                            ws()._on_load_clicked() if ws() else None
                        ),
                        style={
                            "Button": {
                                "background_color": 0xFF292929,
                                "font_size": 14,
                                "margin": 0,
                            },
                            "Button:hovered": {
                                "background_color": NOVAColor.BUTTON_HOVER.color
                            },
                            **TOOLTIP_RESET,
                        },
                    )
                    ui.Button(
                        "",
                        width=28,
                        height=24,
                        image_url=get_icon("refresh.svg"),
                        image_width=16,
                        image_height=16,
                        tooltip_fn=lambda: build_tooltip(
                            "Redraw the stored trajectory curves for the open skills."
                        ),
                        clicked_fn=lambda ws=weakref.ref(self): (
                            ws()._on_refresh_clicked() if ws() else None
                        ),
                        style={
                            "Button": {
                                "background_color": 0xFF292929,
                                "margin": 0,
                            },
                            "Button:hovered": {
                                "background_color": NOVAColor.BUTTON_HOVER.color
                            },
                            **TOOLTIP_RESET,
                        },
                    )
                    ui.Spacer(width=8)
                ui.Spacer()

    # -- Widget management -------------------------------------------------

    def _add_widget(self) -> None:
        # Re-entrancy guard: collapse the blur+click double-call into one skill.
        # Cleared in _rebuild_widgets once the deferred rebuild runs.
        if self._adding_widget:
            return
        self._adding_widget = True
        name = ""
        if self._name_field_model:
            name = self._name_field_model.get_value_as_string().strip()
            self._name_field_model.set_value("")
        if not name:
            name = f"Trajectory {len(self._widgets) + 1}"
        widget = self._new_widget(name)
        widget.set_visible(self._window.visible)
        self._widgets.append(widget)
        self._save_to_store()
        defer_call(self._rebuild_widgets)

    def _remove_widget(self, widget: TrajectoryPlannerWidget) -> None:
        widget.destroy()
        self._widgets = [w for w in self._widgets if w is not widget]
        self._save_to_store()
        defer_call(self._rebuild_widgets)

    def _rebuild_widgets(self) -> None:
        # Release the create guard now that the (deferred) rebuild has run, so the
        # next genuine "Create Skill" works.
        self._adding_widget = False
        self._rebuild_content()

    def _rebuild_widgets_only(self) -> None:
        if self._widgets_frame is None:
            return
        self._widgets_frame.clear()
        with self._widgets_frame:
            with ui.VStack(spacing=0, height=0):
                for i, widget in enumerate(self._widgets):
                    if i > 0:
                        ui.Spacer(height=8)
                        ui.Line(
                            height=2,
                            style={
                                "border_width": 2,
                                "color": NOVAColor.DIVIDER.color,
                            },
                        )
                        ui.Spacer(height=8)
                    frame = ui.Frame(height=0)
                    widget.build(frame)

    # -- Persistence -------------------------------------------------------

    @classmethod
    def get_live_configs(cls):
        """Return current widget configs if the window is alive, else None."""
        instance = cls._singleton
        if instance and instance._widgets:
            try:
                return [w.to_config() for w in instance._widgets]
            except Exception:
                return None
        return None

    def _save_to_store(self) -> None:
        try:
            configs = [w.to_config() for w in self._widgets]
            get_trajectory_planner_store().save_configs(configs)
        except Exception as exc:
            carb.log_warn(f"Failed to save trajectory planner configs: {exc}")

    def _load_from_store(self) -> None:
        try:
            configs = get_trajectory_planner_store().load_configs()
        except Exception as exc:
            carb.log_warn(f"Failed to load trajectory planner configs: {exc}")
            configs = []

        if not configs:
            self._add_widget()
            return

        for config in configs:
            widget = self._new_widget(config.name)
            widget.apply_config(config)
            self._widgets.append(widget)
        self._rebuild_widgets()

    def _new_widget(self, name: str) -> TrajectoryPlannerWidget:
        """Create a widget wired with the standard window callbacks."""
        return TrajectoryPlannerWidget(
            name=name,
            on_delete=weak_cb(self, "_remove_widget"),
            on_selection_changed=weak_cb(self, "_on_widget_selection_changed"),
        )

    # -- Load from Nova ----------------------------------------------------

    def _on_load_clicked(self) -> None:
        # Always open the modal — instance / cell / plan are selected inside it,
        # so it must not depend on a motion group being connected first.
        self._import_dialog = ImportSkillDialog(on_import=self._apply_loaded_config)
        self._import_dialog.show()

    def _on_refresh_clicked(self) -> None:
        # Trajectory curves are never redrawn automatically; the user redraws the
        # stored/restored trajectories for the open skills explicitly here.
        for w in self._widgets:
            try:
                w.refresh_trajectory()
            except Exception as exc:
                carb.log_warn(f"Refresh trajectory failed: {exc}")

    def _apply_loaded_config(self, config: TrajectoryPlannerConfig) -> None:
        # Load by name overwrites an already-open skill with the same name.
        for w in [w for w in self._widgets if w.name == config.name]:
            w.destroy()
        self._widgets = [w for w in self._widgets if w.name != config.name]
        widget = self._new_widget(config.name)
        widget.apply_config(config)
        widget.set_visible(self._window.visible)
        self._widgets.append(widget)
        # Build first; persist locally only after the widget UI has initialized
        # (TCP selector etc.), so to_config() doesn't capture a half-built state.
        # The skill already lives in the Nova store it was loaded from.
        defer_call(self._rebuild_widgets)
        defer_call(self._save_to_store)
        # Re-plan the imported skill so its trajectory is computed and rendered
        # (the stored curve lives in the non-persisted session layer). Deferred
        # after the rebuild so the motion group + poses are restored first.
        defer_call(widget.plan)
        nm.post_notification(
            f"Loaded skill '{config.name}' from Nova.",
            duration=3.0,
            status=nm.NotificationStatus.INFO,
        )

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
        self, widget: TrajectoryPlannerWidget, item: PoseItem | None
    ) -> None:
        self._pending_ignore_prim_path = item.prim_path if item else None
        for w in self._widgets:
            if w is not widget:
                w.clear_selection()


# -- Registration ----------------------------------------------------------


@dataclass
class TrajectoryPlannerSubscription:
    window: TrajectoryPlannerWindow | None = None
    menu_subscriptions: list = field(default_factory=list)
    context_menu_sub: object = None

    def __del__(self):
        if self.window:
            self.window.destroy()
            self.window = None
        if self.menu_subscriptions:
            omni.kit.menu.utils.remove_menu_items(
                self.menu_subscriptions, WINDOW_MENU_ROOT
            )


def register_trajectory_planner_window():
    planner_window = TrajectoryPlannerWindow()
    context_menu_sub = register_trajectory_pose_context_menu()

    def toggle_visibility():
        planner_window.window.visible = not planner_window.window.visible

    def _is_visible(
        window_ref: Callable[[], TrajectoryPlannerWindow | None] = weakref.ref(
            planner_window
        ),
    ) -> bool:
        window_instance = window_ref()
        return window_instance.window.visible if window_instance else False

    ext_id = EXTENSION_ID
    name = "Trajectory Planner"
    action_name = "toggle_trajectory_planner_window"
    action_unique = f"{ext_id}_{name}_{action_name}"
    action_registry = omni.kit.actions.core.get_action_registry()
    action_registry.deregister_action(ext_id, action_unique)
    action_registry.register_action(
        ext_id,
        action_unique,
        toggle_visibility,
        display_name=name,
        tag="MenuItem",
    )

    return TrajectoryPlannerSubscription(
        window=planner_window,
        menu_subscriptions=omni.kit.menu.utils.add_menu_items(
            [
                omni.kit.menu.utils.MenuItemDescription(
                    name=EXTENSION_WINDOW_MENU_ROOT,
                    sub_menu=[
                        omni.kit.menu.utils.MenuItemDescription(
                            name=name,
                            onclick_action=(ext_id, action_unique),
                            ticked_fn=_is_visible,
                        )
                    ],
                )
            ],
            WINDOW_MENU_ROOT,
        ),
        context_menu_sub=context_menu_sub,
    )

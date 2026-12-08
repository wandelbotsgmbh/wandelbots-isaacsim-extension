"""Motion Group Inspector: one connected motion group of the stage with the NOVA
settings that belong to it, starting with its safety zones."""

from __future__ import annotations

import weakref
from typing import Optional

import carb.events
import omni.kit.menu.utils
import omni.ui as ui
import omni.usd

from wandelbots.omni.instances.events import (
    subscribe_to_motion_group_connection_changed,
)
from wandelbots.omni.instances.instances_service import NOVAInstancesService
from wandelbots.omni.manipulators import MotionGroupConfiguration
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.instances.safety.safety_zone_service import (
    release_safety_zone_service,
)
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service import (
    release_joint_limit_service,
)
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limits_section import (
    JointLimitsSection,
)
from wandelbots.omni.ui.tool.motion_group_inspector.legend_section import (
    LegendSection,
)
from wandelbots.omni.ui.tool.motion_group_inspector.safety_zones_section import (
    SafetyZonesSection,
)
from wandelbots.omni.ui.menu_layout import MENU_ROOT
from wandelbots.omni.ui.tool.tabbed_tool_window import (
    ToolWindowSubscription,
    register_tool_window,
)
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.form_row import form_row, message_row
from wandelbots.omni.ui.widgets.icon_button import IconButton
from wandelbots.omni.ui.wb_theme import (
    COMBOBOX_STYLE,
    FIELD_STYLE,
    FORM_HEADER_GAP,
    SECTION_GAP,
    SPACING_MD,
    SPACING_SM,
    TOOLTIP_RESET,
    build_tooltip,
)

__all__ = [
    "MotionGroupInspectorWindow",
    "open_motion_group_inspector",
    "register_motion_group_inspector_window",
]

WINDOW_TITLE = "Motion Group Inspector"
_MOTION_GROUP_TOOLTIP = "Connected motion group of the stage to inspect."

_STAGE_REPLACED_EVENTS = (
    int(omni.usd.StageEventType.OPENED),
    int(omni.usd.StageEventType.CLOSED),
)

_registered_window: Optional[weakref.ReferenceType[MotionGroupInspectorWindow]] = None


class MotionGroupInspectorWindow:
    def __init__(self, title: str = WINDOW_TITLE, width: int = 440, height: int = 560):
        self._instances_service = NOVAInstancesService()
        self._configs: list[MotionGroupConfiguration] = []
        self._selected_path: Optional[str] = None
        self._combo_subscription = None
        self._motion_group_frame: Optional[ui.Frame] = None
        self.safety_zones: Optional[SafetyZonesSection] = None
        self.joint_limits: Optional[JointLimitsSection] = None
        self.legend: Optional[LegendSection] = None
        self.motion_group_section: Optional[CollapsibleSection] = None

        self.window = ui.Window(title, width=width, height=height)
        self.window.set_visibility_changed_fn(weak_cb(self, "_on_visibility_changed"))
        self.window.visible = False
        self.window.deferred_dock_in("Property", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE)
        self._build_ui()

        # A robot that is connected, disconnected or replaced by another stage
        # changes what the inspector may show, whether or not it was asked to.
        self._connection_subscription = subscribe_to_motion_group_connection_changed(
            weak_cb(self, "_on_connections_changed")
        )
        self._stage_subscription = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(
                weak_cb(self, "_on_stage_event"),
                name="wandelbots.omni.motion_group_inspector.stage",
            )
        )

    @property
    def selected(self) -> Optional[MotionGroupConfiguration]:
        return next(
            (c for c in self._configs if c.prim_path == self._selected_path), None
        )

    def select_motion_group(self, prim_path: str) -> None:
        """Inspect the motion group at *prim_path*, re-reading the stage first."""
        self._selected_path = prim_path
        self.refresh_motion_groups()

    def refresh_motion_groups(self) -> None:
        self._configs = [
            config
            for config in self._instances_service.get_stage_motion_group_configurations()
            if config.motion_stream_configuration.host
        ]
        if self.selected is None:
            self._selected_path = self._configs[0].prim_path if self._configs else None
        if self._motion_group_frame is not None:
            self._motion_group_frame.rebuild()
        if self.safety_zones is not None:
            self.safety_zones.set_motion_group(self.selected)
        if self.joint_limits is not None:
            self.joint_limits.set_motion_group(self.selected)

    def destroy(self) -> None:
        if self.safety_zones is not None:
            self.safety_zones.destroy()
            self.safety_zones = None
        if self.joint_limits is not None:
            self.joint_limits.destroy()
            self.joint_limits = None
        release_joint_limit_service()
        release_safety_zone_service()

    def _build_ui(self) -> None:
        self.window.frame.clear()
        # The ground is styled through a type name override, like the other tool
        # windows: a flat background_color would cascade into every descendant.
        self.window.frame.style_type_name_override = "RootFrame"
        self.window.frame.style = {
            "RootFrame": {"background_color": NOVAColor.LAYER_BASE.color}
        }
        with self.window.frame:
            with ui.ScrollingFrame(
                vertical_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                width=ui.Percent(100),
                height=ui.Percent(100),
            ):
                with ui.HStack():
                    ui.Spacer(width=SPACING_MD)
                    with ui.VStack(spacing=SECTION_GAP, height=0):
                        ui.Spacer(height=SPACING_SM)
                        # Only the safety zones are open at first: with every card
                        # open the window is taller than the screen.
                        self.motion_group_section = CollapsibleSection(
                            "Motion Group",
                            collapsed=True,
                            build_header_fn=weak_cb(self, "_build_motion_group_header"),
                        )
                        with self.motion_group_section.body:
                            self._motion_group_frame = ui.Frame(height=0)
                        self._motion_group_frame.set_build_fn(
                            weak_cb(self, "_build_motion_group_rows")
                        )
                        self.safety_zones = SafetyZonesSection()
                        self.joint_limits = JointLimitsSection(collapsed=True)
                        self.legend = LegendSection(collapsed=True)
                    ui.Spacer(width=SPACING_MD)

    def _build_motion_group_header(self, _section: CollapsibleSection) -> None:
        IconButton(
            "refresh.svg",
            tooltip="Look for connected motion groups in the stage again.",
            clicked_fn=weak_cb(self, "refresh_motion_groups"),
        )

    def _build_motion_group_rows(self) -> None:
        with ui.VStack(height=0, spacing=SPACING_SM):
            ui.Spacer(height=FORM_HEADER_GAP)
            if not self._configs:
                message_row(
                    "No connected motion group in the stage. Connect a robot in "
                    "Connect to NOVA first.",
                    NOVAColor.TEXT_SECONDARY.color,
                )
                ui.Spacer(height=SPACING_MD)
                return
            self._build_selection_row()
            selected = self.selected
            if selected is not None:
                stream = selected.motion_stream_configuration
                self._build_value_row("Instance", stream.host)
                self._build_value_row("Cell", stream.cell)
                self._build_value_row("Controller", stream.controller)
                self._build_value_row("Motion group", stream.motion_group)
            ui.Spacer(height=SPACING_MD)

    def _build_selection_row(self) -> None:
        paths = [config.prim_path for config in self._configs]
        selected_index = (
            paths.index(self._selected_path) if self._selected_path in paths else 0
        )
        with form_row("Prim", tooltip=_MOTION_GROUP_TOOLTIP):
            combo = ui.ComboBox(
                selected_index,
                *paths,
                height=20,
                style={**COMBOBOX_STYLE, **TOOLTIP_RESET},
                tooltip_fn=lambda: build_tooltip(_MOTION_GROUP_TOOLTIP),
            )
            self._combo_subscription = combo.model.subscribe_item_changed_fn(
                weak_cb(self, "_on_motion_group_selected")
            )

    @staticmethod
    def _build_value_row(label: str, value: Optional[str]) -> None:
        with form_row(label):
            ui.StringField(
                model=ui.SimpleStringModel(value or ""),
                read_only=True,
                height=20,
                style=FIELD_STYLE,
            )

    def _on_motion_group_selected(
        self, model: ui.AbstractItemModel, _item: Optional[ui.AbstractItem]
    ) -> None:
        index = model.get_item_value_model().get_value_as_int()
        if 0 <= index < len(self._configs):
            self.select_motion_group(self._configs[index].prim_path)

    def _on_connections_changed(self, _payload: Optional[dict] = None) -> None:
        if self.window.visible:
            self.refresh_motion_groups()

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type not in _STAGE_REPLACED_EVENTS:
            return
        if self.window.visible:
            self.refresh_motion_groups()
            return
        # Hidden, there is nothing to read yet. The cards forget the robot of the
        # old stage, so showing the window loads the new one even when it is the
        # same file with the same robot.
        self._configs = []
        self._selected_path = None
        if self.safety_zones is not None:
            self.safety_zones.set_motion_group(None)
        if self.joint_limits is not None:
            self.joint_limits.set_motion_group(None)

    def _on_visibility_changed(self, visible: bool) -> None:
        omni.kit.menu.utils.refresh_menu_items(MENU_ROOT)
        if self.safety_zones is None or self.joint_limits is None:
            return
        if not visible:
            self.safety_zones.stop_following()
            self.joint_limits.stop_following()
            return
        # The stage may have gained or lost connections since the last open.
        self.refresh_motion_groups()
        self.safety_zones.start_following()
        self.joint_limits.start_following()


def open_motion_group_inspector(prim_path: str) -> None:
    """Show the inspector with the motion group at *prim_path* selected."""
    window = _registered_window() if _registered_window else None
    if window is None:
        return
    window.select_motion_group(prim_path)
    window.window.visible = True
    window.window.focus()


def register_motion_group_inspector_window() -> ToolWindowSubscription:
    global _registered_window
    window = MotionGroupInspectorWindow()
    _registered_window = weakref.ref(window)
    return register_tool_window(
        window, WINDOW_TITLE, "toggle_motion_group_inspector_window"
    )

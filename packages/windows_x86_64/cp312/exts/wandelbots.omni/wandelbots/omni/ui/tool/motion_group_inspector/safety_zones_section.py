"""Safety zones card of the Motion Group Inspector: show the zones, follow the
controller safety state and the live status of every zone."""

from __future__ import annotations

import asyncio
import time
from typing import Any, Optional

import carb
import carb.settings
import omni.kit.app
import omni.ui as ui
from omni.kit.async_engine import run_coroutine
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.core.safety.zones import SafetyZone, ZoneStatus, is_violation
from wandelbots.omni.instances.events import subscribe_to_safety_zones_changed
from wandelbots.omni.manipulators import MotionGroupConfiguration
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.instances.safety.controller_safety_state import (
    ControllerSafetyState,
    safety_state_label,
)
from wandelbots.omni.ui.instances.safety.safety_zone_service import (
    get_safety_zone_service,
)
from wandelbots.omni.ui.utils import defer_call, weak_cb
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.form_row import form_row, message_row
from wandelbots.omni.ui.widgets.icon_button import IconButton
from wandelbots.omni.ui.widgets.section_divider import section_divider
from wandelbots.omni.ui.widgets.switch import Switch
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.visualization.zone_display import (
    ZONE_DISPLAY_LABELS,
    ZONE_DISPLAY_SETTING,
    ZoneDisplay,
    save_zone_display,
    zone_display,
)
from wandelbots.omni.ui.wb_theme import (
    COMBOBOX_STYLE,
    FORM_HEADER_GAP,
    FORM_SIDE_MARGIN,
    SPACING_MD,
    SPACING_SM,
    TOOLTIP_RESET,
    build_tooltip,
)

__all__ = ["SafetyZonesSection"]

# The status is a sample of the robot; four times a second follows a jog
# without costing a frame.
_STATUS_INTERVAL_S = 0.25
_ZONE_ROW_HEIGHT = 26
_KIND_WIDTH = 70
_STATUS_WIDTH = 100
_DISPLAY_WIDTH = 160
_STATUS_NOTE = (
    "The status is computed from the joints and TCPs of the robot in the scene. "
    "A link that crosses a zone between two joints is not caught."
)


class SafetyZonesSection:
    """The zones of one motion group, read from NOVA when it is selected."""

    def __init__(self) -> None:
        self._config: Optional[MotionGroupConfiguration] = None
        self._stage_identity = ""
        self._service = get_safety_zone_service()
        self._load_task: Optional[asyncio.Future] = None
        self._error: Optional[str] = None
        self._rows: dict[str, tuple[ui.Circle, ui.Label]] = {}
        self._state_label: Optional[ui.Label] = None
        self._shown_model: Optional[ui.SimpleBoolModel] = None
        self._display_combo: Optional[ui.ComboBox] = None
        self._safety_state: Optional[ControllerSafetyState] = None
        self._update_subscription: Any = None
        self._last_update = 0.0
        self._following = False

        self._section = CollapsibleSection(
            "Safety Zones",
            collapsed=False,
            build_header_fn=weak_cb(self, "_build_header"),
        )
        with self._section.body:
            self._frame = ui.Frame(height=0)
        self._frame.set_build_fn(weak_cb(self, "_build_body"))
        self._zones_subscription = subscribe_to_safety_zones_changed(
            weak_cb(self, "_on_zones_changed")
        )
        # The Preferences page writes the same setting; the selector follows it even
        # before any zone is drawn, when no zones-changed event comes.
        self._display_subscription: Any = (
            carb.settings.get_settings().subscribe_to_node_change_events(
                ZONE_DISPLAY_SETTING, weak_cb(self, "_on_display_setting_changed")
            )
        )

    @property
    def collapsed(self) -> bool:
        return self._section.collapsed

    @property
    def motion_group(self) -> Optional[MotionGroupConfiguration]:
        return self._config

    @property
    def display_combo(self) -> Optional[ui.ComboBox]:
        """The choice between blocks, wires and both; None while the card lists
        no zones."""
        return self._display_combo

    @property
    def loading(self) -> bool:
        return self._load_task is not None and not self._load_task.done()

    def set_motion_group(self, config: Optional[MotionGroupConfiguration]) -> None:
        """Show the zones of *config*; None clears the card."""
        stage_identity = SceneUtils.stage_identity()
        if config == self._config and stage_identity == self._stage_identity:
            return
        self._stage_identity = stage_identity
        self._stop_safety_state()
        self._config = config
        self._error = None
        self._load(refresh=False)

    def start_following(self) -> None:
        """Follow the live status while the inspector is visible."""
        self._following = True
        if self._update_subscription is None:
            self._update_subscription = (
                omni.kit.app.get_app()
                .get_update_event_stream()
                .create_subscription_to_pop(
                    weak_cb(self, "_on_update"),
                    name="wandelbots.omni.motion_group_inspector.safety_zones",
                )
            )
        self._start_safety_state()

    def stop_following(self) -> None:
        self._following = False
        self._update_subscription = None
        self._stop_safety_state()

    def destroy(self) -> None:
        self.stop_following()
        if self._load_task is not None:
            self._load_task.cancel()
        if self._display_subscription is not None:
            carb.settings.get_settings().unsubscribe_to_change_events(
                self._display_subscription
            )
            self._display_subscription = None

    def _load(self, refresh: bool) -> None:
        if self._load_task is not None:
            self._load_task.cancel()
            self._load_task = None
        if self._config is not None:
            self._load_task = run_coroutine(self._load_async(self._config, refresh))
        self._rebuild()

    async def _load_async(
        self, config: MotionGroupConfiguration, refresh: bool
    ) -> None:
        try:
            if refresh:
                await self._service.redraw(config)
            else:
                await self._service.load(config)
        except (ApiException, OSError) as exc:
            carb.log_warn(
                f"Could not read the safety zones of {config.prim_path}: {exc}"
            )
            self._error = f"Could not read the safety zones: {exc}"
        if config == self._config:
            self._service.resume(config)
            self._start_safety_state()
            self._rebuild()

    def _rebuild(self) -> None:
        defer_call(self._frame.rebuild)

    def _build_header(self, _section: CollapsibleSection) -> None:
        IconButton(
            "refresh.svg",
            tooltip="Read the zones again from NOVA and redraw them.",
            clicked_fn=weak_cb(self, "refresh"),
        )

    def refresh(self) -> None:
        """Read the data of the selected motion group again; nothing without one."""
        if self._config is None:
            return
        self._error = None
        self._load(refresh=True)

    def _build_body(self) -> None:
        self._rows = {}
        self._state_label = None
        zone_set = self._service.zone_set(self._config) if self._config else None
        self._section.title = (
            f"Safety Zones ({len(zone_set.zones)})" if zone_set else "Safety Zones"
        )
        with ui.VStack(height=0, spacing=SPACING_SM):
            ui.Spacer(height=FORM_HEADER_GAP)
            if self._config is None:
                message_row(
                    "Select a connected motion group to see its safety zones.",
                    NOVAColor.TEXT_SECONDARY.color,
                )
            elif self.loading:
                message_row(
                    "Reading the safety zones from NOVA...",
                    NOVAColor.TEXT_SECONDARY.color,
                )
            elif self._error:
                message_row(self._error, NOVAColor.ERROR_MAIN.color)
            elif zone_set is None or not zone_set.zones:
                message_row(
                    "The controller reports no safety zones.",
                    NOVAColor.TEXT_SECONDARY.color,
                )
            else:
                self._build_settings(self._config)
                ui.Spacer(height=SPACING_SM)
                section_divider()
                ui.Spacer(height=SPACING_SM)
                for zone in zone_set.zones:
                    self._build_zone_row(self._config, zone)
                ui.Spacer(height=SPACING_SM)
                message_row(_STATUS_NOTE, NOVAColor.TEXT_SECONDARY.color)
            ui.Spacer(height=SPACING_MD)
        self._refresh_status()

    def _build_settings(self, config: MotionGroupConfiguration) -> None:
        with form_row(
            "Show safety zones",
            tooltip="Draw the zones around the robot base and store them in the stage.",
            field_width=0,
        ):
            self._shown_model = ui.SimpleBoolModel(self._service.is_shown(config))
            self._shown_model.add_value_changed_fn(weak_cb(self, "_on_shown_changed"))
            Switch(height=17, model=self._shown_model)
        with form_row(
            "Display",
            tooltip="Draw the zones as transparent blocks, as a wireframe or as both.",
            field_width=_DISPLAY_WIDTH,
        ):
            modes = list(ZoneDisplay)
            self._display_combo = ui.ComboBox(
                modes.index(zone_display()),
                *[ZONE_DISPLAY_LABELS[mode] for mode in modes],
                height=20,
                style=COMBOBOX_STYLE,
            )
            self._display_combo.model.add_item_changed_fn(
                weak_cb(self, "_on_display_chosen")
            )
        with form_row(
            "Controller safety state",
            tooltip="The state the controller reports for the whole robot.",
            field_width=120,
        ):
            self._state_label = ui.Label(
                "Unknown",
                alignment=ui.Alignment.RIGHT_CENTER,
                style={"color": NOVAColor.TEXT_SECONDARY.color},
            )

    def _on_display_chosen(self, model: ui.AbstractItemModel, _item: Any) -> None:
        mode = list(ZoneDisplay)[model.get_item_value_model().as_int]
        if mode != zone_display():
            save_zone_display(mode)

    def _on_display_setting_changed(self, *_arguments: Any) -> None:
        # The change can come from this card's own combo box; its model is only
        # touched again once that callback has returned.
        defer_call(weak_cb(self, "_sync_display_combo"))

    def _sync_display_combo(self) -> None:
        if self._display_combo is None:
            return
        index = list(ZoneDisplay).index(zone_display())
        value = self._display_combo.model.get_item_value_model()
        if value.as_int != index:
            value.set_value(index)

    def _on_shown_changed(self, model: ui.SimpleBoolModel) -> None:
        config = self._config
        if config is None:
            return

        async def show() -> None:
            try:
                await self._service.show(config, model.get_value_as_bool())
            except (ApiException, OSError) as exc:
                carb.log_warn(
                    f"Could not read the safety zones of {config.prim_path}: {exc}"
                )

        run_coroutine(show())

    def _build_zone_row(
        self, config: MotionGroupConfiguration, zone: SafetyZone
    ) -> None:
        shown = self._service.is_shown(config)
        zone_shown = shown and self._service.is_zone_shown(
            config.prim_path, zone.zone_id
        )
        with ui.HStack(height=_ZONE_ROW_HEIGHT, spacing=SPACING_MD):
            ui.Spacer(width=FORM_SIDE_MARGIN - SPACING_MD)
            with ui.VStack(width=10):
                ui.Spacer()
                dot = ui.Circle(
                    radius=5,
                    width=10,
                    height=10,
                    size_policy=ui.CircleSizePolicy.FIXED,
                    style={"background_color": NOVAColor.TEXT_SECONDARY.color},
                )
                ui.Spacer()
            ui.Label(zone.label, elided_text=True)
            ui.Label(
                _kind_label(zone),
                width=_KIND_WIDTH,
                style={"color": NOVAColor.TEXT_SECONDARY.color},
            )
            status = ui.Label(
                "Unknown",
                width=_STATUS_WIDTH,
                style=TOOLTIP_RESET,
                tooltip_fn=lambda note=zone.status_note or _STATUS_NOTE: build_tooltip(
                    note
                ),
            )
            with ui.VStack(width=0):
                ui.Spacer()
                IconButton(
                    "eye_open.svg" if zone_shown else "eye_closed.svg",
                    tooltip="Hide this zone" if zone_shown else "Show this zone",
                    clicked_fn=weak_cb(
                        self, "_toggle_zone", zone.zone_id, not zone_shown
                    ),
                    enabled=shown and zone.drawable,
                )
                ui.Spacer()
            ui.Spacer(width=FORM_SIDE_MARGIN - SPACING_MD)
        self._rows[zone.zone_id] = (dot, status)

    def _toggle_zone(self, zone_id: str, visible: bool) -> None:
        if self._config is None:
            return
        self._service.set_zone_shown(self._config.prim_path, zone_id, visible)

    def _on_zones_changed(self, payload: dict[str, Any]) -> None:
        if (
            self._config is not None
            and payload.get("prim_path") == self._config.prim_path
        ):
            self._rebuild()

    def _start_safety_state(self) -> None:
        if not self._following or self._config is None or self._safety_state:
            return
        self._safety_state = ControllerSafetyState(
            self._config.motion_stream_configuration
        )
        run_coroutine(self._safety_state.start())

    def _stop_safety_state(self) -> None:
        if self._safety_state is not None:
            run_coroutine(self._safety_state.stop())
            self._safety_state = None

    def _on_update(self, _event: Any) -> None:
        now = time.monotonic()
        if now - self._last_update < _STATUS_INTERVAL_S:
            return
        self._last_update = now
        self._refresh_status()

    def _refresh_status(self) -> None:
        if self._config is None:
            return
        zone_set = self._service.zone_set(self._config)
        if zone_set is None or not self._rows:
            return
        statuses = self._service.statuses(self._config)
        for zone in zone_set.zones:
            row = self._rows.get(zone.zone_id)
            if row is None:
                continue
            dot, label = row
            status = statuses.get(zone.zone_id, ZoneStatus.UNKNOWN)
            color = _status_color(zone, status).color
            dot.style = {"background_color": color}
            label.text = _status_label(zone, status)
            label.style = {"color": color, **TOOLTIP_RESET}
        self._refresh_safety_state()

    def _refresh_safety_state(self) -> None:
        if self._state_label is None:
            return
        state = self._safety_state.safety_state if self._safety_state else None
        self._state_label.text = safety_state_label(state)
        normal = state in (None, "SAFETY_STATE_NORMAL")
        self._state_label.style = {
            "color": (
                NOVAColor.TEXT_SECONDARY.color if normal else NOVAColor.ERROR_MAIN.color
            )
        }


def _kind_label(zone: SafetyZone) -> str:
    if zone.restricted is False:
        return "Monitor"
    return "Keep-in" if zone.keep_in else "Keep-out"


def _status_label(zone: SafetyZone, status: ZoneStatus) -> str:
    if zone.status_note:
        return "Not checked"
    if status is ZoneStatus.UNKNOWN:
        return "Unknown"
    if status is ZoneStatus.INSIDE:
        return "Robot inside"
    return "Robot outside" if zone.keep_in else "Clear"


def _status_color(zone: SafetyZone, status: ZoneStatus) -> NOVAColor:
    if status is ZoneStatus.UNKNOWN:
        return NOVAColor.TEXT_SECONDARY
    if is_violation(zone, status):
        return NOVAColor.ERROR_MAIN
    if zone.restricted is False and status is ZoneStatus.INSIDE:
        return NOVAColor.WARNING_MAIN
    return NOVAColor.SUCCESS_MAIN

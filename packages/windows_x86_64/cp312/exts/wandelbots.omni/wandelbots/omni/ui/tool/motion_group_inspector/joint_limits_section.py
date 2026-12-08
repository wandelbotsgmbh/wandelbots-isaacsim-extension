"""Joint limits card of the Motion Group Inspector: show the limits on the robot
and follow where each joint stands in its range."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Any, Optional

import carb
import carb.settings
import omni.kit.app
import omni.ui as ui
from omni.kit.async_engine import run_coroutine
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.core.joint_limits.limits import JointLimit, LimitState
from wandelbots.omni.instances.events import subscribe_to_joint_limits_changed
from wandelbots.omni.manipulators import MotionGroupConfiguration
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service import (
    JointLimitService,
    get_joint_limit_service,
)
from wandelbots.omni.ui.utils import defer_call, weak_cb
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.form_row import form_row, message_row
from wandelbots.omni.ui.widgets.icon_button import IconButton
from wandelbots.omni.ui.widgets.section_divider import section_divider
from wandelbots.omni.ui.widgets.switch import Switch
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.visualization.joint_limits import JOINT_LABELS_SETTING
from wandelbots.omni.ui.wb_theme import (
    CORNER_RADIUS,
    FORM_HEADER_GAP,
    FORM_SIDE_MARGIN,
    SPACING_MD,
    SPACING_SM,
)

__all__ = ["JointLimitsSection"]

# The angles are a sample of the robot; four times a second follows a jog
# without costing a frame.
_STATUS_INTERVAL_S = 0.25
_JOINT_ROW_HEIGHT = 26
_NAME_WIDTH = 64
_LIMIT_WIDTH = 56
_VALUE_WIDTH = 72
_GAUGE_HEIGHT = 8
_NEEDLE_WIDTH = 4
_RANGE_NOTE = (
    "The limits are the ranges NOVA plans with in automatic mode. "
    "The robot asset may allow a different range."
)


class JointLimitsSection:
    """The limits of one motion group, read from NOVA when it is selected."""

    def __init__(
        self, service: Optional[JointLimitService] = None, collapsed: bool = False
    ) -> None:
        self._config: Optional[MotionGroupConfiguration] = None
        self._stage_identity = ""
        self._service = service or get_joint_limit_service()
        self._load_task: Optional[asyncio.Future] = None
        self._error: Optional[str] = None
        self._rows: list[tuple[ui.Spacer, ui.Spacer, ui.Rectangle, ui.Label]] = []
        self._shown_model: Optional[ui.SimpleBoolModel] = None
        self._labels_model: Optional[ui.SimpleBoolModel] = None
        self._eyes: list[ui.Button] = []
        self._update_subscription: Any = None
        self._last_update = 0.0

        self._section = CollapsibleSection(
            "Joint Limits",
            collapsed=collapsed,
            build_header_fn=weak_cb(self, "_build_header"),
        )
        with self._section.body:
            self._frame = ui.Frame(height=0)
        self._frame.set_build_fn(weak_cb(self, "_build_body"))
        self._limits_subscription = subscribe_to_joint_limits_changed(
            weak_cb(self, "_on_limits_changed")
        )

    @property
    def collapsed(self) -> bool:
        return self._section.collapsed

    @property
    def motion_group(self) -> Optional[MotionGroupConfiguration]:
        return self._config

    @property
    def joint_values(self) -> list[str]:
        """The text each joint row shows for the current angle."""
        return [value.text for _before, _after, _needle, value in self._rows]

    @property
    def joint_eyes(self) -> list[ui.Button]:
        """The button that shows or hides each joint's limit, in joint order."""
        return self._eyes

    @property
    def labels_switch(self) -> Optional[ui.SimpleBoolModel]:
        """The model of the switch that names the joints in the viewport; None
        while the card shows no limits."""
        return self._labels_model

    @property
    def loading(self) -> bool:
        return self._load_task is not None and not self._load_task.done()

    def set_motion_group(self, config: Optional[MotionGroupConfiguration]) -> None:
        """Show the limits of *config*; None clears the card."""
        stage_identity = SceneUtils.stage_identity()
        if config == self._config and stage_identity == self._stage_identity:
            return
        self._stage_identity = stage_identity
        self._config = config
        self._error = None
        self._load(refresh=False)

    def start_following(self) -> None:
        """Follow the joint angles while the inspector is visible."""
        if self._update_subscription is None:
            self._update_subscription = (
                omni.kit.app.get_app()
                .get_update_event_stream()
                .create_subscription_to_pop(
                    weak_cb(self, "_on_update"),
                    name="wandelbots.omni.motion_group_inspector.joint_limits_status",
                )
            )

    def stop_following(self) -> None:
        self._update_subscription = None

    def destroy(self) -> None:
        self.stop_following()
        self._limits_subscription = None
        if self._load_task is not None:
            self._load_task.cancel()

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
                f"Could not read the joint limits of {config.prim_path}: {exc}"
            )
            self._error = f"Could not read the joint limits: {exc}"
        if config == self._config:
            self._service.resume(config)
            self._rebuild()

    def _rebuild(self) -> None:
        defer_call(self._frame.rebuild)

    def _build_header(self, _section: CollapsibleSection) -> None:
        IconButton(
            "refresh.svg",
            tooltip="Read the limits again from NOVA and redraw them.",
            clicked_fn=weak_cb(self, "refresh"),
        )

    def refresh(self) -> None:
        """Read the data of the selected motion group again; nothing without one."""
        if self._config is None:
            return
        self._error = None
        self._load(refresh=True)

    def _build_body(self) -> None:
        self._rows = []
        self._eyes = []
        limit_set = self._service.limit_set(self._config) if self._config else None
        with ui.VStack(height=0, spacing=SPACING_SM):
            ui.Spacer(height=FORM_HEADER_GAP)
            if self._config is None:
                message_row(
                    "Select a connected motion group to see its joint limits.",
                    NOVAColor.TEXT_SECONDARY.color,
                )
            elif self.loading:
                message_row(
                    "Reading the joint limits from NOVA...",
                    NOVAColor.TEXT_SECONDARY.color,
                )
            elif self._error:
                message_row(self._error, NOVAColor.ERROR_MAIN.color)
            elif limit_set is None:
                message_row(
                    "NOVA reports no joint limits that fit the joints of this robot.",
                    NOVAColor.TEXT_SECONDARY.color,
                )
            else:
                self._build_settings(self._config)
                ui.Spacer(height=SPACING_SM)
                section_divider()
                ui.Spacer(height=SPACING_SM)
                for index, limit in enumerate(limit_set.limits):
                    self._build_joint_row(index, limit)
                ui.Spacer(height=SPACING_SM)
                message_row(_RANGE_NOTE, NOVAColor.TEXT_SECONDARY.color)
            ui.Spacer(height=SPACING_MD)
        self._refresh_status()

    def _build_settings(self, config: MotionGroupConfiguration) -> None:
        with form_row(
            "Show joint limits",
            tooltip="Draw the allowed range of each joint on the robot.",
            field_width=0,
        ):
            self._shown_model = ui.SimpleBoolModel(self._service.is_shown(config))
            self._shown_model.add_value_changed_fn(weak_cb(self, "_on_shown_changed"))
            Switch(height=17, model=self._shown_model)
        with form_row(
            "Show joint labels",
            tooltip="Write the name of each shown joint next to its ring.",
            field_width=0,
        ):
            self._labels_model = ui.SimpleBoolModel(
                carb.settings.get_settings().get_as_bool(JOINT_LABELS_SETTING)
            )
            self._labels_model.add_value_changed_fn(weak_cb(self, "_on_labels_changed"))
            Switch(height=17, model=self._labels_model)

    def _on_labels_changed(self, model: ui.SimpleBoolModel) -> None:
        carb.settings.get_settings().set_bool(
            JOINT_LABELS_SETTING, model.get_value_as_bool()
        )

    def _on_limits_changed(self, payload: dict[str, Any]) -> None:
        if (
            self._config is not None
            and payload.get("prim_path") == self._config.prim_path
        ):
            self._rebuild()

    def _toggle_joint(self, index: int, visible: bool) -> None:
        if self._config is None:
            return
        self._service.set_joint_shown(self._config, index, visible)

    def _on_shown_changed(self, model: ui.SimpleBoolModel) -> None:
        config = self._config
        if config is None:
            return

        async def show() -> None:
            try:
                await self._service.show(config, model.get_value_as_bool())
            except (ApiException, OSError) as exc:
                carb.log_warn(
                    f"Could not read the joint limits of {config.prim_path}: {exc}"
                )

        run_coroutine(show())

    def _build_joint_row(self, index: int, limit: JointLimit) -> None:
        with ui.HStack(height=_JOINT_ROW_HEIGHT, spacing=SPACING_MD):
            ui.Spacer(width=FORM_SIDE_MARGIN - SPACING_MD)
            ui.Label(limit.name, width=_NAME_WIDTH, elided_text=True)
            ui.Label(
                _degrees(limit.lower),
                width=_LIMIT_WIDTH,
                alignment=ui.Alignment.RIGHT_CENTER,
                style={"color": NOVAColor.TEXT_SECONDARY.color},
            )
            with ui.VStack():
                ui.Spacer()
                with ui.ZStack(height=_GAUGE_HEIGHT):
                    ui.Rectangle(
                        style={
                            "background_color": NOVAColor.SURFACE_OVERLAY.color,
                            "border_radius": CORNER_RADIUS,
                        }
                    )
                    with ui.HStack(spacing=0):
                        before = ui.Spacer(width=ui.Fraction(0.5))
                        needle = ui.Rectangle(
                            width=_NEEDLE_WIDTH,
                            style={
                                "background_color": NOVAColor.TEXT_SECONDARY.color,
                                "border_radius": CORNER_RADIUS,
                            },
                        )
                        after = ui.Spacer(width=ui.Fraction(0.5))
                ui.Spacer()
            ui.Label(
                _degrees(limit.upper),
                width=_LIMIT_WIDTH,
                style={"color": NOVAColor.TEXT_SECONDARY.color},
            )
            value = ui.Label(
                "", width=_VALUE_WIDTH, alignment=ui.Alignment.RIGHT_CENTER
            )
            self._eyes.append(self._build_eye(index))
            ui.Spacer(width=FORM_SIDE_MARGIN - SPACING_MD)
        self._rows.append((before, after, needle, value))

    def _build_eye(self, index: int) -> ui.Button:
        """The eye of one joint; off while the limits are hidden or this joint
        has no ring, because a joint that is not drawn has nothing to hide."""
        config = self._config
        joint_shown = self._service.is_joint_shown(config, index) if config else None
        enabled = bool(
            config and self._service.is_shown(config) and joint_shown is not None
        )
        with ui.VStack(width=0):
            ui.Spacer()
            eye = IconButton(
                "eye_open.svg" if joint_shown is not False else "eye_closed.svg",
                tooltip=(
                    "Hide this joint limit"
                    if joint_shown is not False
                    else "Show this joint limit"
                ),
                clicked_fn=weak_cb(self, "_toggle_joint", index, joint_shown is False),
                enabled=enabled,
            )
            ui.Spacer()
        return eye

    def _on_update(self, _event: Any) -> None:
        now = time.monotonic()
        if now - self._last_update < _STATUS_INTERVAL_S:
            return
        self._last_update = now
        self._refresh_status()

    def _refresh_status(self) -> None:
        if self._config is None or not self._rows:
            return
        limit_set = self._service.limit_set(self._config)
        if limit_set is None:
            return
        angles = self._service.angles(self._config)
        for index, (limit, row) in enumerate(zip(limit_set.limits, self._rows)):
            angle = angles[index] if index < len(angles) else None
            before, after, needle, value = row
            state = limit.state(angle)
            color = _state_color(state).color
            if angle is not None:
                position = min(max(limit.fraction(angle), 0.0), 1.0)
                before.width = ui.Fraction(max(position, 0.001))
                after.width = ui.Fraction(max(1.0 - position, 0.001))
            needle.style = {"background_color": color, "border_radius": CORNER_RADIUS}
            value.text = _degrees(angle) if angle is not None else "-"
            value.style = {"color": color}


def _degrees(radians: float) -> str:
    return f"{math.degrees(radians):.1f}"


def _state_color(state: LimitState) -> NOVAColor:
    if state is LimitState.OUTSIDE:
        return NOVAColor.ERROR_MAIN
    if state is LimitState.NEAR:
        return NOVAColor.WARNING_MAIN
    if state is LimitState.WITHIN:
        return NOVAColor.SUCCESS_MAIN
    return NOVAColor.TEXT_SECONDARY

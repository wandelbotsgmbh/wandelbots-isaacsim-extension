"""The routine's bottom controls: Plan and Execute on NOVA.

Plan and Execute map NOVA's command routines service: Plan sends the routine to
planCommandRoutine and draws the trajectory it returns, Execute starts a run of exactly
that plan, and turns into Stop while the run lasts.
"""

from __future__ import annotations

from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.widgets.status_line import StatusKind, status_line
from wandelbots.omni.ui.wb_theme import (
    BUTTON_DANGER_STYLE,
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    TOOLTIP_RESET,
    TOOLTIP_STYLE,
    build_tooltip,
)

#: Plan, Execute and Export look alike; only Stop stands out while a run lasts.
ACTION_STYLE = {**BUTTON_PRIMARY_STYLE, **TOOLTIP_RESET}
DANGER_STYLE = {**BUTTON_DANGER_STYLE, **TOOLTIP_RESET}

_EXPORT_TOOLTIP = (
    "Export the routine to NOVA with the Dataset Exchange. Plan the routine first; "
    "it stays available while nothing changes."
)
_PLAN_TOOLTIP = (
    "Plan the routine on NOVA: its poses as they stand on the stage, with the "
    "postures picked from their IK solutions. Poses without IK solutions get them "
    "first. The trajectory is drawn; nothing moves."
)
_EXECUTE_TOOLTIP = (
    "Run the plan on the robot exactly as it was drawn. Plan again after a change."
)
_STOP_TOOLTIP = "Stop the run; the robot stops where it is."
_NO_API_TOOLTIP = (
    "Needs a wandelbots-api-client with the command routines endpoints, which the "
    "installed one does not have yet."
)


def _set_tooltip(widget: ui.Widget, text: str) -> None:
    """Themed replacement for assigning ``widget.tooltip`` - the default string
    tooltip ignores per-widget "Tooltip" styles in this build."""
    widget.set_tooltip_fn(lambda t=text: build_tooltip(t))


class TrajectoryControls:
    def __init__(
        self,
        on_plan: Callable[[], None],
        on_execute: Callable[[], None],
        on_stop: Callable[[], None],
        on_export: Callable[[], None] | None = None,
    ) -> None:
        self._on_plan = on_plan
        self._on_execute = on_execute
        self._on_stop = on_stop
        self._on_export = on_export

        self._plan_btn: ui.Button | None = None
        self._execute_btn: ui.Button | None = None
        self._export_btn: ui.Button | None = None
        self._export_enabled = False
        self._status_frame: ui.Frame | None = None
        #: The status and kind the frame shows; None until it shows one.
        self._shown_status: tuple[str, StatusKind] | None = None
        self._status_label: ui.Label | None = None
        # can_plan, can_execute, running, status, api_available, status_kind
        self._run_state: tuple[bool, bool, bool, str, bool, StatusKind] = (
            False,
            False,
            False,
            "",
            True,
            "info",
        )

    def build(
        self,
        live_update_widget_fn: Callable[[], None] | None = None,
        leading_widget_fn: Callable[[], None] | None = None,
    ) -> None:
        """*leading_widget_fn* fills the row left of the buttons, such as the slider
        through the plan."""
        with ui.VStack(spacing=SPACING_XS, style=TOOLTIP_STYLE):
            with ui.HStack(height=BUTTON_HEIGHT + SPACING_MD, spacing=SPACING_SM):
                if leading_widget_fn is None:
                    ui.Spacer()
                else:
                    with ui.VStack(width=ui.Fraction(1)):
                        ui.Spacer()
                        leading_widget_fn()
                        ui.Spacer()
                with ui.HStack(spacing=SPACING_SM, width=0, height=BUTTON_HEIGHT):
                    if live_update_widget_fn:
                        live_update_widget_fn()
                    self._plan_btn = ui.Button(
                        "Plan",
                        width=0,
                        height=BUTTON_HEIGHT,
                        clicked_fn=weak_cb(self, "_plan_clicked"),
                        style=ACTION_STYLE,
                    )
                    self._execute_btn = ui.Button(
                        "Execute",
                        width=0,
                        height=BUTTON_HEIGHT,
                        clicked_fn=weak_cb(self, "_execute_clicked"),
                        style=ACTION_STYLE,
                    )
                    if self._on_export is not None:
                        self._export_btn = ui.Button(
                            "Export",
                            width=0,
                            height=BUTTON_HEIGHT,
                            enabled=self._export_enabled,
                            tooltip_fn=lambda: build_tooltip(_EXPORT_TOOLTIP),
                            clicked_fn=weak_cb(self, "_export_clicked"),
                            style=ACTION_STYLE,
                        )
                ui.Spacer(width=SPACING_SM)
            # The status under the buttons, wrapped over as many lines as it needs.
            self._status_frame = ui.Frame(height=0)
            self._shown_status = None
        self.set_run_state(*self._run_state)

    def set_export_enabled(self, enabled: bool) -> None:
        self._export_enabled = enabled
        if self._export_btn is not None:
            self._export_btn.enabled = enabled

    def set_run_state(
        self,
        can_plan: bool,
        can_execute: bool,
        running: bool,
        status: str,
        api_available: bool,
        status_kind: StatusKind = "info",
    ) -> None:
        self._run_state = (
            can_plan,
            can_execute,
            running,
            status,
            api_available,
            status_kind,
        )
        if self._plan_btn is None or self._execute_btn is None:
            return
        self._plan_btn.enabled = can_plan and not running
        _set_tooltip(
            self._plan_btn, _PLAN_TOOLTIP if api_available else _NO_API_TOOLTIP
        )
        self._execute_btn.text = "Stop" if running else "Execute"
        self._execute_btn.style = DANGER_STYLE if running else ACTION_STYLE
        self._execute_btn.enabled = running or can_execute
        tooltip = _STOP_TOOLTIP if running else _EXECUTE_TOOLTIP
        _set_tooltip(self._execute_btn, tooltip if api_available else _NO_API_TOOLTIP)
        self._show_status(status, status_kind)

    def _show_status(self, status: str, kind: StatusKind) -> None:
        # The run state is set again on every sweep of the window. Building the box
        # anew each time reloaded its icon, which made it blink.
        if self._status_frame is None or self._shown_status == (status, kind):
            return
        shown = self._shown_status
        self._shown_status = (status, kind)
        if status and shown and shown[0] and shown[1] == kind and self._status_label:
            # Same kind, new text, such as the seconds counting up: the box stays.
            self._status_label.text = status
            return
        self._status_frame.clear()
        self._status_label = None
        if not status:
            return
        with self._status_frame:
            # Wrapped, so a long error such as a busy motion group is read in full.
            self._status_label = status_line(status, kind, margin=SPACING_SM)

    def _export_clicked(self) -> None:
        if self._on_export is not None:
            self._on_export()

    def _plan_clicked(self) -> None:
        self._on_plan()

    def _execute_clicked(self) -> None:
        if self._run_state[2]:
            self._on_stop()
        else:
            self._on_execute()

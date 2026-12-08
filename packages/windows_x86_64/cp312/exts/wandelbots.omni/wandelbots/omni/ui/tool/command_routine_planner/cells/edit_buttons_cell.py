"""Edit buttons cell for the pose TreeView (move up/down, visibility, remove)."""

from __future__ import annotations

from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    POSE_ROW_HEIGHT,
)
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import ICON_BTN_TOOLTIP_STYLE, build_tooltip
from wandelbots.omni.ui.utils import get_icon


_INVISIBLE = {
    "background_color": NOVAColor.SURFACE_TRANSPARENT.color,
    "color": NOVAColor.SURFACE_TRANSPARENT.color,
}
_PLACEHOLDER_STYLE = {
    "Button": _INVISIBLE,
    "Button:disabled": _INVISIBLE,
    "Button.Image": _INVISIBLE,
    "Button.Image:disabled": _INVISIBLE,
}


# Tooltips are self-drawn via build_tooltip; reset the wrapper popup.
def build_edit_buttons_cell(
    item_index: int,
    item_count: int,
    is_visible: bool,
    on_move_up: Callable[[], None],
    on_move_down: Callable[[], None],
    on_toggle_visibility: Callable[[], None],
    on_remove: Callable[[], None],
    widgets_out: list,
    show_visibility: bool = True,
) -> None:
    with ui.VStack(height=POSE_ROW_HEIGHT):
        ui.Spacer()
        with ui.HStack(spacing=2, height=0):
            btn_up = ui.Button(
                "",
                width=24,
                height=24,
                image_url=get_icon("arrow_up.svg"),
                image_width=16,
                image_height=16,
                tooltip_fn=lambda: build_tooltip("Move up"),
                clicked_fn=on_move_up,
                style=ICON_BTN_TOOLTIP_STYLE,
                enabled=item_index > 0,
            )
            widgets_out.append(btn_up)
            btn_down = ui.Button(
                "",
                width=24,
                height=24,
                image_url=get_icon("arrow_down.svg"),
                image_width=16,
                image_height=16,
                tooltip_fn=lambda: build_tooltip("Move down"),
                clicked_fn=on_move_down,
                style=ICON_BTN_TOOLTIP_STYLE,
                enabled=item_index < item_count - 1,
            )
            widgets_out.append(btn_down)
            # A command has nothing on the stage to show or hide, so it gets a gap
            # where the eye sits on a waypoint and the remaining buttons stay in
            # line with the rows above.
            if show_visibility:
                icon_name = "eye_open.svg" if is_visible else "eye_closed.svg"
                btn_vis = ui.Button(
                    "",
                    width=24,
                    height=24,
                    image_url=get_icon(icon_name),
                    image_width=16,
                    image_height=16,
                    tooltip_fn=lambda: build_tooltip("Toggle visibility"),
                    clicked_fn=on_toggle_visibility,
                    style=ICON_BTN_TOOLTIP_STYLE,
                )
                widgets_out.append(btn_vis)
            else:
                # A button and not a spacer: a button is laid out wider than the
                # width it is given, so a spacer left the remove button out of line.
                ui.Button(
                    "",
                    width=24,
                    height=24,
                    image_url=get_icon("eye_open.svg"),
                    image_width=16,
                    image_height=16,
                    enabled=False,
                    style=_PLACEHOLDER_STYLE,
                )
            btn_remove = ui.Button(
                "",
                width=24,
                height=24,
                image_url=get_icon("close.svg"),
                image_width=16,
                image_height=16,
                tooltip_fn=lambda: build_tooltip("Remove from list"),
                clicked_fn=on_remove,
                style=ICON_BTN_TOOLTIP_STYLE,
            )
            widgets_out.append(btn_remove)
        ui.Spacer()

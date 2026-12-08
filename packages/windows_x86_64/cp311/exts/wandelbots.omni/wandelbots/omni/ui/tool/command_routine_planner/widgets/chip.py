"""The chip that shows a time or a length beside an icon in the planner."""

from __future__ import annotations

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CYCLE_TIME_ICON_SIZE,
    POSE_NAME_TEXT_SIZE,
)
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.wb_theme import (
    CORNER_RADIUS,
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    TOOLTIP_RESET,
    build_tooltip,
)

#: Edge of the icon beside a chip in the Commands header.
CHIP_ICON_SIZE = 20
#: Room left and right of the time inside its chip.
CHIP_PADDING = SPACING_MD

#: Text height of the chip's label, so the chip hugs it.
_CHIP_TEXT_HEIGHT = 20


def time_chip(
    text: str,
    tooltip: str,
    *,
    font_size: int = POSE_NAME_TEXT_SIZE,
    icon_size: int = CYCLE_TIME_ICON_SIZE,
    padding: int = SPACING_XS,
    icon: str = "timer.svg",
) -> ui.Label:
    """*icon*, a stopwatch unless named, and *text* on a chip, as each motion shows
    its cycle time, *padding* left and right of the text. Returns the chip's label."""
    with ui.HStack(width=0, spacing=0):
        with ui.VStack(width=icon_size):
            ui.Spacer()
            ui.Image(
                get_icon(icon),
                width=icon_size,
                height=icon_size,
                style={"color": NOVAColor.ACTION_ACTIVE.color},
            )
            ui.Spacer()
        ui.Spacer(width=SPACING_SM)
        with ui.VStack(width=0):
            ui.Spacer()
            # The chip hugs its text: a line of the font and a margin above and below.
            chip_height = max(_CHIP_TEXT_HEIGHT, font_size + 6) + 2 * SPACING_XS
            with ui.ZStack(width=0, height=chip_height):
                ui.Rectangle(
                    style={
                        "background_color": NOVAColor.SURFACE_OVERLAY.color,
                        "border_radius": CORNER_RADIUS,
                    }
                )
                with ui.HStack(width=0):
                    ui.Spacer(width=padding)
                    label = ui.Label(
                        text,
                        width=0,
                        alignment=ui.Alignment.CENTER,
                        tooltip_fn=lambda: build_tooltip(tooltip),
                        tooltip_offset_y=18,
                        style={
                            "color": NOVAColor.INFO_LIGHT.color,
                            "font_size": font_size,
                            **TOOLTIP_RESET,
                        },
                    )
                    ui.Spacer(width=padding)
            ui.Spacer()
    return label

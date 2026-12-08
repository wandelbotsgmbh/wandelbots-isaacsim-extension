"""A string field that shows a grey hint while it is empty, optionally behind an icon."""

from typing import Optional

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.wb_theme import (
    CORNER_RADIUS,
    FIELD_STYLE,
    SPACING_SM,
    TOOLTIP_RESET,
    build_tooltip,
)

_ICON_SIZE = 16
_HEIGHT = 24


def placeholder_field(
    model: ui.AbstractValueModel,
    placeholder: str,
    *,
    icon: Optional[str] = None,
    tooltip: str = "",
    height: int = _HEIGHT,
) -> ui.StringField:
    """Build the field; the hint hides as soon as *model* holds text.

    omni.ui's StringField has no placeholder of its own, so the hint is a label
    drawn over it. The box draws the field background and the field itself is
    transparent, so an icon reads as part of it and the field can keep its own
    height inside a taller box.
    """
    # The tooltip sits on the box, not on the field: the field's flat style keys bleed
    # into any popup it owns and make it transparent.
    with ui.ZStack(height=height, style=TOOLTIP_RESET) as box:
        ui.Rectangle(
            style={
                "background_color": FIELD_STYLE["background_color"],
                "border_radius": CORNER_RADIUS,
            }
        )
        with ui.HStack(spacing=0):
            if icon:
                ui.Spacer(width=SPACING_SM)
                with ui.VStack(width=_ICON_SIZE):
                    ui.Spacer()
                    ui.Image(
                        get_icon(icon),
                        width=_ICON_SIZE,
                        height=_ICON_SIZE,
                        style={"color": NOVAColor.TEXT_SECONDARY.color},
                    )
                    ui.Spacer()
            with ui.ZStack():
                # omni.ui draws the field's text from its top edge, so a field
                # stretched to the box would show the text high; the spacers centre
                # a field of its natural height instead.
                with ui.VStack():
                    ui.Spacer()
                    field = ui.StringField(
                        model,
                        height=0,
                        style={
                            "background_color": NOVAColor.SURFACE_TRANSPARENT.color,
                            "color": FIELD_STYLE["color"],
                        },
                    )
                    ui.Spacer()
                with ui.HStack():
                    ui.Spacer(width=SPACING_SM)
                    hint = ui.Label(
                        placeholder,
                        alignment=ui.Alignment.LEFT_CENTER,
                        style={"color": NOVAColor.TEXT_DISABLED.color},
                    )

    def _toggle(value_model: ui.AbstractValueModel) -> None:
        hint.visible = value_model.get_value_as_string() == ""

    _toggle(model)
    model.add_value_changed_fn(_toggle)
    if tooltip:
        box.set_tooltip_fn(lambda: build_tooltip(tooltip))
    return field

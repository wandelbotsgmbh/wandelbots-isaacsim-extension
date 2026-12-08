"""Sizes and styles of the Command Routine Planner, as its Figma frame gives them.

The frame is "Omniverse NOVA App", node 2499:12954. Spacing and colours follow
the frame. Text keeps Isaac Sim's default font and the sizes the planner had
before, which are larger than the frame's, so some widths and heights grow.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import (
    BUTTON_DISABLED_STYLE,
    BUTTON_HEIGHT,
    COMBOBOX_STYLE,
    CORNER_RADIUS,
    FIELD_STYLE,
    FONT_SIZE_MD,
    FONT_SIZE_SM,
    FONT_SIZE_XS,
    SPACING_MD,
    SPACING_XL,
    TOOLTIP_RESET,
    TREEVIEW_STYLE,
    build_tooltip,
)
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.widgets.form_row import FormLook

#: Padding of the window, the routine card and every section, and the gap
#: between the blocks inside them.
WINDOW_SIDE_PADDING = SPACING_XL
CARD_PADDING = SPACING_MD
#: Kit keeps this much room free at the right of a ScrollingFrame for its
#: scrollbar, also when the scrollbar is off and whatever its style says
#: (measured in Isaac Sim 6.0.1). Content inside one leaves that much less padding.
SCROLLING_FRAME_RIGHT_INSET = 12
CARD_GAP = SPACING_MD
#: Padding of the tables inside a section: the poses and the settings rows.
TABLE_PADDING = SPACING_MD
#: Gap between two rows of a section.
ROW_GAP = SPACING_MD

#: Text sizes besides the default: pose names and their cycle time, the labels
#: of the motion type and IK columns, and the values of the plots and legend.
POSE_NAME_TEXT_SIZE = FONT_SIZE_MD
TABLE_TEXT_SIZE = FONT_SIZE_SM
TICK_TEXT_SIZE = FONT_SIZE_XS

#: Height of a field, a combo and a small button.
CONTROL_HEIGHT = 24
#: Load and Create Routine.
LARGE_BUTTON_HEIGHT = BUTTON_HEIGHT
CHECKBOX_SLOT = 20
CHECKBOX_SIZE = 15
#: Width of the field of a planning or rendering setting.
FIELD_WIDTH = 200
#: The reference frame picker leaves room for its pick button.
REFERENCE_FIELD_WIDTH = 172

#: General Settings: rows indented this far, labels this wide, this far from
#: their field.
GENERAL_ROW_INSET = SPACING_XL
#: Fits "Default Collision Scene" at the default size; the frame's 131 is for
#: 12 px text.
GENERAL_LABEL_WIDTH = 180
GENERAL_LABEL_GAP = 24

#: A row of the command list: its control plus half a row gap above and below.
POSE_ROW_HEIGHT = CONTROL_HEIGHT + ROW_GAP
POSE_ICON_SIZE = 16
#: Space a table row keeps in front of its icon or label for the expander.
EXPANDER_SLOT = 16
#: Gap between the icon, the label and the expander slot of a row.
ROW_ICON_GAP = 6
#: Gap between the columns on the right of a command row.
POSE_COLUMN_GAP = SPACING_XL
#: Fits the timer and "100.00 sec" at the pose name size.
CYCLE_TIME_WIDTH = 100
CYCLE_TIME_ICON_SIZE = 18
#: Fits "Cartesian PTP" and the combo's arrow at the default size.
MOTION_TYPE_WIDTH = 140

TITLE_STYLE = {"color": NOVAColor.TEXT_SECONDARY.color}
LABEL_STYLE = {
    "color": NOVAColor.TEXT_SECONDARY.color,
    **TOOLTIP_RESET,
}
DISABLED_LABEL_STYLE = {
    "color": NOVAColor.TEXT_DISABLED.color,
    **TOOLTIP_RESET,
}
POSE_NAME_STYLE = {**LABEL_STYLE, "font_size": POSE_NAME_TEXT_SIZE}
TABLE_LABEL_STYLE = {**LABEL_STYLE, "font_size": TABLE_TEXT_SIZE}
TABLE_DISABLED_LABEL_STYLE = {**DISABLED_LABEL_STYLE, "font_size": TABLE_TEXT_SIZE}
COMBO_STYLE = {
    **COMBOBOX_STYLE,
    "color": NOVAColor.TEXT_SECONDARY.color,
}
INPUT_STYLE = {
    **FIELD_STYLE,
    **TOOLTIP_RESET,
    "color": NOVAColor.TEXT_SECONDARY.color,
}

#: The command list sits on its section with no background of its own. Its rows
#: draw the selection themselves (PoseDelegate.selected_item), so the TreeView's
#: own selected colour is clear.
_CLEAR_SELECTION = {
    "background_color": NOVAColor.SURFACE_TRANSPARENT.color,
    "border_color": NOVAColor.SURFACE_TRANSPARENT.color,
    "border_width": 0,
}
COMMAND_TABLE_STYLE = {
    **TREEVIEW_STYLE,
    "TreeView": {"background_color": NOVAColor.SURFACE_TRANSPARENT.color},
    "TreeView.Item:selected": _CLEAR_SELECTION,
    "TreeView.Row:selected": _CLEAR_SELECTION,
}


#: Button padding. The frame's 10 and 8 leave no room for the default text size
#: in its 30 and 24 px buttons.
_LARGE_BUTTON_PADDING = 6
_BUTTON_PADDING = 4


def _button_style(
    background: NOVAColor, hover: NOVAColor, text: NOVAColor, pad: int
) -> dict:
    return {
        "Button": {
            "background_color": background.color,
            "border_radius": CORNER_RADIUS,
            "padding": pad,
        },
        "Button.Label": {"color": text.color},
        "Button:hovered": {"background_color": hover.color},
        **BUTTON_DISABLED_STYLE,
        **TOOLTIP_RESET,
    }


#: Load and Create Routine.
LARGE_PRIMARY_BUTTON_STYLE = _button_style(
    NOVAColor.PRIMARY_MAIN,
    NOVAColor.PRIMARY_DARK,
    NOVAColor.PRIMARY_CONTRAST_TEXT,
    _LARGE_BUTTON_PADDING,
)
LARGE_SECONDARY_BUTTON_STYLE = _button_style(
    NOVAColor.SECONDARY_TONAL,
    NOVAColor.SURFACE_OVERLAY_HOVER,
    NOVAColor.SECONDARY_CONTRAST_TEXT,
    _LARGE_BUTTON_PADDING,
)
#: The buttons inside a routine: Add Command, Edit, Move to.
PRIMARY_BUTTON_STYLE = _button_style(
    NOVAColor.PRIMARY_MAIN,
    NOVAColor.PRIMARY_DARK,
    NOVAColor.PRIMARY_CONTRAST_TEXT,
    _BUTTON_PADDING,
)
SECONDARY_BUTTON_STYLE = _button_style(
    NOVAColor.SECONDARY_TONAL,
    NOVAColor.SURFACE_OVERLAY_HOVER,
    NOVAColor.SECONDARY_CONTRAST_TEXT,
    _BUTTON_PADDING,
)


@contextmanager
def general_row(label: str, tooltip: str | None = None) -> Iterator[None]:
    """A General Settings row: a fixed label column and a field that takes the
    rest of the row. The ``with`` body builds the field."""
    with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
        ui.Spacer(width=GENERAL_ROW_INSET)
        _row_label(label, tooltip, width=GENERAL_LABEL_WIDTH)
        ui.Spacer(width=GENERAL_LABEL_GAP)
        with ui.VStack():
            ui.Spacer()
            with ui.VStack(height=0):
                yield
            ui.Spacer()
        ui.Spacer(width=GENERAL_ROW_INSET)


@contextmanager
def table_row(
    label: str, tooltip: str | None = None, info: bool = False
) -> Iterator[None]:
    """A row of the planning and rendering settings: the label behind an empty
    expander slot on the left, the controls on the right, as wide as they are.

    *info* adds the info icon the design puts behind labels whose tooltip
    explains more than the name.
    """
    with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
        ui.Spacer(width=TABLE_PADDING + EXPANDER_SLOT + ROW_ICON_GAP)
        _row_label(label, tooltip, width=0)
        if info:
            ui.Spacer(width=ROW_ICON_GAP)
            with ui.VStack(width=POSE_ICON_SIZE):
                ui.Spacer()
                ui.Image(
                    get_icon("info.svg"),
                    width=POSE_ICON_SIZE,
                    height=POSE_ICON_SIZE,
                    tooltip_fn=(lambda t=tooltip: build_tooltip(t))
                    if tooltip
                    else None,
                    style={"color": NOVAColor.ACTION_ACTIVE.color, **TOOLTIP_RESET},
                )
                ui.Spacer()
        ui.Spacer()
        with ui.VStack(width=0):
            ui.Spacer()
            with ui.HStack(width=0, height=0, spacing=ROW_GAP):
                yield
            ui.Spacer()
        ui.Spacer(width=TABLE_PADDING)


def _row_label(label: str, tooltip: str | None, width: int) -> None:
    kwargs = {
        "width": width,
        "alignment": ui.Alignment.LEFT_CENTER,
        "style": LABEL_STYLE,
    }
    if tooltip:
        kwargs["tooltip_fn"] = lambda t=tooltip: build_tooltip(t)
    ui.Label(label, **kwargs)


def checkbox_slot(model: ui.AbstractValueModel | None = None) -> ui.CheckBox:
    """The design's checkbox: a small box centred in a 20 px square."""
    from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox

    with ui.ZStack(width=CHECKBOX_SLOT, height=CHECKBOX_SLOT):
        with ui.VStack():
            ui.Spacer()
            with ui.HStack(height=0):
                ui.Spacer()
                checkbox = styled_checkbox(
                    model=model, width=CHECKBOX_SIZE, height=CHECKBOX_SIZE
                )
                ui.Spacer()
            ui.Spacer()
    return checkbox


#: How the planning settings lay out their fields: as table rows with fixed
#: width fields.
SETTINGS_FORM_LOOK = FormLook(
    row=table_row,
    field_height=CONTROL_HEIGHT,
    field_width=FIELD_WIDTH,
    combo_style=COMBO_STYLE,
    field_style=INPUT_STYLE,
    hint_style=DISABLED_LABEL_STYLE,
    checkbox=checkbox_slot,
)

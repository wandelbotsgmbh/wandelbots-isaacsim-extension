import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import CORNER_RADIUS


def inset_box() -> None:
    """The darker surface a tree or a log sits on inside its card or dialog.

    Draw it first inside a ``ui.ZStack``; the content goes on top.
    """
    ui.Rectangle(
        style={
            "background_color": NOVAColor.TREEVIEW_BACKGROUND.color,
            "border_radius": CORNER_RADIUS,
        }
    )

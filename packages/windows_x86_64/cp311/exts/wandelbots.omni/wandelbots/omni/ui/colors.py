"""Colours of the Wandelbots NOVA design system, as omni.ui wants them.

Every value comes from the ``wandelbots-design-tokens`` package, theme
``simulation``: the palette the design department maintains for Isaac Sim,
generated from the same Figma source as the web tokens. The token descriptions
in that package carry the usage rule per colour ("In IsaacSim: ..."); the
member names below keep the roles this extension has always used, so a widget
reads the same name while the value follows the design system. Never add a
hand-picked colour here: ask design for a token.
"""

from collections.abc import Mapping
from enum import Enum

import omni.ui as ui
from wandelbots_design_tokens import DARK, THEMES, as_mapping

ColorRGBA = list[float]

_SIMULATION: Mapping[str, str] = as_mapping(THEMES["simulation"])
_DARK: Mapping[str, str] = as_mapping(DARK)


def _token(name: str) -> str:
    return _SIMULATION[f"zero-gravity.{name}"]


def _primitive(name: str) -> str:
    """A step of the design system's colour scales, such as "indigo.300"."""
    return _SIMULATION[f"colors.{name}"]


def _dark_token(name: str) -> str:
    """A NOVA dark-theme value, for the few shades the simulation theme marks
    "no use" but this UI still needs, such as the pressed state of a primary
    button; the simulation theme ships them transparent or unparseable."""
    return _DARK[f"zero-gravity.{name}"]


def hex_to_float_array(hex_string: str) -> list[float]:
    hex_string = hex_string.lstrip("#")
    if len(hex_string) == 6:
        hex_string += "FF"
    r = int(hex_string[0:2], 16) / 255.0
    g = int(hex_string[2:4], 16) / 255.0
    b = int(hex_string[4:6], 16) / 255.0
    a = int(hex_string[6:8], 16) / 255.0
    return [r, g, b, a]


def float_array_to_hex(rgba: list[float]) -> str:
    if len(rgba) == 3:
        rgba = rgba + [1.0]
    r = int(rgba[0] * 255)
    g = int(rgba[1] * 255)
    b = int(rgba[2] * 255)
    a = int(rgba[3] * 255)
    return f"#{r:02X}{g:02X}{b:02X}{a:02X}"


class NOVAColor(Enum):
    """Colour palette namespace for NOVA UI components.

    Members that share a token are aliases of one another, which is what the
    design intends: the same role, the same colour.
    """

    # Text
    TEXT_PRIMARY_CONTRAST = _token("text.primary")
    TEXT_PRIMARY = _token("text.primary")
    TEXT_SECONDARY = _token("text.secondary")
    TEXT_DISABLED = _token("text.disabled")

    # Primary: the brand colour. Buttons, loading bar, active elements.
    PRIMARY_MAIN = _token("primary.main")
    PRIMARY_DARK = _dark_token("primary.dark")
    PRIMARY_LIGHT = _token("primary.light")
    PRIMARY_CONTRAST_TEXT = _token("primary.contrast")
    PRIMARY_HOVER = _token("primary.states.hover")
    PRIMARY_SELECTED = _token("primary.states.selected")
    PRIMARY_OUTLINE_BORDER = _token("primary.states.outlined-border")

    # Secondary: white-based accents for less prominent actions.
    SECONDARY_MAIN = _token("secondary.main")
    SECONDARY_DARK = _token("secondary.dark")
    SECONDARY_CONTRAST_TEXT = _token("secondary.contrast")
    SECONDARY_TONAL = _token("secondary.tonal")

    # Tertiary: the mint accent, used sparingly.
    TERTIARY_MAIN = _token("tertiary.main")
    TERTIARY_DARK = _token("tertiary.dark")
    TERTIARY_LIGHT = _token("tertiary.light")
    TERTIARY_CONTRAST_TEXT = _token("tertiary.contrast")

    # Error and the destructive actions that share its colour.
    ERROR_MAIN = _token("error.main")
    ERROR_DARK = _dark_token("error.dark")
    ERROR_LIGHT = _token("error.light")
    ERROR_CONTRAST_TEXT = _token("error.contrast")
    BUTTON_STOP = _token("error.main")
    DELETE_MAIN = _token("error.main")

    # Warning. Warning text in Isaac Sim is the light shade.
    WARNING_MAIN = _token("warning.main")
    WARNING_DARK = _dark_token("warning.dark")
    WARNING_LIGHT = _token("warning.light")
    WARNING_CONTRAST_TEXT = _token("warning.contrast")

    # Success.
    SUCCESS_MAIN = _token("success.main")
    SUCCESS_DARK = _token("success.dark")
    SUCCESS_LIGHT = _token("success.light")
    SUCCESS_CONTRAST_TEXT = _token("success.contrast")

    # Info. In Isaac Sim the light shade is the colour of neutral readouts
    # such as cycle times and of chart lines.
    INFO_LIGHT = _token("info.light")

    # One line per joint in the motion profile, in this order. The design system
    # has no chart palette, so these are its scale steps that read on
    # background.default: every neighbour pair stays apart for colour-blind
    # viewers and every pair of the first six for everyone. A seventh joint is
    # told from the others by its legend entry too.
    JOINT_SERIES_1 = _primitive("indigo.300")
    JOINT_SERIES_2 = _primitive("orange.900")
    JOINT_SERIES_3 = _primitive("purple.a400")
    JOINT_SERIES_4 = _primitive("green.800")
    JOINT_SERIES_5 = _primitive("blue.a700")
    JOINT_SERIES_6 = _primitive("teal.400")
    JOINT_SERIES_7 = _primitive("pink.600")

    # Action states: icon foregrounds and neutral overlays.
    ACTION_ACTIVE = _token("action.active")
    ACTION_HOVER = _token("action.hover")
    ACTION_SELECTED = _token("action.selected")
    ACTION_DISABLED = _token("action.disabled")
    ACTION_DISABLED_BACKGROUND = _token("action.disabled-background")
    ACTION_FOCUS = _token("common.white-states.focus")

    # Background layers. Isaac Sim stacks three interface layers on the
    # default background; the elevations above three are unused here.
    BACKGROUND_ELEVATION_0 = _token("background.paper-elevation-0")
    BACKGROUND_ELEVATION_1 = _token("background.paper-elevation-1")
    BACKGROUND_ELEVATION_2 = _token("background.paper-elevation-2")
    BACKGROUND_ELEVATION_3 = _token("background.paper-elevation-3")
    BACKGROUND_PAPER = _token("background.paper-elevation-1")
    BACKGROUND_DEFAULT = _token("background.paper-elevation-3")
    BACKGROUND_PAPER_DARK = _token("background.paper-elevation-0")

    # Header, dropdown body and menu body share the default background; the
    # dropdown button sits on elevation 0 and interfaces start on elevation 1.
    LAYER_DROPDOWN_BODY = _token("background.default")
    LAYER_DROPDOWN_WIDGET = _token("background.paper-elevation-0")
    LAYER_HEADER = _token("background.default")
    LAYER_BASE = _token("background.paper-elevation-1")

    # Collapsible section cards: header on elevation 0, body on elevation 2.
    COLLAPSIBLE_SECTION_HEADER = _token("background.paper-elevation-0")
    COLLAPSIBLE_SECTION_HEADER_HOVER = _token("background.default")
    COLLAPSIBLE_SECTION_BODY = _token("background.paper-elevation-2")
    COLLAPSIBLE_SECTION_HEADER_ICON = _token("action.active")

    # Item lists: rows tint with the neutral overlays.
    TREEVIEW_BACKGROUND = _token("background.default")
    TREEVIEW_SELECTED = _token("action.selected")
    TREEVIEW_HOVERED = _token("action.hover")

    # Tooltip popup.
    TOOLTIP_FILL = _token("components.tooltip.fill")
    TOOLTIP_BORDER = _token("divider")

    PROGRESS_BAR_BACKGROUND = _token("background.default")

    # Neutral overlays on top of a surface.
    SURFACE_OVERLAY = _token("action.hover")
    SURFACE_OVERLAY_HOVER = _token("components.chip.default-hover-fill")
    OVERLAY_LIGHT = _token("components.input.filled.enabled-fill")
    OVERLAY_DARK = _token("components.backdrop.fill")
    BUTTON_HOVER = _token("action.hover")

    # Fully transparent; not a colour choice, so no token.
    SURFACE_TRANSPARENT = "#FFFFFF00"

    COMMON_WHITE = "#FFFFFF"
    COMMON_BLACK = "#000000"

    DIVIDER = _token("divider")

    # Jogging panel axis colours. No tokens exist for them yet; ask design
    # before changing them.
    X_AXIS_BACKGROUND = "#D74238"
    X_AXIS_BORDER = "#D74238"
    X_AXIS_BUTTON_DEFAULT = "#F14D42"
    X_AXIS_BUTTON_PRESSED = "#8A2923"
    X_AXIS_BUTTON_HOVERED = "#F14D42"
    X_AXIS_BUTTON_DISABLED = "#F14D42"
    X_AXIS_COLOR = "#FFC6C6"
    Y_AXIS_BACKGROUND = "#14976C"
    Y_AXIS_BORDER = "#14976C"
    Y_AXIS_BUTTON_DEFAULT = "#1CBC87"
    Y_AXIS_BUTTON_PRESSED = "#0B593F"
    Y_AXIS_BUTTON_DISABLED = "#1CBC87"
    Y_AXIS_BUTTON_HOVERED = "#1CBC87"
    Y_AXIS_COLOR = "#D7FFF2"
    Z_AXIS_BACKGROUND = "#01579B"
    Z_AXIS_BORDER = "#01579B"
    Z_AXIS_BUTTON_DEFAULT = "#0288D1"
    Z_AXIS_BUTTON_PRESSED = "#024072"
    Z_AXIS_BUTTON_DISABLED = "#0288D1"
    Z_AXIS_BUTTON_HOVERED = "#0288D1"
    Z_AXIS_COLOR = "#D2EFFF"

    @property
    def color(self):
        """Get the ui.color object for this color."""
        return ui.color(self.value)

    @property
    def rgb(self) -> tuple[float, float, float]:
        """Red, green and blue as floats, for the color of a USD material."""
        red, green, blue, _alpha = hex_to_float_array(self.value)
        return red, green, blue

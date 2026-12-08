"""The colors of the safety zones and joint limits drawn in the viewport.

The safety zones start in the ISO 3864 safety colors, the joint limits in colors of
the Wandelbots design system. Each one can be changed in the Motion Group Inspector;
the choice is kept in the persistent settings, so it survives a restart and shows up
on the Preferences page.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Union

import carb.settings

from wandelbots.omni.ui.colors import NOVAColor, float_array_to_hex, hex_to_float_array
from wandelbots.omni.ui.preferences.settings_catalog import is_hex_color

__all__ = [
    "ALERT_COLORS",
    "JOINT_ALLOWED",
    "JOINT_NEAR",
    "JOINT_PAST",
    "KEEP_IN",
    "KEEP_OUT",
    "KIND_COLORS",
    "MONITOR",
    "OVERLAY_COLORS",
    "OverlayColor",
    "SafetyColor",
    "overlay_color_rgb",
    "reset_overlay_colors",
    "save_overlay_color",
    "ZONE_ENTERED",
    "ZONE_VIOLATED",
]

_SETTINGS_ROOT = "/persistent/exts/wandelbots.omni"


class SafetyColor(Enum):
    """The ISO 3864 safety colors, as the RAL signal colors that print them."""

    # RAL 1003: caution.
    SIGNAL_YELLOW = "#E8BF28"
    # RAL 2010: warning, as at machines.
    SIGNAL_ORANGE = "#CB6119"
    # RAL 3001: prohibition and stop.
    SIGNAL_RED = "#A1262D"
    # RAL 5005: mandatory action.
    SIGNAL_BLUE = "#004873"

    @property
    def rgb(self) -> tuple[float, float, float]:
        red, green, blue, _alpha = hex_to_float_array(self.value)
        return red, green, blue


@dataclass(frozen=True)
class OverlayColor:
    """One color the viewport overlays can be painted in."""

    key: str
    label: str
    description: str
    default: Union[NOVAColor, SafetyColor]
    # Defaults of earlier versions, as "#RRGGBB". Kit saved them like a choice, so
    # they are told apart from a color the user picked by their value.
    earlier_defaults: tuple[str, ...] = ()

    @property
    def setting_path(self) -> str:
        # The key ends in "color", which is how the Preferences page knows to
        # offer a color picker for it.
        return f"{_SETTINGS_ROOT}/{self.key}"


KEEP_OUT = OverlayColor(
    "safety_zones/keep_out_color",
    "Keep-out zone",
    "The robot must not enter it.",
    SafetyColor.SIGNAL_RED,
    earlier_defaults=("#EF5350",),
)
KEEP_IN = OverlayColor(
    "safety_zones/keep_in_color",
    "Keep-in zone",
    "The robot must not leave it, for example the boundary of the cell.",
    SafetyColor.SIGNAL_BLUE,
    earlier_defaults=("#8E56FC",),
)
MONITOR = OverlayColor(
    "safety_zones/monitor_color",
    "Monitoring zone",
    "The controller only reports it and does not stop the robot.",
    SafetyColor.SIGNAL_YELLOW,
    earlier_defaults=("#FFAB40",),
)
JOINT_ALLOWED = OverlayColor(
    "joint_limits/allowed_color",
    "Joint range",
    "Where the joint may move.",
    NOVAColor.SUCCESS_MAIN,
)
ZONE_ENTERED = OverlayColor(
    "safety_zones/entered_color",
    "Zone entered",
    "A monitoring zone the robot is in.",
    SafetyColor.SIGNAL_ORANGE,
    earlier_defaults=("#FF9100",),
)
ZONE_VIOLATED = OverlayColor(
    "safety_zones/violated_color",
    "Zone violated",
    "The robot is in a keep-out zone, or outside a keep-in zone.",
    SafetyColor.SIGNAL_RED,
    earlier_defaults=("#E53935",),
)
JOINT_NEAR = OverlayColor(
    "joint_limits/near_color",
    "Near the limit",
    "The joint is within 5 % of its range from a limit.",
    NOVAColor.WARNING_MAIN,
)
JOINT_PAST = OverlayColor(
    "joint_limits/past_color",
    "Past the limit",
    "The joint is outside the range NOVA plans with.",
    NOVAColor.ERROR_MAIN,
)
# What each overlay is made of; no two of these may look alike.
KIND_COLORS = (KEEP_OUT, KEEP_IN, MONITOR, JOINT_ALLOWED)
# The colors an overlay turns into while the robot is in or near it. They
# deliberately sit close to the color they replace: they are told apart by the
# glow and the opacity, and by being the only ones that change.
ALERT_COLORS = (ZONE_ENTERED, ZONE_VIOLATED, JOINT_NEAR, JOINT_PAST)
OVERLAY_COLORS = KIND_COLORS + ALERT_COLORS


def overlay_color_rgb(color: OverlayColor) -> tuple[float, float, float]:
    """The chosen color, or the default while none is saved."""
    stored = carb.settings.get_settings().get_as_string(color.setting_path)
    if not stored or not is_hex_color(stored):
        return color.default.rgb
    red, green, blue, _alpha = hex_to_float_array(stored)
    return red, green, blue


def save_overlay_color(color: OverlayColor, rgb: tuple[float, float, float]) -> None:
    carb.settings.get_settings().set_string(
        color.setting_path, float_array_to_hex([*rgb, 1.0])
    )


def reset_overlay_colors() -> None:
    for color in OVERLAY_COLORS:
        save_overlay_color(color, color.default.rgb)

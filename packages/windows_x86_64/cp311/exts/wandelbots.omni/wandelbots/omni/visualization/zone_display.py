"""How the safety zones are drawn: transparent blocks, a wireframe or both.

The choice is one persistent setting for every zone set in the stage. It is a
string, so the Preferences page can offer it as a combo box.
"""

from __future__ import annotations

import enum

import carb.settings

__all__ = [
    "ZONE_DISPLAY_LABELS",
    "ZONE_DISPLAY_SETTING",
    "ZoneDisplay",
    "parse_zone_display",
    "save_zone_display",
    "zone_display",
]

ZONE_DISPLAY_SETTING = "/persistent/exts/wandelbots.omni/safety_zones/display_mode"


class ZoneDisplay(enum.Enum):
    SOLID = "solid"
    WIREFRAME = "wireframe"
    BOTH = "both"

    @property
    def shows_solid(self) -> bool:
        return self is not ZoneDisplay.WIREFRAME

    @property
    def shows_wire(self) -> bool:
        return self is not ZoneDisplay.SOLID


ZONE_DISPLAY_LABELS = {
    ZoneDisplay.SOLID: "Transparent blocks",
    ZoneDisplay.WIREFRAME: "Wireframe",
    ZoneDisplay.BOTH: "Both",
}


def parse_zone_display(value: object) -> ZoneDisplay:
    """The mode a stored name stands for; anything else is transparent blocks,
    the way zones were always drawn."""
    if not isinstance(value, str):
        return ZoneDisplay.SOLID
    try:
        return ZoneDisplay(value.strip().lower())
    except ValueError:
        return ZoneDisplay.SOLID


def zone_display() -> ZoneDisplay:
    return parse_zone_display(
        carb.settings.get_settings().get_as_string(ZONE_DISPLAY_SETTING)
    )


def save_zone_display(mode: ZoneDisplay) -> None:
    carb.settings.get_settings().set_string(ZONE_DISPLAY_SETTING, mode.value)

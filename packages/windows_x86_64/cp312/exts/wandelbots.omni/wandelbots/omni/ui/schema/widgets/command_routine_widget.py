"""The Property window section of a command routine prim."""

from __future__ import annotations

from omni.kit.property.usd.usd_property_widget import UsdPropertyUiEntry
from pxr import Usd

from wandelbots.omni.ui.schema.widgets.placeholders import with_placeholder
from wandelbots.omni.ui.schema.widgets.prim_section import PrimSection

from wandelbots.omni.usd.command_routine_properties import (
    DESCRIPTION_ATTRIBUTE,
    NAMESPACE,
    ROUTINE_DISPLAY_NAMES,
    is_routine_prim,
)

TITLE = "Command Routine"
_ORDER = {name: index for index, name in enumerate(ROUTINE_DISPLAY_NAMES)}


def property_display_name(prop_name: str) -> str:
    """What the section calls a routine property; one it does not know keeps its
    name without the namespace."""
    if prop_name in ROUTINE_DISPLAY_NAMES:
        return ROUTINE_DISPLAY_NAMES[prop_name]
    return prop_name.removeprefix(NAMESPACE)


def property_order(prop_name: str) -> tuple[int, str]:
    """The known properties in the order of ROUTINE_DISPLAY_NAMES, then the rest by
    name."""
    return (_ORDER.get(prop_name, len(_ORDER)), prop_name)


class CommandRoutinePropertiesWidget(PrimSection):
    """The routine's own properties, under readable names.

    A routine prim carries no applied API, so unlike the schema sections this one is
    chosen by the routine's properties. The names are only shown, never written to the
    prim: selecting a routine must not change the stage.
    """

    def __init__(self) -> None:
        super().__init__(TITLE, collapsed=False)

    def shows(self, prim: Usd.Prim | None) -> bool:
        return is_routine_prim(prim)

    def _filter_props_to_build(self, props: list[Usd.Property]) -> list[Usd.Property]:
        return [prop for prop in props if prop.GetName().startswith(NAMESPACE)]

    def _get_shared_properties_from_selected_prims(
        self, anchor_prim: Usd.Prim
    ) -> list[UsdPropertyUiEntry] | None:
        return with_placeholder(
            super()._get_shared_properties_from_selected_prims(anchor_prim),
            DESCRIPTION_ATTRIBUTE,
        )

    def _customize_props_layout(
        self, props: list[UsdPropertyUiEntry]
    ) -> list[UsdPropertyUiEntry]:
        for prop in props:
            prop.override_display_name(property_display_name(prop.prop_name))
        return sorted(props, key=lambda prop: property_order(prop.prop_name))

"""Fields the Property window shows before their property exists."""

from __future__ import annotations

from omni.kit.property.usd.usd_property_widget import UsdPropertyUiEntry
from pxr import Sdf, Usd


def text_placeholder(prop_name: str) -> UsdPropertyUiEntry:
    """An empty text field for *prop_name*.

    Kit creates the attribute on the first edit, so selecting the prim leaves the
    stage as it is.
    """
    return UsdPropertyUiEntry(
        prop_name,
        "",
        {Sdf.PrimSpec.TypeNameKey: "string", "customData": {"default": ""}},
        Usd.Attribute,
    )


def with_placeholder(
    props: list[UsdPropertyUiEntry] | None, prop_name: str
) -> list[UsdPropertyUiEntry] | None:
    """*props* with an empty field for *prop_name* when the prim lacks it.

    Kit builds nothing for a prim without a matching property, so the field has to
    be added to the shared properties, before the layout is customised.
    """
    if props is None:
        return None
    if any(prop.prop_name == prop_name for prop in props):
        return props
    return [*props, text_placeholder(prop_name)]

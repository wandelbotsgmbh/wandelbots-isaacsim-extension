"""Showing and hiding the overlays without touching what the user hid around them."""

from __future__ import annotations

from pxr import Usd, UsdGeom

__all__ = ["set_own_visibility"]


def set_own_visibility(prim: Usd.Prim, visible: bool) -> None:
    """Set the visibility of *prim* itself and nothing above it.

    ``Imageable.MakeVisible`` also makes every invisible ancestor visible, which
    would bring back a robot or an overlay group the user hid. The attribute is
    written only when it differs, so a prim that is already right causes no edit.
    """
    attribute = UsdGeom.Imageable(prim).GetVisibilityAttr()
    wanted = UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible
    if attribute.Get() != wanted:
        attribute.Set(wanted)

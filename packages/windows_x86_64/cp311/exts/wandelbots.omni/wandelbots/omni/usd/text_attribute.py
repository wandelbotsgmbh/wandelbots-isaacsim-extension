"""Text attributes the extension writes on prims, such as a description."""

from __future__ import annotations

from pxr import Sdf, Usd


def get_text(prim: Usd.Prim | None, name: str) -> str | None:
    """The text *prim* holds in *name*: None when it was never written, "" when it
    was cleared."""
    if prim is None or not prim.IsValid():
        return None
    attribute = prim.GetAttribute(name)
    if not attribute or not attribute.HasAuthoredValue():
        return None
    return str(attribute.Get() or "")


def set_text(prim: Usd.Prim | None, name: str, text: str | None) -> None:
    """Write *text* to *name*; None or an empty text removes the attribute."""
    if prim is None or not prim.IsValid():
        return
    if not text:
        prim.RemoveProperty(name)
        return
    prim.CreateAttribute(name, Sdf.ValueTypeNames.String, custom=True).Set(text)

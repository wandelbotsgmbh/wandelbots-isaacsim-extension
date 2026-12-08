"""Helper geometry the overlays draw must not darken the scene it explains."""

from __future__ import annotations

from pxr import Sdf, Usd, UsdGeom

__all__ = ["disable_shadow_casting"]

_DO_NOT_CAST_SHADOWS = "doNotCastShadows"


def disable_shadow_casting(root: Usd.Prim) -> None:
    """Keep *root* and every gprim below it out of the shadows RTX casts.

    A translucent zone or ring would otherwise lay a shadow on the floor and on
    the robot it surrounds. Applying it to a whole subtree also reaches the prims
    an earlier draw left in the stage and a redraw reuses.
    """
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        primvar = UsdGeom.PrimvarsAPI(prim).CreatePrimvar(
            _DO_NOT_CAST_SHADOWS, Sdf.ValueTypeNames.Bool, UsdGeom.Tokens.constant
        )
        primvar.Set(True)

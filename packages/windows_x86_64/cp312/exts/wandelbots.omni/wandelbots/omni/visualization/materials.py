"""Translucent materials for the helper geometry drawn around a robot."""

from __future__ import annotations

from pxr import Gf, Sdf, Usd, UsdShade

__all__ = [
    "define_translucent_material",
    "linear_rgb",
    "set_translucent_material_color",
]

_SRGB_THRESHOLD = 0.04045


def linear_rgb(color: tuple[float, float, float]) -> tuple[float, float, float]:
    """The linear-light color of an sRGB color.

    Design system colors are sRGB, a material's color is linear. Used as they
    are, they render washed out: a red of (0.94, 0.33, 0.31) shows as pink.
    """
    red, green, blue = (
        value / 12.92 if value <= _SRGB_THRESHOLD else ((value + 0.055) / 1.055) ** 2.4
        for value in color
    )
    return red, green, blue


def define_translucent_material(
    stage: Usd.Stage,
    path: str,
    color: tuple[float, float, float],
    opacity: float,
    glow: float = 0.0,
) -> UsdShade.Material:
    """A translucent material of one color; *glow* above zero makes it emit that
    color too, so it stands out against a lit scene."""
    color = linear_rgb(color)
    material = UsdShade.Material.Define(stage, path)
    # RTX renders the MDL; other renderers fall back to the preview surface.
    mdl = UsdShade.Shader.Define(stage, f"{path}/OmniPBR")
    mdl.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    mdl.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    mdl.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(*color)
    )
    mdl.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
    mdl.CreateInput("opacity_constant", Sdf.ValueTypeNames.Float).Set(opacity)
    if glow > 0.0:
        mdl.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(True)
        mdl.CreateInput("emissive_color", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*color)
        )
        mdl.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(glow)
    material.CreateSurfaceOutput("mdl").ConnectToSource(mdl.ConnectableAPI(), "out")

    preview = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    preview.CreateIdAttr("UsdPreviewSurface")
    preview.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(*color)
    )
    preview.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    if glow > 0.0:
        preview.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*color)
        )
    material.CreateSurfaceOutput().ConnectToSource(preview.ConnectableAPI(), "surface")
    return material


def set_translucent_material_color(
    stage: Usd.Stage, path: str, color: tuple[float, float, float]
) -> None:
    """Repaint a material made by ``define_translucent_material``. A material
    the stage does not have, as in a stage saved by an earlier version, is
    skipped."""
    color = linear_rgb(color)
    for shader_name, input_name in (
        ("OmniPBR", "inputs:diffuse_color_constant"),
        ("OmniPBR", "inputs:emissive_color"),
        ("PreviewSurface", "inputs:diffuseColor"),
        ("PreviewSurface", "inputs:emissiveColor"),
    ):
        shader = stage.GetPrimAtPath(f"{path}/{shader_name}")
        if not shader:
            continue
        attribute = shader.GetAttribute(input_name)
        if attribute:
            attribute.Set(Gf.Vec3f(*color))

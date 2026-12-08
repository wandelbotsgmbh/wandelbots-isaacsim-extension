"""Legend card of the Motion Group Inspector: what each color in the viewport
means, and a picker to change it."""

from __future__ import annotations

from typing import Optional

import omni.ui as ui
import omni.usd

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.form_row import message_row
from wandelbots.omni.ui.wb_theme import (
    BUTTON_HEIGHT,
    BUTTON_STYLE,
    FORM_HEADER_GAP,
    FORM_SIDE_MARGIN,
    SPACING_MD,
    SPACING_SM,
    TOOLTIP_RESET,
    build_tooltip,
)
from wandelbots.omni.visualization.joint_limits import recolor_joint_limits
from wandelbots.omni.visualization.overlay_colors import (
    JOINT_ALLOWED,
    JOINT_NEAR,
    JOINT_PAST,
    KEEP_IN,
    KEEP_OUT,
    MONITOR,
    ZONE_ENTERED,
    ZONE_VIOLATED,
    OverlayColor,
    overlay_color_rgb,
    reset_overlay_colors,
    save_overlay_color,
)
from wandelbots.omni.visualization.safety_zones import recolor_safety_zones

__all__ = ["LegendSection"]

_LEGEND_ROW_HEIGHT = 26
_SWATCH_WIDTH = 44
_SWATCH_HEIGHT = 18
_GROUP_TITLE_HEIGHT = 22
# The colors by what they paint, in the order the legend lists them.
_GROUPS = (
    ("Safety zones", (KEEP_OUT, KEEP_IN, MONITOR, ZONE_ENTERED, ZONE_VIOLATED)),
    ("Joint limits", (JOINT_ALLOWED, JOINT_NEAR, JOINT_PAST)),
)


class LegendSection:
    """Every color of the overlays, drawn as a swatch you can click to change."""

    def __init__(self, collapsed: bool = False) -> None:
        self._swatches: dict[str, ui.ColorWidget] = {}
        self._group_titles: list[str] = []
        self._color_labels: list[str] = []
        self._section = CollapsibleSection("Legend", collapsed=collapsed)
        with self._section.body:
            self._frame = ui.Frame(height=0)
        self._frame.set_build_fn(weak_cb(self, "_build_body"))

    @property
    def group_titles(self) -> list[str]:
        """The titles of the groups the legend lists, in order."""
        return list(self._group_titles)

    @property
    def color_labels(self) -> list[str]:
        """The label of every color the legend lists, in order."""
        return list(self._color_labels)

    @property
    def collapsed(self) -> bool:
        return self._section.collapsed

    def set_color(self, color: OverlayColor, rgb: tuple[float, float, float]) -> None:
        """Keep *rgb* as the color and repaint what is drawn in it."""
        save_overlay_color(color, rgb)
        self._repaint()

    def reset(self) -> None:
        """Return every color to the Wandelbots design system."""
        reset_overlay_colors()
        self._repaint()
        self._frame.rebuild()

    def _repaint(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        recolor_safety_zones(stage)
        recolor_joint_limits(stage)

    def _build_body(self) -> None:
        self._swatches = {}
        self._group_titles = []
        self._color_labels = []
        with ui.VStack(height=0, spacing=SPACING_SM):
            ui.Spacer(height=FORM_HEADER_GAP)
            for title, colors in _GROUPS:
                self._build_group_title(title)
                for color in colors:
                    self._build_row(color)
            ui.Spacer(height=SPACING_SM)
            message_row(
                "Click a color to change it. The colors are kept in the settings.",
                NOVAColor.TEXT_SECONDARY.color,
            )
            with ui.HStack(height=BUTTON_HEIGHT, spacing=SPACING_MD):
                ui.Spacer(width=ui.Fraction(1))
                ui.Button(
                    "Reset colors",
                    width=0,
                    height=BUTTON_HEIGHT,
                    style=BUTTON_STYLE,
                    tooltip="Use the Wandelbots design system colors again",
                    clicked_fn=weak_cb(self, "reset"),
                )
                ui.Spacer(width=FORM_SIDE_MARGIN)
            ui.Spacer(height=SPACING_MD)

    def _build_group_title(self, title: str) -> None:
        self._group_titles.append(title)
        with ui.HStack(height=_GROUP_TITLE_HEIGHT):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            ui.Label(
                title,
                alignment=ui.Alignment.LEFT_BOTTOM,
                style={"color": NOVAColor.TEXT_SECONDARY.color},
            )

    def _build_row(self, color: OverlayColor) -> None:
        self._color_labels.append(color.label)
        with ui.HStack(height=_LEGEND_ROW_HEIGHT, spacing=SPACING_MD):
            ui.Spacer(width=FORM_SIDE_MARGIN - SPACING_MD)
            swatch = ui.ColorWidget(
                *overlay_color_rgb(color),
                width=_SWATCH_WIDTH,
                height=_SWATCH_HEIGHT,
                tooltip=f"Change the color of {color.label.lower()}",
            )
            swatch.model.add_end_edit_fn(
                weak_cb(self, "_on_color_edited", color, swatch)
            )
            self._swatches[color.key] = swatch
            ui.Label(
                color.label,
                width=ui.Fraction(1),
                style=TOOLTIP_RESET,
                tooltip_fn=lambda text=color.description: build_tooltip(text),
            )
            ui.Spacer(width=FORM_SIDE_MARGIN - SPACING_MD)

    def _on_color_edited(
        self,
        color: OverlayColor,
        swatch: ui.ColorWidget,
        _model: Optional[ui.AbstractItemModel] = None,
        _item: Optional[ui.AbstractItem] = None,
    ) -> None:
        children = swatch.model.get_item_children()
        red, green, blue = (
            swatch.model.get_item_value_model(child).get_value_as_float()
            for child in children[:3]
        )
        self.set_color(color, (red, green, blue))

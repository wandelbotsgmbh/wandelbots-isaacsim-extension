"""Collapsible rendering/visualization settings panel for command routine planner.

Groups everything that only affects how the trajectory is *drawn* - colors,
velocity coloring, and the reference-frame/mounting-offset adjustments used to
correct the visualization when the robot is mounted on an external axis. None
of these affect the planned motion.
"""

from __future__ import annotations

import weakref
from typing import Callable

import carb
import carb.settings
import omni.ui as ui
import omni.usd
from pxr import Usd, UsdGeom

import wandelbots.omni.ui.colors as color_utils
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CARD_PADDING,
    CHECKBOX_SLOT,
    FIELD_WIDTH,
    ROW_GAP,
    TABLE_PADDING,
    TICK_TEXT_SIZE,
    checkbox_slot,
    table_row,
)
from wandelbots.omni.ui.wb_theme import SPACING_XS
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.coordinates_input import (
    CoordinateInputFieldModel,
    CoordinatesInput,
)
from wandelbots.omni.ui.widgets.prim_picker import (
    PrimPicker,
    PrimPickerDialogProperties,
)
from wandelbots.omni.ui.widgets.section_divider import section_divider
from wandelbots.omni.utils.teaching import CARB_SETTINGS_PREFIX

# The overlay setting is hex RGBA; the section only edits the color.
_OVERLAY_ALPHA = 0.3
CARB_OVERLAY_COLOR = f"{CARB_SETTINGS_PREFIX}/overlay_color"
_LEGEND_LABEL_STYLE = {
    "color": NOVAColor.TEXT_DISABLED.color,
    "font_size": TICK_TEXT_SIZE,
}
#: The controls of a row with a checkbox or swatch in front of its field.
_CONTROLS_WIDTH = CHECKBOX_SLOT + ROW_GAP + FIELD_WIDTH
_SWATCH_STYLE = {"border_radius": 2}
_VISUALIZATION_ONLY = "Visualization only - the planned motion is unchanged."


class RenderingSettingsSection:
    """Collapsible settings widget for trajectory colors and visualization-only
    pose adjustments (reference frame, mounting offset)."""

    def __init__(
        self,
        overlay_color: list[float] | None = None,
        trajectory_color: list[float] | None = None,
        velocity_coloring: bool = False,
        reference_frame_path: str | None = None,
        mounting_offset: list[float] | None = None,
        mounting_rotation: list[float] | None = None,
        on_setting_changed: Callable[[str, object], None] | None = None,
    ) -> None:
        self.overlay_color = overlay_color or self._read_overlay_color_from_carb()
        self.trajectory_color = trajectory_color or [0.808, 0.0, 0.345]
        self.velocity_coloring = velocity_coloring
        #: mm/s the velocity coloring shows as full green; None until a plan is shown.
        self.legend_top_speed: float | None = None
        self.reference_frame_path = reference_frame_path
        self.mounting_offset = (
            [float(v) for v in mounting_offset]
            if mounting_offset and len(mounting_offset) == 3
            else [0.0, 0.0, 0.0]
        )
        self.mounting_rotation = (
            [float(v) for v in mounting_rotation]
            if mounting_rotation and len(mounting_rotation) == 3
            else [0.0, 0.0, 0.0]
        )
        self._on_setting_changed = on_setting_changed
        self._loading = False

        self._velocity_coloring_checkbox: ui.CheckBox | None = None
        self._velocity_legend: ui.VStack | None = None
        self._velocity_legend_max_label: ui.Label | None = None
        self._reference_frame_picker: PrimPicker | None = None
        self._reference_frame_frame: ui.Frame | None = None
        self._mounting_offset_frame: ui.Frame | None = None
        self._mounting_rotation_frame: ui.Frame | None = None

        # Persistent X/Y/Z models so set_mounting_offset()/set_mounting_rotation()
        # can update the fields after they've been built.
        self._mounting_offset_models: list[ui.SimpleFloatModel] = [
            ui.SimpleFloatModel(SceneUtils.millimeters_to_stage_value(v))
            for v in self.mounting_offset
        ]
        for axis_idx, model in enumerate(self._mounting_offset_models):
            model.add_value_changed_fn(
                lambda m, i=axis_idx, ws=weakref.ref(self): (
                    ws()._on_offset_changed(i, m.get_value_as_float()) if ws() else None
                )
            )
        self._mounting_rotation_models: list[ui.SimpleFloatModel] = [
            ui.SimpleFloatModel(v) for v in self.mounting_rotation
        ]
        for axis_idx, model in enumerate(self._mounting_rotation_models):
            model.add_value_changed_fn(
                lambda m, i=axis_idx, ws=weakref.ref(self): (
                    ws()._on_rotation_changed(i, m.get_value_as_float())
                    if ws()
                    else None
                )
            )

    def build(self) -> None:
        self._section = CollapsibleSection(
            "Rendering Settings",
            collapsed=True,
            card_padding=CARD_PADDING,
            margin=0,
            header_color=NOVAColor.BACKGROUND_ELEVATION_3,
        )
        with self._section.body:
            ui.Spacer(height=TABLE_PADDING)
            with ui.VStack(spacing=ROW_GAP, height=0):
                self._build_overlay_color_row()
                self._build_trajectory_color_row()
                self._build_velocity_coloring_row()
                self._build_velocity_legend_row()
                section_divider(inset=TABLE_PADDING)
                # Where the curve is drawn; the curve follows each change at once.
                self._build_reference_frame_row()
                self._build_mounting_offset_row()
                self._build_mounting_rotation_row()
            ui.Spacer(height=TABLE_PADDING)

    def set_legend_top_speed(self, speed: float | None) -> None:
        """The speed the shown plan colors full green, from its motion profile;
        None, without a plan, labels the top "max"."""
        self.legend_top_speed = speed if speed is not None and speed > 0 else None
        if self._velocity_legend_max_label:
            self._velocity_legend_max_label.text = self._velocity_legend_max_text()

    def set_reference_frame(self, path: str | None) -> None:
        self.reference_frame_path = path or None

    def set_mounting_offset(self, offset: list[float] | None) -> None:
        if offset and len(offset) == 3:
            self.mounting_offset = [float(v) for v in offset]
            # Loading a routine is no edit: the fields follow without a notice.
            self._loading = True
            for model, value in zip(self._mounting_offset_models, self.mounting_offset):
                model.set_value(SceneUtils.millimeters_to_stage_value(value))
            self._loading = False

    def set_mounting_rotation(self, rotation: list[float] | None) -> None:
        if rotation and len(rotation) == 3:
            self.mounting_rotation = [float(v) for v in rotation]
            self._loading = True
            for model, value in zip(
                self._mounting_rotation_models, self.mounting_rotation
            ):
                model.set_value(value)
            self._loading = False

    def _notify(self, key: str, value: object) -> None:
        if self._on_setting_changed:
            self._on_setting_changed(key, value)

    def _build_overlay_color_row(self) -> None:
        with table_row(
            "Overlay Color", tooltip="Color of the robot overlay drawn at each pose."
        ):
            widget = self._build_color_widget(self.overlay_color)
        widget.model.add_end_edit_fn(
            lambda m, _item, ws=weakref.ref(self): (
                ws()._on_overlay_color_changed(m) if ws() else None
            )
        )

    @staticmethod
    def _build_color_widget(color: list[float]) -> ui.ColorWidget:
        widget = ui.ColorWidget(
            *color, width=CHECKBOX_SLOT, height=CHECKBOX_SLOT, style=_SWATCH_STYLE
        )
        ui.Spacer(width=FIELD_WIDTH)
        return widget

    @staticmethod
    def _read_rgb(model: ui.AbstractItemModel) -> list[float]:
        items = model.get_item_children()
        return [
            model.get_item_value_model(items[i]).get_value_as_float() for i in range(3)
        ]

    def _on_overlay_color_changed(self, model: ui.AbstractItemModel) -> None:
        self.overlay_color = self._read_rgb(model)
        hex_color = color_utils.float_array_to_hex(
            self.overlay_color + [_OVERLAY_ALPHA]
        )
        settings = carb.settings.get_settings()
        settings.set(CARB_OVERLAY_COLOR, hex_color)
        self._notify("overlay_color", self.overlay_color)

    def _build_trajectory_color_row(self) -> None:
        with table_row(
            "Trajectory Color",
            tooltip="Solid color of the trajectory curve when velocity coloring is off.",
        ):
            widget = self._build_color_widget(self.trajectory_color)
        widget.model.add_end_edit_fn(
            lambda m, _item, ws=weakref.ref(self): (
                ws()._on_trajectory_color_changed(m) if ws() else None
            )
        )

    def _on_trajectory_color_changed(self, model: ui.AbstractItemModel) -> None:
        self.trajectory_color = self._read_rgb(model)
        self._notify("trajectory_color", self.trajectory_color)

    def _build_velocity_coloring_row(self) -> None:
        with table_row(
            "Velocity Coloring",
            tooltip=(
                "Color the trajectory curve by TCP speed (green = fast, "
                "red = slow). When off, the solid Trajectory Color is used."
            ),
        ):
            self._velocity_coloring_checkbox = checkbox_slot()
            ui.Spacer(width=FIELD_WIDTH)
        self._velocity_coloring_checkbox.model.set_value(self.velocity_coloring)
        self._velocity_coloring_checkbox.model.add_value_changed_fn(
            lambda m, ws=weakref.ref(self): (
                ws()._on_velocity_coloring_toggled(m.get_value_as_bool())
                if ws()
                else None
            )
        )

    def _build_velocity_legend_row(self) -> None:
        # A red(slow)->green(fast) gradient matching the trajectory velocity overlay
        # (see planning_orchestrator.speeds_to_colors). Visible only when coloring is
        # on and aligned with the field column of the rows above.
        self._velocity_legend = ui.VStack(
            spacing=SPACING_XS, height=0, visible=self.velocity_coloring
        )
        with self._velocity_legend:
            with ui.HStack(height=10):
                ui.Spacer()
                steps = 16
                with ui.HStack(width=FIELD_WIDTH, spacing=0):
                    for step in range(steps):
                        t = step / (steps - 1)
                        ui.Rectangle(
                            style={"background_color": ui.color(1.0 - t, t, 0.0)}
                        )
                ui.Spacer(width=TABLE_PADDING)
            with ui.HStack(height=14):
                ui.Spacer()
                with ui.HStack(width=FIELD_WIDTH):
                    ui.Label(
                        "0",
                        alignment=ui.Alignment.LEFT_CENTER,
                        style=_LEGEND_LABEL_STYLE,
                    )
                    self._velocity_legend_max_label = ui.Label(
                        self._velocity_legend_max_text(),
                        alignment=ui.Alignment.RIGHT_CENTER,
                        style=_LEGEND_LABEL_STYLE,
                    )
                ui.Spacer(width=TABLE_PADDING)

    def _velocity_legend_max_text(self) -> str:
        if self.legend_top_speed is not None:
            return f"{self.legend_top_speed:.0f} mm/s"
        return "max"

    def _on_velocity_coloring_toggled(self, enabled: bool) -> None:
        self.velocity_coloring = enabled
        if self._velocity_legend:
            self._velocity_legend.visible = enabled
        self._notify("velocity_coloring", enabled)

    def _build_reference_frame_row(self) -> None:
        stage = omni.usd.get_context().get_stage()
        with table_row(
            "Reference Frame",
            tooltip=(
                "Prim the trajectory is drawn relative to (it follows this prim's "
                "transform). Leave empty to use the robot base. "
                f"{_VISUALIZATION_ONLY}"
            ),
        ):
            self._reference_frame_frame = ui.Frame(width=_CONTROLS_WIDTH)
            with self._reference_frame_frame:
                if stage:
                    self._reference_frame_picker = self._make_reference_picker(stage)

    def _make_reference_picker(self, stage: Usd.Stage) -> PrimPicker:
        ref_prim = (
            stage.GetPrimAtPath(self.reference_frame_path)
            if self.reference_frame_path
            else None
        )
        return PrimPicker(
            stage=stage,
            prim_picked_fn=self._on_reference_frame_picked,
            prim=ref_prim if (ref_prim and ref_prim.IsValid()) else None,
            dialog_properties=PrimPickerDialogProperties(
                title="Select Reference Frame",
                filter_fn=lambda p: bool(UsdGeom.Xformable(p)),
            ),
        )

    def _on_reference_frame_picked(self, prim: Usd.Prim | None) -> None:
        self.reference_frame_path = (
            prim.GetPath().pathString if (prim and prim.IsValid()) else None
        )
        self._notify("reference_frame", self.reference_frame_path)

    def _build_mounting_offset_row(self) -> None:
        unit = SceneUtils.get_unit_label()
        with table_row(
            f"Mounting Offset ({unit})",
            tooltip=(
                f"Translation XYZ ({unit}) to correct the trajectory's placement, e.g. "
                f"when the robot is mounted on an external axis. {_VISUALIZATION_ONLY}"
            ),
        ):
            self._mounting_offset_frame = ui.Frame(width=_CONTROLS_WIDTH, height=0)
            self._rebuild_mounting_offset_row()

    def _rebuild_mounting_offset_row(self) -> None:
        """Draw the inline colored X/Y/Z offset fields."""
        if self._mounting_offset_frame is None:
            return
        self._mounting_offset_frame.clear()
        with self._mounting_offset_frame:
            fields = [
                CoordinateInputFieldModel(
                    model=self._mounting_offset_models[i],
                    label=axis,
                    tooltip=f"{axis} offset ({SceneUtils.get_unit_label()})",
                )
                for i, axis in enumerate(("X", "Y", "Z"))
            ]
            CoordinatesInput(fields=fields)

    def _on_offset_changed(self, axis_idx: int, value: float) -> None:
        if 0 <= axis_idx < len(self.mounting_offset):
            # The field shows the stage unit; the offset is stored in mm.
            self.mounting_offset[axis_idx] = SceneUtils.value_to_millimeters(value)
            if not self._loading:
                self._notify("mounting", list(self.mounting_offset))

    def _build_mounting_rotation_row(self) -> None:
        with table_row(
            "Mounting Rotation (deg)",
            tooltip=(
                "Rotation XYZ (degrees, extrinsic) to correct the trajectory's "
                "orientation, e.g. when the robot's mount is rotated relative to "
                f"the reference frame. {_VISUALIZATION_ONLY}"
            ),
        ):
            self._mounting_rotation_frame = ui.Frame(width=_CONTROLS_WIDTH, height=0)
            self._rebuild_mounting_rotation_row()

    def _rebuild_mounting_rotation_row(self) -> None:
        """Draw the inline colored X/Y/Z rotation fields."""
        if self._mounting_rotation_frame is None:
            return
        self._mounting_rotation_frame.clear()
        with self._mounting_rotation_frame:
            fields = [
                CoordinateInputFieldModel(
                    model=self._mounting_rotation_models[i],
                    label=axis,
                    tooltip=f"{axis} rotation (deg)",
                    step=1.0,
                )
                for i, axis in enumerate(("X", "Y", "Z"))
            ]
            CoordinatesInput(fields=fields)

    def _on_rotation_changed(self, axis_idx: int, value: float) -> None:
        if 0 <= axis_idx < len(self.mounting_rotation):
            self.mounting_rotation[axis_idx] = value
            if not self._loading:
                self._notify("mounting", list(self.mounting_rotation))

    @staticmethod
    def _read_overlay_color_from_carb() -> list[float]:
        settings = carb.settings.get_settings()
        hex_color = settings.get_as_string(CARB_OVERLAY_COLOR)
        if hex_color:
            rgba = color_utils.hex_to_float_array(hex_color)
            return rgba[:3]
        return [0.4, 1.0, 0.4]

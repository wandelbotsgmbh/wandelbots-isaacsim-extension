"""Blending editor shared by the planning settings and the segment dialog."""

from __future__ import annotations

import copy
from typing import Callable

import omni.ui as ui
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.segment_settings import (
    BLENDING_AUTO,
    BLENDING_NONE,
    BLENDING_POSITION,
    blending_type,
)
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.widgets.form_row import DEFAULT_FORM_LOOK, FormLook

BLENDING_TYPES = [BLENDING_NONE, BLENDING_AUTO, BLENDING_POSITION]
BLENDING_LABELS = ["None", "Auto", "Position"]
_SPACE_OPTIONS = ["JOINT", "CARTESIAN"]
_DEFAULT_MIN_VELOCITY_PERCENT = 50
_MAX_ZONE_PERCENTAGE = 100.0


def clamp_zone_value(attribute: str, value: float) -> float:
    """Keep a zone field in the range the server accepts."""
    if attribute.endswith("_percentage"):
        return min(value, _MAX_ZONE_PERCENTAGE)
    return value


# (attribute of BlendingPosition, row label, tooltip)
_POSITION_FIELDS = (
    (
        "position_zone_radius",
        "Position Zone Radius [mm]",
        "Largest radius around the target where the TCP path may deviate.",
    ),
    (
        "position_zone_percentage",
        "Position Zone [%]",
        "Largest share of the segment length used for position blending.",
    ),
    (
        "orientation_zone_radius",
        "Orientation Zone Radius [rad]",
        "Largest angle around the target orientation used for blending.",
    ),
    (
        "orientation_zone_percentage",
        "Orientation Zone [%]",
        "Largest share of the segment used for orientation blending.",
    ),
    (
        "joints_zone_radius",
        "Joints Zone Radius [rad]",
        "Largest joint-space radius around the target used for blending.",
    ),
    (
        "joints_zone_percentage",
        "Joints Zone [%]",
        "Largest share of the segment used for joint-space blending.",
    ),
)


class BlendingForm:
    """Type combo plus the fields of the chosen blending; reports every change."""

    def __init__(
        self,
        blending: wb_v2_models.MotionCommandBlending | None,
        on_changed: Callable[[wb_v2_models.MotionCommandBlending | None], None],
        label: str = "Blending",
        tooltip: str = (
            "How the robot passes the target: stop there (None), keep a share "
            "of its speed (Auto) or round the corner inside zones (Position)."
        ),
        look: FormLook = DEFAULT_FORM_LOOK,
    ) -> None:
        self._on_changed = on_changed
        self._look = look
        self._label = label
        self._tooltip = tooltip
        self._type = blending_type(blending)
        instance = blending.actual_instance if blending else None
        self._auto_min_velocity = _DEFAULT_MIN_VELOCITY_PERCENT
        if isinstance(instance, wb_v2_models.BlendingAuto):
            if instance.min_velocity_in_percent is not None:
                self._auto_min_velocity = instance.min_velocity_in_percent
        self._position = (
            copy.deepcopy(instance)
            if isinstance(instance, wb_v2_models.BlendingPosition)
            else wb_v2_models.BlendingPosition(blending_name="BlendingPosition")
        )
        self._fields_frame: ui.Frame | None = None
        self._subscriptions: list = []
        # Dropped on every rebuild of the fields; the type combo's stays.
        self._field_subscriptions: list = []

    @property
    def value(self) -> wb_v2_models.MotionCommandBlending | None:
        if self._type == BLENDING_AUTO:
            return wb_v2_models.MotionCommandBlending(
                wb_v2_models.BlendingAuto(
                    min_velocity_in_percent=self._auto_min_velocity,
                    blending_name="BlendingAuto",
                )
            )
        if self._type == BLENDING_POSITION:
            return wb_v2_models.MotionCommandBlending(copy.deepcopy(self._position))
        return None

    def build(self) -> None:
        with self._look.row(self._label, tooltip=self._tooltip):
            combo = ui.ComboBox(
                BLENDING_TYPES.index(self._type),
                *BLENDING_LABELS,
                height=self._look.field_height,
                width=self._look.width(),
                style=self._look.combo_style,
            )
            self._subscriptions.append(
                combo.model.subscribe_item_changed_fn(weak_cb(self, "_on_type_changed"))
            )
        self._fields_frame = ui.Frame(height=0)
        self._rebuild_fields()

    def _notify(self) -> None:
        self._on_changed(self.value)

    def _on_type_changed(self, model: ui.AbstractItemModel, _item: object) -> None:
        index = model.get_item_value_model().get_value_as_int()
        if not 0 <= index < len(BLENDING_TYPES):
            return
        self._type = BLENDING_TYPES[index]
        self._rebuild_fields()
        self._notify()

    def _rebuild_fields(self) -> None:
        if self._fields_frame is None:
            return
        self._field_subscriptions.clear()
        self._fields_frame.clear()
        with self._fields_frame:
            with ui.VStack(spacing=self._look.gap, height=0):
                if self._type == BLENDING_AUTO:
                    self._build_auto_fields()
                elif self._type == BLENDING_POSITION:
                    self._build_position_fields()

    def _build_auto_fields(self) -> None:
        with self._look.row(
            "Min Velocity [%]",
            tooltip="Lowest speed, as a share of the limit, kept while blending.",
        ):
            drag = ui.IntDrag(
                min=0,
                max=100,
                height=self._look.field_height,
                width=self._look.width(),
                style=self._look.field_style,
            )
            drag.model.set_value(self._auto_min_velocity)
            self._field_subscriptions.append(
                drag.model.subscribe_value_changed_fn(
                    weak_cb(self, "_on_auto_min_velocity_changed")
                )
            )

    def _on_auto_min_velocity_changed(self, model: ui.AbstractValueModel) -> None:
        self._auto_min_velocity = max(0, min(100, model.get_value_as_int()))
        self._notify()

    def _build_position_fields(self) -> None:
        for attribute, label, tooltip in _POSITION_FIELDS:
            self._build_zone_field(attribute, label, tooltip)
        with self._look.row("Space", tooltip="Space the blend is computed in."):
            space = self._position.space.value if self._position.space else None
            index = _SPACE_OPTIONS.index(space) if space in _SPACE_OPTIONS else 0
            combo = ui.ComboBox(
                index,
                *_SPACE_OPTIONS,
                height=self._look.field_height,
                width=self._look.width(),
                style=self._look.combo_style,
            )
            self._field_subscriptions.append(
                combo.model.subscribe_item_changed_fn(
                    weak_cb(self, "_on_space_changed")
                )
            )

    def _build_zone_field(self, attribute: str, label: str, tooltip: str) -> None:
        # The API takes None for an unused zone; the field shows that as 0.
        is_percentage = attribute.endswith("_percentage")
        with self._look.row(label, tooltip=tooltip):
            drag = ui.FloatDrag(
                min=0.0,
                **({"max": _MAX_ZONE_PERCENTAGE} if is_percentage else {}),
                height=self._look.field_height,
                width=self._look.width(),
                style=self._look.field_style,
            )
            drag.model.set_value(getattr(self._position, attribute) or 0.0)
            self._field_subscriptions.append(
                drag.model.subscribe_value_changed_fn(
                    weak_cb(self, "_on_zone_changed", attribute)
                )
            )

    def _on_zone_changed(self, attribute: str, model: ui.AbstractValueModel) -> None:
        value = clamp_zone_value(attribute, model.get_value_as_float())
        setattr(self._position, attribute, value if value > 0 else None)
        self._notify()

    def _on_space_changed(self, model: ui.AbstractItemModel, _item: object) -> None:
        index = model.get_item_value_model().get_value_as_int()
        if not 0 <= index < len(_SPACE_OPTIONS):
            return
        self._position.space = wb_v2_models.BlendingSpace(_SPACE_OPTIONS[index])
        self._notify()

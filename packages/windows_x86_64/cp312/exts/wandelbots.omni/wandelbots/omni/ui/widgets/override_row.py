"""Form row for an optional number: a checkbox in front of a drag field."""

from __future__ import annotations

from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.wb_theme import HINT_LABEL_STYLE, build_tooltip
from wandelbots.omni.ui.widgets.form_row import DEFAULT_FORM_LOOK, FormLook

OVERRIDE_FIELD_HEIGHT = DEFAULT_FORM_LOOK.field_height


#: Shown in place of the field while the robot defines no value and no
#: override is set. A field would read "0.0" there, which looks like a limit
#: of zero rather than none.
NO_ROBOT_DEFAULT_HINT = "Not set by the robot"
_HINT_TOOLTIP = "The robot's description has no value here. Tick the box to set one."


class OverrideRow:
    """Checkbox plus number field. Unchecked leaves the value None and shows
    the default greyed out, so an override is always deliberate."""

    def __init__(
        self,
        label: str,
        tooltip: str,
        value: float | None,
        default: float | None,
        on_changed: Callable[[float | None], None],
        step: float,
        integer: bool = False,
        minimum: float = 0.0,
        look: FormLook = DEFAULT_FORM_LOOK,
    ) -> None:
        self._label = label
        self._tooltip = tooltip
        self._value = value
        self._default = default
        self._on_changed = on_changed
        self._step = step
        self._integer = integer
        self._minimum = minimum
        self._look = look
        shown = value if value is not None else (default or 0)
        self.enabled_model = ui.SimpleBoolModel(value is not None)
        self.value_model = (
            ui.SimpleIntModel(int(shown)) if integer else ui.SimpleFloatModel(shown)
        )
        self._field: ui.Widget | None = None
        self._hint_label: ui.Label | None = None
        self._showing_default = False

    @property
    def value(self) -> float | None:
        return self._value

    @property
    def hint_visible(self) -> bool:
        """True while the row shows the no-default hint instead of the field."""
        return self._value is None and self._default is None

    def build(self) -> None:
        look = self._look
        with look.row(self._label, tooltip=self._tooltip):
            with ui.HStack(height=look.field_height, spacing=look.gap):
                look.checkbox(self.enabled_model)
                with ui.ZStack(width=look.width()):
                    self._build_field()
                    self._hint_label = ui.Label(
                        NO_ROBOT_DEFAULT_HINT,
                        height=look.field_height,
                        alignment=ui.Alignment.LEFT_CENTER,
                        visible=self.hint_visible,
                        tooltip_fn=lambda: build_tooltip(_HINT_TOOLTIP),
                        tooltip_offset_y=18,
                        style=look.hint_style or HINT_LABEL_STYLE,
                    )
        self.enabled_model.add_value_changed_fn(
            weak_cb(self, "_on_enabled_model_changed")
        )
        self.value_model.add_value_changed_fn(weak_cb(self, "_on_value_changed"))

    def _build_field(self) -> None:
        field_class = ui.IntDrag if self._integer else ui.FloatDrag
        # ui.IntDrag takes an int minimum; a float raises when the field is built.
        minimum = int(self._minimum) if self._integer else self._minimum
        self._field = field_class(
            model=self.value_model,
            min=minimum,
            step=self._step,
            height=self._look.field_height,
            enabled=self._value is not None,
            visible=not self.hint_visible,
            style=self._look.field_style,
        )

    def set_default(self, default: float | None) -> None:
        self._default = default
        if self._value is None and default is not None:
            self._show(default)
        self._update_visibility()

    def _update_visibility(self) -> None:
        if self._field is not None:
            self._field.visible = not self.hint_visible
        if self._hint_label is not None:
            self._hint_label.visible = self.hint_visible

    def _show(self, value: float) -> None:
        # Writing the default into the field must not count as an edit.
        self._showing_default = True
        try:
            self.value_model.set_value(int(value) if self._integer else float(value))
        finally:
            self._showing_default = False

    def _field_value(self) -> float:
        if self._integer:
            return float(self.value_model.get_value_as_int())
        value: float = self.value_model.get_value_as_float()
        return value

    def _on_enabled_changed(self, enabled: bool) -> None:
        if enabled:
            self._value = self._field_value()
        else:
            self._value = None
            if self._default is not None:
                self._show(self._default)
        if self._field is not None:
            self._field.enabled = enabled
        self._update_visibility()
        self._on_changed(self._value)

    def _on_enabled_model_changed(self, model: ui.AbstractValueModel) -> None:
        self._on_enabled_changed(model.get_value_as_bool())

    def _on_value_changed(self, _model: ui.AbstractValueModel) -> None:
        if self._showing_default or not self.enabled_model.get_value_as_bool():
            return
        self._value = self._field_value()
        self._on_changed(self._value)

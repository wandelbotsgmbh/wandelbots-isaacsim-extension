"""The routine's name in its card header, which a click turns into a field."""

from __future__ import annotations

import weakref
from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CONTROL_HEIGHT,
    TITLE_STYLE,
)
from wandelbots.omni.ui.wb_theme import build_tooltip

_FIELD_WIDTH = 240


class RoutineNameEditor:
    """Shows the routine's name; clicking it opens a field to rename the routine.

    Enter or leaving the field hands the text to *on_renamed*, which decides whether
    it is a new name and sets :attr:`name`.
    """

    def __init__(self, name: str, on_renamed: Callable[[str], None]) -> None:
        self._name = name
        self._on_renamed = on_renamed
        self._label: ui.Label | None = None
        self._field: ui.StringField | None = None

    @property
    def name(self) -> str:
        return self._name

    @name.setter
    def name(self, name: str) -> None:
        self._name = name
        if self._label is not None:
            self._label.text = name

    @property
    def is_editing(self) -> bool:
        return self._field is not None and self._field.visible

    def build(self) -> None:
        self._label = ui.Label(
            self._name,
            width=0,
            style=TITLE_STYLE,
            tooltip_fn=lambda: build_tooltip("Click to rename the routine."),
            mouse_pressed_fn=lambda _x, _y, button, _mod, ws=weakref.ref(self): (
                ws().start_editing() if ws() and button == 0 else None
            ),
        )
        self._field = ui.StringField(
            width=_FIELD_WIDTH, height=CONTROL_HEIGHT, visible=False
        )
        self._field.model.add_end_edit_fn(
            lambda model, ws=weakref.ref(self): (
                ws().finish_editing(model.get_value_as_string()) if ws() else None
            )
        )

    def start_editing(self) -> None:
        if self._label is None or self._field is None:
            return
        self._field.model.set_value(self._name)
        self._label.visible = False
        self._field.visible = True
        self._field.focus_keyboard()

    def finish_editing(self, text: str) -> None:
        if not self.is_editing or self._label is None or self._field is None:
            return
        self._field.visible = False
        self._label.visible = True
        self._on_renamed(text)

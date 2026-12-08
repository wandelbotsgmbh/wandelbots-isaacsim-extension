"""Progress bar with optional status hint label."""

from __future__ import annotations

import omni.ui as ui

from wandelbots.omni.ui.wb_theme import HINT_LABEL_STYLE, PROGRESS_BAR_STYLE

_HINT_ROW_HEIGHT = 16


class ProgressStatusBar:
    """Thin wrapper around a ProgressBar + hint label pair."""

    def __init__(self, name: str = "") -> None:
        self._name = name
        self._progress_bar: ui.ProgressBar | None = None
        self._hint_label: ui.Label | None = None
        self._percent_label: ui.Label | None = None

    def build(self) -> None:
        # The row keeps one line of height while empty and grows when a long
        # hint, such as a planner error, wraps onto more lines. Without the
        # wrap the label would widen the whole window to fit the text.
        with ui.HStack(height=0):
            ui.Spacer(width=0, height=_HINT_ROW_HEIGHT)
            ui.Spacer(width=5)
            # The container keeps the hint's column while the label is hidden,
            # so the percent label stays at the right edge.
            with ui.HStack(height=0):
                self._hint_label = ui.Label(
                    "",
                    visible=False,
                    word_wrap=True,
                    height=0,
                    style=HINT_LABEL_STYLE,
                )
            self._percent_label = ui.Label(
                "",
                width=0,
                height=0,
                visible=False,
                alignment=ui.Alignment.RIGHT,
                style=HINT_LABEL_STYLE,
            )
            ui.Spacer(width=5)

        self._progress_bar = ui.ProgressBar(
            height=4,
            style=PROGRESS_BAR_STYLE,
        )
        self._progress_bar.model.set_value(0.0)
        self._progress_bar.visible = False

    def show(self, value: float = 0.1) -> None:
        if self._progress_bar:
            self._progress_bar.model.set_value(value)
            self._progress_bar.visible = True
        self._update_percent(value)

    def update(self, value: float) -> None:
        if self._progress_bar:
            self._progress_bar.model.set_value(min(value, 1.0))
        self._update_percent(value)

    def _update_percent(self, value: float) -> None:
        if self._percent_label:
            self._percent_label.text = f"{round(min(value, 1.0) * 100)}%"
            self._percent_label.visible = True

    def hide(self) -> None:
        if self._progress_bar:
            self._progress_bar.model.set_value(0.0)
            self._progress_bar.visible = False
        if self._percent_label:
            self._percent_label.text = ""
            self._percent_label.visible = False
        self.clear_hint()

    def set_hint(self, text: str) -> None:
        if self._hint_label:
            prefix = f"[{self._name}] " if self._name else ""
            self._hint_label.text = f"{prefix}{text}"
            self._hint_label.visible = True

    def clear_hint(self) -> None:
        if self._hint_label:
            self._hint_label.text = ""
            self._hint_label.visible = False

    @property
    def visible(self) -> bool:
        return self._progress_bar.visible if self._progress_bar else False

    @property
    def value(self) -> float:
        return (
            self._progress_bar.model.get_value_as_float() if self._progress_bar else 0.0
        )

    @property
    def hint_text(self) -> str:
        return self._hint_label.text if self._hint_label else ""

    @property
    def hint_visible(self) -> bool:
        return self._hint_label.visible if self._hint_label else False

    def restore_state(
        self,
        progress_visible: bool,
        progress_value: float,
        hint_text: str,
        hint_visible: bool,
    ) -> None:
        if progress_visible and self._progress_bar:
            self._progress_bar.model.set_value(progress_value)
            self._progress_bar.visible = True
            self._update_percent(progress_value)
        if hint_visible and self._hint_label:
            self._hint_label.text = hint_text
            self._hint_label.visible = True

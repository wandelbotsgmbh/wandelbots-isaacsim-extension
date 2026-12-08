"""Modal dialog showing the diff between an incoming dataset version and an
existing on-stage import, letting the user accept changes per item."""

from __future__ import annotations

import weakref
from typing import Callable, Optional

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import defer_call
from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox
from wandelbots.omni.ui.wb_theme import (
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    BUTTON_STYLE,
    FONT_SIZE_SM,
    SPACING_LG,
    SPACING_MD,
    SPACING_XS,
    TOOLTIP_STYLE,
)
from wandelbots.omni.core.teaching_datasets import DiffKind, PoseDiff

_WINDOW_WIDTH = 540

# Callback receives the list of accepted diffs.
MergeCallback = Callable[[list[PoseDiff]], None]

_KIND_COLOR = {
    DiffKind.ADDED: NOVAColor.SUCCESS_MAIN,
    DiffKind.CHANGED: NOVAColor.WARNING_MAIN,
    DiffKind.REMOVED: NOVAColor.ERROR_MAIN,
    DiffKind.UNCHANGED: NOVAColor.TEXT_SECONDARY,
}

# Whether a diff kind is accepted by default.
_DEFAULT_ACCEPT = {
    DiffKind.ADDED: True,
    DiffKind.CHANGED: True,
    DiffKind.REMOVED: False,
    DiffKind.UNCHANGED: False,
}


class MergeDialog:
    def __init__(
        self,
        revision_label: str,
        diffs: list[PoseDiff],
        on_apply: MergeCallback,
    ) -> None:
        self._revision_label = revision_label
        self._diffs = diffs
        self._on_apply = on_apply
        self._window: Optional[ui.Window] = None
        self._models: list[tuple[PoseDiff, ui.SimpleBoolModel]] = []
        # Starts ticked only when every row starts ticked; removals start cleared.
        self._select_all_model = ui.SimpleBoolModel(
            all(
                _DEFAULT_ACCEPT[diff.kind]
                for diff in diffs
                if diff.kind != DiffKind.UNCHANGED
            )
        )
        self._select_all_model.add_value_changed_fn(self._on_select_all_changed)

    @property
    def is_open(self) -> bool:
        return self._window is not None

    def show(self) -> None:
        self._window = ui.Window(
            "Merge dataset version",
            width=_WINDOW_WIDTH,
            height=560,
            flags=ui.WINDOW_FLAGS_MODAL | ui.WINDOW_FLAGS_NO_SCROLLBAR,
        )
        counts = self._counts()
        with self._window.frame:
            with ui.VStack(spacing=SPACING_MD, style=TOOLTIP_STYLE):
                ui.Spacer(height=SPACING_MD)
                with ui.HStack(height=0):
                    ui.Spacer(width=SPACING_LG)
                    ui.Label(
                        f"{self._revision_label} vs the existing import: {counts}",
                        word_wrap=True,
                        style={"color": NOVAColor.TEXT_SECONDARY.color},
                    )
                    ui.Spacer(width=SPACING_LG)
                self._build_select_all_row()
                with ui.ScrollingFrame(
                    height=ui.Fraction(1),
                    horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                ):
                    with ui.VStack(spacing=SPACING_XS, height=0):
                        for diff in self._diffs:
                            self._build_row(diff)
                with ui.HStack(height=0, spacing=SPACING_MD):
                    ui.Spacer()
                    ui.Button(
                        "Cancel",
                        width=0,
                        height=BUTTON_HEIGHT,
                        style=BUTTON_STYLE,
                        clicked_fn=lambda ws=weakref.ref(self): (
                            ws().close() if ws() else None
                        ),
                    )
                    ui.Button(
                        "Apply merge",
                        width=0,
                        height=BUTTON_HEIGHT,
                        style=BUTTON_PRIMARY_STYLE,
                        clicked_fn=lambda ws=weakref.ref(self): (
                            ws()._apply() if ws() else None
                        ),
                    )
                    ui.Spacer(width=SPACING_LG)
                ui.Spacer(height=SPACING_MD)

    def _build_select_all_row(self) -> None:
        """One checkbox that ticks or clears every row that can be accepted."""
        if not any(diff.kind != DiffKind.UNCHANGED for diff in self._diffs):
            return
        with ui.HStack(height=0, spacing=SPACING_MD):
            ui.Spacer(width=SPACING_LG)
            styled_checkbox(self._select_all_model, width=18)
            ui.Label(
                "Select all",
                style={
                    "color": NOVAColor.TEXT_SECONDARY.color,
                    "font_size": FONT_SIZE_SM,
                },
            )
            ui.Spacer(width=SPACING_LG)

    def _on_select_all_changed(self, model: ui.AbstractValueModel) -> None:
        checked = model.get_value_as_bool()
        for _, row_model in self._models:
            row_model.set_value(checked)

    def _counts(self) -> str:
        tally: dict[DiffKind, int] = {}
        for d in self._diffs:
            tally[d.kind] = tally.get(d.kind, 0) + 1
        return ", ".join(f"{n} {k.value}" for k, n in tally.items()) or "no changes"

    def _build_row(self, diff: PoseDiff) -> None:
        with ui.HStack(height=26, spacing=SPACING_MD):
            ui.Spacer(width=SPACING_LG)
            if diff.kind == DiffKind.UNCHANGED:
                # Unchanged rows are informational; no checkbox.
                ui.Spacer(width=18)
            else:
                model = ui.SimpleBoolModel(_DEFAULT_ACCEPT[diff.kind])
                styled_checkbox(model, width=18)
                self._models.append((diff, model))
            ui.Label(
                diff.kind.value.capitalize(),
                width=70,
                style={
                    "color": _KIND_COLOR[diff.kind].color,
                    "font_size": FONT_SIZE_SM,
                },
            )
            ui.Label(
                diff.name,
                width=ui.Fraction(1),
                elided_text=True,
                style={
                    "color": NOVAColor.TEXT_PRIMARY.color,
                    "font_size": FONT_SIZE_SM,
                },
            )
            if diff.detail:
                ui.Label(
                    diff.detail,
                    width=0,
                    style={
                        "color": NOVAColor.TEXT_SECONDARY.color,
                        "font_size": FONT_SIZE_SM,
                    },
                )
            ui.Spacer(width=SPACING_LG)

    def _apply(self) -> None:
        accepted = [diff for diff, model in self._models if model.as_bool]
        self._on_apply(accepted)
        self.close()

    def close(self) -> None:
        if self._window is None:
            return
        window, self._window = self._window, None
        window.visible = False
        # Called from the dialog's own buttons; omni.ui refuses to destroy a
        # window while it dispatches that click.
        defer_call(window.destroy)

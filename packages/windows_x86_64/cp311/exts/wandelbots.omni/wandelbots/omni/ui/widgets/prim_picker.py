import asyncio
import sys
from typing import Callable
from attr import dataclass
from pxr import Usd
import weakref
import omni.ui as ui
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.dialogs import PrimSelectDialog
from wandelbots.omni.ui.widgets.icon_button import ICON_BUTTON_SIZE, IconButton
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.wb_theme import TOOLTIP_RESET, build_tooltip
import omni.usd
from omni.kit.async_engine import run_coroutine
import omni.kit.app


@dataclass
class PrimPickerDialogProperties:
    title: str = "Select Prim"
    filter_fn: Callable[[Usd.Prim], bool] = lambda _: True


def _deferred_build(build_fn: Callable) -> None:
    async def wait_one_frame():
        await omni.kit.app.get_app().next_update_async()
        build_fn()

    run_coroutine(wait_one_frame())


class PrimPicker:
    def __init__(
        self,
        stage: Usd.Stage,
        prim_picked_fn: Callable[[Usd.Prim], None],
        prim: Usd.Prim = None,
        dialog_properties: PrimPickerDialogProperties = PrimPickerDialogProperties(),
        placeholder: str = "",
        placeholder_tooltip: str = "",
        pick_icon: str = "colorize.svg",
    ):
        self._stage = stage
        self._pick_icon = pick_icon
        self._prim = prim
        # Shown in place of the "Select prim" button while no prim is picked, for a
        # picker whose empty state still means something.
        self._placeholder = placeholder
        self._placeholder_tooltip = placeholder_tooltip or placeholder
        self._prim_picked_fn = prim_picked_fn
        self._root_widget = ui.HStack(spacing=5)
        self._dialog_properties = dialog_properties
        self._select_dialog: PrimSelectDialog | None = None
        self._show_task: asyncio.Task | None = None
        self._build_ui()

    def set_stage(self, stage: Usd.Stage) -> None:
        self._stage = stage

    def close(self) -> None:
        """Close the selection window this picker opened, as if it was cancelled."""
        # The window opens on the next update, so a picker closed before then would
        # still open it.
        if self._show_task is not None:
            self._show_task.cancel()
        if self._select_dialog is not None:
            self._select_dialog.hide()

    def pick_prim(self):
        if self._stage is None:
            return

        def _on_prim_selected(future: asyncio.Future[list[Usd.Prim] | None]) -> None:
            prims = None if future.cancelled() else future.result()
            self._prim = prims[0] if prims and len(prims) > 0 else None
            self._deferred_build_ui()
            self._prim_picked_fn(self._prim)

        dialog = PrimSelectDialog(
            stage=self._stage,
            window_title=self._dialog_properties.title,
            modal_window=True,
        )
        self._select_dialog = dialog
        self._show_task = run_coroutine(
            dialog.show(1, self._dialog_properties.filter_fn)
        )
        self._show_task.add_done_callback(_on_prim_selected)

    def _highlight_prim(self):
        if not self._prim:
            return

        context_selection = omni.usd.get_context().get_selection()
        context_selection.clear_selected_prim_paths()
        context_selection.set_selected_prim_paths(
            [self._prim.GetPath().pathString], False
        )

    def clear(self):
        self._prim = None
        self._deferred_build_ui()
        self._prim_picked_fn(None)

    def _build_ui(self):
        self._root_widget.clear()
        with self._root_widget:
            if self._prim is None:
                self._build_prim_none_ui()
            else:
                self._build_prim_selected_ui()

    def _deferred_build_ui(self):
        _deferred_build(self._build_ui)

    def _build_prim_none_ui(self):
        if self._placeholder:
            self._build_placeholder_ui()
            return
        with self._root_widget:
            ui.Button(
                text="Select prim",
                clicked_fn=lambda a=weakref.proxy(self): a.pick_prim(),
                height=20,
                alignment=ui.Alignment.CENTER,
                tooltip_fn=lambda t=self._dialog_properties.title: build_tooltip(
                    f"Pick a prim from the stage ({t})."
                ),
                # The default Button margin insets the drawn face from the
                # layout bounds, breaking the shared right edge of form rows.
                style={"margin": 0, **TOOLTIP_RESET},
            )

    def _build_placeholder_ui(self):
        with self._root_widget:
            with ui.HStack(spacing=0):
                ui.StringField(
                    model=ui.SimpleStringModel(self._placeholder),
                    read_only=True,
                    height=20,
                    width=ui.Fraction(1),
                    tooltip_fn=lambda p=self._placeholder_tooltip: build_tooltip(p),
                    style={"color": NOVAColor.TEXT_DISABLED.color, **TOOLTIP_RESET},
                )
                # Where the selected state has its clear button, so the pick buttons
                # of a column of pickers line up.
                ui.Spacer(width=ICON_BUTTON_SIZE)
            self._build_pick_button()

    def _build_pick_button(self):
        IconButton(
            self._pick_icon,
            tooltip="Select a new prim",
            clicked_fn=lambda a=weakref.proxy(self): a.pick_prim(),
        )

    def _build_prim_selected_ui(self):
        with self._root_widget:
            with ui.HStack(spacing=0):
                ui.StringField(
                    model=ui.SimpleStringModel(self._prim.GetPath().pathString),
                    read_only=True,
                    height=20,
                    alignment=ui.Alignment.CENTER,
                    width=ui.Fraction(1),
                    mouse_released_fn=lambda a1, a2, a3, a4, a=weakref.proxy(self): (
                        a._highlight_prim()
                    ),
                    tooltip_fn=lambda p=self._prim.GetPath().pathString: build_tooltip(
                        f"{p}\nClick to select this prim in the stage."
                    ),
                    style=TOOLTIP_RESET,
                )
                IconButton(
                    "close.svg",
                    tooltip="Clear selection",
                    clicked_fn=lambda a=weakref.proxy(self): a.clear(),
                )
            self._build_pick_button()

    @property
    def prim(self):
        return self._prim


class MultiPrimPicker:
    def __init__(
        self,
        stage: Usd.Stage,
        prims_picked_fn: Callable[[list[Usd.Prim]], None],
        prims: list[Usd.Prim] | None = None,
        dialog_properties: PrimPickerDialogProperties = PrimPickerDialogProperties(),
        show_selection_summary: bool = True,
    ):
        # Callers that render the selected paths themselves keep the pick
        # button instead of the redundant "N prim(s) selected" row.
        self._stage = stage
        self._prims: list[Usd.Prim] = prims or []
        self._prims_picked_fn = prims_picked_fn
        self._root_widget = ui.HStack(spacing=5)
        self._dialog_properties = dialog_properties
        self._show_selection_summary = show_selection_summary
        self._build_ui()

    def set_stage(self, stage: Usd.Stage) -> None:
        self._stage = stage

    def _pick_prims(self):
        def _on_prims_selected(
            future: asyncio.Future[list[Usd.Prim] | None],
        ) -> None:
            prims = future.result()
            self._prims = prims if prims else []
            self._deferred_build_ui()
            self._prims_picked_fn(self._prims)

        if self._stage is None:
            return

        dialog = PrimSelectDialog(
            stage=self._stage,
            window_title=self._dialog_properties.title,
            modal_window=True,
        )
        run_coroutine(
            dialog.show(sys.maxsize, self._dialog_properties.filter_fn)
        ).add_done_callback(_on_prims_selected)

    def clear(self):
        self._prims = []
        self._deferred_build_ui()
        self._prims_picked_fn([])

    def _build_ui(self):
        self._root_widget.clear()
        with self._root_widget:
            if not self._prims or not self._show_selection_summary:
                self._build_prims_none_ui()
            else:
                self._build_prims_selected_ui()

    def _deferred_build_ui(self):
        _deferred_build(self._build_ui)

    def _build_prims_none_ui(self):
        with self._root_widget:
            ui.Button(
                text="Select prims",
                clicked_fn=lambda a=weakref.proxy(self): a._pick_prims(),
                height=20,
                alignment=ui.Alignment.CENTER,
                tooltip_fn=lambda t=self._dialog_properties.title: build_tooltip(
                    f"Pick one or more prims from the stage ({t})."
                ),
                # The default Button margin insets the drawn face from the
                # layout bounds, breaking the shared right edge of form rows.
                style={"margin": 0, **TOOLTIP_RESET},
            )

    def _build_prims_selected_ui(self):
        with self._root_widget:
            with ui.HStack(spacing=0):
                ui.Label(
                    f"{len(self._prims)} prim(s) selected",
                    height=20,
                    alignment=ui.Alignment.LEFT_CENTER,
                    width=ui.Fraction(1),
                    tooltip_fn=lambda paths="\n".join(prim.GetPath().pathString for prim in self._prims): (
                        build_tooltip(paths)
                    ),
                    style=TOOLTIP_RESET,
                )
                ui.Button(
                    clicked_fn=lambda a=weakref.proxy(self): a.clear(),
                    image_url=get_icon("close.svg"),
                    width=ui.Pixel(24),
                    height=ui.Pixel(24),
                    tooltip_fn=lambda: build_tooltip("Clear selection"),
                    style={"margin": 0, "padding": 2, **TOOLTIP_RESET},
                )
            ui.Button(
                clicked_fn=lambda a=weakref.proxy(self): a._pick_prims(),
                image_url=get_icon("colorize.svg"),
                width=ui.Pixel(24),
                height=ui.Pixel(24),
                tooltip_fn=lambda: build_tooltip("Select prims"),
                style={"margin": 0, "padding": 2, **TOOLTIP_RESET},
            )

    @property
    def prims(self) -> list[Usd.Prim]:
        return self._prims

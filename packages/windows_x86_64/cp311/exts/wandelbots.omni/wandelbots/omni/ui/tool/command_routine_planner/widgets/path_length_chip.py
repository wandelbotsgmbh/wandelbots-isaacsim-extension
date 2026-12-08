"""The length of the tool's planned path, on a chip in the Commands header."""

from __future__ import annotations

import math

import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.widgets.chip import (
    CHIP_ICON_SIZE,
    CHIP_PADDING,
    time_chip,
)
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.wb_theme import FONT_SIZE_XL


#: Below the precision the chip shows, so a smaller change needs no rebuild.
_LENGTH_TOLERANCE_MM = 0.5


def path_length_text(length_mm: float) -> str:
    """Millimetres up to a metre, metres with two decimals beyond."""
    if length_mm < 1000.0:
        return f"{length_mm:.0f} mm"
    return f"{length_mm / 1000.0:.2f} m"


def _same_length(first: float | None, second: float | None) -> bool:
    if first is None or second is None:
        return first is second
    return math.isclose(first, second, abs_tol=_LENGTH_TOLERANCE_MM)


class PathLengthChip:
    """Empty until a plan is shown; show(None) empties it again."""

    def __init__(self) -> None:
        self._frame: ui.Frame | None = None
        self._length_mm: float | None = None

    @property
    def text(self) -> str:
        """What the chip reads; empty while there is no plan."""
        return "" if self._length_mm is None else path_length_text(self._length_mm)

    def build(self) -> None:
        self._frame = ui.Frame(width=0)
        self._frame.set_build_fn(weak_cb(self, "_build_chip"))

    def show(self, length_mm: float | None) -> None:
        if _same_length(length_mm, self._length_mm):
            return
        self._length_mm = length_mm
        if self._frame is None:
            return
        if length_mm is None:
            # A rebuild that adds nothing keeps the old chip; clearing removes it.
            self._frame.clear()
        else:
            self._frame.rebuild()

    def _build_chip(self) -> None:
        if self._length_mm is None:
            return
        time_chip(
            self.text,
            "Length of the path the tool centre point travels in the planned routine.",
            font_size=FONT_SIZE_XL,
            icon_size=CHIP_ICON_SIZE,
            padding=CHIP_PADDING,
            icon="path.svg",
        )

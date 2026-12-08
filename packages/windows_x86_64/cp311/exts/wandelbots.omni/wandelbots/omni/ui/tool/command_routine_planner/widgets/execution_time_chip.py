"""The routine's expected execution time, on a chip in the Commands header."""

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


#: Below the two decimals the chip shows, so a smaller change needs no rebuild.
_DURATION_TOLERANCE_S = 0.005


def execution_time_text(duration_s: float, waits_for_signals: bool) -> str:
    """The time with two decimals; a wait for a signal lasts as long as the signal
    takes, which no plan can say, so it is named instead of counted."""
    text = f"{duration_s:.2f} sec"
    return f"{text} + I/O waits" if waits_for_signals else text


def _same_duration(first: float | None, second: float | None) -> bool:
    if first is None or second is None:
        return first is second
    return math.isclose(first, second, abs_tol=_DURATION_TOLERANCE_S)


class ExecutionTimeChip:
    """Empty until a plan is shown; show(None) empties it again."""

    def __init__(self) -> None:
        self._frame: ui.Frame | None = None
        self._duration_s: float | None = None
        self._waits_for_signals = False

    @property
    def text(self) -> str:
        """What the chip reads; empty while there is no plan."""
        if self._duration_s is None:
            return ""
        return execution_time_text(self._duration_s, self._waits_for_signals)

    def build(self) -> None:
        self._frame = ui.Frame(width=0)
        self._frame.set_build_fn(weak_cb(self, "_build_chip"))

    def show(self, duration_s: float | None, waits_for_signals: bool = False) -> None:
        if waits_for_signals == self._waits_for_signals and _same_duration(
            duration_s, self._duration_s
        ):
            return
        self._duration_s = duration_s
        self._waits_for_signals = waits_for_signals
        if self._frame is None:
            return
        if duration_s is None:
            # A rebuild that adds nothing keeps the old chip; clearing removes it.
            self._frame.clear()
        else:
            self._frame.rebuild()

    def _build_chip(self) -> None:
        if self._duration_s is None:
            return
        time_chip(
            self.text,
            "Expected execution time of the planned routine, its fixed waits "
            "included."
            + (
                " Waits for I/O last as long as the signal takes."
                if self._waits_for_signals
                else ""
            ),
            font_size=FONT_SIZE_XL,
            icon_size=CHIP_ICON_SIZE,
            padding=CHIP_PADDING,
        )

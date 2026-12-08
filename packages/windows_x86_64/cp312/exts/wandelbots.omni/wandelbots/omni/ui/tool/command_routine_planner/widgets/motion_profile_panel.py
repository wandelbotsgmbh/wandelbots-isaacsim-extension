"""Collapsible panel plotting a planned trajectory's motion profile (distance,
velocity, acceleration over time) with omni.ui's native Plot widget.

The layout follows omni.physics.ui's Simulation Data Visualizer: plots are
overlaid in a ZStack with transparent backgrounds over one box rectangle,
and every overlaid plot shares the same value range so the limit lines
align with the data.
"""

from __future__ import annotations

import bisect
from enum import Enum

from typing import Sequence

import carb.settings
import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.motion_profile import MotionProfile
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CARD_GAP,
    CARD_PADDING,
    TICK_TEXT_SIZE,
    checkbox_slot,
)
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.wb_theme import (
    CORNER_RADIUS,
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    TOOLTIP_FONT_SIZE,
    TOOLTIP_RESET,
)
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.segmented_tab_bar import SegmentedTabBar

#: Where the height the user dragged the plots to is kept, in pixels.
CARB_PLOT_HEIGHT = "/persistent/exts/wandelbots.omni/command_routine_planner/motion_profile_plot_height"
DEFAULT_PLOT_HEIGHT = 80
MIN_PLOT_HEIGHT = 40
MAX_PLOT_HEIGHT = 400
_HANDLE_HEIGHT = 10
#: The data cursor's readout: light text on black.
CURSOR_TEXT_COLOR = NOVAColor.COMMON_WHITE.color
CURSOR_BACKGROUND_COLOR = NOVAColor.COMMON_BLACK.color
#: Names the drag grip, so a test can find it.
GRIP_IDENTIFIER = "motion_profile_grip"
_HANDLE_GRIP_WIDTH = 48
_HANDLE_STYLE = {"background_color": NOVAColor.DIVIDER.color, "border_radius": 2}
#: The frame's 20 px, raised to fit the default text size.
_TITLE_ROW_HEIGHT = 24
_PLOT_BOX_STYLE = {"background_color": NOVAColor.PROGRESS_BAR_BACKGROUND.color}
_TICK_STYLE = {
    "font_size": TICK_TEXT_SIZE,
    "margin_width": SPACING_SM,
    "margin_height": 0,
    "color": NOVAColor.TEXT_DISABLED.color,
}
_AXIS_LABEL_STYLE = {
    "font_size": TICK_TEXT_SIZE,
    "color": NOVAColor.TEXT_DISABLED.color,
}
_TITLE_STYLE = {"color": NOVAColor.TEXT_SECONDARY.color}
_LIMIT_LABEL_STYLE = {
    "font_size": TICK_TEXT_SIZE,
    "color": NOVAColor.WARNING_LIGHT.color,
}
_BOUNDARY_LINE_STYLE = {"background_color": NOVAColor.DIVIDER.color}
#: Every series in one colour, the limit lines as faint as the segment marks.
_SERIES_COLOR = NOVAColor.INFO_LIGHT.color
_LIMIT_COLOR = NOVAColor.DIVIDER.color
_ZERO_LINE_COLOR = NOVAColor.TEXT_DISABLED.color
#: One colour per joint, in this order; see NOVAColor.JOINT_SERIES_1. A joint
#: beyond these is not drawn.
JOINT_COLORS = [
    member.color
    for member in (
        NOVAColor.JOINT_SERIES_1,
        NOVAColor.JOINT_SERIES_2,
        NOVAColor.JOINT_SERIES_3,
        NOVAColor.JOINT_SERIES_4,
        NOVAColor.JOINT_SERIES_5,
        NOVAColor.JOINT_SERIES_6,
        NOVAColor.JOINT_SERIES_7,
    )
]
_LEGEND_SWATCH = 10


def stored_plot_height() -> int:
    """The height last dragged to, within the allowed range; the default before."""
    stored: int = carb.settings.get_settings().get_as_int(CARB_PLOT_HEIGHT)
    if not stored:
        return DEFAULT_PLOT_HEIGHT
    return min(max(stored, MIN_PLOT_HEIGHT), MAX_PLOT_HEIGHT)


def _plot_style(color: int) -> dict:
    # Transparent so overlaid plots show through; the box rectangle behind
    # them provides the visible background.
    return {"color": color, "background_color": 0x00000000, "margin": 0, "padding": 0}


def _format_value(value: float) -> str:
    if abs(value) >= 100:
        return f"{value:.0f}"
    if abs(value) >= 1:
        return f"{value:.1f}"
    return f"{value:.2f}"


def value_range(values: list[float]) -> tuple[float, float]:
    """Padded [low, high] covering the values and 0, so the zero line is always in
    the plot; never degenerate, so a flat series still gets a visible range. A
    series that never goes negative (distance, speed) keeps its axis at 0 instead
    of showing a padded negative tick, and one that never goes positive keeps its
    top at 0."""
    low = min(min(values, default=0.0), 0.0)
    high = max(max(values, default=0.0), 0.0)
    padding = (high - low) * 0.05 if high > low else 1.0
    padded_low = low - padding if low < 0.0 else 0.0
    # An all-zero series still gets a range above its line.
    padded_high = high + padding if high > 0.0 or low >= 0.0 else 0.0
    return padded_low, padded_high


def _zero_line(height: int) -> ui.Plot:
    """A line at 0 over the whole time span, drawn behind the series."""
    return ui.Plot(ui.Type.LINE2D, height=height, style=_plot_style(_ZERO_LINE_COLOR))


def _show_zero_line(
    plot: ui.Plot, time_start: float, time_end: float, low: float, high: float
) -> None:
    plot.scale_min = low
    plot.scale_max = high
    plot.set_xy_data([(time_start, 0.0), (time_end, 0.0)])
    plot.visible = True


def _draw_boundaries(
    overlay: ui.HStack, boundaries: list[float], time_start: float, time_end: float
) -> int:
    """One thin line per boundary, placed by its share of the plotted time span.
    The plot maps its first and last sample to the box edges, so fractions of
    that span land on the right pixel column. Returns the lines drawn."""
    overlay.clear()
    inside = sorted(time for time in boundaries if time_start < time < time_end)
    if not inside:
        return 0
    with overlay:
        previous = time_start
        for time in inside:
            ui.Spacer(width=ui.Fraction(time - previous))
            ui.Rectangle(width=1, style=_BOUNDARY_LINE_STYLE)
            previous = time
        ui.Spacer(width=ui.Fraction(time_end - previous))
    return len(inside)


def cursor_text(
    series_by_name: Sequence[tuple[str, list[tuple[float, float]]]],
    time: float,
    unit: str,
) -> str:
    """The time and, per series, the value of its sample nearest to *time*."""
    lines = [f"t = {time:.2f} s"]
    for name, series in series_by_name:
        if not series:
            continue
        # The series is sorted by time, so the search needs no list of its own.
        index = bisect.bisect_left(series, time, key=lambda sample: sample[0])
        nearest = min(
            (i for i in (index - 1, index) if 0 <= i < len(series)),
            key=lambda i: abs(series[i][0] - time),
        )
        value = _format_value(series[nearest][1])
        reading = f"{value} {unit}".strip()
        lines.append(f"{name}  {reading}" if name else reading)
    return "\n".join(lines)


#: Room between the pointer and the readout's corner.
_READOUT_OFFSET = 14


class _Readout:
    """The data cursor's text on black, drawn in the panel on top of the plots.
    Not a tooltip: omni.ui measures a tooltip once, so it kept the size of its
    first text. One readout serves every plot, since one pointer reads at a time."""

    def __init__(self) -> None:
        self._area: ui.Widget | None = None
        self._placer: ui.Placer | None = None
        # One single-line label per line: a multi-line label with automatic width
        # wraps its lines and reports too small a height.
        self._lines: ui.VStack | None = None
        self._shown_lines: list[str] = []
        self.box: ui.ZStack | None = None
        #: What the readout shows; empty while the button is up.
        self.text = ""

    def build(self, area: ui.Widget) -> None:
        """Lay the readout over *area*; call inside the ZStack *area* is."""
        self._area = area
        self._placer = ui.Placer(visible=False)
        with self._placer:
            self.box = ui.ZStack(width=0, height=0)
            with self.box:
                ui.Rectangle(
                    style={
                        "background_color": CURSOR_BACKGROUND_COLOR,
                        "border_radius": CORNER_RADIUS,
                    }
                )
                with ui.HStack(width=0, height=0):
                    ui.Spacer(width=SPACING_SM)
                    with ui.VStack(width=0, height=0):
                        ui.Spacer(height=SPACING_XS)
                        self._lines = ui.VStack(width=0, height=0)
                        ui.Spacer(height=SPACING_XS)
                    ui.Spacer(width=SPACING_SM)

    def show(self, text: str, x: float, y: float) -> None:
        """*text* beside the screen point (*x*, *y*), left of it near the right edge."""
        self.text = text
        if self._area is None or self._placer is None:
            return
        self._set_lines(text.split("\n"))
        left = x - self._area.screen_position_x + _READOUT_OFFSET
        width = self.box.computed_width if self.box is not None else 0.0
        if left + width > self._area.computed_width:
            left = x - self._area.screen_position_x - _READOUT_OFFSET - width
        self._placer.offset_x = ui.Pixel(max(left, 0.0))
        self._placer.offset_y = ui.Pixel(
            y - self._area.screen_position_y + _READOUT_OFFSET
        )
        self._placer.visible = True

    def hide(self) -> None:
        self.text = ""
        if self._placer is not None:
            self._placer.visible = False

    def _set_lines(self, lines: list[str]) -> None:
        """New labels whenever the lines change: a label of automatic width keeps
        the width of its first text, so a longer reading would run past the box."""
        if self._lines is None or lines == self._shown_lines:
            return
        self._shown_lines = list(lines)
        self._lines.clear()
        with self._lines:
            for line in lines:
                ui.Label(
                    line,
                    width=0,
                    height=0,
                    style={
                        "color": CURSOR_TEXT_COLOR,
                        "font_size": TOOLTIP_FONT_SIZE,
                    },
                )


class _DataCursor:
    """A transparent plot over a plot box that reads the series under the pointer
    into the panel's readout while the mouse button is held: omni.ui reports
    pointer moves only then. Its own tooltip is parked off screen, as Isaac Sim's
    plot widget does; that keeps omni.ui's index readout, always 0 for (time,
    value) data, out of sight."""

    def __init__(self, unit: str) -> None:
        self._unit = unit
        self._series: list[tuple[str, list[tuple[float, float]]]] = []
        #: Where the reading goes; the panel shares one among its plots.
        self.readout: _Readout | None = None
        self.widget: ui.Plot | None = None

    def build(self, height: int) -> ui.Plot:
        self.widget = ui.Plot(
            ui.Type.LINE,
            0.0,
            1.0,
            height=height,
            style={**_plot_style(0x00000000), **TOOLTIP_RESET},
            tooltip=" ",
            tooltip_offset_x=-2000,
            tooltip_offset_y=-2000,
            mouse_moved_fn=weak_cb(self, "_on_moved"),
        )
        self.widget.set_mouse_pressed_fn(weak_cb(self, "_on_moved"))
        self.widget.set_mouse_released_fn(weak_cb(self, "_on_released"))
        return self.widget

    def set_series(
        self,
        series_by_name: Sequence[tuple[str, list[tuple[float, float]]]],
        unit: str | None = None,
    ) -> None:
        if unit is not None:
            self._unit = unit
        self._series = [(name, series) for name, series in series_by_name if series]

    def time_at(self, x: float) -> float | None:
        """The plotted time at screen column *x*; None without data."""
        if self.widget is None or not self._series or self.widget.computed_width <= 0:
            return None
        first = self._series[0][1]
        start, end = first[0][0], first[-1][0]
        share = float(x - self.widget.screen_position_x) / self.widget.computed_width
        return float(start + min(max(share, 0.0), 1.0) * (end - start))

    def _on_moved(self, x: float, y: float, *_args: object) -> None:
        time = self.time_at(x)
        if self.readout is None or time is None:
            return
        self.readout.show(cursor_text(self._series, time, self._unit), x, y)

    def _on_released(self, *_args: object) -> None:
        if self.readout is not None:
            self.readout.hide()


class _SizedPlot:
    """A plot box whose height the panel sets; the box and every layer in it
    take that height."""

    def __init__(self) -> None:
        self.height = DEFAULT_PLOT_HEIGHT
        self._sized: list[ui.Widget] = []
        self.cursor = _DataCursor(unit="")

    def set_height(self, height: int) -> None:
        self.height = height
        for widget in self._sized:
            widget.height = ui.Pixel(height)


class _ProfilePlot(_SizedPlot):
    """One series in its own color, with optional red limit line(s) overlaid
    on the same value range. ``symmetric_limit`` draws the limit at +/- value,
    which is what an acceleration limit means."""

    def __init__(self, title: str, color: int, symmetric_limit: bool) -> None:
        super().__init__()
        self._title = title
        self._color = color
        self._symmetric_limit = symmetric_limit
        self._data_plot: ui.Plot | None = None
        self._zero_plot: ui.Plot | None = None
        self._limit_plots: list[ui.Plot] = []
        self._limit_label: ui.Label | None = None
        self._max_label: ui.Label | None = None
        self._min_label: ui.Label | None = None
        self._boundary_overlay: ui.HStack | None = None
        self.boundary_line_count = 0

    def build(self) -> None:
        with ui.VStack(spacing=0, height=0):
            with ui.HStack(height=_TITLE_ROW_HEIGHT, spacing=0):
                ui.Spacer(width=SPACING_SM)
                ui.Label(
                    self._title,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=_TITLE_STYLE,
                )
                self._limit_label = ui.Label(
                    "",
                    width=0,
                    alignment=ui.Alignment.RIGHT_CENTER,
                    style=_LIMIT_LABEL_STYLE,
                )
                ui.Spacer(width=SPACING_SM)
            box = ui.ZStack(height=self.height)
            with box:
                ui.Rectangle(style=_PLOT_BOX_STYLE)
                # Segment boundary lines, laid out by time fraction behind the data.
                self._boundary_overlay = ui.HStack(height=self.height)
                zero_plot = self._zero_plot = _zero_line(self.height)
                # LINE2D honors the (time, value) pairs from set_xy_data.
                self._data_plot = ui.Plot(
                    ui.Type.LINE2D, height=self.height, style=_plot_style(self._color)
                )
                limit_style = _plot_style(_LIMIT_COLOR)
                self._limit_plots = [
                    ui.Plot(
                        ui.Type.LINE2D,
                        height=self.height,
                        style=limit_style,
                        visible=False,
                    )
                    for _ in range(2)
                ]
                self._max_label = ui.Label(
                    "", width=0, alignment=ui.Alignment.LEFT_TOP, style=_TICK_STYLE
                )
                self._min_label = ui.Label(
                    "", width=0, alignment=ui.Alignment.LEFT_BOTTOM, style=_TICK_STYLE
                )
                cursor = self.cursor.build(self.height)
            self._sized = [
                box,
                self._boundary_overlay,
                zero_plot,
                self._data_plot,
                *self._limit_plots,
                cursor,
            ]

    def update(
        self,
        series: list[tuple[float, float]],
        limit: float | None,
        unit: str,
        boundaries: list[float] | None = None,
    ) -> None:
        if (
            not self._data_plot
            or self._max_label is None
            or self._min_label is None
            or self._limit_label is None
        ):
            return
        self._data_plot.set_xy_data(series)
        self.cursor.set_series([("", series)], unit)
        if not series:
            self._show_limits([], 0.0, 0.0)
            self._show_boundaries([], 0.0, 0.0)
            if self._zero_plot is not None:
                self._zero_plot.visible = False
            self._max_label.text = self._min_label.text = self._limit_label.text = ""
            return
        limits = self._limit_values(limit)
        low, high = value_range([value for _, value in series] + limits)
        for plot in [self._data_plot, *self._limit_plots]:
            plot.scale_min = low
            plot.scale_max = high
        if self._zero_plot is not None:
            _show_zero_line(self._zero_plot, series[0][0], series[-1][0], low, high)
        self._show_limits(limits, series[0][0], series[-1][0])
        self._show_boundaries(boundaries or [], series[0][0], series[-1][0])
        self._max_label.text = _format_value(high)
        self._min_label.text = _format_value(low)
        self._limit_label.text = (
            f"limit {_format_value(limit)} {unit}" if limit is not None else ""
        )

    def _show_boundaries(
        self, boundaries: list[float], time_start: float, time_end: float
    ) -> None:
        if self._boundary_overlay is None:
            return
        self.boundary_line_count = _draw_boundaries(
            self._boundary_overlay, boundaries, time_start, time_end
        )

    def _limit_values(self, limit: float | None) -> list[float]:
        if limit is None:
            return []
        return [limit, -limit] if self._symmetric_limit else [limit]

    def _show_limits(
        self, limits: list[float], time_start: float, time_end: float
    ) -> None:
        for plot, value in zip(self._limit_plots, limits):
            # Same time span as the data so both plots map X identically.
            plot.set_xy_data([(time_start, value), (time_end, value)])
            plot.visible = True
        for plot in self._limit_plots[len(limits) :]:
            plot.visible = False


class _JointPlot(_SizedPlot):
    """Every joint's series in its own colour, overlaid on one value range."""

    def __init__(self, title: str, unit: str) -> None:
        super().__init__()
        self._title = title
        self.cursor = _DataCursor(unit)
        self._plots: list[ui.Plot] = []
        self._zero_plot: ui.Plot | None = None
        self._max_label: ui.Label | None = None
        self._min_label: ui.Label | None = None
        self._boundary_overlay: ui.HStack | None = None
        self.shown_joints: list[int] = []

    def build(self) -> None:
        with ui.VStack(spacing=0, height=0):
            with ui.HStack(height=_TITLE_ROW_HEIGHT, spacing=0):
                ui.Spacer(width=SPACING_SM)
                ui.Label(
                    self._title, alignment=ui.Alignment.LEFT_CENTER, style=_TITLE_STYLE
                )
            box = ui.ZStack(height=self.height)
            with box:
                ui.Rectangle(style=_PLOT_BOX_STYLE)
                self._boundary_overlay = ui.HStack(height=self.height)
                zero_plot = self._zero_plot = _zero_line(self.height)
                self._plots = [
                    ui.Plot(
                        ui.Type.LINE2D, height=self.height, style=_plot_style(color)
                    )
                    for color in JOINT_COLORS
                ]
                self._max_label = ui.Label(
                    "", width=0, alignment=ui.Alignment.LEFT_TOP, style=_TICK_STYLE
                )
                self._min_label = ui.Label(
                    "", width=0, alignment=ui.Alignment.LEFT_BOTTOM, style=_TICK_STYLE
                )
                cursor = self.cursor.build(self.height)
            self._sized = [box, self._boundary_overlay, zero_plot, *self._plots, cursor]

    def update(
        self,
        series_per_joint: list[list[tuple[float, float]]],
        boundaries: list[float],
        visible: Sequence[bool],
    ) -> None:
        """Draw the joints *visible* marks; the range fits only those, so hiding
        a joint that moves far lets the others fill the plot."""
        if self._max_label is None or self._min_label is None:
            return
        drawn = [
            index
            for index, series in enumerate(series_per_joint[: len(self._plots)])
            if series and index < len(visible) and visible[index]
        ]
        self.shown_joints = drawn
        self.cursor.set_series(
            [(f"J{index + 1}", series_per_joint[index]) for index in drawn]
        )
        for index, plot in enumerate(self._plots):
            plot.visible = index in drawn
            plot.set_xy_data(series_per_joint[index] if index in drawn else [])
        if not drawn:
            self._max_label.text = self._min_label.text = ""
            if self._boundary_overlay is not None:
                self._boundary_overlay.clear()
            if self._zero_plot is not None:
                self._zero_plot.visible = False
            return
        # One range for all drawn joints, so their lines compare directly.
        low, high = value_range(
            [value for index in drawn for _, value in series_per_joint[index]]
        )
        for plot in self._plots:
            plot.scale_min = low
            plot.scale_max = high
        first = series_per_joint[drawn[0]]
        if self._zero_plot is not None:
            _show_zero_line(self._zero_plot, first[0][0], first[-1][0], low, high)
        if self._boundary_overlay is not None:
            _draw_boundaries(
                self._boundary_overlay, boundaries, first[0][0], first[-1][0]
            )
        self._max_label.text = _format_value(high)
        self._min_label.text = _format_value(low)


def _build_joint_legend(shown: Sequence[ui.SimpleBoolModel], joint_count: int) -> None:
    """J1, J2, ... beside their colours, so a joint is never told by colour alone;
    each box shows or hides its joint. One entry per joint of the plan."""
    with ui.HStack(height=_TITLE_ROW_HEIGHT, spacing=SPACING_MD):
        ui.Spacer(width=0)
        entries = list(zip(JOINT_COLORS, shown))[:joint_count]
        for index, (color, model) in enumerate(entries):
            with ui.HStack(width=0, spacing=SPACING_XS):
                checkbox_slot(model)
                with ui.VStack(width=_LEGEND_SWATCH):
                    ui.Spacer()
                    ui.Rectangle(
                        height=_LEGEND_SWATCH, style={"background_color": color}
                    )
                    ui.Spacer()
                ui.Label(f"J{index + 1}", width=0, style=_AXIS_LABEL_STYLE)
        ui.Spacer()


class MotionProfileView(str, Enum):
    """The two views of the panel, in the order of their tabs. A string, so the
    value is also the label of the tab."""

    CARTESIAN = "Cartesian"
    JOINTS = "Joints"


VIEWS = tuple(MotionProfileView)


class MotionProfilePanel:
    """Collapsible "Motion Profile" section over one shared time axis: the TCP's
    distance, velocity and acceleration, or, on the Joints tab, every joint's
    position, velocity, acceleration and estimated torque. Call build() once, then
    update() after each plan; update(None) clears the plots."""

    def __init__(self) -> None:
        self._section: CollapsibleSection | None = None
        self._distance = _ProfilePlot(
            "Distance [mm]", _SERIES_COLOR, symmetric_limit=False
        )
        self._velocity = _ProfilePlot(
            "Velocity [mm/s]", _SERIES_COLOR, symmetric_limit=False
        )
        self._acceleration = _ProfilePlot(
            "Acceleration [mm/s^2]", _SERIES_COLOR, symmetric_limit=True
        )
        self._joint_positions = _JointPlot("Joint Positions [deg]", "deg")
        self._joint_velocities = _JointPlot("Joint Velocities [deg/s]", "deg/s")
        self._joint_accelerations = _JointPlot(
            "Joint Accelerations [deg/s^2]", "deg/s^2"
        )
        # Estimated from NOVA's dynamic model of the robot: no friction, no payload.
        self._joint_torques = _JointPlot("Joint Torques [Nm], estimated", "Nm")
        self._cartesian_frame: ui.VStack | None = None
        self._joints_frame: ui.VStack | None = None
        self._view_tabs: SegmentedTabBar | None = None
        self._view = MotionProfileView.CARTESIAN
        self._joint_shown = [ui.SimpleBoolModel(True) for _ in JOINT_COLORS]
        for model in self._joint_shown:
            model.add_value_changed_fn(weak_cb(self, "_on_joint_shown_changed"))
        self._profile = MotionProfile(distance=[], velocity=[], acceleration=[])
        self._time_start_label: ui.Label | None = None
        self._time_end_label: ui.Label | None = None
        # Mouse height and plot height when the grip was pressed; None while idle.
        self._drag_start: tuple[float, float] | None = None
        self._legend_frame: ui.Frame | None = None
        self._legend_joint_count = 0
        # Not rounded per drag step: the plots get whole pixels, the drag keeps
        # its fractions, so a slow drag still adds up.
        self._plot_height = float(stored_plot_height())
        for plot in self._plots():
            plot.set_height(round(self._plot_height))
        self._readout = _Readout()
        for plot in self._plots():
            plot.cursor.readout = self._readout

    @property
    def plot_height(self) -> int:
        """Pixels each plot is high; the same for both views."""
        return round(self._plot_height)

    def _plots(self) -> list[_SizedPlot]:
        return [
            self._distance,
            self._velocity,
            self._acceleration,
            self._joint_positions,
            self._joint_velocities,
            self._joint_accelerations,
            self._joint_torques,
        ]

    def _plots_in_view(self) -> int:
        # Distance, velocity and acceleration of the TCP, or position, velocity,
        # acceleration and torque of the joints.
        return 4 if self._view is MotionProfileView.JOINTS else 3

    @property
    def view(self) -> MotionProfileView:
        """The tab on show; Cartesian at first."""
        return self._view

    def show_view(self, view: MotionProfileView | str) -> None:
        """Raises ValueError for a view the panel does not have."""
        index = VIEWS.index(MotionProfileView(view))
        if self._view_tabs is not None:
            # The tab bar calls back into _on_view_selected.
            self._view_tabs.select(index)
        else:
            self._on_view_selected(index)

    def set_joint_shown(self, joint_index: int, shown: bool) -> None:
        """Show or hide one joint in both joint plots, as its legend box does."""
        if 0 <= joint_index < len(self._joint_shown):
            self._joint_shown[joint_index].set_value(shown)

    @property
    def shown_joints(self) -> list[int]:
        """Indices of the joints drawn in the joint position plot."""
        return self._joint_positions.shown_joints

    @property
    def shown_joint_count(self) -> int:
        """Joints drawn in the joint position plot."""
        return len(self.shown_joints)

    @property
    def boundary_line_count(self) -> int:
        """Segment boundary lines drawn over the velocity plot."""
        return self._velocity.boundary_line_count

    @property
    def collapsed(self) -> bool:
        return self._section.collapsed if self._section else True

    @collapsed.setter
    def collapsed(self, value: bool) -> None:
        if self._section:
            self._section.collapsed = value

    def build(self) -> None:
        """Build the section. Built again, it stays open or closed and shows the
        same plan."""
        collapsed = self._section.collapsed if self._section else True
        self._section = CollapsibleSection(
            title="Motion Profile",
            collapsed=collapsed,
            card_padding=CARD_PADDING,
            margin=0,
            header_color=NOVAColor.BACKGROUND_ELEVATION_3,
        )
        with self._section.body:
            # The readout lies over the plots, so it is drawn last in one stack.
            area = ui.ZStack(height=0)
            with area:
                self._build_plots()
                self._readout.build(area)
        self.update(self._profile)

    def _build_plots(self) -> None:
        with ui.VStack(spacing=CARD_GAP):
            self._view_tabs = SegmentedTabBar(
                [view.value for view in VIEWS],
                on_changed_fn=weak_cb(self, "_on_view_selected"),
                selected=VIEWS.index(self._view),
                height=_TITLE_ROW_HEIGHT,
                fill=False,
            )
            self._cartesian_frame = ui.VStack(
                spacing=CARD_GAP,
                height=0,
                visible=self._view is MotionProfileView.CARTESIAN,
            )
            with self._cartesian_frame:
                self._distance.build()
                self._velocity.build()
                self._acceleration.build()
            self._joints_frame = ui.VStack(
                spacing=CARD_GAP,
                height=0,
                visible=self._view is MotionProfileView.JOINTS,
            )
            with self._joints_frame:
                self._legend_frame = ui.Frame(height=_TITLE_ROW_HEIGHT)
                self._legend_frame.set_build_fn(weak_cb(self, "_build_legend"))
                self._joint_positions.build()
                self._joint_velocities.build()
                self._joint_accelerations.build()
                self._joint_torques.build()
            with ui.HStack(height=14):
                self._time_start_label = ui.Label("", width=0, style=_AXIS_LABEL_STYLE)
                ui.Label(
                    "Time (s)",
                    alignment=ui.Alignment.CENTER,
                    style=_AXIS_LABEL_STYLE,
                )
                self._time_end_label = ui.Label(
                    "",
                    width=0,
                    alignment=ui.Alignment.RIGHT,
                    style=_AXIS_LABEL_STYLE,
                )
            # Below the time axis, so the axis stays with the plots it labels.
            self._build_resize_handle()

    def _build_resize_handle(self) -> None:
        """A grip under the time axis; dragging it makes every plot taller or
        shorter."""
        grip = ui.HStack(
            height=_HANDLE_HEIGHT,
            identifier=GRIP_IDENTIFIER,
            tooltip="Drag to make the plots taller or shorter.",
            mouse_pressed_fn=weak_cb(self, "_on_grip_pressed"),
            mouse_moved_fn=weak_cb(self, "_on_grip_moved"),
            mouse_released_fn=weak_cb(self, "_on_grip_released"),
        )
        with grip:
            ui.Spacer()
            with ui.VStack(width=_HANDLE_GRIP_WIDTH):
                ui.Spacer()
                ui.Rectangle(height=4, style=_HANDLE_STYLE)
                ui.Spacer()
            ui.Spacer()

    def _on_grip_pressed(
        self, _x: float, y: float, button: int, *_args: object
    ) -> None:
        if button == 0:
            self._drag_start = (y, self._plot_height)

    def _on_grip_moved(self, _x: float, y: float, *_args: object) -> None:
        """The plots of the view share the distance dragged since the press, so the
        grip stays under the pointer. Counted from the press, not per event: the
        grip moves with the plots, and adding up its own moves ran away."""
        if self._drag_start is None:
            return
        start_y, start_height = self._drag_start
        self._plot_height = min(
            max(start_height + (y - start_y) / self._plots_in_view(), MIN_PLOT_HEIGHT),
            MAX_PLOT_HEIGHT,
        )
        for plot in self._plots():
            plot.set_height(round(self._plot_height))
        carb.settings.get_settings().set_int(CARB_PLOT_HEIGHT, self.plot_height)

    def _on_grip_released(self, *_args: object) -> None:
        self._drag_start = None

    def _on_view_selected(self, index: int) -> None:
        self._view = VIEWS[index]
        if self._cartesian_frame is not None:
            self._cartesian_frame.visible = self._view is MotionProfileView.CARTESIAN
        if self._joints_frame is not None:
            self._joints_frame.visible = self._view is MotionProfileView.JOINTS

    @property
    def legend_joint_count(self) -> int:
        """Joints listed in the legend: those of the shown plan."""
        return self._legend_joint_count

    def _build_legend(self) -> None:
        _build_joint_legend(self._joint_shown, self._legend_joint_count)

    def _follow_joint_count(self) -> None:
        """A plan for a robot with another number of joints lists its own joints."""
        joint_count = min(len(self._profile.joint_positions), len(JOINT_COLORS))
        if joint_count == self._legend_joint_count:
            return
        self._legend_joint_count = joint_count
        if self._legend_frame is not None:
            self._legend_frame.rebuild()

    def _on_joint_shown_changed(self, _model: ui.AbstractValueModel) -> None:
        self._draw_joints()

    def _draw_joints(self) -> None:
        self._follow_joint_count()
        shown = [model.get_value_as_bool() for model in self._joint_shown]
        boundaries = self._profile.segment_boundaries
        self._joint_positions.update(self._profile.joint_positions, boundaries, shown)
        self._joint_velocities.update(self._profile.joint_velocities, boundaries, shown)
        self._joint_accelerations.update(
            self._profile.joint_accelerations, boundaries, shown
        )
        self._joint_torques.update(self._profile.joint_torques, boundaries, shown)

    @property
    def readout(self) -> str:
        """What the data cursor shows; empty while the button is up."""
        return self._readout.text

    @property
    def readout_box(self) -> ui.ZStack | None:
        """The box the readout is drawn in."""
        return self._readout.box

    def update(self, profile: MotionProfile | None) -> None:
        if profile is None:
            profile = MotionProfile(distance=[], velocity=[], acceleration=[])
        # Kept, so showing or hiding a joint draws it again without a new plan, and
        # a plan that arrives before build() is drawn by it.
        self._profile = profile
        if self._time_start_label is None or self._time_end_label is None:
            return
        boundaries = profile.segment_boundaries
        self._distance.update(profile.distance, None, "mm", boundaries)
        self._velocity.update(
            profile.velocity, profile.velocity_limit, "mm/s", boundaries
        )
        self._acceleration.update(
            profile.acceleration, profile.acceleration_limit, "mm/s^2", boundaries
        )
        self._draw_joints()
        if profile.distance:
            self._time_start_label.text = f"{profile.distance[0][0]:.2f}"
            self._time_end_label.text = f"{profile.distance[-1][0]:.2f}"
        else:
            self._time_start_label.text = self._time_end_label.text = ""

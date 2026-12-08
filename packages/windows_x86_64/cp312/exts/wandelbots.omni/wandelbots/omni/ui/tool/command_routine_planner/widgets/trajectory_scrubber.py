"""A slider along the planned path: drag it to put the robot where the tool has
travelled that far."""

from __future__ import annotations

from bisect import bisect_left, bisect_right
from typing import Callable, Protocol, Sequence

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.wb_theme import FONT_SIZE_SM, SPACING_SM

#: A plan whose tool travels less than this [mm] gets no slider: its numbers show
#: whole millimetres, and a slider that short cannot be told from standing still.
_MIN_PATH_LENGTH = 1.0
_ROW_HEIGHT = 20
_PATH_LABEL_WIDTH = 120
_LABEL_STYLE = {"color": NOVAColor.TEXT_SECONDARY.color, "font_size": FONT_SIZE_SM}
_ROBOT_TOOLTIP = (
    "Drag along the planned path of the tool to place the virtual robot there. "
    "Plays the timeline."
)
_GHOST_TOOLTIP = "Drag along the planned path of the tool to see the robot there."


class PlannedJoints(Protocol):
    """The joint trajectory of a plan: one row of joints per sample time."""

    times: Sequence[float]
    joint_positions: Sequence[Sequence[float]]


def joints_at(
    times: Sequence[float], joint_positions: Sequence[Sequence[float]], time: float
) -> list[float]:
    """The joints at *time*, between the two planned samples around it. Raises
    ValueError when the samples and their times do not pair up."""
    if len(joint_positions) != len(times):
        raise ValueError(
            f"{len(joint_positions)} joint samples for {len(times)} sample times"
        )
    if not times:
        return []
    if time <= times[0]:
        return list(joint_positions[0])
    if time >= times[-1]:
        return list(joint_positions[-1])
    # The first sample later than *time*: samples sharing a moment never span it.
    after = bisect_right(times, time)
    before = after - 1
    share = (time - times[before]) / (times[after] - times[before])
    return [
        start + (end - start) * share
        for start, end in zip(joint_positions[before], joint_positions[after])
    ]


def time_at_distance(path: Sequence[tuple[float, float]], distance: float) -> float:
    """The moment the tool has travelled *distance* along *path*, (time, travelled)
    pairs. Where the tool stands still while the axes turn, the travelled length
    stays the same, and the first moment of that stop is taken. A stop at the very
    start is passed over for any distance beyond it: the robot jumps from the first
    to the last sample of that stop, because the path has no length to show the
    turning of the axes on."""
    if not path:
        return 0.0
    travelled = [length for _, length in path]
    if distance <= travelled[0]:
        return path[0][0]
    if distance >= travelled[-1]:
        return path[-1][0]
    after = bisect_left(travelled, distance)
    (time_a, length_a), (time_b, length_b) = path[after - 1], path[after]
    share = (distance - length_a) / (length_b - length_a)
    return time_a + (time_b - time_a) * share


class TrajectoryScrubber:
    """Shown while a plan and its path exist.

    The joints at the chosen point of the path go to *on_move_robot* while the
    robot can be placed, a virtual one, and to *on_scrub*, which shows the ghost,
    while it cannot.
    """

    def __init__(
        self,
        on_scrub: Callable[[list[float]], None],
        on_move_robot: Callable[[list[float]], None] | None = None,
    ) -> None:
        self._on_scrub = on_scrub
        self._on_move_robot = on_move_robot
        self._times: list[float] = []
        self._joint_positions: list[list[float]] = []
        self._path: list[tuple[float, float]] = []
        self._frame: ui.Frame | None = None
        self._slider: ui.FloatSlider | None = None
        self._path_label: ui.Label | None = None
        # Resetting the slider for a new plan is no scrub: nothing moves for it.
        self._resetting = False
        self._model = ui.SimpleFloatModel(0.0)
        self._model.add_value_changed_fn(weak_cb(self, "_on_moved"))
        self._robot_movable = False

    @property
    def path_length(self) -> float:
        """Millimetres the tool travels along the whole plan."""
        return self._path[-1][1] - self._path[0][1] if self._path else 0.0

    @property
    def moves_robot(self) -> bool:
        return self._robot_movable and self._on_move_robot is not None

    def set_robot_movable(self, movable: bool) -> None:
        if movable == self._robot_movable:
            return
        self._robot_movable = movable
        if self._slider is not None:
            self._slider.tooltip = (
                _ROBOT_TOOLTIP if self.moves_robot else _GHOST_TOOLTIP
            )

    def build(self) -> None:
        self._frame = ui.Frame(height=_ROW_HEIGHT)
        self._frame.set_build_fn(weak_cb(self, "_build_row"))

    def set_trajectory(self, joint_trajectory: PlannedJoints | None) -> None:
        """Follow *joint_trajectory*; None hides the slider."""
        if joint_trajectory is None:
            times, positions = [], []
        else:
            times = list(joint_trajectory.times)
            positions = [list(joints) for joints in joint_trajectory.joint_positions]
        if times == self._times and positions == self._joint_positions:
            return
        self._times = times
        self._joint_positions = positions
        self._refresh()

    def set_path(self, path: Sequence[tuple[float, float]] | None) -> None:
        """The tool's travelled length over time, (seconds, mm), as the motion
        profile plots it; None hides the slider."""
        path = list(path or [])
        if path == self._path:
            return
        self._path = path
        self._refresh()

    def scrub_to(self, distance: float) -> None:
        """Move to *distance* mm along the path."""
        self._model.set_value(distance)

    def _shown(self) -> bool:
        return (
            bool(self._times)
            and len(self._path) >= 2
            and self.path_length >= _MIN_PATH_LENGTH
        )

    def _reset_slider(self) -> None:
        self._resetting = True
        try:
            self._model.set_value(self._path[0][1] if self._path else 0.0)
        finally:
            self._resetting = False

    def _refresh(self) -> None:
        self._reset_slider()
        if self._frame is None:
            return
        if self._shown():
            self._frame.rebuild()
        else:
            # A rebuild that adds nothing keeps the old slider; clearing removes it.
            self._frame.clear()
            self._slider = None
            self._path_label = None

    def _build_row(self) -> None:
        if not self._shown():
            return
        with ui.HStack(height=_ROW_HEIGHT, spacing=SPACING_SM):
            ui.Spacer(width=SPACING_SM)
            self._slider = ui.FloatSlider(
                self._model,
                min=self._path[0][1],
                max=self._path[-1][1],
                # Whole millimetres; finer would only add noise to the number.
                precision=0,
                tooltip=_ROBOT_TOOLTIP if self.moves_robot else _GHOST_TOOLTIP,
            )
            self._path_label = ui.Label(
                self._path_text(),
                width=_PATH_LABEL_WIDTH,
                alignment=ui.Alignment.RIGHT_CENTER,
                style=_LABEL_STYLE,
            )

    def _path_text(self) -> str:
        travelled = self._model.get_value_as_float() - (
            self._path[0][1] if self._path else 0.0
        )
        return f"{travelled:.0f} mm / {self.path_length:.0f} mm"

    def _on_moved(self, model: ui.AbstractValueModel) -> None:
        if not self._shown() or self._resetting:
            return
        if self._path_label is not None:
            self._path_label.text = self._path_text()
        time = time_at_distance(self._path, model.get_value_as_float())
        joints = joints_at(self._times, self._joint_positions, time)
        move_robot = self._on_move_robot
        if self.moves_robot and move_robot is not None:
            move_robot(joints)
        else:
            self._on_scrub(joints)

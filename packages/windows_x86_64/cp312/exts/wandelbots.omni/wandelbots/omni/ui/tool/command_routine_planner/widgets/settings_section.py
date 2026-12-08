"""Planning settings that apply to the whole plan request."""

from __future__ import annotations

import weakref
from typing import Callable

import omni.ui as ui
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.segment_settings import (
    blending_from_dict,
    blending_to_dict,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.blending_form import (
    BlendingForm,
)
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CARD_PADDING,
    COMBO_STYLE,
    CONTROL_HEIGHT,
    FIELD_WIDTH,
    INPUT_STYLE,
    ROW_GAP,
    SETTINGS_FORM_LOOK,
    TABLE_PADDING,
    table_row,
)
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.override_row import OverrideRow
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.utils.kinematics import clamp_step_size


#: What the step size field shows, and accepts, for "let the algorithm decide".
_ADAPTIVE_TEXT = "Auto"

# global_limits key, robot limits key, label, tooltip, drag step.
GLOBAL_LIMIT_ROWS = (
    (
        "velocity",
        "tcp_velocity",
        "TCP Velocity [mm/s]",
        "Largest TCP speed of the whole plan.",
        10.0,
    ),
    (
        "acceleration",
        "tcp_acceleration",
        "TCP Acceleration [mm/s^2]",
        "Largest TCP acceleration of the whole plan.",
        10.0,
    ),
    (
        "orientation_velocity",
        "tcp_orientation_velocity",
        "TCP Orientation Velocity [rad/s]",
        "Largest TCP rotation speed of the whole plan.",
        0.1,
    ),
    (
        "orientation_acceleration",
        "tcp_orientation_acceleration",
        "TCP Orientation Acceleration [rad/s^2]",
        "Largest TCP rotation acceleration of the whole plan.",
        0.1,
    ),
)

# Stored value and combo label. None leaves the choice to the planner.
SINGULARITY_HANDLING_OPTIONS: list[tuple[str | None, str]] = [
    (None, "Planner Default"),
    ("NONE", "None"),
    ("PALLETIZING_WRIST", "Palletizing wrist"),
    ("ADAPTIVE_SAMPLING", "Adaptive sampling"),
]


def _parsed_number(text: str) -> float | None:
    try:
        return float(text)
    except ValueError:
        return None


class SettingsSection:
    """Collapsible "Planning Settings": limits, default blending, singularity
    handling, cycle time and the collision-free options."""

    def __init__(
        self,
        live_update: bool = False,
        global_limits: dict | None = None,
        torque_limits: list[float | None] | None = None,
        global_blending: dict | None = None,
        singularity_handling: str | None = None,
        cycle_time: int | None = None,
        cf_max_iterations: int = 10000,
        cf_step_size: float | None = None,
        collision_scene_selected: bool = False,
        on_setting_changed: Callable[[str, object], None] | None = None,
    ) -> None:
        self.live_update = live_update
        self.global_limits: dict | None = dict(global_limits) if global_limits else None
        self.torque_limits: list[float | None] | None = (
            list(torque_limits) if torque_limits else None
        )
        self.global_blending = global_blending
        self.singularity_handling = singularity_handling
        self.cycle_time = cycle_time
        self.cf_max_iterations = cf_max_iterations
        self.cf_step_size = cf_step_size
        self._on_setting_changed = on_setting_changed
        self._collision_scene_selected: bool = collision_scene_selected
        self._motion_group_limits: dict = {}
        # Rows by global_limits key; public so tests can drive their models.
        self.limit_rows: dict[str, OverrideRow] = {}
        # One per joint, while the robot has torque limits; public for tests.
        self.torque_rows: list[OverrideRow] = []
        self._torque_frame: ui.Frame | None = None
        self.cycle_time_row: OverrideRow | None = None
        self._blending_form: BlendingForm | None = None
        self._cf_step_size_field: ui.StringField | None = None
        self._subscriptions: list = []

    def build(self) -> None:
        self._settings_section = CollapsibleSection(
            "Planning Settings",
            collapsed=True,
            card_padding=CARD_PADDING,
            margin=0,
            header_color=NOVAColor.BACKGROUND_ELEVATION_3,
        )
        with self._settings_section.body:
            ui.Spacer(height=TABLE_PADDING)
            with ui.VStack(spacing=ROW_GAP, height=0):
                self._build_global_limit_rows()
                # Built again once the robot's limits are in: only then is the
                # number of joints known.
                self._torque_frame = ui.Frame(height=0)
                self._fill_torque_frame()
                self._build_default_blending()
                self._build_singularity_handling_row()
                self._build_cycle_time_row()
                if self._collision_scene_selected:
                    self._build_cf_max_iterations_row()
                    self._build_cf_step_size_row()
            ui.Spacer(height=TABLE_PADDING)

    def set_collision_scene_selected(self, selected: bool) -> None:
        """A collision scene means collision-free planning, which has its own
        rows; takes effect the next time build() runs."""
        self._collision_scene_selected = selected

    def set_motion_group_limits(self, limits: dict | None) -> None:
        """Robot limits and cycle time shown while no override is set."""
        self._motion_group_limits = dict(limits or {})
        for key, robot_key, _label, _tooltip, _step in GLOBAL_LIMIT_ROWS:
            row = self.limit_rows.get(key)
            if row is not None:
                row.set_default(self._motion_group_limits.get(robot_key))
        if self.cycle_time_row is not None:
            self.cycle_time_row.set_default(self._motion_group_limits.get("cycle_time"))
        self._fill_torque_frame()

    def robot_torque_limits(self) -> list[float | None]:
        """The robot's torque limit per joint, None for a joint it sets none for;
        empty until the robot's joints are known."""
        return list(self._motion_group_limits.get("joint_torque_limits") or [])

    def effective_global_limits(self) -> dict[str, float]:
        """Robot TCP limits overlaid with the overrides, keyed like global_limits."""
        limits: dict[str, float] = {}
        for key, robot_key, _label, _tooltip, _step in GLOBAL_LIMIT_ROWS:
            robot_value = self._motion_group_limits.get(robot_key)
            if robot_value is not None:
                limits[key] = robot_value
        limits.update(self.global_limits or {})
        return limits

    def set_live_update(self, enabled: bool) -> None:
        self.live_update = enabled
        self._notify("live_update", enabled)

    def _notify(self, key: str, value: object) -> None:
        if self._on_setting_changed:
            self._on_setting_changed(key, value)

    def _build_global_limit_rows(self) -> None:
        overrides = self.global_limits or {}
        for key, robot_key, label, tooltip, step in GLOBAL_LIMIT_ROWS:
            row = OverrideRow(
                label,
                tooltip,
                value=overrides.get(key),
                default=self._motion_group_limits.get(robot_key),
                on_changed=weak_cb(self, "_on_global_limit_changed", key),
                step=step,
                look=SETTINGS_FORM_LOOK,
            )
            row.build()
            self.limit_rows[key] = row

    def _fill_torque_frame(self) -> None:
        """Build the rows into their frame right away: a frame in the collapsed
        section would not build until it is opened."""
        if self._torque_frame is None:
            return
        self._torque_frame.clear()
        self.torque_rows = []
        robot_limits = self.robot_torque_limits()
        if not robot_limits:
            return
        overrides = self.torque_limits or []
        with self._torque_frame, ui.VStack(spacing=ROW_GAP, height=0):
            for index, robot_limit in enumerate(robot_limits):
                row = OverrideRow(
                    f"J{index + 1} Torque [Nm]",
                    "Largest torque of this joint over the whole plan.",
                    value=overrides[index] if index < len(overrides) else None,
                    default=robot_limit,
                    on_changed=weak_cb(self, "_on_torque_limit_changed", index),
                    step=10.0,
                    look=SETTINGS_FORM_LOOK,
                )
                row.build()
                self.torque_rows.append(row)

    def _on_torque_limit_changed(self, index: int, value: float | None) -> None:
        limits = list(self.torque_limits or [])
        limits += [None] * (index + 1 - len(limits))
        limits[index] = value
        self.torque_limits = (
            limits if any(limit is not None for limit in limits) else None
        )
        self._notify("torque_limits", self.torque_limits)

    def _on_global_limit_changed(self, key: str, value: float | None) -> None:
        limits = dict(self.global_limits or {})
        if value is None:
            limits.pop(key, None)
        else:
            limits[key] = value
        self.global_limits = limits or None
        self._notify("global_limits", self.global_limits)

    def _build_default_blending(self) -> None:
        self._blending_form = BlendingForm(
            blending_from_dict(self.global_blending),
            on_changed=weak_cb(self, "_on_default_blending_changed"),
            label="Default Blending",
            tooltip=(
                "Blending of every segment that does not set its own in its "
                "segment settings."
            ),
            look=SETTINGS_FORM_LOOK,
        )
        self._blending_form.build()

    def _on_default_blending_changed(
        self, blending: wb_v2_models.MotionCommandBlending | None
    ) -> None:
        self.global_blending = blending_to_dict(blending)
        self._notify("global_blending", self.global_blending)

    def _build_singularity_handling_row(self) -> None:
        values = [value for value, _ in SINGULARITY_HANDLING_OPTIONS]
        labels = [label for _, label in SINGULARITY_HANDLING_OPTIONS]
        index = (
            values.index(self.singularity_handling)
            if self.singularity_handling in values
            else 0
        )
        with table_row(
            "Singularity Handling (experimental)",
            tooltip=(
                "How the planner treats wrist singularities along a Cartesian "
                "path. Marked experimental by NOVA."
            ),
        ):
            combo = ui.ComboBox(
                index,
                *labels,
                width=FIELD_WIDTH,
                height=CONTROL_HEIGHT,
                style=COMBO_STYLE,
            )
            self._subscriptions.append(
                combo.model.subscribe_item_changed_fn(
                    lambda model, _, ws=weakref.ref(self): (
                        ws()._on_singularity_handling_changed(
                            model.get_item_value_model().get_value_as_int()
                        )
                        if ws()
                        else None
                    )
                )
            )

    def _on_singularity_handling_changed(self, index: int) -> None:
        if not 0 <= index < len(SINGULARITY_HANDLING_OPTIONS):
            return
        self.singularity_handling = SINGULARITY_HANDLING_OPTIONS[index][0]
        self._notify("singularity_handling", self.singularity_handling)

    def _build_cycle_time_row(self) -> None:
        self.cycle_time_row = OverrideRow(
            "Cycle Time [ms]",
            "Controller cycle the trajectory is sampled at. Unchecked uses the "
            "motion group's own cycle time.",
            value=self.cycle_time,
            default=self._motion_group_limits.get("cycle_time"),
            on_changed=weak_cb(self, "_on_cycle_time_changed"),
            step=1,
            integer=True,
            minimum=1,
            look=SETTINGS_FORM_LOOK,
        )
        self.cycle_time_row.build()

    def _on_cycle_time_changed(self, value: float | None) -> None:
        self.cycle_time = max(1, int(value)) if value is not None else None
        self._notify("cycle_time", self.cycle_time)

    def _build_cf_max_iterations_row(self) -> None:
        with table_row(
            "CF Max Iterations",
            tooltip="Most iterations the collision-free planner spends per segment.",
            info=True,
        ):
            drag = ui.IntDrag(
                min=1, width=FIELD_WIDTH, height=CONTROL_HEIGHT, style=INPUT_STYLE
            )
            drag.model.set_value(self.cf_max_iterations)
            drag.model.add_value_changed_fn(
                lambda model, ws=weakref.ref(self): (
                    ws()._on_cf_max_iterations_changed(model.get_value_as_int())
                    if ws()
                    else None
                )
            )

    def _on_cf_max_iterations_changed(self, value: int) -> None:
        self.cf_max_iterations = max(1, value)
        self._notify("cf_max_iterations", self.cf_max_iterations)

    def _build_cf_step_size_row(self) -> None:
        with table_row(
            "CF Step Size",
            tooltip=(
                "Largest step, in joint space, that collision-free planning "
                "extends its search by. Smaller steps follow narrow passages "
                "more closely and plan more slowly. Clear the field, or type "
                f"{_ADAPTIVE_TEXT}, to leave the step size to the algorithm."
            ),
            info=True,
        ):
            # A number field cannot show "no value", so the step size is edited
            # as text: that keeps adaptive and fixed apart on one control.
            self._cf_step_size_field = ui.StringField(
                width=FIELD_WIDTH, height=CONTROL_HEIGHT, style=INPUT_STYLE
            )
            self._cf_step_size_field.model.set_value(self._cf_step_size_text())
            self._cf_step_size_field.model.add_end_edit_fn(
                lambda model, ws=weakref.ref(self): (
                    ws()._on_cf_step_size_edited(model.get_value_as_string())
                    if ws()
                    else None
                )
            )

    def _cf_step_size_text(self) -> str:
        if self.cf_step_size is None:
            return _ADAPTIVE_TEXT
        return f"{self.cf_step_size:g}"

    def _on_cf_step_size_edited(self, text: str) -> None:
        entered = text.strip()
        if not entered or entered.casefold() == _ADAPTIVE_TEXT.casefold():
            self.cf_step_size = None
        else:
            step_size = clamp_step_size(_parsed_number(entered))
            # Text that is not a step size the planner can use leaves the
            # setting as it was, and the line below puts the old value back in
            # the field.
            if step_size is not None:
                self.cf_step_size = step_size
        if self._cf_step_size_field is not None:
            self._cf_step_size_field.model.set_value(self._cf_step_size_text())
        self._notify("cf_step_size", self.cf_step_size)

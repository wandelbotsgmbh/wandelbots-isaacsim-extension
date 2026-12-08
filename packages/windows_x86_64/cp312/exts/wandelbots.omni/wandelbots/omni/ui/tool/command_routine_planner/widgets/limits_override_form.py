"""Editor for every field of a NOVA LimitsOverride on one motion command."""

from __future__ import annotations

import copy
from typing import Callable

import omni.ui as ui
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.utils import weak_cb

from wandelbots.omni.ui.wb_theme import FIELD_STYLE, SPACING_SM, TOOLTIP_RESET
from wandelbots.omni.ui.widgets.form_row import form_row
from wandelbots.omni.ui.widgets.override_row import OVERRIDE_FIELD_HEIGHT, OverrideRow
from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox

_FIELD_STYLE = {**FIELD_STYLE, **TOOLTIP_RESET}

# LimitsOverride field, robot limits key (None when the robot has no such
# limit), label, tooltip, drag step.
TCP_LIMIT_FIELDS = (
    (
        "tcp_velocity_limit",
        "tcp_velocity",
        "TCP Velocity [mm/s]",
        "Largest TCP speed on this segment; merged with the global limit, the "
        "stricter one wins.",
        10.0,
    ),
    (
        "tcp_acceleration_limit",
        "tcp_acceleration",
        "TCP Acceleration [mm/s^2]",
        "Largest TCP acceleration on this segment.",
        10.0,
    ),
    (
        "tcp_jerk_limit",
        None,
        "TCP Jerk [mm/s^3] (experimental)",
        "Largest TCP jerk on this segment. Marked experimental by NOVA.",
        100.0,
    ),
    (
        "tcp_orientation_velocity_limit",
        "tcp_orientation_velocity",
        "TCP Orientation Velocity [rad/s]",
        "Largest TCP rotation speed on this segment.",
        0.1,
    ),
    (
        "tcp_orientation_acceleration_limit",
        "tcp_orientation_acceleration",
        "TCP Orientation Acceleration [rad/s^2]",
        "Largest TCP rotation acceleration on this segment.",
        0.1,
    ),
    (
        "tcp_orientation_jerk_limit",
        None,
        "TCP Orientation Jerk [rad/s^3] (experimental)",
        "Largest TCP rotation jerk on this segment. Marked experimental by NOVA.",
        1.0,
    ),
)

# LimitsOverride field, robot limits key, label, tooltip.
JOINT_LIMIT_FIELDS = (
    (
        "joint_velocity_limits",
        "joint_velocity_limits",
        "Joint Velocities [rad/s]",
        "Largest speed per joint on this segment, one value per joint.",
    ),
    (
        "joint_acceleration_limits",
        "joint_acceleration_limits",
        "Joint Accelerations [rad/s^2]",
        "Largest acceleration per joint on this segment, one value per joint.",
    ),
    (
        "joint_jerk_limits",
        None,
        "Joint Jerks [rad/s^3] (experimental)",
        "Largest jerk per joint on this segment. Marked experimental by NOVA.",
    ),
)


def usable_joint_limits(
    values: list[float] | None, joint_count: int
) -> list[float] | None:
    """The list when it holds a positive limit for every joint, else None.

    The API wants all joints or none, and a zero limit would stop the joint, so
    a list that is empty, has the wrong length or holds a zero counts as unset
    instead of being padded with guesses.
    """
    if not values or len(values) != joint_count:
        return None
    if any(limit <= 0 for limit in values):
        return None
    return list(values)


def usable_tcp_limit(value: float | None) -> float | None:
    """The limit when it is positive; zero or less counts as unset."""
    if value is None or value <= 0:
        return None
    return value


class JointLimitsRow:
    """Checkbox plus one field per joint; the API wants all joints or none."""

    def __init__(
        self,
        label: str,
        tooltip: str,
        values: list[float] | None,
        defaults: list[float | None] | None,
        joint_count: int,
        on_changed: Callable[[list[float] | None], None],
    ) -> None:
        self._label = label
        self._tooltip = tooltip
        self._joint_count = joint_count
        self._on_changed = on_changed
        usable = usable_joint_limits(values, joint_count)
        shown = usable or [
            (defaults[index] if defaults and index < len(defaults) else None) or 0.0
            for index in range(joint_count)
        ]
        self.enabled_model = ui.SimpleBoolModel(usable is not None)
        self.value_models = [ui.SimpleFloatModel(float(limit)) for limit in shown]
        self._fields: list[ui.FloatDrag] = []
        self._subscriptions: list = []

    @property
    def value(self) -> list[float] | None:
        if not self.enabled_model.get_value_as_bool():
            return None
        limits = [model.get_value_as_float() for model in self.value_models]
        return usable_joint_limits(limits, self._joint_count)

    def build(self) -> None:
        enabled = self.enabled_model.get_value_as_bool()
        with form_row(self._label, tooltip=self._tooltip):
            with ui.HStack(height=OVERRIDE_FIELD_HEIGHT, spacing=SPACING_SM):
                styled_checkbox(model=self.enabled_model, width=18, height=18)
                for model in self.value_models:
                    self._fields.append(
                        ui.FloatDrag(
                            model=model,
                            min=0.0,
                            step=0.1,
                            precision=2,
                            height=OVERRIDE_FIELD_HEIGHT,
                            enabled=enabled,
                            style=_FIELD_STYLE,
                        )
                    )
        self._subscriptions = [
            self.enabled_model.subscribe_value_changed_fn(
                weak_cb(self, "_on_enabled_changed")
            ),
            *(
                model.subscribe_value_changed_fn(weak_cb(self, "_on_value_changed"))
                for model in self.value_models
            ),
        ]

    def _on_enabled_changed(self, model: ui.AbstractValueModel) -> None:
        for field in self._fields:
            field.enabled = model.get_value_as_bool()
        self._on_changed(self.value)

    def _on_value_changed(self, _model: ui.AbstractValueModel) -> None:
        if self.enabled_model.get_value_as_bool():
            self._on_changed(self.value)


class LimitsOverrideForm:
    """All LimitsOverride fields as override rows; reports every change."""

    def __init__(
        self,
        limits: wb_v2_models.LimitsOverride | None,
        motion_group_limits: dict,
        joint_count: int,
        on_changed: Callable[[wb_v2_models.LimitsOverride | None], None],
    ) -> None:
        self._limits = (
            copy.deepcopy(limits) if limits else wb_v2_models.LimitsOverride()
        )
        self._drop_unusable_limits(joint_count)
        self._motion_group_limits = motion_group_limits
        self._joint_count = joint_count
        self._on_changed = on_changed
        self.rows: dict[str, OverrideRow | JointLimitsRow] = {}

    def _drop_unusable_limits(self, joint_count: int) -> None:
        for name, *_ in TCP_LIMIT_FIELDS:
            setattr(self._limits, name, usable_tcp_limit(getattr(self._limits, name)))
        for name, *_ in JOINT_LIMIT_FIELDS:
            limits = usable_joint_limits(getattr(self._limits, name), joint_count)
            setattr(self._limits, name, limits)

    @property
    def value(self) -> wb_v2_models.LimitsOverride | None:
        names = [name for name, *_ in TCP_LIMIT_FIELDS + JOINT_LIMIT_FIELDS]
        if any(getattr(self._limits, name) is not None for name in names):
            return copy.deepcopy(self._limits)
        return None

    def build(self) -> None:
        for name, robot_key, label, tooltip, step in TCP_LIMIT_FIELDS:
            row = OverrideRow(
                label,
                tooltip,
                value=getattr(self._limits, name),
                default=self._motion_group_limits.get(robot_key) if robot_key else None,
                on_changed=weak_cb(self, "_set_field", name),
                step=step,
            )
            row.build()
            self.rows[name] = row
        for name, robot_key, label, tooltip in JOINT_LIMIT_FIELDS:
            joint_row = JointLimitsRow(
                label,
                tooltip,
                values=getattr(self._limits, name),
                defaults=self._motion_group_limits.get(robot_key)
                if robot_key
                else None,
                joint_count=self._joint_count,
                on_changed=weak_cb(self, "_set_field", name),
            )
            joint_row.build()
            self.rows[name] = joint_row

    def _set_field(self, name: str, value: float | list[float] | None) -> None:
        if not isinstance(value, list):
            value = usable_tcp_limit(value)
        setattr(self._limits, name, value)
        self._on_changed(self.value)

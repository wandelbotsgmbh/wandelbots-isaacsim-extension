"""Persistent storage for command routine planner configurations."""

from __future__ import annotations

from typing import Annotated, Literal, Union, overload

import carb
from pydantic import BaseModel, Field, field_validator, model_validator

from wandelbots.omni.core.teaching_datasets.routine_models import (
    backfill_blending_name,
)
from wandelbots.omni.utils.database import BaseStore
from wandelbots.omni.utils.kinematics import clamp_step_size


@overload
def migrate_blending_dict(d: dict) -> dict: ...


@overload
def migrate_blending_dict(d: None) -> None: ...


def migrate_blending_dict(d: dict | None) -> dict | None:
    """Backfill the `blending_name` discriminator on a legacy blending dict.

    Configs saved before the client that introduced this discriminator
    (MotionCommandBlending.from_dict requires it) don't have it, so
    reopening or replanning a pre-upgrade skill would otherwise raise.

    The classification lives next to the blending models, so there is one rule rather
    than a copy here that could drift and migrate legacy configs to the wrong type.
    """
    return backfill_blending_name(d)


# LimitsOverride fields of an older config's global override and the
# CartesianLimits field they become in global_limits.
_LIMITS_OVERRIDE_TO_GLOBAL_LIMITS = {
    "tcp_velocity_limit": "velocity",
    "tcp_acceleration_limit": "acceleration",
    "tcp_orientation_velocity_limit": "orientation_velocity",
    "tcp_orientation_acceleration_limit": "orientation_acceleration",
}


def limits_override_fields_not_kept(override: dict | None) -> list[str]:
    """The fields of a routine-wide limits override the planner has no place for: its
    routine-wide limits are TCP limits only."""
    return sorted(
        name
        for name, value in (override or {}).items()
        if value is not None and name not in _LIMITS_OVERRIDE_TO_GLOBAL_LIMITS
    )


def _positive_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if value > 0 else None


def _legacy_global_limits(data: dict) -> dict | None:
    limits: dict[str, float] = {}
    for legacy_key, key in (
        ("tcp_velocity", "velocity"),
        ("tcp_acceleration", "acceleration"),
    ):
        value = _positive_number(data.get(legacy_key))
        if value is not None:
            limits[key] = value
    override = data.get("global_limits_override")
    if isinstance(override, dict):
        for legacy_key, key in _LIMITS_OVERRIDE_TO_GLOBAL_LIMITS.items():
            value = _positive_number(override.get(legacy_key))
            if value is not None:
                limits[key] = value
    return limits or None


def _legacy_global_blending(data: dict) -> dict | None:
    if not data.get("auto_blending"):
        return None
    return {
        "blending_name": "BlendingAuto",
        "min_velocity_in_percent": data.get("blending_min_velocity_percent", 50),
    }


def migrate_legacy_config(data: dict) -> dict:
    """Map a config saved by an older build onto the current fields.

    Older configs carried the TCP limits as tcp_velocity/tcp_acceleration plus
    a limits override repeated on every motion command, auto blending as two
    flags, and the payload as a free-text name with a mass. The mass has no
    place any more: payloads come from the store, so it is dropped with a
    warning.
    """
    migrated = dict(data)
    if "global_limits" not in migrated:
        migrated["global_limits"] = _legacy_global_limits(data)
    if migrated.get("global_blending") is None:
        migrated["global_blending"] = _legacy_global_blending(data)
    if _positive_number(data.get("payload_mass")) is not None:
        carb.log_warn(
            f"Command routine '{data.get('name')}': the payload mass "
            f"{data['payload_mass']} kg is dropped, pick a stored payload instead."
        )
    return migrated


class DirectionConstraintConfig(BaseModel):
    """Unit vectors in the world and the TCP frame the planner keeps aligned."""

    world: list[float] = Field(default_factory=lambda: [0.0, 0.0, 1.0])
    tcp: list[float] = Field(default_factory=lambda: [0.0, 0.0, -1.0])
    tolerance_deg: float = 5.0


class PathOptions(BaseModel):
    """Inputs a path variant needs beyond the target pose."""

    # PathCircle: pose prim shaping the arc (a Bezier control point, not hit).
    via_pose_prim_path: str | None = None
    # PathCubicSpline: control pose prims in order with their path parameter.
    control_pose_prim_paths: list[str] = Field(default_factory=list)
    control_path_parameters: list[float] = Field(default_factory=list)
    # Direction constrained variants.
    direction_constraint: DirectionConstraintConfig | None = None
    # ConstrainedPose orientation: rotation about the constraint axis [deg].
    constrained_orientation_deg: float | None = None
    # PathCartesianPTP: send the selected IK solution's kinematic branch.
    pin_kinematic_branch: bool = False


class PoseConfig(BaseModel):
    """A motion command: a taught pose the robot moves to.

    Named ``PoseConfig`` for continuity - it is what every stored skill already calls
    its entries - but it is one member of the command union now, tagged with the same
    ``type`` the API uses.
    """

    type: Literal["motion_command"] = "motion_command"
    prim_path: str
    motion_type: str = "PathCartesianPTP"
    selected_joint_config: list[float] | None = None
    joint_configs: list[list[float]] = Field(default_factory=list)
    selected_config_idx: int = 0
    # Serialized NOVA KinematicConfiguration per entry of joint_configs (None = unknown).
    kinematic_configurations: list[dict | None] = Field(default_factory=list)
    selected_kinematic_configuration: dict | None = None
    is_ghost_object: bool = False
    tcp_name: str | None = None  # per-pose TCP override; falls back to skill tcp_name
    blending: dict | None = None  # serialized MotionCommandBlending.to_dict()
    limits_override: dict | None = None  # serialized LimitsOverride.to_dict()
    # Per-segment overrides of the skill defaults; None inherits, like tcp_name.
    collision_setup: str | None = None
    # False plans this segment with its motion type and no collision check,
    # even while the skill has a collision scene.
    collision_check: bool = True
    payload_name: str | None = None
    path_options: PathOptions = Field(default_factory=PathOptions)
    # Metadata other tools keep on the command, such as NovaFlow's ids; published again.
    metadata: dict[str, str] = Field(default_factory=dict)
    # The serialized target of a move the routine holds itself (an inline pose or a
    # pose of another dataset). Its prim only shows it and is no dataset pose.
    routine_target: dict | None = None

    @field_validator("blending", mode="before")
    @classmethod
    def _backfill_blending_name(cls, v):
        return migrate_blending_dict(v) if isinstance(v, dict) else v


class _OverlayCommandConfig(BaseModel):
    """Shared fields of the commands that ride along a trajectory rather than shape it.

    ``intent`` is the spec's free-text note on why a command is there; it survives the
    round trip and is the only place a user can say something the format has no field
    for.
    """

    intent: str | None = None
    # Metadata other tools keep on the command; published again.
    metadata: dict[str, str] = Field(default_factory=dict)


class IOTriggerConfig(BaseModel):
    """Where along the motion an IO command fires, as NOVA's ``at`` trigger.

    *value* is millimetres for a distance, seconds for a time and a fraction in
    [0, 1) of the next motion for a path fraction. A path fraction has no reference.
    """

    kind: Literal["distance", "path_fraction", "time"]
    value: float = Field(ge=0.0)
    reference: Literal["previous", "next"] | None = None

    @model_validator(mode="after")
    def _check_reference_and_fraction(self) -> IOTriggerConfig:
        if self.kind == "path_fraction":
            if self.reference is not None:
                raise ValueError("A path fraction trigger has no reference.")
            if self.value >= 1.0:
                raise ValueError("A path fraction is below 1.")
        elif self.reference is None:
            raise ValueError(f"A {self.kind} trigger needs a reference.")
        return self


class _IOCommandConfig(_OverlayCommandConfig):
    """An IO command; without a trigger it fires at its place in the command list."""

    trigger: IOTriggerConfig | None = None


class SetIOCommandConfig(_IOCommandConfig):
    type: Literal["set_io"] = "set_io"
    io: str = ""
    value: bool | float | int = False
    io_origin: str = "CONTROLLER"


class WaitForIOCommandConfig(_IOCommandConfig):
    type: Literal["wait_for_io"] = "wait_for_io"
    io: str = ""
    value: bool | float | int = True
    comparator: str = "COMPARATOR_EQUALS"
    io_origin: str = "CONTROLLER"
    timeout_ms: int | None = None


class PauseOnIOCommandConfig(_IOCommandConfig):
    type: Literal["pause_on_io"] = "pause_on_io"
    io: str = ""
    value: bool | float | int = True
    comparator: str = "COMPARATOR_EQUALS"
    io_origin: str = "CONTROLLER"


class WaitForTimeCommandConfig(_OverlayCommandConfig):
    type: Literal["wait_for_time"] = "wait_for_time"
    duration_ms: int = 500


class MarkerCommandConfig(_OverlayCommandConfig):
    type: Literal["marker"] = "marker"
    name: str = "marker"


CommandConfig = Annotated[
    Union[
        PoseConfig,
        SetIOCommandConfig,
        WaitForIOCommandConfig,
        PauseOnIOCommandConfig,
        WaitForTimeCommandConfig,
        MarkerCommandConfig,
    ],
    Field(discriminator="type"),
]

#: The overlay commands a user can add, in the order the Add menu offers them.
OVERLAY_COMMAND_TYPES: dict[str, type[_OverlayCommandConfig]] = {
    "set_io": SetIOCommandConfig,
    "wait_for_io": WaitForIOCommandConfig,
    "pause_on_io": PauseOnIOCommandConfig,
    "wait_for_time": WaitForTimeCommandConfig,
    "marker": MarkerCommandConfig,
}

COMMAND_LABELS = {
    "motion_command": "Motion",
    "set_io": "Set I/O",
    "wait_for_io": "Wait for I/O",
    "pause_on_io": "Pause on I/O",
    "wait_for_time": "Wait for time",
    "marker": "Marker",
}

#: The icon file of each command that is no motion, in the command list and in the
#: Dataset Exchange preview alike.
COMMAND_ICONS = {
    "set_io": "io.svg",
    "wait_for_io": "io.svg",
    "pause_on_io": "io.svg",
    "wait_for_time": "wait_timer.svg",
    "marker": "arrow_outward.svg",
}
#: The icon file of a motion to a pose.
POSE_ICON = "pose_2.svg"


#: Marks the routine's own collision setup and payload in the dropdowns, next to
#: the instance's stored entries of the same name.
ROUTINE_ENTRY_SUFFIX = " (dataset import)"


def routine_entry_label(name: str) -> str:
    return f"{name}{ROUTINE_ENTRY_SUFFIX}"


def without_link_chain(setup: dict) -> dict:
    """*setup* without the robot's link geometry, which belongs to the robot model
    and is added again before every plan."""
    return {key: value for key, value in setup.items() if key != "link_chain"}


class RoutineCollisionSetup(BaseModel):
    """A collision setup the routine carries itself: its name and its contents,
    as a serialized CollisionSetup without the link chain."""

    name: str
    setup: dict


class PlannedTrajectoryConfig(BaseModel):
    joint_positions: list[list[float]] = Field(default_factory=list)
    locations: list[float] = Field(default_factory=list)
    times: list[float] = Field(default_factory=list)
    collision_free: bool = False
    # Via points the collision-free planner inserted; drawn as markers on the curve.
    via_joint_positions: list[list[float]] | None = None


class CommandRoutinePlannerConfig(BaseModel):
    name: str
    robot_prim_path: str | None = None
    tcp_name: str | None = None
    # Collision scene the IK is filtered by and every segment is planned
    # collision-free through; None plans the motion types unchecked.
    collision_setup: str | None = None
    commands: list[CommandConfig] = Field(default_factory=list)
    live_update: bool = False
    overlay_color: list[float] = Field(default_factory=lambda: [0.4, 1.0, 0.4])
    trajectory_color: list[float] = Field(default_factory=lambda: [0.808, 0.0, 0.345])
    # When True, color the trajectory curve by TCP speed (green=fast, red=slow);
    # when False, use the solid trajectory_color. Off by default - the per-vertex
    # gradient is heavier to render.
    velocity_coloring: bool = False
    # TCP limits sent as MotionGroupSetup.global_limits, keyed like
    # CartesianLimits: velocity [mm/s], acceleration [mm/s^2],
    # orientation_velocity [rad/s], orientation_acceleration [rad/s^2].
    # None = the robot's own limits.
    global_limits: dict | None = None
    # Torque limit per joint [Nm], sent in MotionGroupSetup.global_limits.joints.
    # None, or None for a joint, keeps the robot's own limit.
    torque_limits: list[float | None] | None = None
    # Blending every segment starts from; serialized MotionCommandBlending.
    global_blending: dict | None = None
    # Name of a payload object in the store, or the label of the routine's own
    # payload (routine_entry_label); None = no payload.
    payload_name: str | None = None
    # The routine's own copies, from a dataset import or written by Save. Selected
    # through their label, they are planned with instead of a stored entry.
    routine_collision_setup: RoutineCollisionSetup | None = None
    # Copies of the other setups segments plan through, picked by their label,
    # so the routine plans the same on an instance that does not store them.
    segment_collision_setups: list[RoutineCollisionSetup] = Field(default_factory=list)
    # Serialized Payload, its name included.
    routine_payload: dict | None = None
    # SingularityHandling value; None leaves it to the planner.
    singularity_handling: str | None = None
    # Controller cycle time [ms]; None = the motion group description's value.
    cycle_time: int | None = None
    cf_max_iterations: int = 10000
    # Metadata other tools keep on the routine, such as the NovaFlow flow it belongs
    # to; published again with it.
    routine_metadata: dict[str, str] = Field(default_factory=dict)
    # The routine NovaFlow resolved this one from. NovaFlow writes such a routine, so
    # it is shown but never published.
    resolved_from: str | None = None

    @model_validator(mode="before")
    @classmethod
    def _migrate_poses_to_commands(cls, data):
        """Read a skill saved before commands existed.

        Such a skill stores ``poses``: a flat list of motion targets. Each becomes a
        motion command, which is what it always was - only now it sits in a list that
        can hold I/O waits and markers between the moves. Untagged entries are tagged,
        so a config written by an older build loads unchanged.
        """
        if not isinstance(data, dict) or data.get("commands") is not None:
            return data
        legacy = data.get("poses")
        if legacy is None:
            return data
        data = dict(data)
        data["commands"] = [
            {**entry, "type": entry.get("type", "motion_command")}
            if isinstance(entry, dict)
            else entry
            for entry in legacy
        ]
        return data

    def selected_collision_setup_copy(self) -> RoutineCollisionSetup | None:
        """The routine's own collision setup, when it is the selected scene."""
        return self.collision_setup_copy(self.collision_setup)

    def selected_payload_copy(self) -> dict | None:
        """The routine's own payload, when it is the selected payload."""
        return self.payload_copy(self.payload_name)

    def collision_setup_copy(self, scene: str | None) -> RoutineCollisionSetup | None:
        """The routine's own collision setup, when *scene* is its label; a segment
        may pick it as well as the routine."""
        copies = [self.routine_collision_setup, *self.segment_collision_setups]
        return next(
            (
                copy
                for copy in copies
                if copy is not None and scene == routine_entry_label(copy.name)
            ),
            None,
        )

    def payload_copy(self, payload_name: str | None) -> dict | None:
        """The routine's own payload, when *payload_name* is its label."""
        copy = self.routine_payload
        if not copy or payload_name != routine_entry_label(copy.get("name", "")):
            return None
        return copy

    @property
    def poses(self) -> list[PoseConfig]:
        """The motion commands, in order.

        A read-only view kept because planning, export and the overlay all ask "which
        poses does this skill move through" - a question the overlay commands do not
        answer. Mutating the skill goes through ``commands``.
        """
        return [c for c in self.commands if isinstance(c, PoseConfig)]

    @field_validator("global_blending", mode="before")
    @classmethod
    def _backfill_blending_name(cls, v):
        return migrate_blending_dict(v) if isinstance(v, dict) else v

    @field_validator("payload_name", mode="before")
    @classmethod
    def _empty_payload_name_is_none(cls, value):
        # Before payloads came from the store this was a free-text field whose
        # empty string meant "no payload".
        return value or None

    @model_validator(mode="before")
    @classmethod
    def _migrate_legacy_fields(cls, data):
        return migrate_legacy_config(data) if isinstance(data, dict) else data

    # None, which is also every config saved before this field existed, leaves
    # the step size to RRT-Connect so those configs plan exactly as before.
    cf_step_size: float | None = None

    @field_validator("cf_step_size")
    @classmethod
    def _clamp_cf_step_size(cls, value: float | None) -> float | None:
        # A config edited by hand or written by an older build can hold a value
        # the settings field would never have allowed. A zero step in
        # particular leaves the search extending by nothing.
        return clamp_step_size(value)

    # A selected collision_setup means collision-free planning; the former
    # plan_collision_free flag of older configs is ignored on load.
    collapsed: bool = False
    poses_collapsed: bool = False
    planned_trajectory: PlannedTrajectoryConfig | None = None
    # Visualization-only adjustments. None of these affect the planned motion.
    # Prim the trajectory is anchored to (None = robot base).
    reference_frame_path: str | None = None
    # Mounting offset: translation (mm) and rotation (degrees, extrinsic XYZ)
    # applied to correct the trajectory's placement when the robot is mounted
    # on an external axis or otherwise offset from the reference frame.
    mounting_offset: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    mounting_rotation: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    #: Names the routine had before it was renamed: an export replaces the
    #: dataset routines published under them.
    former_names: list[str] = Field(default_factory=list)
    #: The description the routine prim holds, read with the routine. The prim
    #: is where it is edited, so it is not part of the stored config.
    description: str | None = None

    @property
    def names(self) -> set[str]:
        """The routine's name and the names it had before."""
        return {self.name, *self.former_names}


class CommandRoutinePlannerStore(BaseStore):
    def __init__(self):
        super().__init__(file_name="command_routine_planner.json")

    def save_configs(self, configs: list[CommandRoutinePlannerConfig]) -> None:
        self._data = {"skills": [c.model_dump() for c in configs]}
        self.save_data()

    def load_configs(self) -> list[CommandRoutinePlannerConfig]:
        skills = self._data.get("skills", self._data.get("sections", []))
        configs = []
        for entry in skills:
            try:
                configs.append(CommandRoutinePlannerConfig(**entry))
            except (ValueError, TypeError) as exc:
                carb.log_warn(f"Failed to load command routine planner config: {exc}")
        return configs


_store = CommandRoutinePlannerStore()


def get_command_routine_planner_store() -> CommandRoutinePlannerStore:
    return _store

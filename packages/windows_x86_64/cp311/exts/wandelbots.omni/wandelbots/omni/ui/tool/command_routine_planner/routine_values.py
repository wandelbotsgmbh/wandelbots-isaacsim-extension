"""The property values a planner config is stored as, worked out before the stage is
touched.

Pure conversion: nothing here reads or writes a stage. TCP prim paths come from a
function the caller passes, because only the stage knows which prim a TCP name
stands for.
"""

from __future__ import annotations

import hashlib
import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from pxr import Gf, Sdf, Vt

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandConfig,
    CommandRoutinePlannerConfig,
    IOTriggerConfig,
    MarkerCommandConfig,
    PauseOnIOCommandConfig,
    PoseConfig,
    SetIOCommandConfig,
    WaitForIOCommandConfig,
    WaitForTimeCommandConfig,
)
from wandelbots.omni.usd import command_routine_properties as names

#: Planner motion types and the command:type token plus directionConstrained flag
#: each is stored as. The collisionFree token is read as a PTP planned collision-free.
MOTION_TYPES = {
    "PathCartesianPTP": ("ptp", False),
    "PathJointPTP": ("jointPtp", False),
    "PathDirectionConstrainedCartesianPTP": ("ptp", True),
    "PathDirectionConstrainedJointPTP": ("jointPtp", True),
    "PathLine": ("line", False),
    "PathCircle": ("circle", False),
    "PathCubicSpline": ("spline", False),
}
#: IO trigger kind of the planner config -> io:atKind token.
TRIGGER_KIND_TOKENS = {
    "distance": "distance",
    "path_fraction": "pathFraction",
    "time": "time",
}
#: IO trigger kind of the planner config -> the attribute that holds its value.
TRIGGER_VALUE_ATTRIBUTES = {
    "distance": names.IO_AT_DISTANCE_ATTRIBUTE,
    "path_fraction": names.IO_AT_PATH_FRACTION_ATTRIBUTE,
    "time": names.IO_AT_TIME_ATTRIBUTE,
}
BLENDING_NAME_TOKENS = {"BlendingAuto": "auto", "BlendingPosition": "position"}
#: Routine-wide TCP limits by CartesianLimits key; 0 stands for the robot's limit.
GLOBAL_LIMIT_ATTRIBUTES = {
    "velocity": names.DEFAULT_TCP_VELOCITY_ATTRIBUTE,
    "acceleration": names.DEFAULT_TCP_ACCELERATION_ATTRIBUTE,
    "orientation_velocity": names.DEFAULT_TCP_ORIENTATION_VELOCITY_ATTRIBUTE,
    "orientation_acceleration": names.DEFAULT_TCP_ORIENTATION_ACCELERATION_ATTRIBUTE,
}
#: Per-command limits by LimitsOverride key; the joint limits are one value per joint.
LIMITS_OVERRIDE_ATTRIBUTES = {
    "tcp_velocity_limit": names.TCP_VELOCITY_ATTRIBUTE,
    "tcp_acceleration_limit": names.TCP_ACCELERATION_ATTRIBUTE,
    "tcp_jerk_limit": names.TCP_JERK_ATTRIBUTE,
    "tcp_orientation_velocity_limit": names.TCP_ORIENTATION_VELOCITY_ATTRIBUTE,
    "tcp_orientation_acceleration_limit": names.TCP_ORIENTATION_ACCELERATION_ATTRIBUTE,
    "tcp_orientation_jerk_limit": names.TCP_ORIENTATION_JERK_ATTRIBUTE,
    "joint_velocity_limits": names.JOINT_VELOCITY_LIMITS_ATTRIBUTE,
    "joint_acceleration_limits": names.JOINT_ACCELERATION_LIMITS_ATTRIBUTE,
    "joint_jerk_limits": names.JOINT_JERK_LIMITS_ATTRIBUTE,
}


class RoutineWriteError(ValueError):
    """The routine cannot be stored as asked; nothing on the stage was changed."""


@dataclass(frozen=True)
class BlendingNames:
    kind: str
    radius: str
    minimum_velocity: str
    zone: str


ROUTINE_BLENDING = BlendingNames(
    names.DEFAULT_BLENDING_ATTRIBUTE,
    names.DEFAULT_BLENDING_RADIUS_ATTRIBUTE,
    names.DEFAULT_BLENDING_MINIMUM_VELOCITY_ATTRIBUTE,
    names.DEFAULT_BLENDING_ZONE_ATTRIBUTE,
)
COMMAND_BLENDING = BlendingNames(
    names.BLENDING_ATTRIBUTE,
    names.BLENDING_RADIUS_ATTRIBUTE,
    names.BLENDING_MINIMUM_VELOCITY_ATTRIBUTE,
    names.BLENDING_ZONE_ATTRIBUTE,
)


@dataclass(frozen=True)
class AttributeValue:
    type_name: Sdf.ValueTypeName
    value: object


@dataclass
class CommandValues:
    attributes: dict[str, AttributeValue] = field(default_factory=dict)
    #: Relationship name -> its targets in order.
    relationships: dict[str, list[str]] = field(default_factory=dict)
    #: customData key -> a plain Python value; None clears the key.
    custom_data: dict[str, object] = field(default_factory=dict)

    def signature(self) -> tuple:
        """What tells one command from another when an edit is matched to the prims."""
        command_type = self.attributes[names.COMMAND_TYPE_ATTRIBUTE].value
        return (
            command_type,
            tuple(self.relationships.get(names.TARGET_RELATIONSHIP, [])),
            tuple(self.relationships.get(names.VIA_RELATIONSHIP, [])),
        )


@dataclass
class RoutineValues:
    display_name: str = ""
    attributes: dict[str, AttributeValue] = field(default_factory=dict)
    #: Authored only on a routine that has no value yet: the config has no field for
    #: them, so a write must not overwrite what the user set.
    initial_attributes: dict[str, AttributeValue] = field(default_factory=dict)
    relationships: dict[str, list[str]] = field(default_factory=dict)
    custom_data: dict[str, object] = field(default_factory=dict)
    commands: list[CommandValues] = field(default_factory=list)
    #: Config fields that hold a value the stage has no property for.
    not_stored: list[str] = field(default_factory=list)


def _token(value: str) -> AttributeValue:
    return AttributeValue(Sdf.ValueTypeNames.Token, value)


def _string(value: str | None) -> AttributeValue:
    return AttributeValue(Sdf.ValueTypeNames.String, value or "")


def _double(value: float) -> AttributeValue:
    return AttributeValue(Sdf.ValueTypeNames.Double, float(value))


def _bool(value: bool) -> AttributeValue:
    return AttributeValue(Sdf.ValueTypeNames.Bool, bool(value))


def _int(value: int) -> AttributeValue:
    return AttributeValue(Sdf.ValueTypeNames.Int, int(value))


#: The attribute type of each IO value type.
IO_VALUE_CONVERTERS: dict[str, Callable[[Any], AttributeValue]] = {
    "bool": _bool,
    "int": _int,
    "float": _double,
}


def _double_array(values: list[float] | None) -> AttributeValue:
    return AttributeValue(
        Sdf.ValueTypeNames.DoubleArray, [float(value) for value in values or []]
    )


def _double3(values: list[float]) -> AttributeValue:
    return AttributeValue(
        Sdf.ValueTypeNames.Double3, [float(value) for value in values]
    )


def _string_array(values: list[str]) -> AttributeValue:
    return AttributeValue(
        Sdf.ValueTypeNames.StringArray, [str(value) for value in values]
    )


def usd_value(value: AttributeValue) -> object:
    """The value in the type USD expects for the attribute."""
    converters = {
        Sdf.ValueTypeNames.DoubleArray: Vt.DoubleArray,
        Sdf.ValueTypeNames.StringArray: Vt.StringArray,
        Sdf.ValueTypeNames.Double3: lambda items: Gf.Vec3d(*items),
    }
    converter = converters.get(value.type_name)
    return converter(value.value) if converter else value.value


# -- Blending and limits -------------------------------------------------------------


def blending_values(blending: dict | None, attribute_names: BlendingNames) -> dict:
    """The attributes a blending dict is stored as."""
    if not blending:
        return {
            attribute_names.kind: _token("none"),
            attribute_names.radius: _double(0.0),
        }
    token = BLENDING_NAME_TOKENS.get(blending.get("blending_name", ""))
    if token is None:
        raise RoutineWriteError(f"Unknown blending {blending.get('blending_name')!r}.")
    values = {
        attribute_names.kind: _token(token),
        attribute_names.radius: _double(blending.get("position_zone_radius") or 0.0),
    }
    if blending.get("min_velocity_in_percent") is not None:
        values[attribute_names.minimum_velocity] = _int(
            blending["min_velocity_in_percent"]
        )
    if blending.get("position_zone_percentage") is not None:
        values[attribute_names.zone] = _double(blending["position_zone_percentage"])
    return values


def blending_dict(
    token: str,
    radius_millimeters: float,
    minimum_velocity_percent: int | None = None,
    zone_percent: float | None = None,
) -> dict | None:
    if token == "auto":
        blending: dict[str, Any] = {"blending_name": "BlendingAuto"}
        if minimum_velocity_percent is not None:
            blending["min_velocity_in_percent"] = int(minimum_velocity_percent)
        return blending
    if token != "position":
        return None
    blending = {"blending_name": "BlendingPosition"}
    # A radius of 0 next to a zone percentage stands for no radius.
    if radius_millimeters or zone_percent is None:
        blending["position_zone_radius"] = radius_millimeters
    if zone_percent is not None:
        blending["position_zone_percentage"] = zone_percent
    return blending


def _global_limit_attributes(limits: dict | None) -> dict:
    limits = limits or {}
    return {
        name: _double(limits.get(key) or 0.0)
        for key, name in GLOBAL_LIMIT_ATTRIBUTES.items()
    }


def _limits_override_attributes(limits: dict | None) -> dict:
    attributes = {}
    for key, value in (limits or {}).items():
        name = LIMITS_OVERRIDE_ATTRIBUTES.get(key)
        if name is None or value is None:
            continue
        is_list = isinstance(value, (list, tuple))
        attributes[name] = _double_array(value) if is_list else _double(value)
    return attributes


# -- The routine -------------------------------------------------------------------


def _routine_attributes(config: CommandRoutinePlannerConfig) -> dict:
    # A torque limit of 0 keeps the robot's own limit for that joint.
    torque_limits = [limit or 0.0 for limit in config.torque_limits or []]
    return {
        names.KIND_ATTRIBUTE: _token(names.ROUTINE_KIND),
        names.DESCRIPTION_ATTRIBUTE: _string(config.description),
        names.COLLISION_SETUP_ATTRIBUTE: _string(config.collision_setup),
        names.PAYLOAD_ATTRIBUTE: _string(config.payload_name),
        names.DEFAULT_COLLISION_FREE_ATTRIBUTE: _bool(
            config.collision_setup is not None
        ),
        names.TORQUE_LIMITS_ATTRIBUTE: _double_array(torque_limits),
        names.SINGULARITY_HANDLING_ATTRIBUTE: _token(config.singularity_handling or ""),
        names.CYCLE_TIME_ATTRIBUTE: _int(config.cycle_time or 0),
        names.COLLISION_FREE_MAX_ITERATIONS_ATTRIBUTE: _int(config.cf_max_iterations),
        names.COLLISION_FREE_STEP_SIZE_ATTRIBUTE: _double(config.cf_step_size or 0.0),
        names.MOUNTING_OFFSET_ATTRIBUTE: _double3(config.mounting_offset),
        names.MOUNTING_ROTATION_ATTRIBUTE: _double3(config.mounting_rotation),
        names.FORMER_NAMES_ATTRIBUTE: _string_array(config.former_names),
        **_global_limit_attributes(config.global_limits),
        **blending_values(config.global_blending, ROUTINE_BLENDING),
    }


def _routine_custom_data(config: CommandRoutinePlannerConfig) -> dict:
    collision_setup = config.routine_collision_setup
    segment_setups = [setup.model_dump() for setup in config.segment_collision_setups]
    return {
        names.ROUTINE_COLLISION_SETUP_KEY: (
            collision_setup.model_dump() if collision_setup else None
        ),
        names.SEGMENT_COLLISION_SETUPS_KEY: segment_setups or None,
        names.ROUTINE_PAYLOAD_KEY: config.routine_payload,
    }


def _initial_attributes(routine_id: str) -> dict:
    return {
        names.SCHEMA_VERSION_ATTRIBUTE: _int(names.SCHEMA_VERSION),
        names.ROUTINE_ID_ATTRIBUTE: _string(routine_id),
        names.START_JOINT_POSITION_ATTRIBUTE: _double_array([]),
        names.DEFAULT_PATH_TYPE_ATTRIBUTE: _token("ptp"),
        names.DEFAULT_JOINT_VELOCITY_SCALE_ATTRIBUTE: _double(1.0),
    }


# -- Motion commands ---------------------------------------------------------------


def _pose_overrides(pose: PoseConfig) -> dict:
    """The overrides a pose sets; one it leaves out uses the routine default."""
    overrides = _limits_override_attributes(pose.limits_override)
    if pose.blending:
        overrides.update(blending_values(pose.blending, COMMAND_BLENDING))
    if not pose.collision_check:
        overrides[names.COLLISION_FREE_ATTRIBUTE] = _bool(False)
    if pose.collision_setup:
        overrides[names.COMMAND_COLLISION_SETUP_ATTRIBUTE] = _string(
            pose.collision_setup
        )
    if pose.payload_name:
        overrides[names.COMMAND_PAYLOAD_ATTRIBUTE] = _string(pose.payload_name)
    return overrides


def _path_option_attributes(pose: PoseConfig) -> dict:
    options = pose.path_options
    attributes = {
        names.SPLINE_PARAMETERS_ATTRIBUTE: _double_array(
            options.control_path_parameters
        ),
        names.PIN_KINEMATIC_BRANCH_ATTRIBUTE: _bool(options.pin_kinematic_branch),
    }
    constraint = options.direction_constraint
    if constraint is not None:
        attributes[names.DIRECTION_WORLD_ATTRIBUTE] = _double3(constraint.world)
        attributes[names.DIRECTION_TCP_ATTRIBUTE] = _double3(constraint.tcp)
        attributes[names.DIRECTION_TOLERANCE_ATTRIBUTE] = _double(
            constraint.tolerance_deg
        )
    if options.constrained_orientation_deg is not None:
        attributes[names.CONSTRAINED_ORIENTATION_ATTRIBUTE] = _double(
            options.constrained_orientation_deg
        )
    return attributes


def _pose_relationships(pose: PoseConfig, tcp_path_for: Callable[[str], str]) -> dict:
    options = pose.path_options
    via = [options.via_pose_prim_path] if options.via_pose_prim_path else []
    relationships = {
        names.TARGET_RELATIONSHIP: [pose.prim_path],
        names.VIA_RELATIONSHIP: via + list(options.control_pose_prim_paths),
    }
    if pose.tcp_name:
        relationships[names.TCP_RELATIONSHIP] = [tcp_path_for(pose.tcp_name)]
    return relationships


def _pose_values(pose: PoseConfig, tcp_path_for: Callable[[str], str]) -> CommandValues:
    if pose.motion_type not in MOTION_TYPES:
        raise RoutineWriteError(
            f"The motion type {pose.motion_type} has no stored form."
        )
    if not pose.prim_path:
        raise RoutineWriteError("A motion command has no target pose.")
    token, constrained = MOTION_TYPES[pose.motion_type]
    attributes = {
        names.COMMAND_TYPE_ATTRIBUTE: _token(token),
        names.INTENT_ATTRIBUTE: _string(""),
        names.ENABLED_ATTRIBUTE: _bool(True),
        names.TARGET_JOINT_POSITION_ATTRIBUTE: _double_array(
            pose.selected_joint_config
        ),
        names.DIRECTION_CONSTRAINED_ATTRIBUTE: _bool(constrained),
        **_path_option_attributes(pose),
        **_pose_overrides(pose),
    }
    relationships = _pose_relationships(pose, tcp_path_for)
    return CommandValues(attributes, relationships, {names.IO_CONDITION_KEY: None})


# -- Other commands ----------------------------------------------------------------


def io_value_type(value: object) -> str:
    # bool first: a bool is an int to Python.
    if isinstance(value, bool):
        return "bool"
    if isinstance(value, int):
        return "int"
    if isinstance(value, float):
        return "float"
    raise RoutineWriteError(f"The IO value {value!r} is no bool, int or float.")


def _set_io_attributes(command: SetIOCommandConfig) -> dict:
    value_type = io_value_type(command.value)
    return {
        names.COMMAND_TYPE_ATTRIBUTE: _token("setIo"),
        names.IO_NAME_ATTRIBUTE: _string(command.io),
        names.IO_VALUE_TYPE_ATTRIBUTE: _token(value_type),
        names.IO_VALUE_ATTRIBUTES[value_type]: IO_VALUE_CONVERTERS[value_type](
            command.value
        ),
        names.IO_ORIGIN_ATTRIBUTE: _token(command.io_origin),
    }


def trigger_attributes(trigger: IOTriggerConfig | None) -> dict:
    """The io:at* attributes of an IO trigger; none for a command without one."""
    if trigger is None:
        return {}
    attributes = {
        names.IO_AT_KIND_ATTRIBUTE: _token(TRIGGER_KIND_TOKENS[trigger.kind]),
        TRIGGER_VALUE_ATTRIBUTES[trigger.kind]: _double(trigger.value),
    }
    if trigger.reference is not None:
        attributes[names.IO_AT_REFERENCE_ATTRIBUTE] = _token(trigger.reference)
    return attributes


def io_condition(command: WaitForIOCommandConfig | PauseOnIOCommandConfig) -> dict:
    """The condition tree of a planner wait: one condition."""
    # Raises RoutineWriteError for a value no IO can hold; the type is not stored.
    io_value_type(command.value)
    condition = {
        "io": command.io,
        "value": command.value,
        "comparator": command.comparator,
        "negate": False,
        "origin": command.io_origin,
    }
    return {"condition": condition}


def _overlay_attributes(command: CommandConfig) -> dict:
    if isinstance(command, SetIOCommandConfig):
        return _set_io_attributes(command)
    if isinstance(command, WaitForIOCommandConfig):
        # A timeout of 0 stands for no timeout.
        return {
            names.COMMAND_TYPE_ATTRIBUTE: _token("waitForIo"),
            names.IO_TIMEOUT_ATTRIBUTE: _int(command.timeout_ms or 0),
        }
    if isinstance(command, PauseOnIOCommandConfig):
        return {names.COMMAND_TYPE_ATTRIBUTE: _token("pauseOnIo")}
    if isinstance(command, WaitForTimeCommandConfig):
        return {
            names.COMMAND_TYPE_ATTRIBUTE: _token("waitTime"),
            names.WAIT_DURATION_ATTRIBUTE: _int(command.duration_ms),
        }
    if isinstance(command, MarkerCommandConfig):
        return {
            names.COMMAND_TYPE_ATTRIBUTE: _token("marker"),
            names.MARKER_NAME_ATTRIBUTE: _string(command.name),
        }
    raise RoutineWriteError(f"The command {command.type} has no stored form.")


def command_values(
    command: CommandConfig, tcp_path_for: Callable[[str], str] = str
) -> CommandValues:
    if isinstance(command, PoseConfig):
        return _pose_values(command, tcp_path_for)
    waits = (WaitForIOCommandConfig, PauseOnIOCommandConfig)
    attributes = {
        **_overlay_attributes(command),
        names.INTENT_ATTRIBUTE: _string(command.intent),
        names.ENABLED_ATTRIBUTE: _bool(True),
    }
    if isinstance(command, (SetIOCommandConfig, *waits)):
        attributes.update(trigger_attributes(command.trigger))
    condition = io_condition(command) if isinstance(command, waits) else None
    return CommandValues(attributes, {}, {names.IO_CONDITION_KEY: condition})


# -- What is not stored ------------------------------------------------------------


def not_stored_fields(config: CommandRoutinePlannerConfig) -> list[str]:
    """The fields of *config* whose value the stage cannot keep. The card's view and
    the IK candidates are left out: they are not the routine's."""
    unknown = set((config.global_limits or {}).keys()) - GLOBAL_LIMIT_ATTRIBUTES.keys()
    not_stored = [f"global_limits.{key}" for key in sorted(unknown)]
    for index, command in enumerate(config.commands):
        if not isinstance(command, PoseConfig):
            continue
        keys = set((command.limits_override or {}).keys())
        unknown = keys - LIMITS_OVERRIDE_ATTRIBUTES.keys()
        not_stored += [
            f"commands[{index}].limits_override.{key}" for key in sorted(unknown)
        ]
    return not_stored


def routine_values(
    config: CommandRoutinePlannerConfig,
    tcp_path_for: Callable[[str], str] = str,
    routine_id: str = "",
) -> RoutineValues:
    """What *config* is stored as. Raises RoutineWriteError for a value that has no
    stored form. *tcp_path_for* turns a TCP name into the TCP prim path."""
    if not config.name.strip():
        raise RoutineWriteError("A routine needs a name.")
    tcp_path = tcp_path_for(config.tcp_name) if config.tcp_name else None
    relationships = {
        names.MOTION_GROUP_RELATIONSHIP: _targets(config.robot_prim_path),
        names.TCP_RELATIONSHIP: _targets(tcp_path),
        names.REFERENCE_FRAME_RELATIONSHIP: _targets(config.reference_frame_path),
    }
    return RoutineValues(
        display_name=config.name,
        attributes=_routine_attributes(config),
        initial_attributes=_initial_attributes(routine_id),
        relationships=relationships,
        custom_data=_routine_custom_data(config),
        commands=[command_values(command, tcp_path_for) for command in config.commands],
        not_stored=not_stored_fields(config),
    )


def _targets(path: str | None) -> list[str]:
    return [path] if path else []


# -- Comparing ---------------------------------------------------------------------


def values_equal(left: object, right: object) -> bool:
    """Whether two values are the same, floats within a tolerance, lists and dicts
    item by item."""
    if isinstance(left, dict) or isinstance(right, dict):
        return _dicts_equal(left, right)
    if isinstance(left, bool) or isinstance(right, bool):
        return left == right
    if isinstance(left, (int, float)) and isinstance(right, (int, float)):
        return math.isclose(left, right, rel_tol=1e-9, abs_tol=1e-9)
    if isinstance(left, str) or isinstance(right, str) or left is None or right is None:
        return left == right
    return _sequences_equal(left, right)


def _dicts_equal(left: object, right: object) -> bool:
    if not isinstance(left, dict) or not isinstance(right, dict):
        return False
    if left.keys() != right.keys():
        return False
    return all(values_equal(left[key], right[key]) for key in left)


def _sequences_equal(left: Any, right: Any) -> bool:
    try:
        left_items, right_items = list(left), list(right)
    except TypeError:
        return bool(left == right)
    if len(left_items) != len(right_items):
        return False
    return all(values_equal(a, b) for a, b in zip(left_items, right_items))


def canonical_text(value: object) -> str:
    """A text form of *value* that is the same for equal values, dict order aside."""
    if isinstance(value, dict):
        items = sorted((str(key), canonical_text(item)) for key, item in value.items())
        return "{" + ",".join(f"{key}:{item}" for key, item in items) + "}"
    if isinstance(value, (list, tuple)):
        return "[" + ",".join(canonical_text(item) for item in value) + "]"
    if isinstance(value, float):
        return repr(round(value, 9))
    if isinstance(value, AttributeValue):
        return canonical_text(value.value)
    return repr(value)


def _command_view(command: CommandValues, leave_out: frozenset[str]) -> dict:
    attributes = {
        name: value
        for name, value in command.attributes.items()
        if name not in leave_out
    }
    return {
        "attributes": attributes,
        "relationships": command.relationships,
        "customData": command.custom_data,
    }


def values_fingerprint(
    values: RoutineValues, leave_out: frozenset[str] = frozenset()
) -> str:
    """A short hash of what *values* store, without the properties in *leave_out*."""
    view = {
        "name": values.display_name,
        "attributes": {
            name: value
            for name, value in values.attributes.items()
            if name not in leave_out
        },
        "relationships": values.relationships,
        "customData": values.custom_data,
        "commands": [_command_view(command, leave_out) for command in values.commands],
    }
    return hashlib.sha256(canonical_text(view).encode("utf-8")).hexdigest()

"""Reading a routine prim back into a planner config.

A routine that cannot be read in full is still returned, with an error or a warning
entry for each part that was left out, so the planner can show it and say why.
Errors keep the routine from being planned or published; warnings do not.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from pydantic import ValidationError
from pxr import Sdf, Usd

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandConfig,
    CommandRoutinePlannerConfig,
    DirectionConstraintConfig,
    IOTriggerConfig,
    MarkerCommandConfig,
    PathOptions,
    PauseOnIOCommandConfig,
    PoseConfig,
    RoutineCollisionSetup,
    SetIOCommandConfig,
    WaitForIOCommandConfig,
    WaitForTimeCommandConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_values import (
    COMMAND_BLENDING,
    GLOBAL_LIMIT_ATTRIBUTES,
    LIMITS_OVERRIDE_ATTRIBUTES,
    MOTION_TYPES,
    ROUTINE_BLENDING,
    TRIGGER_KIND_TOKENS,
    TRIGGER_VALUE_ATTRIBUTES,
    BlendingNames,
    blending_dict,
)
from wandelbots.omni.usd import command_routine_properties as names
from wandelbots.omni.usd.custom_data_values import from_custom_data

#: (command:type token, directionConstrained) -> planner motion type.
TOKEN_MOTION_TYPES = {stored: motion for motion, stored in MOTION_TYPES.items()}
#: io:atKind token -> IO trigger kind of the planner config.
TOKEN_TRIGGER_KINDS = {token: kind for kind, token in TRIGGER_KIND_TOKENS.items()}
#: Paths of the children a traversal may also see through an instance.
CHILDREN_PREDICATE = Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)


@dataclass(frozen=True)
class PublishedRoutine:
    """What the routine was last published to NOVA as."""

    dataset: str
    revision: int
    routine_id: str
    fingerprint: str


@dataclass
class RoutineReading:
    prim_path: str
    config: CommandRoutinePlannerConfig
    routine_id: str
    #: True for a routine written by a newer build, seen through an instance or
    #: naming several motion groups: it is shown, never written.
    read_only: bool
    published: PublishedRoutine | None
    #: The published:* values belong to the routine this prim was copied from.
    published_from_copy: bool
    #: The command prim of each command of config, in the same order.
    command_paths: list[str]
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


class _Problems:
    def __init__(self) -> None:
        self.errors: list[str] = []
        self.warnings: list[str] = []
        self.read_only = False


def authored_value(prim: Usd.Prim, name: str) -> Any:
    """The authored value of attribute *name*, or None; never a schema fallback."""
    attribute = prim.GetAttribute(name)
    if not attribute or not attribute.HasAuthoredValue():
        return None
    return attribute.Get()


def custom_data_value(prim: Usd.Prim, key: str) -> Any:
    """The plain Python value stored under customData *key*, or None."""
    value = prim.GetCustomDataByKey(key)
    return None if value is None else from_custom_data(value)


def _required(prim: Usd.Prim, name: str, problems: _Problems) -> Any:
    value = authored_value(prim, name)
    if value is None:
        problems.errors.append(f"{prim.GetPath()}: {name} has no value.")
    return value


def _token(
    prim: Usd.Prim, name: str, allowed: tuple[str, ...], problems: _Problems
) -> str | None:
    value = _required(prim, name, problems)
    if value is None:
        return None
    if str(value) not in allowed:
        problems.errors.append(
            f"{prim.GetPath()}: {name} has the unknown value {value!r}."
        )
        return None
    return str(value)


def _floats(value: Any) -> list[float] | None:
    return None if value is None else [float(item) for item in value]


def relationship_targets(prim: Usd.Prim, name: str) -> list[Sdf.Path]:
    relationship = prim.GetRelationship(name)
    return list(relationship.GetTargets()) if relationship else []


def _target_prim(
    prim: Usd.Prim, name: str, path: Sdf.Path, problems: _Problems
) -> Usd.Prim | None:
    target = prim.GetStage().GetPrimAtPath(path)
    if not target or not target.IsActive():
        problems.errors.append(f"{prim.GetPath()}: {name} target {path} is missing.")
        return None
    return target


def _single_target(prim: Usd.Prim, name: str, problems: _Problems) -> Usd.Prim | None:
    """The one target of an optional relationship; None without one."""
    targets = relationship_targets(prim, name)
    if not targets:
        return None
    if len(targets) > 1:
        problems.errors.append(f"{prim.GetPath()}: {name} has more than one target.")
        return None
    return _target_prim(prim, name, targets[0], problems)


def _tcp_name(prim: Usd.Prim, problems: _Problems) -> str | None:
    """The TCP of a routine or a command is the prim name of the target; no target
    is the flange, or for a command the routine's TCP."""
    tcp = _single_target(prim, names.TCP_RELATIONSHIP, problems)
    return tcp.GetName() if tcp else None


# -- Blending and limits -------------------------------------------------------------


def _blending(prim: Usd.Prim, attribute_names: BlendingNames) -> dict | None:
    token = authored_value(prim, attribute_names.kind)
    if token is None:
        return None
    radius = authored_value(prim, attribute_names.radius) or 0.0
    return blending_dict(
        str(token),
        float(radius),
        authored_value(prim, attribute_names.minimum_velocity),
        authored_value(prim, attribute_names.zone),
    )


def _limits_override(prim: Usd.Prim) -> dict | None:
    limits = {}
    for key, name in LIMITS_OVERRIDE_ATTRIBUTES.items():
        value = authored_value(prim, name)
        if value is None:
            continue
        is_array = not isinstance(value, (int, float))
        limits[key] = _floats(value) if is_array else float(value)
    return limits or None


# -- Commands ------------------------------------------------------------------------


def _direction_constraint(prim: Usd.Prim) -> DirectionConstraintConfig | None:
    world = authored_value(prim, names.DIRECTION_WORLD_ATTRIBUTE)
    tcp = authored_value(prim, names.DIRECTION_TCP_ATTRIBUTE)
    tolerance = authored_value(prim, names.DIRECTION_TOLERANCE_ATTRIBUTE)
    if world is None or tcp is None or tolerance is None:
        return None
    return DirectionConstraintConfig(
        world=[float(item) for item in world],
        tcp=[float(item) for item in tcp],
        tolerance_deg=float(tolerance),
    )


def _check_targets_exist(
    prim: Usd.Prim, name: str, targets: list[Sdf.Path], problems: _Problems
) -> None:
    """An error for each target that is gone; the command keeps its paths, so a
    write does not drop them."""
    for target in targets:
        _target_prim(prim, name, target, problems)


def _path_options(prim: Usd.Prim, motion_type: str, problems: _Problems) -> PathOptions:
    via_targets = relationship_targets(prim, names.VIA_RELATIONSHIP)
    _check_targets_exist(prim, names.VIA_RELATIONSHIP, via_targets, problems)
    via = [path.pathString for path in via_targets]
    parameters = _required(prim, names.SPLINE_PARAMETERS_ATTRIBUTE, problems)
    pin = _required(prim, names.PIN_KINEMATIC_BRANCH_ATTRIBUTE, problems)
    orientation = authored_value(prim, names.CONSTRAINED_ORIENTATION_ATTRIBUTE)
    return PathOptions(
        via_pose_prim_path=via[0] if motion_type == "PathCircle" and via else None,
        control_pose_prim_paths=via if motion_type == "PathCubicSpline" else [],
        control_path_parameters=_floats(parameters) or [],
        direction_constraint=_direction_constraint(prim),
        constrained_orientation_deg=None if orientation is None else float(orientation),
        pin_kinematic_branch=bool(pin),
    )


def _motion_type(prim: Usd.Prim, command_type: str, problems: _Problems) -> str:
    # collisionFree is a PTP planned collision-free; the planner has no own type for it.
    if command_type == "collisionFree":
        return "PathCartesianPTP"
    constrained = _required(prim, names.DIRECTION_CONSTRAINED_ATTRIBUTE, problems)
    motion_type = TOKEN_MOTION_TYPES.get((command_type, bool(constrained)))
    if motion_type is None:
        problems.errors.append(
            f"{prim.GetPath()}: a {command_type} cannot be direction constrained."
        )
        return TOKEN_MOTION_TYPES[(command_type, False)]
    return motion_type


def _read_pose(
    prim: Usd.Prim, command_type: str, problems: _Problems
) -> PoseConfig | None:
    targets = relationship_targets(prim, names.TARGET_RELATIONSHIP)
    if len(targets) != 1:
        problems.errors.append(f"{prim.GetPath()}: a motion needs one target pose.")
        return None
    _check_targets_exist(prim, names.TARGET_RELATIONSHIP, targets, problems)
    motion_type = _motion_type(prim, command_type, problems)
    joints = _required(prim, names.TARGET_JOINT_POSITION_ATTRIBUTE, problems)
    collision_free = authored_value(prim, names.COLLISION_FREE_ATTRIBUTE)
    return PoseConfig(
        prim_path=targets[0].pathString,
        motion_type=motion_type,
        selected_joint_config=_floats(joints) or None,
        tcp_name=_tcp_name(prim, problems),
        blending=_blending(prim, COMMAND_BLENDING),
        limits_override=_limits_override(prim),
        collision_setup=authored_value(prim, names.COMMAND_COLLISION_SETUP_ATTRIBUTE),
        collision_check=collision_free is not False,
        payload_name=authored_value(prim, names.COMMAND_PAYLOAD_ATTRIBUTE),
        path_options=_path_options(prim, motion_type, problems),
    )


def _trigger(prim: Usd.Prim, problems: _Problems) -> IOTriggerConfig | None:
    """The trigger of an IO command; None without one. An unreadable trigger adds an
    error entry and gives None too."""
    if authored_value(prim, names.IO_AT_KIND_ATTRIBUTE) is None:
        return None
    token = _token(prim, names.IO_AT_KIND_ATTRIBUTE, names.IO_AT_KINDS, problems)
    if token is None:
        return None
    kind = TOKEN_TRIGGER_KINDS[token]
    value = _required(prim, TRIGGER_VALUE_ATTRIBUTES[kind], problems)
    reference = None
    if kind != "path_fraction":
        reference = _token(
            prim, names.IO_AT_REFERENCE_ATTRIBUTE, names.IO_AT_REFERENCES, problems
        )
    if value is None or (kind != "path_fraction" and reference is None):
        return None
    try:
        trigger = IOTriggerConfig.model_validate(
            {"kind": kind, "value": float(value), "reference": reference}
        )
    except ValidationError as error:
        reason = error.errors()[0]["msg"]
        problems.errors.append(f"{prim.GetPath()}: the IO trigger is invalid: {reason}")
        return None
    return trigger


def _read_set_io(prim: Usd.Prim, problems: _Problems) -> SetIOCommandConfig | None:
    name = _required(prim, names.IO_NAME_ATTRIBUTE, problems)
    value_type = _token(
        prim, names.IO_VALUE_TYPE_ATTRIBUTE, names.IO_VALUE_TYPES, problems
    )
    origin = _required(prim, names.IO_ORIGIN_ATTRIBUTE, problems)
    if name is None or value_type is None or origin is None:
        return None
    value = _required(prim, names.IO_VALUE_ATTRIBUTES[value_type], problems)
    if value is None:
        return None
    value = {"bool": bool, "int": int, "float": float}[value_type](value)
    return SetIOCommandConfig(io=str(name), value=value, io_origin=str(origin))


def _single_condition(prim: Usd.Prim, problems: _Problems) -> dict | None:
    """The one condition of the IO condition tree; the planner reads no other form."""
    tree = custom_data_value(prim, names.IO_CONDITION_KEY)
    condition = (
        tree.get("condition") if isinstance(tree, dict) and len(tree) == 1 else None
    )
    required = {"io", "value", "comparator", "origin"}
    if not isinstance(condition, dict) or not required <= condition.keys():
        problems.errors.append(
            f"{prim.GetPath()}: the planner reads a single IO condition only."
        )
        return None
    if condition.get("negate"):
        problems.errors.append(
            f"{prim.GetPath()}: the planner cannot negate a condition."
        )
        return None
    return condition


def _read_wait(
    prim: Usd.Prim, command_type: str, problems: _Problems
) -> WaitForIOCommandConfig | PauseOnIOCommandConfig | None:
    condition = _single_condition(prim, problems)
    if condition is None:
        return None
    fields = {
        "io": str(condition["io"]),
        "value": condition["value"],
        "comparator": str(condition["comparator"]),
        "io_origin": str(condition["origin"]),
    }
    if command_type == "pauseOnIo":
        return PauseOnIOCommandConfig(**fields)
    timeout = _required(prim, names.IO_TIMEOUT_ATTRIBUTE, problems)
    if timeout is None:
        return None
    # A timeout of 0 stands for no timeout.
    return WaitForIOCommandConfig(**fields, timeout_ms=int(timeout) or None)


def _read_io(
    prim: Usd.Prim, command_type: str, problems: _Problems
) -> SetIOCommandConfig | WaitForIOCommandConfig | PauseOnIOCommandConfig | None:
    errors_before = len(problems.errors)
    trigger = _trigger(prim, problems)
    if len(problems.errors) > errors_before:
        # Sent without its trigger the command would fire at the wrong place.
        return None
    command: SetIOCommandConfig | WaitForIOCommandConfig | PauseOnIOCommandConfig | None
    if command_type == "setIo":
        command = _read_set_io(prim, problems)
    else:
        command = _read_wait(prim, command_type, problems)
    if command is not None:
        command.trigger = trigger
    return command


def _read_overlay(
    prim: Usd.Prim, command_type: str, problems: _Problems
) -> CommandConfig | None:
    command: CommandConfig | None
    if command_type in names.IO_COMMAND_TYPES:
        command = _read_io(prim, command_type, problems)
    elif command_type == "waitTime":
        milliseconds = _required(prim, names.WAIT_DURATION_ATTRIBUTE, problems)
        command = (
            None
            if milliseconds is None
            else WaitForTimeCommandConfig(duration_ms=int(milliseconds))
        )
    else:
        marker = _required(prim, names.MARKER_NAME_ATTRIBUTE, problems)
        command = None if marker is None else MarkerCommandConfig(name=str(marker))
    intent = _required(prim, names.INTENT_ATTRIBUTE, problems)
    if command is not None and not isinstance(command, PoseConfig):
        command.intent = str(intent) if intent else None
    return command


def _read_command(prim: Usd.Prim, problems: _Problems) -> CommandConfig | None:
    command_type = _token(
        prim, names.COMMAND_TYPE_ATTRIBUTE, names.COMMAND_TYPES, problems
    )
    if command_type is None:
        return None
    if command_type in names.MOTION_COMMAND_TYPES:
        return _read_pose(prim, command_type, problems)
    return _read_overlay(prim, command_type, problems)


def _usable_command_prim(
    stage: Usd.Stage, routine_path: Sdf.Path, target: Sdf.Path, problems: _Problems
) -> Usd.Prim | None:
    if target.GetParentPath() != routine_path:
        problems.warnings.append(f"{target} is no command of {routine_path}; skipped.")
        return None
    command_prim = stage.GetPrimAtPath(target)
    if not command_prim or not command_prim.IsActive():
        problems.warnings.append(
            f"The command {target} is missing or inactive; skipped."
        )
        return None
    return command_prim


def _read_commands(prim: Usd.Prim, problems: _Problems) -> tuple[list, list[str]]:
    commands: list[CommandConfig] = []
    paths: list[str] = []
    listed: set[Sdf.Path] = set()
    for target in relationship_targets(prim, names.COMMANDS_RELATIONSHIP):
        if target in listed:
            problems.warnings.append(f"The command {target} is listed twice; run once.")
            continue
        listed.add(target)
        command_prim = _usable_command_prim(
            prim.GetStage(), prim.GetPath(), target, problems
        )
        if command_prim is None:
            continue
        if authored_value(command_prim, names.ENABLED_ATTRIBUTE) is False:
            continue
        command = _read_command(command_prim, problems)
        if command is not None:
            commands.append(command)
            paths.append(target.pathString)
    _warn_unlisted_children(prim, listed, problems)
    return commands, paths


def _warn_unlisted_children(
    prim: Usd.Prim, listed: set[Sdf.Path], problems: _Problems
) -> None:
    for child in prim.GetFilteredChildren(CHILDREN_PREDICATE):
        if child.GetPath() in listed:
            continue
        if not child.GetAttribute(names.COMMAND_TYPE_ATTRIBUTE):
            continue
        problems.warnings.append(
            f"The command {child.GetPath()} is not in the routine."
        )


# -- The routine ---------------------------------------------------------------------


def _global_limits(prim: Usd.Prim, problems: _Problems) -> dict | None:
    # A limit of 0 stands for the robot's own limit.
    limits = {}
    for key, name in GLOBAL_LIMIT_ATTRIBUTES.items():
        value = _required(prim, name, problems)
        if value:
            limits[key] = float(value)
    return limits or None


def _global_blending(prim: Usd.Prim, problems: _Problems) -> dict | None:
    _token(prim, ROUTINE_BLENDING.kind, names.BLENDING_TYPES, problems)
    _required(prim, ROUTINE_BLENDING.radius, problems)
    return _blending(prim, ROUTINE_BLENDING)


def _motion_group_path(prim: Usd.Prim, problems: _Problems) -> str | None:
    """The routine's robot. Several targets are kept on the stage: the routine is
    read with the first and is read-only, so no write drops the others."""
    targets = relationship_targets(prim, names.MOTION_GROUP_RELATIONSHIP)
    if not targets:
        problems.errors.append(f"{prim.GetPath()}: motionGroup has no target.")
        return None
    if len(targets) > 1:
        problems.warnings.append(
            f"{prim.GetPath()} names {len(targets)} motion groups; this build plans "
            "with the first and shows the routine read-only."
        )
        problems.read_only = True
    target = _target_prim(prim, "motionGroup", targets[0], problems)
    return target.GetPath().pathString if target else None


def _reference_frame_path(prim: Usd.Prim, problems: _Problems) -> str | None:
    frame = _single_target(prim, names.REFERENCE_FRAME_RELATIONSHIP, problems)
    return frame.GetPath().pathString if frame else None


def _text(prim: Usd.Prim, name: str, problems: _Problems) -> str | None:
    """An authored string or token; empty stands for none."""
    value = _required(prim, name, problems)
    return str(value) if value else None


def _number(prim: Usd.Prim, name: str, problems: _Problems) -> float | None:
    """An authored number; 0 stands for none."""
    value = _required(prim, name, problems)
    return value or None


def _torque_limits(prim: Usd.Prim, problems: _Problems) -> list | None:
    # A torque limit of 0 keeps the robot's own limit for that joint.
    limits = _required(prim, names.TORQUE_LIMITS_ATTRIBUTE, problems)
    return [float(limit) or None for limit in limits] if limits else None


def _collision_setups(prim: Usd.Prim) -> dict:
    routine_setup = custom_data_value(prim, names.ROUTINE_COLLISION_SETUP_KEY)
    segment_setups = custom_data_value(prim, names.SEGMENT_COLLISION_SETUPS_KEY) or []
    return {
        "routine_collision_setup": (
            RoutineCollisionSetup.model_validate(routine_setup)
            if routine_setup
            else None
        ),
        "segment_collision_setups": [
            RoutineCollisionSetup.model_validate(setup) for setup in segment_setups
        ],
        "routine_payload": custom_data_value(prim, names.ROUTINE_PAYLOAD_KEY),
    }


def _planning_fields(prim: Usd.Prim, problems: _Problems) -> dict:
    iterations = _required(
        prim, names.COLLISION_FREE_MAX_ITERATIONS_ATTRIBUTE, problems
    )
    offset = _required(prim, names.MOUNTING_OFFSET_ATTRIBUTE, problems)
    rotation = _required(prim, names.MOUNTING_ROTATION_ATTRIBUTE, problems)
    former_names = _required(prim, names.FORMER_NAMES_ATTRIBUTE, problems)
    cycle_time = _number(prim, names.CYCLE_TIME_ATTRIBUTE, problems)
    fields = {
        "torque_limits": _torque_limits(prim, problems),
        "singularity_handling": _text(
            prim, names.SINGULARITY_HANDLING_ATTRIBUTE, problems
        ),
        "cycle_time": None if cycle_time is None else int(cycle_time),
        "cf_step_size": _number(
            prim, names.COLLISION_FREE_STEP_SIZE_ATTRIBUTE, problems
        ),
        "mounting_offset": _floats(offset) or [0.0, 0.0, 0.0],
        "mounting_rotation": _floats(rotation) or [0.0, 0.0, 0.0],
        "former_names": [str(name) for name in former_names or []],
    }
    if iterations is not None:
        fields["cf_max_iterations"] = int(iterations)
    return fields


def _config(
    prim: Usd.Prim, problems: _Problems
) -> tuple[CommandRoutinePlannerConfig, list[str]]:
    commands, paths = _read_commands(prim, problems)
    config = CommandRoutinePlannerConfig(
        name=prim.GetDisplayName() or prim.GetName(),
        description=_text(prim, names.DESCRIPTION_ATTRIBUTE, problems),
        robot_prim_path=_motion_group_path(prim, problems),
        tcp_name=_tcp_name(prim, problems),
        reference_frame_path=_reference_frame_path(prim, problems),
        collision_setup=_text(prim, names.COLLISION_SETUP_ATTRIBUTE, problems),
        payload_name=_text(prim, names.PAYLOAD_ATTRIBUTE, problems),
        global_limits=_global_limits(prim, problems),
        global_blending=_global_blending(prim, problems),
        commands=commands,
        **_planning_fields(prim, problems),
        **_collision_setups(prim),
    )
    return config, paths


def published_source_matches(prim: Usd.Prim) -> bool:
    """Whether the published:* values were written for this prim and not for the one
    it was copied from.

    A copy of a routine is only a hint of the published one: two prims must not claim
    the same NOVA routine. The recorded path is compared with the path of the layer
    spec that holds it, so a routine brought in by a reference still matches while a
    copy in the same layer does not.
    """
    attribute = prim.GetAttribute(names.PUBLISHED_SOURCE_PATH_ATTRIBUTE)
    if not attribute or not attribute.HasAuthoredValue():
        return False
    stack = attribute.GetPropertyStack(Usd.TimeCode.Default())
    authored_path = stack[0].path.GetPrimPath() if stack else prim.GetPath()
    return bool(attribute.Get() == authored_path.pathString)


def _published(prim: Usd.Prim) -> PublishedRoutine | None:
    values = [authored_value(prim, name) for name in names.PUBLISHED_ATTRIBUTES[:4]]
    if any(value is None for value in values) or not published_source_matches(prim):
        return None
    dataset, revision, routine_id, fingerprint = values
    return PublishedRoutine(
        str(dataset), int(revision), str(routine_id), str(fingerprint)
    )


def _is_copy(prim: Usd.Prim) -> bool:
    has_published = authored_value(prim, names.PUBLISHED_DATASET_ATTRIBUTE) is not None
    return has_published and not published_source_matches(prim)


def _check_version(prim: Usd.Prim, problems: _Problems) -> None:
    version = _required(prim, names.SCHEMA_VERSION_ATTRIBUTE, problems)
    if version is not None and int(version) > names.SCHEMA_VERSION:
        problems.warnings.append(
            f"{prim.GetPath()} was written by a newer build (format {version}); "
            "it is shown read-only."
        )
        problems.read_only = True
    if prim.IsInstanceProxy():
        problems.read_only = True


def read_routine_reading(prim: Usd.Prim | None) -> RoutineReading | None:
    """What the routine prim holds, or None for a prim that is no routine."""
    if prim is None or not names.is_routine_prim(prim):
        return None
    problems = _Problems()
    _check_version(prim, problems)
    config, command_paths = _config(prim, problems)
    is_copy = _is_copy(prim)
    if is_copy:
        problems.warnings.append(
            f"{prim.GetPath()} is a copy; the NOVA routine it was published as stays "
            "with the original."
        )
    return RoutineReading(
        prim_path=prim.GetPath().pathString,
        config=config,
        routine_id=str(authored_value(prim, names.ROUTINE_ID_ATTRIBUTE) or ""),
        read_only=problems.read_only,
        published=_published(prim),
        published_from_copy=is_copy,
        command_paths=command_paths,
        errors=problems.errors,
        warnings=problems.warnings,
    )

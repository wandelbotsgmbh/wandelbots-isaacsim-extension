"""Turn NOVA command routines back into command routine planner skills.

Everything is read from spec fields, so a dataset written by another tool imports too.
One routine becomes one skill: a skill split per TCP on export comes back as several.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from wandelbots_api_client.v2.models import DatasetPose, GetDatasetResponse

from wandelbots.omni.core.teaching_datasets.routine_models import (
    CommandRoutine,
    GeneratedPathMotionCommand,
    JointPositionReference,
    LocalPoseReference,
    PathTypeCircle,
    PathTypeCubicSpline,
    blending_to_dict,
    is_motion_command,
    unwrap,
    iter_local_pose_ids,
)

__all__ = [
    "NOVAFLOW_PREFIX",
    "OWN_METADATA_PREFIX",
    "RESOLVED_FROM_KEY",
    "ROUTINE_TARGET_KEY",
    "ImportedOverlay",
    "ImportedPose",
    "ImportedSkill",
    "StartPoseResolver",
    "foreign_metadata",
    "import_dataset_routines",
    "import_routine",
    "novaflow_metadata",
    "overlay_from_command",
    "resolved_from",
    "routine_target_of",
    "trigger_from_at",
    "unreferenced_start_pose",
]

_DEFAULT_MOTION_TYPE = "PathCartesianPTP"

#: The metadata keys this extension writes start with this; all others belong to
#: another tool and are published again unchanged.
OWN_METADATA_PREFIX = "wandelbots.isaacsim/"
#: NovaFlow's keys, which tie a routine to the flow that owns it.
NOVAFLOW_PREFIX = "novaflow."
#: On a routine NovaFlow resolved from another one: the routine it came from.
RESOLVED_FROM_KEY = "novaflow.resolved_from.command_routine"
#: On a stand-in dataset pose for a target the routine holds itself: that target,
#: serialized. Only the import writes such poses; they are never published.
ROUTINE_TARGET_KEY = "wandelbots.isaacsim/routine-target"


def foreign_metadata(metadata: Optional[dict]) -> dict[str, str]:
    """The entries of *metadata* another tool wrote."""
    return {
        key: value
        for key, value in (metadata or {}).items()
        if not key.startswith(OWN_METADATA_PREFIX)
    }


def novaflow_metadata(metadata: Optional[dict]) -> dict[str, str]:
    return {
        key: value
        for key, value in (metadata or {}).items()
        if key.startswith(NOVAFLOW_PREFIX)
    }


def resolved_from(routine: CommandRoutine) -> Optional[str]:
    """The routine NovaFlow resolved *routine* from, or None for any other routine."""
    return (routine.metadata or {}).get(RESOLVED_FROM_KEY) or None


def routine_target_of(pose: Optional[DatasetPose]) -> Optional[dict]:
    """The target a stand-in pose was made for, or None for a real dataset pose."""
    raw = (pose.metadata or {}).get(ROUTINE_TARGET_KEY) if pose else None
    if not raw:
        return None
    try:
        target = json.loads(raw)
    except ValueError:
        return None
    return target if isinstance(target, dict) else None


@dataclass
class ImportedPose:
    """One pose of an imported skill, in planner terms."""

    pose_id: Optional[str]
    name: Optional[str]
    motion_type: str = _DEFAULT_MOTION_TYPE
    selected_joint_config: Optional[list[float]] = None
    blending: Optional[dict] = None
    limits_override: Optional[dict] = None
    path_options: Optional[dict] = None
    #: False for a move with an explicit path: it stays the move it is, also when
    #: the routine carries a collision setup.
    collision_check: bool = True
    metadata: dict = field(default_factory=dict)
    routine_target: Optional[dict] = None

    def config_fields(self) -> dict:
        """The ``PoseConfig`` fields this pose reconstructs.

        ``prim_path`` is deliberately absent: it is scene state, and the caller binds the
        pose to a prim on the stage it is importing into.
        """
        fields: dict = {
            "motion_type": self.motion_type,
            "selected_joint_config": self.selected_joint_config,
            "blending": self.blending,
            "limits_override": self.limits_override,
            "collision_check": self.collision_check,
        }
        if self.metadata:
            fields["metadata"] = self.metadata
        if self.routine_target is not None:
            fields["routine_target"] = self.routine_target
        if self.path_options is not None:
            fields["path_options"] = self.path_options
        return fields


@dataclass
class ImportedOverlay:
    """One non-motion command of an imported routine, in planner terms.

    Kept as the planner's own field names rather than the wire shape, so the caller can
    hand ``config_fields()`` straight to the matching command config.
    """

    type: str
    fields: dict = field(default_factory=dict)
    #: How many motion commands precede it, which is where it goes back in the list.
    after_motion: int = 0

    def config_fields(self) -> dict:
        return {"type": self.type, **self.fields}


def _plain(value):
    """The value of an enum; ``str(IOOrigin.CONTROLLER)`` gives the repr."""
    return getattr(value, "value", value)


def _as_dict(value: Any) -> dict:
    """Flatten whatever the client hands back: wrapper, model or plain dict.

    ``IOValue``, ``IOExpression`` and ``AtTrigger`` are generated ``oneOf`` wrappers, so
    the useful fields sit one level down - and a wrapper built from a dict rather than
    parsed from a response does not always fill that level in.
    """
    inner = getattr(value, "actual_instance", value)
    if isinstance(inner, dict):
        return inner
    if inner is None:
        return {}
    try:
        return inner.to_dict() or {}
    except AttributeError:
        return {}


#: The field that holds the value of each ``at`` trigger type.
_TRIGGER_VALUE_FIELDS = {
    "distance": "millimeters",
    "path_fraction": "value",
    "time": "seconds",
}


def trigger_from_at(at: Any) -> Optional[dict]:
    """The planner's IO trigger fields for NOVA's ``at`` trigger; None without one or
    for a trigger type this build does not know."""
    trigger = _as_dict(at)
    kind = trigger.get("type")
    value = trigger.get(_TRIGGER_VALUE_FIELDS.get(str(kind), ""))
    if value is None:
        return None
    if kind == "path_fraction":
        return {"kind": kind, "value": value}
    reference = _plain(trigger.get("reference"))
    if reference is None:
        return None
    return {"kind": kind, "value": value, "reference": reference}


def overlay_from_command(command: Any, index: int) -> Optional[ImportedOverlay]:
    """Read one overlay command back into planner fields.

    Only the fields the planner can edit are taken; anything else the routine carries
    (a marker payload) has no editor, so it is left behind rather than silently
    half-restored - the warning names it.
    """
    overlay = _overlay_fields(command, index)
    metadata = foreign_metadata(getattr(command, "metadata", None))
    if overlay is not None and metadata:
        overlay.fields["metadata"] = metadata
    return overlay


def _overlay_fields(command: Any, index: int) -> Optional[ImportedOverlay]:
    kind = getattr(command, "type", None)
    intent = getattr(command, "intent", None)

    def io_bits(value_holder: Any) -> dict:
        io_value = _as_dict(getattr(value_holder, "io_value", None))
        return {"io": io_value.get("io", ""), "value": io_value.get("value", False)}

    if kind == "set_io":
        return ImportedOverlay(
            "set_io",
            {
                **io_bits(command),
                "io_origin": _plain(getattr(command, "io_origin", "CONTROLLER")),
                "trigger": trigger_from_at(getattr(command, "at", None)),
                "intent": intent,
            },
            index,
        )
    if kind in ("wait_for_io", "pause_on_io"):
        condition = _as_dict(getattr(command, "condition", None))
        io_value = _as_dict(condition.get("io"))
        fields = {
            "io": io_value.get("io", ""),
            "value": io_value.get("value", True),
            "comparator": _plain(condition.get("comparator", "COMPARATOR_EQUALS")),
            "io_origin": _plain(condition.get("io_origin") or "CONTROLLER"),
            "trigger": trigger_from_at(getattr(command, "at", None)),
            "intent": intent,
        }
        if kind == "wait_for_io":
            fields["timeout_ms"] = getattr(command, "timeout_ms", None)
        return ImportedOverlay(kind, fields, index)
    if kind == "wait_for_time":
        return ImportedOverlay(
            "wait_for_time",
            {"duration_ms": getattr(command, "duration_ms", 0), "intent": intent},
            index,
        )
    if kind == "marker":
        return ImportedOverlay(
            "marker",
            {"name": getattr(command, "name", "marker"), "intent": intent},
            index,
        )
    return None


@dataclass
class ImportedSkill:
    """One command routine, in planner terms."""

    name: str
    tcp_name: Optional[str] = None
    motion_group: Optional[str] = None
    poses: list[ImportedPose] = field(default_factory=list)
    global_blending: Optional[dict] = None
    global_limits_override: Optional[dict] = None
    plan_collision_free: bool = False
    collision_setup: Optional[str] = None
    cf_max_iterations: Optional[int] = None
    cf_step_size: Optional[float] = None
    overlays: list[ImportedOverlay] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def config_fields(self) -> dict:
        """The ``CommandRoutinePlannerConfig`` fields this routine reconstructs.

        Only the fields the routine actually determines. Everything else - colours, the
        collapsed state, the planned trajectory cache, the mounting offsets used purely
        for visualisation - describes how the skill is displayed rather than how it moves,
        and stays with the local planner store.
        """
        fields: dict = {
            "name": self.name,
            "tcp_name": self.tcp_name,
            "global_blending": self.global_blending,
            "global_limits_override": self.global_limits_override,
            "plan_collision_free": self.plan_collision_free,
        }
        if self.collision_setup is not None:
            fields["collision_setup"] = self.collision_setup
        if self.cf_max_iterations is not None:
            fields["cf_max_iterations"] = self.cf_max_iterations
        if self.cf_step_size is not None:
            fields["cf_step_size"] = self.cf_step_size
        return fields


# Resolves the dataset pose a routine's `start_joint_position` corresponds to. The format
# cannot reference it, so it has to be identified some other way; see the gap reported to
# the API owners.
StartPoseResolver = Callable[
    [CommandRoutine, GetDatasetResponse], Optional[DatasetPose]
]


def unreferenced_start_pose(
    routine: CommandRoutine, dataset: GetDatasetResponse
) -> Optional[DatasetPose]:
    """The dataset pose that no command in the dataset targets, in a dataset that holds
    only this routine.

    With several routines the one unreferenced pose may be where another routine
    starts, and a routine that returns home targets its own start, so None is the
    honest answer there. The resolver is injectable for callers that know more.
    """
    if len(dataset.command_routines) > 1:
        return None
    referenced: set[str] = set()
    for candidate in dataset.command_routines:
        referenced.update(iter_local_pose_ids(candidate.commands))
    unreferenced = [
        pose for pose in dataset.poses if pose.dataset_pose not in referenced
    ]
    return unreferenced[0] if len(unreferenced) == 1 else None


def import_routine(
    routine: CommandRoutine,
    dataset: GetDatasetResponse,
    *,
    start_pose_resolver: StartPoseResolver = unreferenced_start_pose,
) -> ImportedSkill:
    """Reconstruct one skill from *routine*."""
    poses_by_id = {pose.dataset_pose: pose for pose in dataset.poses}
    skill = ImportedSkill(
        name=routine.name or routine.command_routine,
        tcp_name=routine.tcp,
        motion_group=routine.motion_group.id if routine.motion_group else None,
    )

    defaults = routine.default_motion_settings
    if defaults is not None:
        if defaults.blending is not None:
            skill.global_blending = blending_to_dict(defaults.blending)
        if defaults.limits_override is not None:
            skill.global_limits_override = defaults.limits_override.to_dict()

    # A routine of generated paths is a collision-free skill; the generator carries the
    # algorithm and its iteration budget.
    generated = [
        c
        for c in (unwrap(command) for command in routine.commands)
        if isinstance(c, GeneratedPathMotionCommand)
    ]
    # Selecting the scene the routine was taught through is what makes the skill
    # collision-free on this side. A setup may carry several; the planner holds one.
    setup = routine.motion_group_setup
    scenes = list(getattr(setup, "collision_setups", None) or {})
    if scenes:
        skill.collision_setup = scenes[0]
    if generated:
        skill.plan_collision_free = True
        algorithm = unwrap(generated[0].generator.algorithm)
        if algorithm.max_iterations is not None:
            skill.cf_max_iterations = algorithm.max_iterations
        # step_size is the current field; max_step_size is its deprecated twin and
        # is only trusted when the search was pinned to a fixed step.
        step_size = getattr(algorithm, "step_size", None)
        if step_size is not None:
            skill.cf_step_size = getattr(step_size, "actual_instance", step_size)
        elif getattr(algorithm, "adaptive_step_size", True) is False:
            skill.cf_step_size = getattr(algorithm, "max_step_size", None)

    start_pose = start_pose_resolver(routine, dataset)
    if start_pose is None:
        skill.warnings.append(
            f"Could not tell which pose routine '{skill.name}' starts from, so its start "
            "pose has to be picked on the stage."
        )
    skill.poses.append(
        ImportedPose(
            pose_id=start_pose.dataset_pose if start_pose else None,
            name=start_pose.name if start_pose else None,
            selected_joint_config=list(routine.start_joint_position or []) or None,
        )
    )

    motions = 0
    for wrapped in routine.commands:
        command = unwrap(wrapped)
        if not is_motion_command(command):
            overlay = overlay_from_command(command, motions)
            if overlay is None:
                skill.warnings.append(
                    f"Routine '{skill.name}' contains a '{command.type}' command the "
                    "command routine planner has no editor for. It stays in the dataset."
                )
            else:
                skill.overlays.append(overlay)
            continue
        skill.poses.append(_imported_pose(command, poses_by_id, skill.warnings))
        motions += 1

    return skill


def _imported_pose(
    command: Any, poses_by_id: dict[str, DatasetPose], warnings: list[str]
) -> ImportedPose:
    target = unwrap(command.target)
    path_type = unwrap(getattr(command, "path_type", None))
    motion_type = (
        path_type.path_definition_name
        if path_type is not None
        else _DEFAULT_MOTION_TYPE
    )

    pose_id: Optional[str] = None
    joints: Optional[list[float]] = None
    if isinstance(target, LocalPoseReference):
        pose_id = target.dataset_pose
        if pose_id not in poses_by_id:
            warnings.append(
                f"A command targets pose '{pose_id}', which is not in the dataset."
            )
    elif isinstance(target, JointPositionReference):
        joints = list(target.joints)
    else:
        warnings.append(
            f"A command uses a '{target.type}' target, which the command routine planner "
            "cannot bind to a pose on the stage."
        )

    dataset_pose = poses_by_id.get(pose_id) if pose_id else None
    imported = ImportedPose(
        pose_id=pose_id,
        name=dataset_pose.name if dataset_pose else None,
        motion_type=motion_type,
        selected_joint_config=joints,
        path_options=_path_options_of(path_type, pose_id or "?", warnings),
        collision_check=getattr(command, "generator", None) is not None,
        metadata=foreign_metadata(getattr(command, "metadata", None)),
        routine_target=routine_target_of(dataset_pose),
    )

    settings = command.motion_settings
    if settings is not None:
        blending = blending_to_dict(settings.blending)
        if blending is not None:
            imported.blending = blending
        if settings.limits_override is not None:
            imported.limits_override = settings.limits_override.to_dict()
    return imported


def _path_options_of(
    path_type: Any, pose_label: str, warnings: list[str]
) -> Optional[dict]:
    """The ``PathOptions`` a path type carries.

    A circle's via pose and a spline's control poses are inline poses in the routine,
    not prims, so they cannot be bound to the stage: the user picks them again.
    """
    if isinstance(path_type, PathTypeCircle):
        warnings.append(
            f"Pose '{pose_label}': the circle's via pose is stored inline in the "
            "routine; pick a via pose on the stage again."
        )
        return None
    if isinstance(path_type, PathTypeCubicSpline):
        warnings.append(
            f"Pose '{pose_label}': the spline's control poses are stored inline in "
            "the routine; pick them on the stage again."
        )
        return {
            "control_path_parameters": [
                point.path_parameter for point in path_type.via_points
            ]
        }
    constraint = getattr(path_type, "constraint", None)
    if constraint is None:
        return None
    return {
        "direction_constraint": {
            "world": list(constraint.world),
            "tcp": list(constraint.tcp),
            "tolerance_deg": constraint.tolerance,
        }
    }


def import_dataset_routines(
    dataset: GetDatasetResponse,
    *,
    start_pose_resolver: StartPoseResolver = unreferenced_start_pose,
) -> list[ImportedSkill]:
    """Reconstruct every skill in *dataset*, in the order the routines are stored."""
    return [
        import_routine(routine, dataset, start_pose_resolver=start_pose_resolver)
        for routine in dataset.command_routines
    ]

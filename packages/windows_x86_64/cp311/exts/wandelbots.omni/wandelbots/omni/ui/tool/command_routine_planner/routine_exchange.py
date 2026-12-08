"""Motion routines between the planner and a NOVA dataset.

The Dataset Exchange is the only way routines go to NOVA and come back: its export
turns the routines stored in the stage into command routines, its import stores
command routines in the stage again.
"""

from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import Any

import carb
import omni.kit.undo

from pxr import Usd
from wandelbots_api_client.v2.models import (
    CommandRoutine,
    DatasetPose,
    GetDatasetResponse,
    KinematicConfiguration,
)

from wandelbots.omni.core.teaching_datasets import build_command_routines
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    anchored_configuration,
    frame_reference,
)
from wandelbots.omni.core.teaching_datasets.routine_builder import (
    effective_tcp,
    get_joint_config,
    group_poses_by_setup,
    resolve_pose_for_prim,
)
from wandelbots.omni.core.teaching_datasets.routine_models import (
    InlinePose,
    PoseRef,
    is_motion_command,
    unwrap,
)
from wandelbots.omni.core.teaching_datasets.frames import PRIM_PATH_KEY
from wandelbots.omni.core.teaching_datasets.pose_merge import content_fingerprint
from wandelbots.omni.core.teaching_datasets.pose_export import PoseBinding, PoseSource
from wandelbots.omni.core.teaching_datasets.routine_import import (
    ImportedOverlay,
    ImportedSkill,
    foreign_metadata,
    import_routine,
    NOVAFLOW_PREFIX,
    novaflow_metadata,
    resolved_from,
    unreferenced_start_pose,
)
from wandelbots.omni.core.teaching_datasets.slugs import SlugAllocator
from wandelbots.omni.core.teaching_datasets.wire_format import to_anchored_shape
from wandelbots.omni.utils.kinematics import joint_values_match
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    config_fingerprint,
    new_routine_path,
    read_routine,
    record_description,
    routine_prims,
    unchanged_since_published,
    write_routine,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_reading import (
    read_routine_reading,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_values import (
    RoutineWriteError,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    PathOptions,
    PoseConfig,
    RoutineCollisionSetup,
    limits_override_fields_not_kept,
    routine_entry_label,
    without_link_chain,
)

#: Where the lossless planner config rides inside a published routine. Namespaced
#: because ``metadata`` is a free-form map that other tools may also write to. It keeps
#: the planner's former name: routines published under it have to stay readable.
CONFIG_METADATA_KEY = "wandelbots.isaacsim/trajectory-planner-config"
#: What the routine's moves were when this extension published them. A routine edited
#: on NOVA since no longer matches, and is rebuilt from its commands instead of the
#: config it carries.
COMMANDS_FINGERPRINT_KEY = "wandelbots.isaacsim/commands-fingerprint"


def routine_pose_paths(config: CommandRoutinePlannerConfig) -> set[str]:
    """The prims a routine moves to, which its dataset has to contain. A target the
    routine holds itself is not in the dataset."""
    return {
        pose.prim_path
        for pose in config.poses
        if pose.prim_path and pose.routine_target is None
    }


#: A pose of a routine, with the routine it belongs to.
_RoutinePose = tuple[PoseConfig, CommandRoutinePlannerConfig]


def with_routine_choices(
    sources: list[PoseSource], configs: list[CommandRoutinePlannerConfig]
) -> list[PoseSource]:
    """*sources*, each pose taking what its prim does not say from the first routine of
    *configs* that moves to it: the TCP it moves with and the joints it picked.

    Without a TCP a pose is published with the flange, and its prim comes back from an
    import naming the flange while the routine moves with another TCP. Without joints
    no posture is stored, and the routine pins the move to joint values, which then
    names no pose.
    """
    choices: dict[str, _RoutinePose] = {}
    for config in configs:
        for pose in config.poses:
            if pose.prim_path and pose.prim_path not in choices:
                choices[pose.prim_path] = (pose, config)
    return [_with_choice(source, choices.get(source.prim_path)) for source in sources]


def _with_choice(source: PoseSource, choice: _RoutinePose | None) -> PoseSource:
    if choice is None:
        return source
    pose, config = choice
    return replace(
        source,
        tcp=source.tcp or effective_tcp(pose, config),
        joint_values=source.joint_values or get_joint_config(pose),
    )


async def command_routines_for(
    configs: list[CommandRoutinePlannerConfig],
    stage: Usd.Stage,
    bindings: dict[str, PoseBinding],
    slugs: SlugAllocator,
    warnings: list[str],
) -> list[CommandRoutine]:
    """Each routine as NOVA command routines, one per run of poses with one TCP.

    The planner config cannot be expressed as a command routine, so its lossless form
    rides in the routine's metadata, which the dataset service keeps. That is what
    makes importing our own export exact.
    """
    routines: list[CommandRoutine] = []
    for config in configs:
        if config.resolved_from:
            warnings.append(resolved_routine_warning(config))
            continue
        build = await build_command_routines(
            config, stage, bindings=bindings, slugs=slugs
        )
        warnings.extend(f"Routine '{config.name}': {w}" for w in build.warnings)
        if len(build.routines) > 1:
            # Only said here: planning and running a routine in parts needs no
            # notice, but the dataset gets more routines than the stage shows.
            warnings.append(
                f"Routine '{config.name}' changes its TCP, collision setup or "
                f"payload, so it is stored as {len(build.routines)} command routines "
                "that run one after another."
            )
        for index, routine in enumerate(build.routines):
            routine.description = config.description
            # Another tool's keys stay on the routine it knows, the first part.
            foreign = config.routine_metadata if index == 0 else {}
            routine.metadata = {
                **(routine.metadata or {}),
                **foreign,
                CONFIG_METADATA_KEY: json.dumps(config.model_dump(mode="json")),
                COMMANDS_FINGERPRINT_KEY: commands_fingerprint(routine),
            }
        routines.extend(build.routines)
    return routines


def resolved_routine_warning(config: CommandRoutinePlannerConfig) -> str:
    return (
        f"Routine '{config.name}' is NovaFlow's resolved copy of "
        f"'{config.resolved_from}' and is not published: NovaFlow writes it. The "
        "dataset keeps its own copy."
    )


def _novaflow_owned(routine: CommandRoutine) -> bool:
    return bool(novaflow_metadata(routine.metadata)) and not resolved_from(routine)


def _replaces_without_keys(
    config: CommandRoutinePlannerConfig, name: str, keys: dict
) -> bool:
    config_keeps_novaflow_keys = keys.items() <= config.routine_metadata.items()
    return name in config.names and not config_keeps_novaflow_keys


def novaflow_routines_replaced(
    dataset_routines: list[CommandRoutine], configs: list[CommandRoutinePlannerConfig]
) -> list[str]:
    """The dataset routines of a NovaFlow flow that a stage routine of the same name
    replaces without their NovaFlow keys. Publishing takes them from NovaFlow."""
    replaced = []
    for routine in dataset_routines:
        if not _novaflow_owned(routine):
            continue
        keys = novaflow_metadata(routine.metadata)
        name = source_routine_name(routine)
        if any(_replaces_without_keys(config, name, keys) for config in configs):
            # A routine without a display name is shown by its id.
            replaced.append(routine.name or routine.command_routine)
    return replaced


def commands_fingerprint(routine: CommandRoutine) -> str:
    """What an edit on NOVA changes in a routine: its commands, settings and TCP."""
    # Taken from the routine as a read from NOVA gives it back: reading drops the
    # type tags a routine is sent with, and the two have to compare equal.
    as_read = CommandRoutine.from_dict(to_anchored_shape(routine.to_dict()))
    content = as_read.to_dict() if as_read is not None else {}
    return content_fingerprint(
        {
            key: _without_novaflow_keys(content.get(key))
            for key in ("commands", "default_motion_settings", "tcp")
        }
    )


def _without_novaflow_keys(value: Any) -> Any:
    """*value* without the NovaFlow keys of any metadata in it. NovaFlow stamps its
    ids on a routine it owns, which is no edit of what the routine does."""
    if isinstance(value, list):
        return [_without_novaflow_keys(item) for item in value]
    if not isinstance(value, dict):
        return value
    kept = {}
    for key, item in value.items():
        if key == "metadata" and isinstance(item, dict):
            item = {
                name: entry
                for name, entry in item.items()
                if not name.startswith(NOVAFLOW_PREFIX)
            }
            if not item:
                continue
        kept[key] = _without_novaflow_keys(item)
    return kept


def edited_since_published(routine: CommandRoutine) -> bool:
    """Whether *routine* was changed on NOVA after this extension published it. A
    routine published before the fingerprint was kept counts as unchanged."""
    published = (routine.metadata or {}).get(COMMANDS_FINGERPRINT_KEY)
    return published is not None and published != commands_fingerprint(routine)


def config_from_routine_metadata(
    routine: CommandRoutine,
) -> CommandRoutinePlannerConfig | None:
    """The planner config a routine published by this extension carries, else None.

    A routine authored elsewhere has none and is reconstructed from its commands.
    """
    raw = (routine.metadata or {}).get(CONFIG_METADATA_KEY)
    if not raw:
        return None
    try:
        return CommandRoutinePlannerConfig.model_validate(json.loads(raw))
    except ValueError as exc:
        carb.log_warn(
            f"Routine '{routine.name}' carries an unreadable planner config ({exc}); "
            "it is reconstructed from its commands instead."
        )
        return None


@dataclass(frozen=True)
class LocalRoutine:
    """A routine of the stage, as the export offers it.

    *location* is the path of the prim the routine is stored at.
    """

    location: str
    config: CommandRoutinePlannerConfig


def read_stage_routines(
    stage: Usd.Stage | None,
) -> tuple[list[LocalRoutine], list[str]]:
    """Every routine stored in the stage. A routine read only in part is reported
    and skipped: a routine with errors is never published."""
    routines: list[LocalRoutine] = []
    warnings: list[str] = []
    for prim in routine_prims(stage):
        reading = read_routine_reading(prim)
        if reading is None:
            continue
        if reading.errors:
            problems = "; ".join(reading.errors)
            warnings.append(f"Skipped {reading.prim_path}: {problems}")
            continue
        routines.append(LocalRoutine(reading.prim_path, reading.config))
    return routines, warnings


def current_routines(
    stage: Usd.Stage | None, routines: list[LocalRoutine]
) -> list[LocalRoutine]:
    """*routines* as their prims hold them now. A routine deleted since is left out."""
    if stage is None:
        return []
    current = []
    for routine in routines:
        config = read_routine(stage.GetPrimAtPath(routine.location))
        if config is not None:
            current.append(LocalRoutine(routine.location, config))
    return current


def source_routine_name(routine: CommandRoutine) -> str:
    """The name of the planner routine a command routine was published from.

    A routine with several TCPs is published as several command routines named
    ``name #2`` and so on; they all carry the one planner config they came from.
    """
    config = config_from_routine_metadata(routine)
    return config.name if config is not None else (routine.name or "")


def imported_routine_configs(
    dataset: GetDatasetResponse,
    pose_prims: dict[str, str],
    motion_groups: list[str],
    warnings: list[str],
) -> list[CommandRoutinePlannerConfig]:
    """The dataset's routines as planner routines on the poses of this import.

    A routine this extension published comes back from the config it carries, with its
    poses moved onto the imported prims; any other routine is rebuilt from its commands.
    The command routines of one routine with several TCPs come back as that one routine.
    """
    configs: list[CommandRoutinePlannerConfig] = []
    for parts in _routines_by_source(dataset.command_routines):
        for config, own_parts in _imported_routine(
            parts, dataset, pose_prims, warnings
        ):
            # What NOVA holds now: it may have been edited there since the export.
            config.description = own_parts[0].description
            config.routine_metadata = foreign_metadata(own_parts[0].metadata)
            config.resolved_from = resolved_from(own_parts[0])
            config.robot_prim_path = _motion_group_for(config, motion_groups, warnings)
            _adopt_routine_setup(config, own_parts, warnings)
            configs.append(config)
    return configs


def _routines_by_source(routines: list[CommandRoutine]) -> list[list[CommandRoutine]]:
    """The command routines grouped by the planner config they carry, in the order
    they were published. The parts of one routine with several TCPs all carry its
    whole config; two routines that only share a name do not."""
    groups: dict[str, list[CommandRoutine]] = {}
    for index, routine in enumerate(routines):
        carried = config_from_routine_metadata(routine)
        # NovaFlow's resolved copy may carry the config of the routine it came from.
        if carried is None or resolved_from(routine):
            key = f"#{index}"
        else:
            key = config_fingerprint(carried)
        parts = groups.setdefault(key, [])
        if all(part.command_routine != routine.command_routine for part in parts):
            parts.append(routine)
    return list(groups.values())


def _imported_routine(
    parts: list[CommandRoutine],
    dataset: GetDatasetResponse,
    pose_prims: dict[str, str],
    warnings: list[str],
) -> list[tuple[CommandRoutinePlannerConfig, list[CommandRoutine]]]:
    """One routine from its parts, or each part rebuilt on its own when the parts do
    not add up to the config they carry. Each routine comes with the parts it is
    made of."""
    skills = [
        import_routine(part, dataset, start_pose_resolver=start_pose_from_config)
        for part in parts
    ]
    for skill in skills:
        warnings.extend(skill.warnings)
    part_pose_ids = [[pose.pose_id for pose in skill.poses] for skill in skills]
    carried = config_from_routine_metadata(parts[0])
    pose_ids_by_prim = _pose_ids_by_prim(dataset)
    if carried is not None and any(edited_since_published(part) for part in parts):
        warnings.append(
            f"Routine '{carried.name}' was changed outside Isaac Sim since it was "
            "published, so it is rebuilt from its commands. Settings only the "
            "planner keeps, such as its colours, start from their defaults."
        )
        carried = None
    if carried is not None:
        # Each part starts where the one before it ended.
        chained = part_pose_ids[0] + [
            pose_id for pose_ids in part_pose_ids[1:] for pose_id in pose_ids[1:]
        ]
        if len(chained) == len(carried.poses):
            config = _rebound(carried, chained, pose_prims, pose_ids_by_prim, warnings)
            _take_command_metadata(config, parts)
            return [(config, parts)]
        if all(len(pose_ids) == len(carried.poses) for pose_ids in part_pose_ids):
            # Published twice as a whole, under two names.
            configs = [
                _rebound(carried, pose_ids, pose_prims, pose_ids_by_prim, warnings)
                for pose_ids in part_pose_ids
            ]
            for config, part in zip(configs, parts):
                _take_command_metadata(config, [part])
            return [(config, [part]) for config, part in zip(configs, parts)]
    return [
        (_rebuilt(skill, pose_prims, warnings), [part])
        for skill, part in zip(skills, parts)
    ]


def _take_command_metadata(
    config: CommandRoutinePlannerConfig, parts: list[CommandRoutine]
) -> None:
    """Give each command of *config* the metadata its published command holds now:
    another tool may have added some since. The start pose is no command."""
    published = [unwrap(command) for part in parts for command in part.commands]
    start = next(
        (entry for entry in config.commands if entry.type == "motion_command"), None
    )
    commands = [entry for entry in config.commands if entry is not start]
    if len(published) != len(commands):
        return
    for entry, command in zip(commands, published):
        if (entry.type == "motion_command") == is_motion_command(command):
            entry.metadata = foreign_metadata(getattr(command, "metadata", None))


def _adopt_routine_setup(
    config: CommandRoutinePlannerConfig,
    parts: list[CommandRoutine],
    warnings: list[str],
) -> None:
    """Keep the collision setup and payload the routine carries as its own and
    select them; a stored entry of the same name on the instance stays as it is.

    Each is read from a part that plans with the routine's default: a part split off
    for a segment with its own scene or payload carries that one instead.
    """
    scene_part = _part_with_default(config, parts, "collision_setup")
    scene_setup = scene_part.motion_group_setup if scene_part is not None else None
    if scene_setup is not None and scene_setup.collision_setups:
        if len(scene_setup.collision_setups) > 1:
            warnings.append(
                f"Routine '{config.name}' carries {len(scene_setup.collision_setups)} "
                "collision setups; only the first is planned through."
            )
        name, scene = next(iter(scene_setup.collision_setups.items()))
        config.routine_collision_setup = RoutineCollisionSetup(
            name=name, setup=without_link_chain(scene.to_dict())
        )
        config.collision_setup = routine_entry_label(name)
    _adopt_segment_scenes(config, parts)
    payload_part = _part_with_default(config, parts, "payload_name")
    payload_setup = (
        payload_part.motion_group_setup if payload_part is not None else None
    )
    if payload_setup is not None and payload_setup.payload is not None:
        config.routine_payload = payload_setup.payload.to_dict()
        config.payload_name = routine_entry_label(payload_setup.payload.name)


def _adopt_segment_scenes(
    config: CommandRoutinePlannerConfig, parts: list[CommandRoutine]
) -> None:
    """Keep a copy of every collision setup a part plans through, and point the
    segments that name one at the copy: the instance importing the routine may
    not store it. Call after the routine's own scene is adopted."""
    own = config.routine_collision_setup
    copies = {own.name: own} if own is not None else {}
    for part in parts:
        setup = part.motion_group_setup
        for name, scene in (setup.collision_setups or {}).items() if setup else ():
            if name not in copies:
                copies[name] = RoutineCollisionSetup(
                    name=name, setup=without_link_chain(scene.to_dict())
                )
    config.segment_collision_setups = [
        copy for name, copy in copies.items() if own is None or name != own.name
    ]
    for pose in config.poses:
        if pose.collision_setup in copies:
            pose.collision_setup = routine_entry_label(pose.collision_setup)


def _part_with_default(
    config: CommandRoutinePlannerConfig, parts: list[CommandRoutine], override: str
) -> CommandRoutine | None:
    """The first of *parts* whose segments leave the pose field *override* unset, so
    it holds the routine's own value; None when every part overrides it."""
    runs = group_poses_by_setup(config.poses, config)
    if len(runs) != len(parts):
        # Not split by setup: the one part holds the routine's own.
        return parts[0]
    for run, part in zip(runs, parts):
        if not getattr(config.poses[run[0]], override):
            return part
    return None


def start_pose_from_config(
    routine: CommandRoutine, dataset: GetDatasetResponse
) -> DatasetPose | None:
    """The pose a routine published from here starts at: the first pose of the
    config it carries, found by its prim path. Only when that pose holds the joints
    the routine starts with, since a later part of a split routine starts elsewhere."""
    config = config_from_routine_metadata(routine)
    first = config.poses[0] if config is not None and config.poses else None
    if first is None:
        return unreferenced_start_pose(routine, dataset)
    joints = first.selected_joint_config
    start = routine.start_joint_position
    if not joints or not start or not joint_values_match(joints, start):
        return unreferenced_start_pose(routine, dataset)
    pose_id = _pose_ids_by_prim(dataset).get(first.prim_path)
    match = next((pose for pose in dataset.poses if pose.dataset_pose == pose_id), None)
    return match or unreferenced_start_pose(routine, dataset)


def _pose_ids_by_prim(dataset: GetDatasetResponse) -> dict[str, str]:
    """The dataset pose each stage prim was published as, by the prim's path then."""
    ids: dict[str, str] = {}
    for pose in dataset.poses:
        prim_path = (pose.metadata or {}).get(PRIM_PATH_KEY)
        if prim_path:
            ids.setdefault(str(prim_path), pose.dataset_pose)
    return ids


def _rebound(
    config: CommandRoutinePlannerConfig,
    pose_ids: list[str | None],
    pose_prims: dict[str, str],
    pose_ids_by_prim: dict[str, str],
    warnings: list[str],
) -> CommandRoutinePlannerConfig:
    config = config.model_copy(deep=True)
    # The callers only pass ids that line up with the poses; a shorter list would
    # leave the last poses on their old prims without a word.
    for pose, pose_id in zip(config.poses, pose_ids, strict=True):
        # The prim a pose was published from says exactly which one it is. The
        # routine's own ids come second: a move stored as joint values names none,
        # and the start pose is only a guess.
        pose_id = pose_ids_by_prim.get(pose.prim_path) or pose_id
        prim_path = pose_prims.get(pose_id or "")
        if prim_path:
            pose.prim_path = prim_path
        else:
            warnings.append(
                f"Routine '{config.name}': pose '{pose.prim_path}' was not imported "
                "and still points at its old prim."
            )
        _rebind_path_options(
            pose.path_options,
            lambda path: pose_prims.get(pose_ids_by_prim.get(path, "")) or path,
        )
    return config


def _rebind_path_options(
    options: PathOptions, imported_path: Callable[[str], str]
) -> None:
    """Point the via pose and the control poses at their imported prims too."""
    if options.via_pose_prim_path:
        options.via_pose_prim_path = imported_path(options.via_pose_prim_path)
    options.control_pose_prim_paths = [
        imported_path(path) for path in options.control_pose_prim_paths
    ]


def _rebuilt(
    skill: ImportedSkill, pose_prims: dict[str, str], warnings: list[str]
) -> CommandRoutinePlannerConfig:
    _warn_about_rebuild(skill, warnings)
    return CommandRoutinePlannerConfig.model_validate(
        {
            **skill.config_fields(),
            "commands": _commands_for(skill, pose_prims, warnings),
        }
    )


def _warn_about_rebuild(skill: ImportedSkill, warnings: list[str]) -> None:
    """What a routine rebuilt from its commands loses."""
    if skill.plan_collision_free and skill.collision_setup is None:
        warnings.append(
            f"Routine '{skill.name}' was planned collision-free elsewhere but brings "
            "no collision setup: its moves come back as plain moves. Select a "
            "collision setup to plan them collision-free again."
        )
    elif skill.plan_collision_free:
        # Generated paths carry neither the motion type nor the constraint of each
        # move; only a routine this extension published brings them along.
        warnings.append(
            f"Routine '{skill.name}' was planned collision-free elsewhere: its moves "
            "come back as collision-free moves without their motion types and "
            "direction constraints, and with the collision settings of its first "
            "move."
        )
    dropped_limits = limits_override_fields_not_kept(skill.global_limits_override)
    if dropped_limits:
        warnings.append(
            f"Routine '{skill.name}': its routine-wide limits "
            f"{', '.join(dropped_limits)} are left out, the planner keeps TCP limits "
            "only."
        )


def _commands_for(
    skill: ImportedSkill, pose_prims: dict[str, str], warnings: list[str]
) -> list[dict]:
    """The planner commands of *skill*, its moves on the imported prims."""
    commands: list[dict] = []
    overlays: dict[int, list[ImportedOverlay]] = {}
    for overlay in skill.overlays:
        overlays.setdefault(overlay.after_motion, []).append(overlay)
    for index, pose in enumerate(skill.poses):
        prim_path = pose_prims.get(pose.pose_id or "")
        if prim_path:
            commands.append(
                {"type": "motion_command", "prim_path": prim_path}
                | pose.config_fields()
            )
        else:
            warnings.append(
                f"Routine '{skill.name}': a pose it moves to was not imported and is "
                "left out."
            )
        commands.extend(overlay.config_fields() for overlay in overlays.get(index, []))
    return commands


def _motion_group_for(
    config: CommandRoutinePlannerConfig, motion_groups: list[str], warnings: list[str]
) -> str | None:
    """The scene robot the routine runs on: its own when the stage has it, else the
    only one there is."""
    if config.robot_prim_path in motion_groups:
        return config.robot_prim_path
    if len(motion_groups) == 1:
        return motion_groups[0]
    warnings.append(
        f"Routine '{config.name}': pick its motion group in the Command Routine Planner."
    )
    return None


def save_imported_routines(
    configs: list[CommandRoutinePlannerConfig],
    stage: Usd.Stage,
    dataset: str | None = None,
    warnings: list[str] | None = None,
    revision: int | None = None,
) -> list[str]:
    """Store *configs* as routines in the stage.

    With *dataset*, a routine of the same name already in the stage is overwritten,
    as a publish overwrites a routine of the same name in the dataset; one an
    earlier import of *dataset* stored goes first. Routines of one import that share
    a name are all stored. With *revision*, the routines are noted as coming from
    that version of *dataset*. The whole import is one undo step, so Ctrl+Z brings
    an overwritten routine back. A routine the stage cannot store is reported and
    left out. Returns the prim paths written.
    """
    warnings = warnings if warnings is not None else []
    existing = _routines_by_name(stage, dataset) if dataset else {}
    source = (dataset, revision) if dataset and revision is not None else None
    written: list[str] = []
    with omni.kit.undo.group():
        for config in configs:
            replaced = existing.get(config.name)
            prim_path = replaced.pop(0) if replaced else None
            overwrites_edits = prim_path is not None and not _plain_reimport(
                stage.GetPrimAtPath(prim_path), dataset
            )
            after_path = prim_path or new_routine_path(stage, config.name, set(written))
            if not _store_routine(
                stage, prim_path, after_path, config, source, warnings
            ):
                continue
            if overwrites_edits:
                warnings.append(
                    f"The routine '{config.name}' at {prim_path} is overwritten "
                    "by the one from the dataset; Ctrl+Z brings it back."
                )
            if source is None:
                record_description(stage, after_path, config.description)
            written.append(after_path)
    return written


def _store_routine(
    stage: Usd.Stage,
    before_path: str | None,
    after_path: str,
    config: CommandRoutinePlannerConfig,
    source: tuple[str, int] | None,
    warnings: list[str],
) -> bool:
    """Write *config* at *after_path*; whether it was stored."""
    try:
        not_stored = write_routine(
            before_path, after_path, config, imported_from=source, stage=stage
        )
    except RoutineWriteError as error:
        warnings.append(f"Routine '{config.name}' was not stored: {error}")
        return False
    if not_stored:
        warnings.append(
            f"Routine '{config.name}' was stored without {', '.join(not_stored)}: "
            "the stage has no property for them."
        )
    return True


def _routines_by_name(stage: Usd.Stage, dataset: str) -> dict[str, list[str]]:
    """The writable routines in the stage by name; those an import of *dataset*
    stored first."""
    found: dict[str, list[tuple[bool, str]]] = {}
    for prim in routine_prims(stage):
        reading = read_routine_reading(prim)
        if reading is None or reading.read_only:
            continue
        published = reading.published
        other = published is None or published.dataset != dataset
        found.setdefault(reading.config.name, []).append((other, reading.prim_path))
    return {
        name: [path for _other, path in sorted(paths)] for name, paths in found.items()
    }


def _plain_reimport(prim: Usd.Prim, dataset: str | None) -> bool:
    """Whether *prim* is what an import of *dataset* stored, unedited since:
    overwriting it loses nothing worth a warning."""
    reading = read_routine_reading(prim)
    published = reading.published if reading is not None else None
    return (
        published is not None
        and published.dataset == dataset
        and unchanged_since_published(prim)
    )


def repoint_stage_routines(
    stage: Usd.Stage,
    new_path_for: Callable[[str], str | None],
    warnings: list[str],
) -> list[str]:
    """Point the poses of the stage's routines whose prims are gone at the prims
    *new_path_for* gives. A move needs none of this, a relationship follows it; an
    import that replaces the poses of an earlier one deletes the prims they targeted.
    A routine that cannot be written is reported in *warnings*.

    Returns the routines written.
    """
    written: list[str] = []
    for prim in routine_prims(stage):
        reading = read_routine_reading(prim)
        if reading is None or reading.read_only:
            continue
        config = reading.config
        if not _repoint_poses(config, stage, new_path_for):
            continue
        if _store_routine(
            stage, reading.prim_path, reading.prim_path, config, None, warnings
        ):
            written.append(reading.prim_path)
    return written


def _repoint_poses(
    config: CommandRoutinePlannerConfig,
    stage: Usd.Stage,
    new_path_for: Callable[[str], str | None],
) -> bool:
    """Whether a pose of *config* now points at another prim."""

    def current(path: str) -> str:
        if not path or stage.GetPrimAtPath(path).IsValid():
            return path
        return new_path_for(path) or path

    before = config.model_dump_json()
    for pose in config.poses:
        pose.prim_path = current(pose.prim_path)
        options = pose.path_options
        if options.via_pose_prim_path:
            options.via_pose_prim_path = current(options.via_pose_prim_path)
        options.control_pose_prim_paths = [
            current(path) for path in options.control_pose_prim_paths
        ]
    return config.model_dump_json() != before


async def resolved_routines_for(
    config: CommandRoutinePlannerConfig, stage: Usd.Stage, warnings: list[str]
) -> list[CommandRoutine]:
    """The routine as NOVA's routines service plans it, built straight from the stage.

    The service only plans a resolved routine: every pose an inline pose in the world
    frame, as the dataset service's resolve returns it. Each pose keeps its TCP and the
    posture picked from its IK solutions, so the robot reaches it the way it was taught.
    """
    bindings: dict[str, PoseBinding] = {}
    for pose in config.poses:
        world = resolve_pose_for_prim(stage, pose.prim_path)
        if world is None:
            continue
        posture = pose.selected_kinematic_configuration
        target = PoseRef(
            InlinePose(
                type="inline_pose",
                pose=world,
                frame=frame_reference(None),
                tcp=effective_tcp(pose, config) or FLANGE_TCP,
                kinematic_configuration=anchored_configuration(
                    KinematicConfiguration.from_dict(posture) if posture else None
                ),
            )
        )
        bindings[pose.prim_path] = PoseBinding(
            pose_id=pose.prim_path, carries_posture=True, target=target
        )
    build = await build_command_routines(config, stage, bindings=bindings)
    warnings.extend(build.warnings)
    return build.routines

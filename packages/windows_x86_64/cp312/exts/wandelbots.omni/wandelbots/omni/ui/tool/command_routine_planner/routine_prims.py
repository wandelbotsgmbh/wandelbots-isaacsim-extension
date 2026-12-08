"""Command routines stored in the stage, as plain typed properties.

A routine is a prim with the properties of
:mod:`wandelbots.omni.usd.command_routine_properties` and one child prim per command.
Every prim a routine names is a relationship, so a move on the stage is followed.
Writers change one property at a time through Kit commands, grouped into one undo
step per user action, and never delete and rebuild the command prims: properties a
newer build added survive an edit.

The planned trajectory is not stored: a routine is planned again when it is opened.
"""

from __future__ import annotations

import functools
import hashlib
import uuid
import weakref
from dataclasses import dataclass, field

import omni.kit.commands
import omni.kit.undo
import omni.usd
from omni.kit.usd_undo import UsdEditTargetUndo
from pxr import Sdf, Tf, Usd, Vt

import wandelbots.usd as wb_schema
from wandelbots.omni.core.teaching_datasets.slugs import ROUTINE_PREFIX, is_slug
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    PoseConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_reading import (
    RoutineReading,
    authored_value,
    custom_data_value,
    read_routine_reading,
    relationship_targets,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_values import (
    AttributeValue,
    CommandValues,
    RoutineValues,
    RoutineWriteError,
    canonical_text,
    command_values,
    routine_values,
    usd_value,
    values_equal,
    values_fingerprint,
)
from wandelbots.omni.usd import command_routine_properties as names
from wandelbots.omni.usd.custom_data_values import to_custom_data
from wandelbots.omni.usd.schema_utils import SchemaUtils
from wandelbots.omni.usd.tcp_utils import TcpUtils

#: Visits unloaded prims too, so a routine hidden in an unloaded payload is reported.
DISCOVERY_PREDICATE = Usd.TraverseInstanceProxies(
    Usd.PrimIsActive & Usd.PrimIsDefined & ~Usd.PrimIsAbstract
)
#: What an edit of the user does not change: the IK posture is worked out by the planner.
DERIVED_ATTRIBUTES = frozenset({names.TARGET_JOINT_POSITION_ATTRIBUTE})


class RoutineReadOnlyError(RoutineWriteError):
    """The routine was written by a newer build, lies inside an instance or names
    several motion groups."""


# -- Where routines live -----------------------------------------------------------


@dataclass
class RoutineDiscovery:
    routines: list[Usd.Prim] = field(default_factory=list)
    #: Prims whose payload is not loaded. Routines inside them are only found once the
    #: payload is loaded; nothing is made up for them.
    unloaded_payloads: list[str] = field(default_factory=list)


def discover_routines(stage: Usd.Stage | None) -> RoutineDiscovery:
    """Every routine on the stage, in references and instances too, in one traversal."""
    found = RoutineDiscovery()
    if stage is None:
        return found
    prims = iter(Usd.PrimRange.Stage(stage, DISCOVERY_PREDICATE))
    for prim in prims:
        if not prim.IsLoaded():
            found.unloaded_payloads.append(prim.GetPath().pathString)
            prims.PruneChildren()
        elif names.is_routine_prim(prim):
            found.routines.append(prim)
            prims.PruneChildren()
    return found


def routine_prims(stage: Usd.Stage | None) -> list[Usd.Prim]:
    """The stage's routine prims, in stage order."""
    return discover_routines(stage).routines


def routines_by_motion_group(stage: Usd.Stage | None) -> dict[str, list[Usd.Prim]]:
    """The routines by the path of their motion group; "" holds those with none."""
    grouped: dict[str, list[Usd.Prim]] = {}
    for prim in routine_prims(stage):
        targets = relationship_targets(prim, names.MOTION_GROUP_RELATIONSHIP)
        key = targets[0].pathString if targets else ""
        grouped.setdefault(key, []).append(prim)
    return grouped


def routine_prim_name(name: str) -> str:
    """The prim name for a routine called *name*. It starts with a letter, so the
    NOVA routine id made from it is valid."""
    stem: str = Tf.MakeValidIdentifier(name.strip() or "Routine")
    if stem[0].isascii() and stem[0].isalpha():
        return stem
    # MakeValidIdentifier turns a leading digit into "_", so prefix the free text.
    prefixed: str = Tf.MakeValidIdentifier(f"{ROUTINE_PREFIX}_{name.strip()}")
    return prefixed


def check_routine_prim_name(prim_name: str) -> None:
    """Raise RoutineWriteError for a prim name that gives no NOVA routine id.

    The id is the prim name with "_" written as "-". A leading "_" would need
    the slug fallback, under which two prim names can give one id.
    """
    if prim_name.startswith("_") or not is_slug(prim_name.replace("_", "-")):
        raise RoutineWriteError(
            f"The routine prim name {prim_name!r} gives no NOVA id: it has to start "
            "with a letter and hold only letters, digits, '_' and '-'."
        )


def _free_child_path(
    stage: Usd.Stage, parent: Sdf.Path, name: str, taken: set[str] | frozenset[str]
) -> str:
    stem = routine_prim_name(name)
    candidate = parent.AppendChild(stem)
    index = 2
    while stage.GetPrimAtPath(candidate) or candidate.pathString in taken:
        candidate = parent.AppendChild(f"{stem}_{index}")
        index += 1
    return str(candidate.pathString)


def new_routine_path(
    stage: Usd.Stage, name: str, taken: set[str] | frozenset[str] = frozenset()
) -> str:
    """A free prim path for a new routine called *name*; *taken* are paths about to
    be used."""
    return _free_child_path(stage, names.ROUTINES_ROOT_PATH, name, taken)


def renamed_routine_path(stage: Usd.Stage, prim_path: str, name: str) -> str:
    """Where the routine at *prim_path* goes once it is called *name*: next to where
    it is now."""
    path = Sdf.Path(prim_path)
    if path.name == routine_prim_name(name):
        return prim_path
    return _free_child_path(stage, path.GetParentPath(), name, frozenset())


# -- Reading -----------------------------------------------------------------------


def read_routine(prim: Usd.Prim | None) -> CommandRoutinePlannerConfig | None:
    """The routine the prim holds, or None for a prim that is no routine. The errors
    and warnings of a routine read only in part come with read_routine_reading()."""
    reading = read_routine_reading(prim)
    return reading.config if reading else None


def _fingerprint(config: CommandRoutinePlannerConfig, leave_out: frozenset[str]) -> str:
    try:
        values = routine_values(config)
    except RoutineWriteError:
        # A config the stage cannot store still needs a key to compare by.
        text = canonical_text(config.model_dump(exclude={"planned_trajectory"}))
        return hashlib.sha256(text.encode("utf-8")).hexdigest()
    return values_fingerprint(values, leave_out)


def config_fingerprint(config: CommandRoutinePlannerConfig) -> str:
    """What two configs of one routine share when nothing that is stored differs,
    the description aside."""
    return _fingerprint(config, frozenset({names.DESCRIPTION_ATTRIBUTE}))


def edit_fingerprint(config: CommandRoutinePlannerConfig) -> str:
    """What two configs of one routine share when the user edited nothing between."""
    return _fingerprint(
        config, frozenset({names.DESCRIPTION_ATTRIBUTE}) | DERIVED_ATTRIBUTES
    )


def motion_fingerprint(config: CommandRoutinePlannerConfig) -> str:
    """What two configs of one routine share when they plan to the same motion. The
    view of the card is not stored, so this is config_fingerprint()."""
    return config_fingerprint(config)


def _property_text(prop: Usd.Property) -> str:
    if isinstance(prop, Usd.Relationship):
        return canonical_text([path.pathString for path in prop.GetTargets()])
    return canonical_text(repr(prop.Get()))


def stored_fingerprint(prim: Usd.Prim) -> str:
    """A cheap way to tell whether the routine changed on the stage."""
    if not names.is_routine_prim(prim):
        return ""
    parts = [prim.GetDisplayName()]
    for owner in [prim, *prim.GetFilteredChildren(Usd.TraverseInstanceProxies())]:
        parts.append(canonical_text(repr(owner.GetCustomData())))
        for prop in owner.GetAuthoredProperties():
            parts.append(f"{prop.GetPath()}={_property_text(prop)}")
    return hashlib.sha256("\n".join(parts).encode("utf-8")).hexdigest()


def unchanged_since_published(prim: Usd.Prim) -> bool:
    """Whether the routine is still what was last imported or exported."""
    reading = read_routine_reading(prim)
    if reading is None or reading.published is None:
        return False
    return reading.published.fingerprint == edit_fingerprint(reading.config)


# -- Kit commands ------------------------------------------------------------------


class SetCommandRoutineRelationshipCommand(omni.kit.commands.Command):
    """Set the targets of a relationship, creating it in the edit target when needed.

    Kit's SetRelationshipTargets needs the relationship to exist already.
    """

    def __init__(self, stage: Usd.Stage, relationship_path: str, targets: list[str]):
        super().__init__()
        self._stage = weakref.ref(stage)
        self._relationship_path = Sdf.Path(relationship_path)
        self._targets = [Sdf.Path(target) for target in targets]
        self._usd_undo: UsdEditTargetUndo | None = None

    def do(self) -> None:
        stage = self._stage()
        if stage is None:
            return
        prim = stage.GetPrimAtPath(self._relationship_path.GetPrimPath())
        self._usd_undo = UsdEditTargetUndo(stage.GetEditTarget())
        self._usd_undo.reserve(self._relationship_path)
        relationship = prim.CreateRelationship(
            self._relationship_path.name, custom=True
        )
        relationship.SetTargets(self._targets)

    def undo(self) -> None:
        if self._usd_undo is not None:
            self._usd_undo.undo()


class SetCommandRoutineMetadataCommand(omni.kit.commands.Command):
    """Set one metadata field of a prim, or one key of a dictionary field such as
    customData; None clears it. Kit's ChangeMetadata cannot address a key."""

    def __init__(
        self,
        stage: Usd.Stage,
        prim_path: str,
        field_name: str,
        value: object,
        dictionary_key: str | None = None,
    ):
        super().__init__()
        self._stage = weakref.ref(stage)
        self._prim_path = Sdf.Path(prim_path)
        self._field_name = field_name
        self._value = value
        self._dictionary_key = dictionary_key
        self._usd_undo: UsdEditTargetUndo | None = None

    def do(self) -> None:
        stage = self._stage()
        if stage is None:
            return
        prim = stage.GetPrimAtPath(self._prim_path)
        self._usd_undo = UsdEditTargetUndo(stage.GetEditTarget())
        self._usd_undo.reserve(self._prim_path, self._field_name)
        if self._dictionary_key is None:
            self._set_field(prim)
        else:
            self._set_dictionary_key(prim)

    def _set_field(self, prim: Usd.Prim) -> None:
        if self._value is None:
            prim.ClearMetadata(self._field_name)
        else:
            prim.SetMetadata(self._field_name, self._value)

    def _set_dictionary_key(self, prim: Usd.Prim) -> None:
        if self._value is None:
            prim.ClearMetadataByDictKey(self._field_name, self._dictionary_key)
        else:
            prim.SetMetadataByDictKey(
                self._field_name, self._dictionary_key, self._value
            )

    def undo(self) -> None:
        if self._usd_undo is not None:
            self._usd_undo.undo()


def _set_attribute(prim: Usd.Prim, name: str, value: AttributeValue) -> None:
    """Author *value* unless the attribute holds it already."""
    current = authored_value(prim, name)
    if current is not None and values_equal(current, value.value):
        return
    omni.kit.commands.execute(
        "ChangeProperty",
        prop_path=prim.GetPath().AppendProperty(name).pathString,
        value=usd_value(value),
        prev=current,
        type_to_create_if_not_exist=value.type_name,
        usd_context_name=prim.GetStage(),
        is_custom=True,
    )


def _set_relationship(prim: Usd.Prim, name: str, targets: list[str]) -> None:
    relationship = prim.GetRelationship(name)
    current = (
        [path.pathString for path in relationship.GetTargets()]
        if relationship
        else None
    )
    if current == targets and relationship.HasAuthoredTargets():
        return
    omni.kit.commands.execute(
        "SetCommandRoutineRelationship",
        stage=prim.GetStage(),
        relationship_path=prim.GetPath().AppendProperty(name).pathString,
        targets=targets,
    )


def _set_display_name(prim: Usd.Prim, display_name: str) -> None:
    if prim.GetDisplayName() == display_name:
        return
    omni.kit.commands.execute(
        "SetCommandRoutineMetadata",
        stage=prim.GetStage(),
        prim_path=prim.GetPath().pathString,
        field_name="displayName",
        value=display_name,
    )


def _set_custom_data(prim: Usd.Prim, key: str, value: object) -> None:
    """Write the whole dictionary under *key* in one edit; None clears the key.

    customData composes key by key across layers, so a key a weaker layer holds and
    *value* leaves out still shows through.
    """
    current = custom_data_value(prim, key)
    if values_equal(current, value):
        return
    omni.kit.commands.execute(
        "SetCommandRoutineMetadata",
        stage=prim.GetStage(),
        prim_path=prim.GetPath().pathString,
        field_name="customData",
        value=None if value is None else to_custom_data(value),
        dictionary_key=key,
    )


def _remove_property(prim: Usd.Prim, name: str) -> None:
    """Remove *name* from the edit target; a weaker layer keeps its opinion."""
    stage = prim.GetStage()
    omni.kit.commands.execute(
        "RemoveProperty",
        prop_path=prim.GetPath().AppendProperty(name).pathString,
        usd_context_name=stage,
        remove_from_layers=[stage.GetEditTarget().GetLayer()],
    )


def _create_scope(stage: Usd.Stage, path: Sdf.Path, type_name: str) -> None:
    omni.kit.commands.execute(
        "CreatePrim",
        prim_type=type_name,
        prim_path=path.pathString,
        select_new_prim=False,
        create_default_xform=False,
        stage=stage,
    )


def _delete_prims(stage: Usd.Stage, paths: list[str]) -> None:
    """Remove the prims from the edit target; one another layer defines is
    deactivated instead."""
    if paths:
        omni.kit.commands.execute(
            "DeletePrims", paths=paths, destructive=False, stage=stage
        )


# -- Planning a write --------------------------------------------------------------


@dataclass
class _CommandSlot:
    """One entry of the commands relationship after the write."""

    #: The command prim's name under the routine; None for a target outside it.
    name: str | None
    #: The target as it is, for an entry the write keeps untouched.
    kept_path: str | None = None
    #: What to author; None for an entry kept untouched.
    values: CommandValues | None = None
    is_new: bool = False


@dataclass
class _WritePlan:
    before_path: str | None
    after_path: str
    values: RoutineValues
    reading: RoutineReading | None
    slots: list[_CommandSlot]
    #: Names of the command prims the write deletes.
    removed: list[str]


def _check_target_path(path: str) -> None:
    if (
        not Sdf.Path.IsValidPathString(path)
        or not Sdf.Path(path).IsAbsoluteRootOrPrimPath()
    ):
        raise RoutineWriteError(f"{path!r} is no prim path.")


def _check_relationship_targets(values: RoutineValues) -> None:
    """Every target is checked before the write starts: a bad one found halfway would
    leave a renamed routine with half of its commands written."""
    owners: list[RoutineValues | CommandValues] = [values, *values.commands]
    for owner in owners:
        for targets in owner.relationships.values():
            for target in targets:
                _check_target_path(target)


def _motion_group_prim(
    stage: Usd.Stage, config: CommandRoutinePlannerConfig
) -> Usd.Prim | None:
    if not config.robot_prim_path:
        return None
    prim = stage.GetPrimAtPath(config.robot_prim_path)
    if not prim or not prim.HasAPI(wb_schema.MotionGroupAPI):
        raise RoutineWriteError(f"{config.robot_prim_path} is no motion group.")
    return prim


def tcp_prim_path(motion_group: Usd.Prim | None, tcp_name: str) -> str:
    """The TCP prim called *tcp_name* under the motion group, else under a tool
    attached to it, such as a gripper fixed to the flange by a joint. Raises
    RoutineWriteError when there is none."""
    if motion_group is None:
        raise RoutineWriteError(f"The TCP {tcp_name} needs a motion group.")
    found = _tcp_prim_under(motion_group, tcp_name)
    if found is None:
        # Finding the tools walks the whole stage, so only when the robot has no match.
        found = _tcp_prim_on_attached_tools(motion_group, tcp_name)
    if found is None:
        raise RoutineWriteError(
            f"There is no TCP prim {tcp_name} under {motion_group.GetPath()} or a "
            "tool attached to it."
        )
    return str(found.GetPath().pathString)


def _tcp_prim_under(root: Usd.Prim, tcp_name: str) -> Usd.Prim | None:
    for prim in Usd.PrimRange(root):
        if prim.GetName() == tcp_name and TcpUtils.is_tcp(prim):
            return prim
    return None


def _tcp_prim_on_attached_tools(
    motion_group: Usd.Prim, tcp_name: str
) -> Usd.Prim | None:
    for tool in SchemaUtils.list_motion_group_tools(motion_group):
        found = _tcp_prim_under(tool, tcp_name)
        if found is not None:
            return found
    return None


def _check_reference_frame(
    stage: Usd.Stage, config: CommandRoutinePlannerConfig
) -> None:
    path = config.reference_frame_path
    if path and not stage.GetPrimAtPath(path):
        raise RoutineWriteError(f"The reference frame {path} does not exist.")


def _existing_reading(stage: Usd.Stage, prim_path: str | None) -> RoutineReading | None:
    if not prim_path:
        return None
    reading = read_routine_reading(stage.GetPrimAtPath(prim_path))
    if reading is not None and reading.read_only:
        reasons = "; ".join(reading.warnings)
        raise RoutineReadOnlyError(f"{prim_path} is read-only. {reasons}")
    return reading


def _used_numbers(routine: Usd.Prim | None) -> set[int]:
    """The numbers of the command prims and of the listed commands, deleted ones too."""
    if not routine:
        return set()
    used_names = [child.GetName() for child in routine.GetAllChildren()]
    used_names += [
        target.name
        for target in relationship_targets(routine, names.COMMANDS_RELATIONSHIP)
    ]
    numbers = set()
    for name in used_names:
        suffix = name[len(names.COMMAND_NAME_PREFIX) :]
        if name.startswith(names.COMMAND_NAME_PREFIX) and suffix.isdigit():
            numbers.add(int(suffix))
    return numbers


def _new_command_names(routine: Usd.Prim | None, count: int) -> list[str]:
    used = _used_numbers(routine)
    number = (
        max(used, default=0) // names.COMMAND_NAME_STEP + 1
    ) * names.COMMAND_NAME_STEP
    created: list[str] = []
    while len(created) < count:
        if number not in used:
            created.append(f"{names.COMMAND_NAME_PREFIX}{number:04d}")
        number += names.COMMAND_NAME_STEP
    return created


def _match_commands(
    existing: list[tuple[str, CommandValues]], wanted: list[CommandValues]
) -> list[str | None]:
    """For each wanted command the name of the existing command prim it edits, or
    None for a new one: the same command first, then the rest in order."""
    matched: list[str | None] = [None] * len(wanted)
    free = list(existing)
    for index, values in enumerate(wanted):
        same = next(
            (entry for entry in free if entry[1].signature() == values.signature()),
            None,
        )
        if same is not None:
            matched[index] = same[0]
            free.remove(same)
    unmatched = [index for index, name in enumerate(matched) if name is None]
    for index, entry in zip(unmatched, free):
        matched[index] = entry[0]
    return matched


def _existing_commands(
    reading: RoutineReading | None,
) -> list[tuple[str, CommandValues]]:
    if reading is None:
        return []
    return [
        (Sdf.Path(path).name, command_values(command))
        for path, command in zip(reading.command_paths, reading.config.commands)
    ]


def _kept_entries(
    stage: Usd.Stage, reading: RoutineReading | None
) -> list[tuple[int, _CommandSlot]]:
    """The listed commands the reader skipped, with their place: a write keeps them."""
    if reading is None:
        return []
    routine = stage.GetPrimAtPath(reading.prim_path)
    kept = []
    seen = set()
    for index, target in enumerate(
        relationship_targets(routine, names.COMMANDS_RELATIONSHIP)
    ):
        if target.pathString in reading.command_paths or target in seen:
            continue
        seen.add(target)
        inside = target.GetParentPath() == routine.GetPath()
        slot = _CommandSlot(
            name=target.name if inside else None, kept_path=target.pathString
        )
        kept.append((index, slot))
    return kept


def _slots(
    stage: Usd.Stage, reading: RoutineReading | None, wanted: list[CommandValues]
) -> tuple[list[_CommandSlot], list[str]]:
    existing = _existing_commands(reading)
    matched = _match_commands(existing, wanted)
    routine = stage.GetPrimAtPath(reading.prim_path) if reading else None
    new_names = iter(_new_command_names(routine, matched.count(None)))
    slots = [
        _CommandSlot(name=name or next(new_names), values=values, is_new=name is None)
        for name, values in zip(matched, wanted)
    ]
    for index, slot in _kept_entries(stage, reading):
        slots.insert(min(index, len(slots)), slot)
    used = {name for name in matched if name}
    removed = [name for name, _values in existing if name not in used]
    return slots, removed


def _plan_write(
    stage: Usd.Stage,
    before_path: str | None,
    after_path: str,
    config: CommandRoutinePlannerConfig,
) -> _WritePlan:
    """Everything the write does, checked before the stage is touched."""
    _check_target_path(after_path)
    reading = _existing_reading(stage, before_path)
    if (reading is None or before_path != after_path) and stage.GetPrimAtPath(
        after_path
    ):
        raise RoutineWriteError(f"{after_path} is taken.")
    check_routine_prim_name(Sdf.Path(after_path).name)
    motion_group = _motion_group_prim(stage, config)
    _check_reference_frame(stage, config)
    values = routine_values(
        config,
        # Once per TCP name, not per command: a gripper's TCP is found by a walk
        # over the whole stage.
        functools.cache(lambda tcp_name: tcp_prim_path(motion_group, tcp_name)),
        str(uuid.uuid4()),
    )
    _check_relationship_targets(values)
    slots, removed = _slots(stage, reading, values.commands)
    targets = [_slot_target(Sdf.Path(after_path), slot) for slot in slots]
    if len(set(targets)) != len(targets):
        raise RoutineWriteError(f"The commands of {after_path} list a command twice.")
    return _WritePlan(before_path, after_path, values, reading, slots, removed)


def _slot_target(routine_path: Sdf.Path, slot: _CommandSlot) -> str:
    if slot.name is None:
        if slot.kept_path is None:
            raise RoutineWriteError("A command entry outside the routine has no path.")
        return slot.kept_path
    return str(routine_path.AppendChild(slot.name).pathString)


# -- Executing a write -------------------------------------------------------------


def _create_routine_prim(stage: Usd.Stage, path: Sdf.Path) -> None:
    _create_missing_scopes(stage, path.GetParentPath())
    _create_scope(stage, path, names.ROUTINE_TYPE_NAME)


def _create_missing_scopes(stage: Usd.Stage, path: Sdf.Path) -> None:
    """*path* and its ancestors as Scopes, where they do not exist yet."""
    missing: list[Sdf.Path] = []
    while path != Sdf.Path.absoluteRootPath and not stage.GetPrimAtPath(path):
        missing.insert(0, path)
        path = path.GetParentPath()
    for scope_path in missing:
        _create_scope(stage, scope_path, "Scope")


def _move_routine(stage: Usd.Stage, before: Sdf.Path, after: Sdf.Path) -> None:
    """A namespace move, never a remove and a write."""
    omni.kit.commands.execute(
        "MovePrim",
        path_from=before.pathString,
        path_to=after.pathString,
        keep_world_transform=False,
        destructive=False,
        stage_or_context=stage,
    )


def _write_values(prim: Usd.Prim, values: CommandValues | RoutineValues) -> None:
    for name, value in values.attributes.items():
        _set_attribute(prim, name, value)
    for name, targets in values.relationships.items():
        _set_relationship(prim, name, targets)
    for key, custom_value in values.custom_data.items():
        _set_custom_data(prim, key, custom_value)


def _write_command(routine: Usd.Prim, slot: _CommandSlot) -> None:
    if slot.values is None or slot.name is None:
        return
    path = routine.GetPath().AppendChild(slot.name)
    if slot.is_new:
        _create_scope(routine.GetStage(), path, names.COMMAND_TYPE_NAME)
    prim = routine.GetStage().GetPrimAtPath(path)
    _write_values(prim, slot.values)
    wanted = slot.values.attributes.keys() | slot.values.relationships.keys()
    _remove_unwanted(prim, names.COMMAND_OPTIONAL_PROPERTIES - wanted)


def _remove_unwanted(prim: Usd.Prim, property_names: frozenset[str]) -> None:
    for name in property_names:
        prop = prim.GetProperty(name)
        if prop and prop.IsAuthored():
            _remove_property(prim, name)


def _write_routine_properties(prim: Usd.Prim, plan: _WritePlan) -> None:
    if plan.reading is not None and plan.reading.published_from_copy:
        # A copy is a routine of its own: it gets an id of its own and no NOVA routine.
        for name in names.PUBLISHED_ATTRIBUTES:
            _remove_property(prim, name)
        _set_attribute(
            prim,
            names.ROUTINE_ID_ATTRIBUTE,
            plan.values.initial_attributes[names.ROUTINE_ID_ATTRIBUTE],
        )
    for name, value in plan.values.initial_attributes.items():
        if authored_value(prim, name) is None:
            _set_attribute(prim, name, value)
    _write_values(prim, plan.values)
    _set_display_name(prim, plan.values.display_name)
    _remove_unwanted(
        prim, names.ROUTINE_OPTIONAL_PROPERTIES - plan.values.attributes.keys()
    )


def _write_commands(prim: Usd.Prim, plan: _WritePlan) -> None:
    _delete_prims(
        prim.GetStage(),
        [prim.GetPath().AppendChild(name).pathString for name in plan.removed],
    )
    for slot in plan.slots:
        if slot.values is not None:
            _write_command(prim, slot)
    targets = [_slot_target(prim.GetPath(), slot) for slot in plan.slots]
    _set_relationship(prim, names.COMMANDS_RELATIONSHIP, targets)


def _execute(stage: Usd.Stage, plan: _WritePlan) -> Usd.Prim:
    after = Sdf.Path(plan.after_path)
    if plan.reading is None:
        _create_routine_prim(stage, after)
    elif plan.before_path != plan.after_path:
        _move_routine(stage, Sdf.Path(plan.before_path), after)
    prim = stage.GetPrimAtPath(after)
    _write_routine_properties(prim, plan)
    _write_commands(prim, plan)
    if plan.reading is not None and plan.reading.published is not None:
        # After a move the recorded path is the old one; the routine stays published.
        _set_attribute(
            prim,
            names.PUBLISHED_SOURCE_PATH_ATTRIBUTE,
            AttributeValue(Sdf.ValueTypeNames.String, after.pathString),
        )
    return prim


def _stage_or_current(stage: Usd.Stage | None) -> Usd.Stage:
    stage = stage or omni.usd.get_context().get_stage()
    if stage is None:
        raise RoutineWriteError("No stage is open.")
    return stage


def write_routine(
    before_path: str | None,
    after_path: str | None,
    config: CommandRoutinePlannerConfig | None,
    *,
    imported_from: tuple[str, int] | None = None,
    stage: Usd.Stage | None = None,
) -> list[str]:
    """Store *config* at *after_path*, moved from *before_path*, as one undo step.
    No *after_path* deletes the routine at *before_path*.

    *imported_from* is the dataset and revision an import brings *config* from.
    Raises RoutineWriteError, before anything is changed, for a routine that cannot
    be stored. Returns the config fields the stage has no property for.
    """
    stage = _stage_or_current(stage)
    if after_path is None:
        delete_routine(before_path, stage=stage)
        return []
    if config is None:
        raise RoutineWriteError("A write needs a config.")
    plan = _plan_write(stage, before_path, after_path, config)
    with omni.kit.undo.group():
        prim = _execute(stage, plan)
        if imported_from is not None:
            _write_published(prim, imported_from, config, undoable=True)
    return plan.values.not_stored


def move_routines_into_nova_scope(stage: Usd.Stage | None) -> list[str]:
    """Move the routines version 2.90 put under /WandelbotsNova into the NOVA
    scope, in one undo step, and remove the old scope once it is empty. Returns
    the new paths. A routine another layer defines stays where it is."""
    old_root = stage.GetPrimAtPath(names.LEGACY_ROUTINES_ROOT_PATH) if stage else None
    if stage is None or not old_root:
        return []
    layer = stage.GetEditTarget().GetLayer()
    routines = [
        prim
        for prim in old_root.GetChildren()
        if names.is_routine_prim(prim) and layer.GetPrimAtPath(prim.GetPath())
    ]
    if not routines and not _is_removable_scope(old_root):
        # Nothing to do, and an empty undo step for it would pile up per call.
        return []
    moved: list[str] = []
    with omni.kit.undo.group():
        if routines:
            _create_missing_scopes(stage, names.ROUTINES_ROOT_PATH)
        for prim in routines:
            new_path = _free_child_path(
                stage, names.ROUTINES_ROOT_PATH, prim.GetName(), frozenset()
            )
            _move_routine(stage, prim.GetPath(), Sdf.Path(new_path))
            moved.append(new_path)
        for scope_path in (
            names.LEGACY_ROUTINES_ROOT_PATH,
            names.LEGACY_ROUTINES_ROOT_PATH.GetParentPath(),
        ):
            if _is_removable_scope(stage.GetPrimAtPath(scope_path)):
                _delete_prims(stage, [scope_path.pathString])
    return moved


def _is_removable_scope(scope: Usd.Prim) -> bool:
    """Whether *scope* is empty and every layer that defines it can be edited.
    DeletePrims leaves a prim of a read-only layer where it is."""
    return (
        bool(scope)
        and not scope.GetChildren()
        and all(spec.layer.permissionToEdit for spec in scope.GetPrimStack())
    )


def delete_routine(prim_path: str | None, *, stage: Usd.Stage | None = None) -> None:
    """Delete the routine and its command prims as one undo step."""
    stage = _stage_or_current(stage)
    if not prim_path or not stage.GetPrimAtPath(prim_path):
        return
    _existing_reading(stage, prim_path)
    _delete_prims(stage, [prim_path])


def write_derived(
    prim_path: str,
    config: CommandRoutinePlannerConfig,
    *,
    stage: Usd.Stage | None = None,
) -> None:
    """Store the IK postures of *config* outside the undo stack: the planner works
    them out, the user did not change them. A routine whose commands differ from
    *config* is left alone."""
    stage = _stage_or_current(stage)
    reading = read_routine_reading(stage.GetPrimAtPath(prim_path))
    if (
        reading is None
        or reading.read_only
        or len(reading.command_paths) != len(config.commands)
    ):
        return
    for path, command in zip(reading.command_paths, config.commands):
        if not isinstance(command, PoseConfig):
            continue
        attribute = stage.GetPrimAtPath(path).GetAttribute(
            names.TARGET_JOINT_POSITION_ATTRIBUTE
        )
        joints = command.selected_joint_config or []
        if attribute and not values_equal(list(attribute.Get() or []), joints):
            attribute.Set(Vt.DoubleArray(joints))


# -- Description and publishing ----------------------------------------------------


def record_description(
    stage: Usd.Stage, prim_path: str, description: str | None
) -> None:
    """Give the routine at *prim_path* *description*, undoably. A path that holds no
    routine, or a read-only one, is left alone."""
    prim = (
        stage.GetPrimAtPath(prim_path)
        if Sdf.Path.IsValidPathString(prim_path)
        else None
    )
    reading = read_routine_reading(prim)
    if reading is None or reading.read_only:
        return
    _set_attribute(
        prim,
        names.DESCRIPTION_ATTRIBUTE,
        AttributeValue(Sdf.ValueTypeNames.String, description or ""),
    )


def _published_values(
    prim: Usd.Prim, dataset: str, revision: int, config: CommandRoutinePlannerConfig
) -> dict[str, AttributeValue]:
    string = Sdf.ValueTypeNames.String
    # The exchange keys the routines of a dataset by name.
    return {
        names.PUBLISHED_DATASET_ATTRIBUTE: AttributeValue(string, dataset),
        names.PUBLISHED_REVISION_ATTRIBUTE: AttributeValue(
            Sdf.ValueTypeNames.Int, int(revision)
        ),
        names.PUBLISHED_ROUTINE_ID_ATTRIBUTE: AttributeValue(string, config.name),
        names.PUBLISHED_FINGERPRINT_ATTRIBUTE: AttributeValue(
            string, edit_fingerprint(config)
        ),
        names.PUBLISHED_SOURCE_PATH_ATTRIBUTE: AttributeValue(
            string, prim.GetPath().pathString
        ),
    }


def _write_published(
    prim: Usd.Prim,
    published: tuple[str, int],
    config: CommandRoutinePlannerConfig,
    undoable: bool,
) -> None:
    for name, value in _published_values(prim, *published, config).items():
        if undoable:
            _set_attribute(prim, name, value)
        else:
            prim.CreateAttribute(name, value.type_name, custom=True).Set(value.value)
        prim.GetAttribute(name).SetCustomDataByKey(names.READ_ONLY_KEY, True)


def record_dataset(
    stage: Usd.Stage, prim_path: str, dataset: str, revision: int
) -> None:
    """Note on the routine at *prim_path* the dataset and revision it was exported to.

    Written outside the undo stack: an undo of an earlier edit must not take back
    what NOVA holds now. A path that holds no routine is left alone.
    """
    if not Sdf.Path.IsValidPathString(prim_path):
        return
    reading = read_routine_reading(stage.GetPrimAtPath(prim_path))
    if reading is None or reading.read_only:
        return
    _write_published(
        stage.GetPrimAtPath(prim_path),
        (dataset, revision),
        reading.config,
        undoable=False,
    )

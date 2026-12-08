"""Turn a command routine planner configuration into NOVA command routines.

The planner config types are imported for type checking only, so this module has no UI
dependency at runtime.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, TYPE_CHECKING, Optional, Sequence

import carb
import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.core.payload import payload_store
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    anchored_configuration,
    frame_reference,
)
from wandelbots.omni.core.teaching_datasets.pose_export import PoseBinding
from wandelbots.omni.core.teaching_datasets.routine_models import (
    Blending,
    LimitsOverride,
    CollisionFreeAlgorithm,
    Command,
    CommandRoutine,
    DatasetPoseReference,
    ExplicitPathMotionCommand,
    GeneratedPathMotionCommand,
    JointPositionReference,
    LocalPoseReference,
    MotionGenerator,
    MotionGroupReference,
    MotionSettings,
    DirectionConstraint,
    InlinePose,
    PathType,
    PathTypeCartesianPTP,
    PathTypeCircle,
    PathTypeCubicSpline,
    PathTypeJointPTP,
    PathTypeLine,
    IOExpression,
    IOValue,
    MarkerCommand,
    PauseOnIOCommand,
    PoseRef,
    SetIOCommand,
    TaggedRRTConnectAlgorithm,
    WaitForIOCommand,
    WaitForTimeCommand,
    blending_from_dict,
    limits_override_from_dict,
    unwrap,
)
from wandelbots.omni.core.planning_setup import (
    CollisionSetupNotFoundError,
    build_motion_group_setup,
    fetch_motion_group_context,
    find_tcp_offset,
)
from wandelbots.omni.core.teaching_datasets.slugs import (
    ROUTINE_PREFIX,
    SlugAllocator,
    slugify,
)
from wandelbots.omni.manipulators.motion_group import (
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.api import get_api_client_from_config
from wandelbots.omni.utils.kinematics import rrt_connect_fields

if TYPE_CHECKING:
    from pxr import Usd

    from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
        CommandConfig,
        IOTriggerConfig,
        PathOptions,
        PauseOnIOCommandConfig,
        PoseConfig,
        SetIOCommandConfig,
        CommandRoutinePlannerConfig,
        WaitForIOCommandConfig,
    )

__all__ = [
    "RoutineBuild",
    "RunSetup",
    "build_command_routines",
    "effective_tcp",
    "fetch_motion_group_setups",
    "get_joint_config",
    "group_poses_by_setup",
    "group_poses_by_tcp",
    "run_setup",
    "segment_collision_setup",
    "segment_payload",
    "resolve_pose_for_prim",
    "routine_id_for",
    "routine_part_name",
    "routine_target_binding",
]

_CONSTRAINED_PATH_TYPES = (
    wb_v2_models.PathTypeDirectionConstrainedCartesianPTP,
    wb_v2_models.PathTypeDirectionConstrainedJointPTP,
)
# The planner's motion types are the spec's `path_definition_name` values verbatim, so
# this is a lookup rather than a translation.
_PATH_TYPES = {
    "PathCartesianPTP": PathTypeCartesianPTP,
    "PathLine": PathTypeLine,
    "PathJointPTP": PathTypeJointPTP,
    "PathCircle": PathTypeCircle,
    "PathCubicSpline": PathTypeCubicSpline,
    "PathDirectionConstrainedCartesianPTP": _CONSTRAINED_PATH_TYPES[0],
    "PathDirectionConstrainedJointPTP": _CONSTRAINED_PATH_TYPES[1],
}
_DEFAULT_MOTION_TYPE = "PathCartesianPTP"

# How a `PathJointPTP` command names its target. The path is joint-space but the target is
# lifted out of the path in this format, and it is unverified whether a server will run
# inverse kinematics on a Cartesian target for a joint-space path. "joint_position" pins
# the posture outright and is therefore the safe default; "local_pose" keeps the target as
# a reference to the taught pose, which is nicer but relies on that behaviour.
# See the spec question raised with the API owners.
JOINT_PTP_TARGET_MODE = "joint_position"


def resolve_pose_for_prim(stage: Usd.Stage, prim_path: str) -> wb_v2_models.Pose | None:
    """World pose of *prim_path*, or None when the prim is gone.

    World, not relative to the robot: every request carries the stage mounting of
    the robot, and NOVA applies it to the targets.
    """
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None
    ws_pose = PrimUtils.get_prim_pose(
        prim_path=prim_path,
        coordinate_system="world",
        rotation_type="cartesian",
        stage=stage,
    )
    return ws_pose.to_nova_pose()


def get_joint_config(pose_cfg: PoseConfig) -> list[float] | None:
    """The joint configuration selected for a pose, if it has one."""
    joint_config: list[float] | None = pose_cfg.selected_joint_config
    if (
        joint_config is None
        and pose_cfg.joint_configs
        and pose_cfg.selected_config_idx < len(pose_cfg.joint_configs)
    ):
        joint_config = pose_cfg.joint_configs[pose_cfg.selected_config_idx]
    return joint_config


def effective_tcp(
    pose_cfg: PoseConfig, config: CommandRoutinePlannerConfig
) -> str | None:
    """Per-pose TCP override, falling back to the skill's default TCP."""
    tcp_name: str | None = getattr(pose_cfg, "tcp_name", None) or config.tcp_name
    return tcp_name


def group_poses_by_tcp(
    poses: Sequence[PoseConfig], config: CommandRoutinePlannerConfig
) -> list[list[int]]:
    """Group the target poses (poses[1:]) into contiguous runs sharing one TCP.

    Returns a list of runs, each a list of indices into ``poses``. The first pose is the
    trajectory start and is never part of a run. Each run becomes its own command routine,
    because both ``CommandRoutine.tcp`` and ``motion_group_setup.tcp_offset`` are
    routine-level: one routine cannot carry two tool offsets.
    """
    runs: list[list[int]] = []
    for index in range(1, len(poses)):
        tcp = effective_tcp(poses[index], config)
        if runs and effective_tcp(poses[runs[-1][-1]], config) == tcp:
            runs[-1].append(index)
        else:
            runs.append([index])
    return runs


@dataclass(frozen=True)
class RunSetup:
    """What a command routine holds once for all its motions."""

    tcp: str | None
    collision_setup: str | None
    payload_name: str | None


def segment_collision_setup(
    pose_cfg: PoseConfig, config: CommandRoutinePlannerConfig
) -> str | None:
    """The scene the motion into *pose_cfg* belongs to: its own, else the routine's.
    A segment that opts out of the check still belongs to it."""
    return getattr(pose_cfg, "collision_setup", None) or getattr(
        config, "collision_setup", None
    )


def segment_payload(
    pose_cfg: PoseConfig, config: CommandRoutinePlannerConfig
) -> str | None:
    """The payload the robot carries into *pose_cfg*: its own, else the routine's."""
    return getattr(pose_cfg, "payload_name", None) or (
        getattr(config, "payload_name", None) or None
    )


def run_setup(pose_cfg: PoseConfig, config: CommandRoutinePlannerConfig) -> RunSetup:
    return RunSetup(
        tcp=effective_tcp(pose_cfg, config),
        collision_setup=segment_collision_setup(pose_cfg, config),
        payload_name=segment_payload(pose_cfg, config),
    )


def group_poses_by_setup(
    poses: Sequence[PoseConfig], config: CommandRoutinePlannerConfig
) -> list[list[int]]:
    """Group the target poses (poses[1:]) into contiguous runs sharing one TCP, one
    collision setup and one payload.

    A command routine holds each of them once, so each run becomes its own routine;
    the runs execute one after another.
    """
    runs: list[list[int]] = []
    for idx in range(1, len(poses)):
        setup = run_setup(poses[idx], config)
        if runs and run_setup(poses[runs[-1][-1]], config) == setup:
            runs[-1].append(idx)
        else:
            runs.append([idx])
    return runs


async def fetch_motion_group_setups(
    config: CommandRoutinePlannerConfig, stage: Usd.Stage, keys: Iterable
) -> dict:
    """One MotionGroupSetup per key in *keys*.

    A key is a RunSetup, or a TCP name standing for that TCP with the routine's
    collision setup and payload. The robot is read once per collision setup and each
    payload once; the setups differ only in TCP offset, scene and payload.
    """
    requested = {
        key: (
            key
            if isinstance(key, RunSetup)
            else RunSetup(
                tcp=key,
                collision_setup=getattr(config, "collision_setup", None),
                payload_name=getattr(config, "payload_name", None) or None,
            )
        )
        for key in keys
    }

    def _empty() -> dict:
        empty = wb_v2_models.MotionGroupSetup(motion_group_model="", cycle_time=4)
        return {key: empty for key in requested}

    if not config.robot_prim_path:
        return _empty()

    prim = stage.GetPrimAtPath(config.robot_prim_path)
    if not prim or not prim.IsValid():
        return _empty()

    mg_config = get_motion_group_configuration_from_prim(prim)
    if not mg_config:
        return _empty()

    stream_config = mg_config.motion_stream_configuration
    api_config = stream_config.get_api_configuration()

    async with get_api_client_from_config(api_config) as api_client:
        contexts = {}
        for scene in {setup.collision_setup for setup in requested.values()}:
            scene_copy = _collision_setup_copy(config, scene)
            contexts[scene] = await fetch_motion_group_context(
                api_client,
                cell=stream_config.cell,
                controller=stream_config.controller,
                motion_group=stream_config.motion_group,
                tcp_name=config.tcp_name,
                collision_setup_name=None if scene_copy else scene,
                collision_setups=scene_copy,
                require_collision_setup=True,
                # Pin the lookup to the skill's robot prim; a registry match
                # could pick a same-named robot of another instance.
                motion_group_prim_path=config.robot_prim_path,
            )
        payloads = {
            name: await load_payload(api_client, stream_config.cell, config, name)
            for name in {setup.payload_name for setup in requested.values()}
        }
        setups = {}
        for key, setup in requested.items():
            ctx = contexts[setup.collision_setup]
            setups[key] = build_motion_group_setup(
                ctx.description,
                find_tcp_offset(ctx.description, setup.tcp),
                tcp_limits=getattr(config, "global_limits", None),
                torque_limits=getattr(config, "torque_limits", None),
                cycle_time=getattr(config, "cycle_time", None),
                payload=payloads[setup.payload_name],
                # Without the stage base pose the exported skill replays an
                # offset or gantry robot at the world origin.
                mounting=ctx.mounting,
                # The scene the run plans through, so a routine searches the same.
                collision_setups=ctx.collision_setups,
            )
        return setups


def _collision_setup_copy(
    config: CommandRoutinePlannerConfig, scene: str | None
) -> dict[str, wb_v2_models.CollisionSetup] | None:
    """The routine's own collision setup by name, when *scene* names it."""
    lookup = getattr(config, "collision_setup_copy", None)
    copy = lookup(scene) if lookup and scene else None
    if copy is None:
        return None
    setup = wb_v2_models.CollisionSetup.from_dict(copy.setup)
    return {copy.name: setup} if setup is not None else None


async def load_payload(
    api_client: wb_v2.ApiClient,
    cell: str,
    config: CommandRoutinePlannerConfig,
    payload_name: str | None,
) -> wb_v2_models.Payload | None:
    """The payload *payload_name* names: the routine's own copy when it is that one,
    else the stored one; the routine goes on without it when the store does not have
    it, since a publish must not fail on a stale name."""
    lookup = getattr(config, "payload_copy", None)
    payload_copy = lookup(payload_name) if lookup and payload_name else None
    if payload_copy:
        return wb_v2_models.Payload.from_dict(payload_copy)
    if not payload_name:
        return None
    try:
        return await payload_store.load_payload(
            wb_v2.StoreObjectApi(api_client), cell, payload_name
        )
    except payload_store.STORE_ERRORS as error:
        carb.log_warn(
            f"Routine '{config.name}': payload '{payload_name}' not published: {error}"
        )
        return None


# -- building command routines ----------------------------------------------


@dataclass
class RoutineBuild:
    """Command routines built from one planner configuration, plus what was lost."""

    routines: list[CommandRoutine] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def routine_id_for(skill_name: str, run_index: int, run_count: int) -> str:
    """Slug for one routine, derived from its name; the allocator makes it unique."""
    return slugify(
        routine_part_name(skill_name, run_index, run_count), prefix=ROUTINE_PREFIX
    )


def _motion_settings(
    blending: Optional[Blending], limits: Optional[LimitsOverride]
) -> Optional[MotionSettings]:
    """Only the fields that are set, so the others are omitted rather than sent as
    ``null``, which would suppress the inherited default instead of using it."""
    if blending is None and limits is None:
        return None
    settings: dict = {}
    if blending is not None:
        settings["blending"] = blending
    if limits is not None:
        settings["limits_override"] = limits
    return MotionSettings(**settings)


def _motion_settings_for_pose(pose_cfg: PoseConfig) -> Optional[MotionSettings]:
    """Per-pose blending and limit overrides, or ``None`` to inherit the routine default."""
    blending = blending_from_dict(getattr(pose_cfg, "blending", None))
    limits = limits_override_from_dict(getattr(pose_cfg, "limits_override", None))
    return _motion_settings(blending, limits)


def _default_motion_settings(
    config: CommandRoutinePlannerConfig,
) -> Optional[MotionSettings]:
    """Skill-level blending and limits, normalized to the canonical wire form.

    The planner still carries a legacy ``auto_blending`` / ``blending_min_velocity_percent``
    pair from before ``global_blending`` existed. It means exactly ``BlendingAuto``, so it
    is normalized here and only the canonical form is ever sent.
    """
    blending = blending_from_dict(getattr(config, "global_blending", None))
    if blending is None and getattr(config, "auto_blending", False):
        blending = blending_from_dict(
            {
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": getattr(
                    config, "blending_min_velocity_percent", 50
                ),
            }
        )
    limits = limits_override_from_dict(getattr(config, "global_limits_override", None))
    return _motion_settings(blending, limits)


def _collision_free_generator(
    config: CommandRoutinePlannerConfig, constraint: DirectionConstraint | None = None
) -> MotionGenerator:
    """The collision-free search settings, so a replanned skill searches as it was taught."""
    algorithm = TaggedRRTConnectAlgorithm(
        **rrt_connect_fields(config.cf_max_iterations, config.cf_step_size)
    )
    return MotionGenerator(
        algorithm=CollisionFreeAlgorithm(algorithm), constraint=constraint
    )


def _target_and_path(
    pose_cfg: PoseConfig,
    binding: PoseBinding,
    config: CommandRoutinePlannerConfig,
    stage: Usd.Stage,
    warnings: list[str],
) -> tuple[PoseRef, PathType]:
    """Target reference and path type for one pose. Returns ``(target, path_type)``."""
    motion_type = getattr(pose_cfg, "motion_type", None) or _DEFAULT_MOTION_TYPE
    path_cls = _PATH_TYPES.get(motion_type)
    if path_cls is None:
        warnings.append(
            f"Pose '{pose_cfg.prim_path}' uses the unsupported motion type "
            f"'{motion_type}'; exported as {_DEFAULT_MOTION_TYPE}."
        )
        path_cls = _PATH_TYPES[_DEFAULT_MOTION_TYPE]
        motion_type = _DEFAULT_MOTION_TYPE

    joints = get_joint_config(pose_cfg)

    def path_type() -> PathType:
        # Called only where it is used, since it can add a warning.
        return _path_type(path_cls, motion_type, pose_cfg, config, stage, warnings)

    # NOVA plans a joint PTP only to a joint position, not to a pose.
    if motion_type == "PathJointPTP" and joints and binding.target is not None:
        return _joint_target(joints), _path(PathTypeJointPTP, "PathJointPTP")

    if binding.target is not None:
        return binding.target, path_type()

    # A pose whose dataset entry cannot carry the posture has to pin it on the target,
    # otherwise the taught robot configuration is lost.
    if not binding.carries_posture and joints:
        return _joint_target(joints), path_type()

    if motion_type == "PathJointPTP" and JOINT_PTP_TARGET_MODE == "joint_position":
        if joints:
            return _joint_target(joints), _path(PathTypeJointPTP, "PathJointPTP")
        warnings.append(
            f"Pose '{pose_cfg.prim_path}' is a joint-space move but has no joint "
            f"configuration; exported as {_DEFAULT_MOTION_TYPE}."
        )
        return (
            _local_target(binding.pose_id),
            _path(_PATH_TYPES[_DEFAULT_MOTION_TYPE], _DEFAULT_MOTION_TYPE),
        )

    return _local_target(binding.pose_id), path_type()


def _joint_target(joints: Sequence[float]) -> PoseRef:
    return PoseRef(JointPositionReference(type="joint_position", joints=list(joints)))


def _local_target(pose_id: str) -> PoseRef:
    return PoseRef(LocalPoseReference(type="local_pose", dataset_pose=pose_id))


def _path(path_cls: type, motion_type: str) -> PathType:
    """Wrap a path variant, supplying the discriminator the generated model requires."""
    return PathType(path_cls(path_definition_name=motion_type))


def _path_type(
    path_cls: type,
    motion_type: str,
    pose_cfg: PoseConfig,
    config: CommandRoutinePlannerConfig,
    stage: Usd.Stage,
    warnings: list[str],
) -> PathType:
    """The path type of one pose, with what the variant needs beyond the target.

    A circle's via pose and a spline's control poses are prims on the stage, not
    dataset poses, so they go into the routine as inline world poses.
    """
    options = getattr(pose_cfg, "path_options", None)
    tcp = effective_tcp(pose_cfg, config) or FLANGE_TCP
    if path_cls is PathTypeCircle:
        via = _inline_pose(stage, getattr(options, "via_pose_prim_path", None), tcp)
        if via is None:
            warnings.append(
                f"Pose '{pose_cfg.prim_path}' is a circle without a via pose on the "
                f"stage; stored as {_DEFAULT_MOTION_TYPE}."
            )
            return _path(PathTypeCartesianPTP, _DEFAULT_MOTION_TYPE)
        return PathType(PathTypeCircle(path_definition_name=motion_type, via_pose=via))
    if path_cls is PathTypeCubicSpline:
        via_points = _spline_via_points(stage, options, tcp)
        if not via_points:
            warnings.append(
                f"Pose '{pose_cfg.prim_path}' is a spline without control poses on "
                f"the stage; stored as {_DEFAULT_MOTION_TYPE}."
            )
            return _path(PathTypeCartesianPTP, _DEFAULT_MOTION_TYPE)
        return PathType(
            PathTypeCubicSpline(path_definition_name=motion_type, via_points=via_points)
        )
    if path_cls in _CONSTRAINED_PATH_TYPES:
        if getattr(options, "constrained_orientation_deg", None):
            warnings.append(
                f"Pose '{pose_cfg.prim_path}': the rotation about the constraint axis "
                "has no place in a routine and is left out."
            )
        return PathType(
            path_cls(
                path_definition_name=motion_type,
                constraint=_direction_constraint(options),
            )
        )
    return _path(path_cls, motion_type)


def _inline_pose(stage: Usd.Stage, prim_path: str | None, tcp: str) -> PoseRef | None:
    """A stage prim as an inline world pose, or None when it is gone."""
    if not prim_path:
        return None
    pose = resolve_pose_for_prim(stage, prim_path)
    if pose is None:
        return None
    return PoseRef(
        InlinePose(
            type="inline_pose",
            pose=pose,
            frame=frame_reference(None),
            tcp=tcp,
            kinematic_configuration=anchored_configuration(None),
        )
    )


def routine_target_binding(
    pose_cfg: PoseConfig, stage: Usd.Stage
) -> PoseBinding | None:
    """The binding of a move whose target the routine holds itself, else None.

    An inline target goes back where its prim stands now, in the world frame, so
    moving the prim moves the target. A pose of another dataset stays a reference.
    """
    target = getattr(pose_cfg, "routine_target", None) or {}
    if target.get("type") == "dataset_pose":
        reference = DatasetPoseReference.from_dict(target)
        return PoseBinding(pose_id=pose_cfg.prim_path, target=PoseRef(reference))
    if target.get("type") != "inline_pose":
        return None
    world = resolve_pose_for_prim(stage, pose_cfg.prim_path)
    inline = InlinePose.from_dict(target)
    if world is None or inline is None:
        return None
    inline.pose = world
    inline.frame = frame_reference(None)
    return PoseBinding(pose_id=pose_cfg.prim_path, target=PoseRef(inline))


def _spline_via_points(
    stage: Usd.Stage, options: PathOptions | None, tcp: str
) -> list[wb_v2_models.CubicSplineViaPoint]:
    """The spline's control poses in order; empty when one of them is gone."""
    prim_paths = list(getattr(options, "control_pose_prim_paths", None) or [])
    parameters = list(getattr(options, "control_path_parameters", None) or [])
    via_points = []
    for index, prim_path in enumerate(prim_paths):
        pose = _inline_pose(stage, prim_path, tcp)
        if pose is None:
            return []
        # Spaced evenly when the user did not place a control pose on the parameter.
        parameter = (
            parameters[index]
            if index < len(parameters)
            else (index + 1) / (len(prim_paths) + 1)
        )
        via_points.append(
            wb_v2_models.CubicSplineViaPoint(pose=pose, path_parameter=parameter)
        )
    return via_points


def _direction_constraint(options: PathOptions | None) -> DirectionConstraint:
    constraint = getattr(options, "direction_constraint", None)
    tolerance = getattr(constraint, "tolerance_deg", None)
    return DirectionConstraint(
        world=list(getattr(constraint, "world", None) or [0.0, 0.0, 1.0]),
        tcp=list(getattr(constraint, "tcp", None) or [0.0, 0.0, -1.0]),
        tolerance=5.0 if tolerance is None else tolerance,
        constraint_name="DirectionConstraint",
    )


def _collision_free_segment(
    pose_cfg: PoseConfig, config: CommandRoutinePlannerConfig
) -> bool:
    """Whether the motion into *pose_cfg* is searched through a collision scene.

    A segment can opt out of the scene or pick its own; the explicit flag is what
    older configs carried.
    """
    if not getattr(pose_cfg, "collision_check", True):
        return False
    return bool(
        segment_collision_setup(pose_cfg, config)
        or getattr(config, "plan_collision_free", False)
    )


def _build_command(
    pose_cfg: PoseConfig,
    binding: PoseBinding,
    config: CommandRoutinePlannerConfig,
    stage: Usd.Stage,
    warnings: list[str],
) -> Command:
    """One command for one target pose."""
    target, path_type = _target_and_path(pose_cfg, binding, config, stage, warnings)

    fields: dict = {"target": target}
    settings = _motion_settings_for_pose(pose_cfg)
    if settings is not None:
        fields["motion_settings"] = settings
    if getattr(pose_cfg, "metadata", None):
        fields["metadata"] = dict(pose_cfg.metadata)

    if _collision_free_segment(pose_cfg, config):
        # A collision-free segment is a generated-path command rather than a request
        # per pose pair: chaining is then implicit, the motion group setup appears
        # once, and a pose without a joint configuration no longer silently drops a
        # segment the way the pairwise form did. A direction constraint travels on
        # the generator, because a generated command has no path type.
        constraint = getattr(unwrap(path_type), "constraint", None)
        return Command(
            GeneratedPathMotionCommand(
                type="motion_command",
                generator=_collision_free_generator(config, constraint),
                **fields,
            )
        )
    return Command(
        ExplicitPathMotionCommand(type="motion_command", path_type=path_type, **fields)
    )


def at_trigger(trigger: IOTriggerConfig | None) -> Optional[wb_v2_models.AtTrigger]:
    """NOVA's ``at`` trigger of an IO command; None fires it at its place in the list.
    The value is millimetres for a distance and seconds for a time."""
    if trigger is None:
        return None
    if trigger.kind == "path_fraction":
        return wb_v2_models.AtTrigger(
            wb_v2_models.PathFractionTrigger(type="path_fraction", value=trigger.value)
        )
    reference = wb_v2_models.AtReference(trigger.reference)
    if trigger.kind == "distance":
        return wb_v2_models.AtTrigger(
            wb_v2_models.DistanceTrigger(
                type="distance", millimeters=trigger.value, reference=reference
            )
        )
    return wb_v2_models.AtTrigger(
        wb_v2_models.TimeTrigger(
            type="time", seconds=trigger.value, reference=reference
        )
    )


def overlay_command(config: CommandConfig) -> Optional[Command]:
    """Turn one planner overlay command into its API command.

    Overlays ride along a trajectory rather than shaping it: they set an output, wait,
    or drop a marker at the point they sit at in the list. Motion commands are built
    separately by :func:`_build_command`, which needs the pose binding.
    """
    if config.type == "motion_command":
        return None
    intent = config.intent or None
    metadata = dict(getattr(config, "metadata", None) or {}) or None

    def io_value(
        cfg: SetIOCommandConfig | WaitForIOCommandConfig | PauseOnIOCommandConfig,
    ) -> IOValue:
        # Built through ``from_dict``: handing the constructor a plain dict yields a
        # wrapper whose ``actual_instance`` is None, and the I/O name is then dropped
        # without a word - both on the wire and on the way back.
        value = cfg.value
        value_type = (
            "boolean"
            if isinstance(value, bool)
            else "integer"
            if isinstance(value, int)
            else "float"
        )
        return IOValue.from_dict(
            {"value_type": value_type, "io": cfg.io, "value": value}
        )

    def condition(cfg: WaitForIOCommandConfig | PauseOnIOCommandConfig) -> IOExpression:
        # A wait that does not name its origin is looked up on the controller, where
        # a fieldbus name does not exist.
        return IOExpression.from_dict(
            {
                "type": "condition",
                "io": io_value(cfg).to_dict(),
                "comparator": cfg.comparator,
                "io_origin": cfg.io_origin,
            }
        )

    if config.type == "set_io":
        return Command(
            SetIOCommand(
                type="set_io",
                io_value=io_value(config),
                io_origin=wb_v2_models.IOOrigin(config.io_origin),
                at=at_trigger(config.trigger),
                intent=intent,
                metadata=metadata,
            )
        )
    if config.type == "wait_for_io":
        return Command(
            WaitForIOCommand(
                type="wait_for_io",
                condition=condition(config),
                timeout_ms=config.timeout_ms,
                at=at_trigger(config.trigger),
                intent=intent,
                metadata=metadata,
            )
        )
    if config.type == "pause_on_io":
        return Command(
            PauseOnIOCommand(
                type="pause_on_io",
                condition=condition(config),
                at=at_trigger(config.trigger),
                intent=intent,
                metadata=metadata,
            )
        )
    if config.type == "wait_for_time":
        return Command(
            WaitForTimeCommand(
                type="wait_for_time",
                duration_ms=config.duration_ms,
                intent=intent,
                metadata=metadata,
            )
        )
    if config.type == "marker":
        return Command(
            MarkerCommand(
                type="marker", name=config.name, intent=intent, metadata=metadata
            )
        )
    return None


#: Key for the overlays that run before the skill has moved anywhere.
BEFORE_FIRST_MOTION = -1


def overlays_after_motion(
    all_commands: Sequence[CommandConfig],
) -> dict[int, list[CommandConfig]]:
    """Overlay commands keyed by the index of the move they follow.

    The index, not the prim path: a skill may visit the same pose twice -- go home,
    grip, go home again -- and keying by path merged both visits.
    """
    following: dict[int, list[CommandConfig]] = {BEFORE_FIRST_MOTION: []}
    motion_index = BEFORE_FIRST_MOTION
    for entry in all_commands:
        if getattr(entry, "type", None) == "motion_command":
            motion_index += 1
            continue
        following.setdefault(motion_index, []).append(entry)
    return following


async def build_command_routines(
    config: CommandRoutinePlannerConfig,
    stage: Usd.Stage,
    *,
    bindings: dict[str, PoseBinding],
    slugs: Optional[SlugAllocator] = None,
) -> RoutineBuild:
    """Build the command routines for one planner skill.

    One routine per run of poses sharing a TCP, a collision setup and a payload, which
    a routine holds once; the routines chain. Poses without an entry in *bindings* are
    skipped. Pass the *slugs* the poses were allocated
    from, so a routine cannot take a pose's identifier.
    """
    poses = list(config.poses or [])
    result = RoutineBuild()
    slugs = slugs if slugs is not None else SlugAllocator()

    if len(poses) < 2:
        result.warnings.append(
            "It has fewer than two poses, so it has no motion to store as a command "
            "routine. Its poses are still published."
        )
        return result

    runs = group_poses_by_setup(poses, config)
    if not runs:
        return result

    overlays = overlays_after_motion(list(getattr(config, "commands", None) or []))

    # Read once, before the await: the planner can edit these poses while NOVA answers,
    # and a key read again afterwards would miss the fetched setups.
    run_keys = [run_setup(poses[run[0]], config) for run in runs]
    try:
        setups = await fetch_motion_group_setups(config, stage, set(run_keys))
    except CollisionSetupNotFoundError as error:
        raise CollisionSetupNotFoundError(
            f"{error} Skill '{config.name}' plans these moves through it: "
            f"{_moves_through_scene(poses, config, error.collision_setup)}.",
            error.collision_setup,
        ) from error
    motion_group = motion_group_id(config, stage)
    defaults = _default_motion_settings(config)

    for run_index, run in enumerate(runs):
        key = run_keys[run_index]
        run_tcp = key.tcp
        # A run starts at the pose before its first target, which is the previous run's
        # last pose, so consecutive routines chain.
        start_joints = get_joint_config(poses[run[0] - 1])
        if not start_joints:
            result.warnings.append(
                f"Segment {run_index + 1} has no joint configuration for its start "
                "pose and was not stored."
            )
            continue

        # The first run also carries the overlays before any move and after the start
        # pose, which is never a target. A later run starts at the previous run's last
        # pose, whose overlays that run has emitted already.
        leading = (
            [*overlays.get(BEFORE_FIRST_MOTION, []), *overlays.get(run[0] - 1, [])]
            if run_index == 0
            else []
        )
        commands: list[Command] = _overlay_commands(leading)
        for idx in run:
            pose_cfg = poses[idx]
            # A target the routine holds itself has no dataset pose to bind to.
            binding = bindings.get(pose_cfg.prim_path) or routine_target_binding(
                pose_cfg, stage
            )
            if binding is None:
                result.warnings.append(
                    f"Pose '{pose_cfg.prim_path}' is not part of the published dataset "
                    "and was left out of the routine."
                )
                continue
            commands.append(
                _build_command(pose_cfg, binding, config, stage, result.warnings)
            )
            # Whatever the user placed after this move follows it here too.
            commands.extend(_overlay_commands(overlays.get(idx, [])))

        if not commands:
            result.warnings.append(
                f"Segment {run_index + 1} has no usable target poses and was not "
                "stored."
            )
            continue

        # Built in one call rather than by assignment: the coupling validator runs at
        # construction, and only the keys passed here count as set, which is what keeps
        # the serialized routine free of fields we did not mean to send.
        fields: dict = {
            "command_routine": slugs.allocate(
                routine_id_for(config.name, run_index, len(runs)),
                prefix=ROUTINE_PREFIX,
            ),
            "name": routine_part_name(config.name, run_index, len(runs)),
            "motion_group_setup": setups[key],
            "start_joint_position": list(start_joints),
            "commands": commands,
        }
        if motion_group is not None:
            fields["motion_group"] = MotionGroupReference(type="id", id=motion_group)
        if run_tcp:
            fields["tcp"] = run_tcp
        if defaults is not None:
            fields["default_motion_settings"] = defaults
        result.routines.append(CommandRoutine(**fields))

    return result


def _overlay_commands(entries: Sequence) -> list[Command]:
    """The commands of the overlay *entries*; an entry with nothing to send is skipped."""
    commands = (overlay_command(entry) for entry in entries)
    return [command for command in commands if command is not None]


def _moves_through_scene(
    poses: Sequence[PoseConfig],
    config: CommandRoutinePlannerConfig,
    collision_setup: str | None,
) -> str:
    """The poses whose motion uses *collision_setup*, by prim name."""
    names = [
        pose.prim_path.rsplit("/", 1)[-1]
        for pose in poses[1:]
        if collision_setup and segment_collision_setup(pose, config) == collision_setup
    ]
    return ", ".join(names) or "none"


def routine_part_name(skill_name: str, run_index: int, run_count: int) -> str:
    """The name the part *run_index* of *run_count* is published under."""
    return skill_name if run_count == 1 else f"{skill_name} #{run_index + 1}"


def motion_group_id(
    config: CommandRoutinePlannerConfig, stage: Usd.Stage | None
) -> Optional[str]:
    """The NOVA motion group identifier for the skill's robot, e.g. ``0@ur10e``."""
    if not getattr(config, "robot_prim_path", None) or stage is None:
        return None
    prim = stage.GetPrimAtPath(config.robot_prim_path)
    if not prim or not prim.IsValid():
        return None
    mg_config = get_motion_group_configuration_from_prim(prim)
    if not mg_config:
        return None
    return mg_config.motion_stream_configuration.motion_group or None

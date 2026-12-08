"""Shared helpers for the command routine planner service layer.

Every request carries world-frame Cartesian poses plus ``mounting``, the
motion group's current link_0 world pose read from the stage. NOVA composes
that mounting for targets and static colliders alike, so stored world-frame
geometry passes through unchanged and planning stays valid wherever the base
currently stands.
"""

from __future__ import annotations

import copy

import asyncio
from dataclasses import dataclass

import aiohttp
import carb
import omni.kit.notification_manager as nm
import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.exceptions import OpenApiException

from wandelbots.omni.core.collision import (
    merge_link_chain_extras,
    validate_setup_matches_motion_group,
)
from wandelbots.omni.manipulators import find_motion_group_prim
from wandelbots.omni.utils.prims import PrimUtils


REQUEST_TIMEOUT = 120.0  # Seconds, to stay under the nginx 504 gateway timeout.

# Everything the NOVA client raises for a failed call. Catching plain
# Exception here would swallow bugs in the request we build.
API_ERRORS = (OpenApiException, aiohttp.ClientError, asyncio.TimeoutError)


def find_current_mounting(
    cell: str,
    controller: str,
    motion_group: str,
    host: str | None = None,
    prim_path: str | None = None,
) -> wb_v2_models.Pose | None:
    """Current world pose of the stage robot's kinematic base as a NOVA
    mounting pose, or None when the robot cannot be resolved.

    Reading it per request is what keeps planning correct for a base that
    moves, such as a gantry-mounted robot.
    """
    motion_group_prim = find_motion_group_prim(
        cell, controller, motion_group, host=host, prim_path=prim_path
    )
    if motion_group_prim is None:
        return None
    base_pose = PrimUtils.get_motion_group_base_world_pose(motion_group_prim)
    return base_pose.to_nova_pose() if base_pose else None


@dataclass
class MotionGroupContext:
    """Pre-fetched context for motion group operations."""

    description: wb_v2_models.MotionGroupDescription
    model_name: str
    tcp_offset: wb_v2_models.Pose | None
    collision_setups: dict | None
    joint_position_limits: list[wb_v2_models.LimitRange] | None
    mounting: wb_v2_models.Pose | None = None


class UnknownTcpError(ValueError):
    """A TCP name the motion group does not define."""


def find_tcp_offset(
    description: wb_v2_models.MotionGroupDescription, tcp_name: str | None
) -> wb_v2_models.Pose | None:
    """The flange-to-TCP pose of a named TCP; None for the flange itself.

    An unknown name raises UnknownTcpError: falling back to the flange would
    plan and solve IK for a point the user did not pick.
    """
    # Imported here: the teaching_datasets package imports this module.
    from wandelbots.omni.core.teaching_datasets.anchoring import FLANGE_TCP

    tcps = description.tcps or {}
    if tcp_name in tcps:
        return tcps[tcp_name].pose
    if not tcp_name or tcp_name == FLANGE_TCP:
        return None
    raise UnknownTcpError(
        f"The TCP '{tcp_name}' is not defined on motion group model "
        f"{description.motion_group_model}; known TCPs: {sorted(tcps)}"
    )


async def _fetch_collision_setups(
    api_client: wb_v2.ApiClient, cell: str, collision_setup_name: str
) -> dict | None:
    """The stored collision setup by name, or None when the fetch failed."""
    try:
        collision_setup = await wb_v2.StoreCollisionSetupsApi(
            api_client
        ).get_stored_collision_setup(cell=cell, setup=collision_setup_name)
    except API_ERRORS as exc:
        carb.log_warn(
            f"Failed to fetch collision setup '{collision_setup_name}': {exc}"
        )
        return None
    return {collision_setup_name: collision_setup}


def _warn_on_foreign_collision_setup(
    collision_setups: dict,
    cell: str,
    controller: str,
    motion_group: str,
    host: str | None,
    motion_group_prim_path: str | None,
) -> None:
    """Warn when a setup's robot-mounted content does not come from the robot
    we are about to plan for. Must run before the canonical merge, which
    replaces the stage paths in the link chain with canonical model ids.
    """
    motion_group_prim = find_motion_group_prim(
        cell, controller, motion_group, host=host, prim_path=motion_group_prim_path
    )
    if motion_group_prim is None:
        return
    for name, setup in collision_setups.items():
        mismatches = validate_setup_matches_motion_group(setup, motion_group_prim)
        if not mismatches:
            continue
        text = (
            f"Collision setup '{name}' may not match motion group "
            f"{motion_group}:\n- " + "\n- ".join(mismatches)
        )
        carb.log_warn(text)
        nm.post_notification(text=text, status=nm.NotificationStatus.WARNING)


async def _merge_canonical_link_chain(
    api_client: wb_v2.ApiClient, collision_setups: dict, motion_group_model: str
) -> bool:
    """Rebuild each setup's link chain from the canonical collision model with
    the stored link extras merged on top. False when the model could not be
    fetched.

    The robot's own geometry is never stored, and the server has no fallback:
    without a link chain the robot is shapeless and nothing collides.
    """
    try:
        canonical = await wb_v2.MotionGroupModelsApi(
            api_client
        ).get_motion_group_collision_model(motion_group_model=motion_group_model)
    except API_ERRORS as exc:
        carb.log_warn(
            f"Failed to fetch the collision model for '{motion_group_model}': "
            f"{exc} - collision checking would see no robot geometry."
        )
        return False
    for setup in collision_setups.values():
        setup.link_chain = merge_link_chain_extras(canonical, setup.link_chain)
    return True


class CollisionSetupNotFoundError(RuntimeError):
    """A collision setup a request names could not be loaded from the instance.
    Planned without it, a collision-free motion would check against nothing."""

    def __init__(self, message: str, collision_setup: str | None = None) -> None:
        super().__init__(message)
        #: The name of the setup that is missing.
        self.collision_setup = collision_setup


async def fetch_motion_group_context(
    api_client: wb_v2.ApiClient,
    cell: str,
    controller: str,
    motion_group: str,
    tcp_name: str | None = None,
    collision_setup_name: str | None = None,
    include_joint_limits: bool = False,
    motion_group_prim_path: str | None = None,
    collision_setups: dict | None = None,
    require_collision_setup: bool = False,
) -> MotionGroupContext:
    """Fetch the motion group description, TCP offset, collision setup, joint
    limits and current mounting in one place, for IK, planning, FK and
    execution alike.

    Pass ``motion_group_prim_path`` when the caller already knows the stage
    robot: it pins the mounting and provenance lookup to that prim instead of
    a registry match, which is ambiguous when two instances reuse the same
    identifiers. Without it, the API client's host picks the prim registered
    for the same instance.

    ``collision_setups`` are setups the caller carries itself, such as a
    routine's own copy; they are used instead of looking
    ``collision_setup_name`` up in the store.

    With ``require_collision_setup``, a named setup the store cannot give raises
    CollisionSetupNotFoundError; without it, the context has no setup and a
    warning is logged.
    """
    client_host = api_client.configuration.host
    carb.log_verbose(
        f"fetch_motion_group_context: cell={cell}, controller={controller}, "
        f"motion_group={motion_group}, tcp={tcp_name}, "
        f"collision={collision_setup_name}"
    )
    description = await wb_v2.MotionGroupApi(api_client).get_motion_group_description(
        cell=cell,
        controller=controller,
        motion_group=motion_group,
    )
    carb.log_verbose(
        f"fetch_motion_group_context: model={description.motion_group_model}, "
        f"tcps={list(description.tcps.keys()) if description.tcps else []}"
    )

    collision_setups = await _resolve_collision_setups(
        api_client,
        cell,
        collision_setup_name,
        collision_setups,
        require_collision_setup,
    )
    if collision_setups:
        _warn_on_foreign_collision_setup(
            collision_setups,
            cell,
            controller,
            motion_group,
            client_host,
            motion_group_prim_path,
        )
        merged = await _merge_canonical_link_chain(
            api_client, collision_setups, description.motion_group_model
        )
        if not merged and require_collision_setup:
            raise CollisionSetupNotFoundError(
                "The collision model of "
                f"'{description.motion_group_model}' could not be loaded, so the "
                "robot would have no geometry to collide with.",
                collision_setup_name,
            )

    mounting = find_current_mounting(
        cell,
        controller,
        motion_group,
        host=client_host,
        prim_path=motion_group_prim_path,
    )
    if mounting is None:
        carb.log_warn(
            f"No stage mounting resolved for {cell}/{controller}/{motion_group}; "
            "sending mounting=None (base assumed at the stage world origin)."
        )

    return MotionGroupContext(
        description=description,
        model_name=description.motion_group_model,
        tcp_offset=find_tcp_offset(description, tcp_name),
        collision_setups=collision_setups,
        joint_position_limits=(
            extract_joint_position_limits(description) if include_joint_limits else None
        ),
        mounting=mounting,
    )


async def _resolve_collision_setups(
    api_client: wb_v2.ApiClient,
    cell: str,
    collision_setup_name: str | None,
    collision_setups: dict | None,
    require_collision_setup: bool,
) -> dict | None:
    """A copy of the caller's setups, else the named setup from the store."""
    if collision_setups:
        # A copy, because the link chain merge rewrites the setups in place.
        return copy.deepcopy(collision_setups)
    if not collision_setup_name:
        return None
    fetched = await _fetch_collision_setups(api_client, cell, collision_setup_name)
    if fetched is None and require_collision_setup:
        raise CollisionSetupNotFoundError(
            f"The collision setup '{collision_setup_name}' is not on this NOVA "
            "instance.",
            collision_setup_name,
        )
    return fetched


def extract_joint_position_limits(
    description: wb_v2_models.MotionGroupDescription,
) -> list[wb_v2_models.LimitRange] | None:
    """One position range per joint, in joint order.

    A joint without a position limit gets an open range, so the list keeps one
    entry per joint and every range stays on its own joint.
    """
    auto_limits = getattr(
        getattr(description, "operation_limits", None), "auto_limits", None
    )
    if not auto_limits or not auto_limits.joints:
        return None
    return [_position_range(joint) for joint in auto_limits.joints]


def _position_range(joint: wb_v2_models.JointLimits) -> wb_v2_models.LimitRange:
    if not joint.position:
        return wb_v2_models.LimitRange()
    return wb_v2_models.LimitRange(
        lower_limit=joint.position.lower_limit,
        upper_limit=joint.position.upper_limit,
    )


# CartesianLimits fields a skill may override in its global limits.
TCP_LIMIT_KEYS = (
    "velocity",
    "acceleration",
    "orientation_velocity",
    "orientation_acceleration",
)


def _positive_tcp_limits(tcp_limits: dict | None) -> dict[str, float]:
    if not tcp_limits:
        return {}
    return {
        key: float(tcp_limits[key])
        for key in TCP_LIMIT_KEYS
        if tcp_limits.get(key) is not None and tcp_limits[key] > 0
    }


def build_global_limits(
    description: wb_v2_models.MotionGroupDescription,
    tcp_limits: dict | None,
    torque_limits: list[float | None] | None = None,
) -> wb_v2_models.LimitSet | None:
    """The robot's auto limits with the given TCP and joint torque limits written
    over them.

    Only positive values override; None or 0 keeps the robot's value. Without
    any override the auto limits are returned as they are.
    """
    base_limits: wb_v2_models.LimitSet | None = description.operation_limits.auto_limits
    overrides = _positive_tcp_limits(tcp_limits)
    if base_limits is None:
        if not overrides:
            return None
        return wb_v2_models.LimitSet(tcp=wb_v2_models.CartesianLimits(**overrides))

    joints = _with_torque_limits(base_limits.joints, torque_limits)
    tcp = _override_cartesian_limits(base_limits.tcp, overrides)
    if joints is base_limits.joints and tcp is base_limits.tcp:
        return base_limits
    # A copy keeps every limit the override does not name, such as the jerk
    # and the elbow and flange limits.
    return base_limits.model_copy(update={"joints": joints, "tcp": tcp})


def _override_cartesian_limits(
    base_tcp: wb_v2_models.CartesianLimits | None, overrides: dict[str, float]
) -> wb_v2_models.CartesianLimits | None:
    """*base_tcp* with *overrides* written over it; the same object without any."""
    if not overrides:
        return base_tcp
    if base_tcp is None:
        return wb_v2_models.CartesianLimits(**overrides)
    return base_tcp.model_copy(update=overrides)


def _with_torque_limits(
    joints: list[wb_v2_models.JointLimits] | None,
    torque_limits: list[float | None] | None,
) -> list[wb_v2_models.JointLimits] | None:
    """*joints* with each positive torque limit written over the robot's. The
    same list when nothing is overridden."""
    if not joints or not torque_limits:
        return joints
    overridden = list(joints)
    for index, torque in enumerate(torque_limits[: len(joints)]):
        if torque is not None and torque > 0:
            overridden[index] = joints[index].model_copy(
                update={"torque": float(torque)}
            )
    if all(new is old for new, old in zip(overridden, joints)):
        return joints
    return overridden


def build_motion_group_setup(
    description: wb_v2_models.MotionGroupDescription,
    tcp_offset: wb_v2_models.Pose | None,
    tcp_limits: dict | None = None,
    cycle_time: float | None = None,
    torque_limits: list[float | None] | None = None,
    payload: wb_v2_models.Payload | None = None,
    mounting: wb_v2_models.Pose | None = None,
    collision_setups: dict | None = None,
) -> wb_v2_models.MotionGroupSetup:
    """Build a MotionGroupSetup from the description and optional overrides.

    *cycle_time* is in milliseconds; None or 0 takes the description's.
    """
    return wb_v2_models.MotionGroupSetup(
        motion_group_model=description.motion_group_model,
        cycle_time=_setup_cycle_time_ms(description, cycle_time),
        # The stage-derived base pose, not description.mounting: the stored
        # value anchors the base plate and can be stale, which shifted
        # executed motion into the ground in the past.
        mounting=mounting,
        tcp_offset=tcp_offset,
        global_limits=build_global_limits(description, tcp_limits, torque_limits),
        payload=payload,
        collision_setups=collision_setups or None,
    )


def _setup_cycle_time_ms(
    description: wb_v2_models.MotionGroupDescription, cycle_time: float | None
) -> int:
    if not cycle_time:
        if description.cycle_time is None:
            raise ValueError(
                f"No cycle time for motion group model {description.motion_group_model}"
            )
        return description.cycle_time
    # The API takes whole milliseconds.
    cycle_time_ms = round(cycle_time)
    if cycle_time_ms < 1:
        raise ValueError(f"A cycle time of {cycle_time} ms is below 1 ms")
    return cycle_time_ms


def pose_arrival_times(
    trajectory: wb_v2_models.JointTrajectory, pose_count: int
) -> list[float | None]:
    """Trajectory time (s) at which each pose is reached; None for a pose the
    trajectory never reaches.

    NOVA counts ``locations`` in whole motion commands: samples in [i, i + 1)
    belong to the motion from pose i to pose i + 1, so the first sample at or
    past i is the arrival at pose i. The final sample is the arrival at the
    last pose even when its location falls short of the last index.
    """
    arrivals: dict[int, float] = {}
    for location, time in zip(trajectory.locations or [], trajectory.times or []):
        arrivals.setdefault(int(location), time)
    if trajectory.times and pose_count > 0:
        arrivals.setdefault(pose_count - 1, trajectory.times[-1])
    return [arrivals.get(pose_index) for pose_index in range(pose_count)]


def segment_cycle_times(
    trajectory: wb_v2_models.JointTrajectory, pose_count: int
) -> list[float | None]:
    """Seconds of the motion into each pose; None for the start pose and for a
    pose the trajectory never reaches."""
    arrivals = pose_arrival_times(trajectory, pose_count)
    cycle_times: list[float | None] = [None] * pose_count
    for pose_index in range(1, pose_count):
        arrival, departure = arrivals[pose_index], arrivals[pose_index - 1]
        if arrival is not None and departure is not None:
            cycle_times[pose_index] = arrival - departure
    return cycle_times


def segment_boundary_times(
    trajectory: wb_v2_models.JointTrajectory, pose_count: int
) -> list[float]:
    """Arrival times at the poses between start and end, where one segment
    hands over to the next."""
    return [
        arrival
        for arrival in pose_arrival_times(trajectory, pose_count)[1:-1]
        if arrival is not None
    ]

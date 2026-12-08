"""Bake a collision-free segment's generated path into poses the user can move.

The collision-free planner finds another path on every plan. Baking keeps the one
just planned: its via points become Joint PTP rows to new pose prims, so the motion
is fixed and each via can be fine tuned like any other pose.
"""

from __future__ import annotations

import asyncio
from typing import Any, Callable, Optional

import carb
import omni.usd
from aiohttp import ClientError
from pxr import Tf, Usd
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseItem,
    PoseModel,
)
from wandelbots.omni.utils.pose_prim import (
    create_pose_prim,
)
from wandelbots.omni.ui.tool.command_routine_planner.service import (
    get_command_routine_planner_service,
)
from wandelbots.omni.utils.api import ApiConfiguration
from wandelbots.omni.utils.pose_prim import set_pose_tcp_name
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

JOINT_PTP = "PathJointPTP"
_FK_FAILURES = (ApiException, ClientError, asyncio.TimeoutError, ValueError)


def generated_paths_by_pose(plan: Any, pose_count: int) -> dict[int, list[dict]]:
    """The generated steps of each collision-free motion of *plan*, by the index in
    the routine's poses of the pose the motion moves into.

    The first pose is where the routine starts, so the k-th motion moves into pose
    k + 1. A plan whose motions do not match the poses one to one, such as one from
    a service that lists no motions, maps nothing.
    """
    entries = [_as_dict(entry) for entry in getattr(plan, "commands", None) or []]
    motions = [
        entry
        for entry in entries
        if (entry.get("command") or {}).get("type") == "motion_command"
    ]
    if len(motions) != pose_count - 1:
        return {}
    return {
        index + 1: list(motion["generated_path"])
        for index, motion in enumerate(motions)
        if motion.get("generated_path")
    }


def via_steps(steps: list[dict]) -> list[dict]:
    """The steps that end at a via point; the last one ends at the motion's target."""
    return steps[:-1]


def step_joints(step: dict) -> list[float]:
    return list((step.get("path") or {}).get("target_joint_position") or [])


def step_blending(step: dict) -> Optional[dict]:
    blending = step.get("blending")
    return dict(blending) if blending else None


def _as_dict(entry: Any) -> dict:
    return entry.to_dict() if hasattr(entry, "to_dict") else dict(entry)


class PathBaker:
    """Turns the planned generated path into the selected row's segment into poses."""

    def __init__(
        self,
        *,
        pose_model: PoseModel,
        generated_path_into: Callable[[int], list[dict]],
        get_api_configuration: Callable[[], Optional[ApiConfiguration]],
        get_stream_parameters: Callable[[], Optional[tuple[str, str, str]]],
        get_tcp_for_item: Callable[[PoseItem], Optional[str]],
        get_motion_group_prim_path: Callable[[], Optional[str]],
        on_baked: Callable[[list[PoseItem]], None],
        report: Callable[[str], None],
    ) -> None:
        self._pose_model = pose_model
        self._generated_path_into = generated_path_into
        self._get_api_configuration = get_api_configuration
        self._get_stream_parameters = get_stream_parameters
        self._get_tcp_for_item = get_tcp_for_item
        self._get_motion_group_prim_path = get_motion_group_prim_path
        self._on_baked = on_baked
        self._report = report

    def can_bake(self, item: Optional[PoseItem]) -> bool:
        """The segment into *item* was planned collision-free through at least one
        via, by the plan that is still current."""
        if item is None or not item.collision_check:
            return False
        return len(self._steps_into(item)) >= 2

    async def bake(self, item: PoseItem) -> None:
        steps = self._steps_into(item)
        if len(steps) < 2 or not item.collision_check:
            self._report("Plan the routine again: this segment has no current path.")
            return
        world_poses = await self._via_world_poses(item, via_steps(steps))
        if world_poses is None:
            return
        # NOVA was asked in between: the stage, the target and the plan may have gone.
        stage = omni.usd.get_context().get_stage()
        if stage is None or not stage.GetPrimAtPath(item.prim_path).IsValid():
            self._report("Baking the path failed: the target pose no longer exists.")
            return
        if self._steps_into(item) != steps:
            self._report("Plan the routine again: it changed while its path was read.")
            return
        rows = self._insert_vias(stage, item, world_poses, via_steps(steps))
        if len(rows) < len(world_poses):
            # The vias made so far stay; the rest of the segment is still searched.
            self._report(
                f"Baking the path stopped after {len(rows)} of {len(world_poses)} "
                "vias: a via pose could not be created."
            )
            if rows:
                self._on_baked(rows)
            return
        # The target keeps its own blending and its planned joints.
        item.motion_type = JOINT_PTP
        item.collision_check = False
        self._on_baked([*rows, item])

    def _insert_vias(
        self,
        stage: Usd.Stage,
        target: PoseItem,
        world_poses: list[WSPose],
        steps: list[dict],
    ) -> list[PoseItem]:
        """A row per via, in order; fewer than asked for when one could not be made."""
        rows: list[PoseItem] = []
        for number, (pose, step) in enumerate(zip(world_poses, steps), start=1):
            try:
                rows.append(self._insert_via(stage, target, number, pose, step))
            except (ValueError, Tf.ErrorException) as exc:
                carb.log_warn(f"Command Routine Planner: via {number} failed: {exc}")
                break
        return rows

    def _steps_into(self, item: PoseItem) -> list[dict]:
        index = self._pose_model.motion_index(item)
        return self._generated_path_into(index) if index > 0 else []

    async def _via_world_poses(
        self, item: PoseItem, steps: list[dict]
    ) -> Optional[list[WSPose]]:
        api_config = self._get_api_configuration()
        params = self._get_stream_parameters()
        if api_config is None or not params:
            self._report("Select and connect a motion group first.")
            return None
        cell, controller, motion_group = params
        try:
            poses = await get_command_routine_planner_service().forward_kinematics(
                api_configuration=api_config,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                joint_positions=[step_joints(step) for step in steps],
                tcp_name=self._get_tcp_for_item(item),
                mounting=True,
                motion_group_prim_path=self._get_motion_group_prim_path(),
            )
        except _FK_FAILURES as exc:
            self._report(f"Baking the path failed: no TCP pose for its vias ({exc}).")
            return None
        return [WSPose(pose=list(pose)) for pose in poses]

    def _insert_via(
        self,
        stage: Usd.Stage,
        target: PoseItem,
        number: int,
        world_pose: WSPose,
        step: dict,
    ) -> PoseItem:
        """A pose prim beside the target at the via's TCP pose, and its row before it."""
        target_prim = stage.GetPrimAtPath(target.prim_path)
        parent_path = target_prim.GetParent().GetPath().pathString
        prim_path = create_pose_prim(
            stage, parent_path, f"{target_prim.GetName()}_via_{number}"
        )
        if prim_path is None:
            raise ValueError(f"No via pose could be created under {parent_path}.")
        PrimUtils.set_prim_pose(
            prim_path,
            WSPose(pose=PrimUtils.pose_below(parent_path, world_pose, stage)),
            stage,
        )
        joints = step_joints(step)
        prim = stage.GetPrimAtPath(prim_path)
        GhostObjectUtils.set_preferred_joint_values(prim, joints)
        set_pose_tcp_name(prim, target.tcp_name)
        row = self._pose_model.add_pose(
            prim_path=prim_path,
            name=prim.GetName(),
            pose=world_pose,
            tcp_name=target.tcp_name,
            index=self._pose_model.get_item_index(target),
        )
        row.motion_type = JOINT_PTP
        row.collision_check = False
        row.blending = step_blending(step)
        row.set_ik_solutions([joints])
        return row

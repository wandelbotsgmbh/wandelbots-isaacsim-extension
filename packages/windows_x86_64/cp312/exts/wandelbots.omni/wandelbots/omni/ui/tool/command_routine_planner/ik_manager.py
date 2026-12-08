"""Async IK fetching and reachability checking for command routine planner poses."""

from __future__ import annotations

import asyncio
import functools
from typing import TYPE_CHECKING, Callable

import carb
import omni.kit.notification_manager as nm
import omni.usd
from omni.kit.async_engine import run_coroutine

from wandelbots.omni.core.planning_setup import (
    API_ERRORS,
    CollisionSetupNotFoundError,
)

from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseItem,
    PoseModel,
)
from wandelbots.omni.ui.tool.command_routine_planner.service import (
    IKResult,
    get_command_routine_planner_service,
)
from wandelbots.omni.utils.api import ApiConfiguration
from wandelbots.omni.utils.kinematics import find_preferred_configuration_index
from wandelbots.omni.utils.teaching import GhostObjectUtils, PreferredConfiguration

if TYPE_CHECKING:
    from wandelbots.omni.ui.tool.command_routine_planner.events import (
        CommandRoutinePlannerEvents,
    )

#: What an IK request fails with: NOVA refuses or is not reached, its answer cannot
#: be read, or the collision setup is missing. Anything else is a bug and is raised.
IK_ERRORS = (*API_ERRORS, ValueError, OSError, CollisionSetupNotFoundError)


def _read_preferred_from_prim(item: PoseItem) -> PreferredConfiguration:
    """Read the selection persisted on the pose's USD prim, if any."""
    stage = omni.usd.get_context().get_stage()
    if not stage:
        return PreferredConfiguration()
    prim = stage.GetPrimAtPath(item.prim_path)
    return GhostObjectUtils.read_preferred_configuration(prim)


def preferred_branch_only(preferred: PreferredConfiguration) -> PreferredConfiguration:
    """The stored branch without the stored joint vector.

    After the pose or the robot moved, the joint vector no longer places the
    TCP on the pose, but the arm shape the user picked is still what the new
    solutions should be matched against.
    """
    return PreferredConfiguration(
        kinematic_configuration=preferred.kinematic_configuration
    )


def apply_ik_result(
    item: PoseItem, result: IKResult, preferred: PreferredConfiguration
) -> None:
    """Store the solutions on the item and re-select the persisted configuration."""
    item.set_ik_solutions(result.joint_configs, result.kinematic_configurations)
    index = find_preferred_configuration_index(
        item.joint_configs,
        item.kinematic_configurations,
        preferred.joint_values,
        preferred.kinematic_configuration,
    )
    item.selected_config_idx = index if index is not None else 0
    item.reachable = bool(result.joint_configs)


def apply_ik_result_by_branch(item: PoseItem, result: IKResult) -> None:
    """Store the solutions and re-select the stored branch; the stored joint
    vector is ignored because the pose it belonged to has moved."""
    apply_ik_result(
        item, result, preferred_branch_only(_read_preferred_from_prim(item))
    )


def _notify_missing_scene(exc: Exception) -> None:
    """Say which collision setup is missing; the batch only logs other failures."""
    if isinstance(exc, CollisionSetupNotFoundError):
        nm.post_notification(
            f"IK not solved: {exc}", duration=6.0, status=nm.NotificationStatus.WARNING
        )


def _cancel(task: asyncio.Task | None) -> None:
    if task is not None:
        task.cancel()


def _notify_unsolved(names: list[str]) -> None:
    if not names:
        return
    preview = ", ".join(names[:5])
    suffix = f" (+{len(names) - 5} more)" if len(names) > 5 else ""
    nm.post_notification(
        f"No IK solution for {len(names)} pose(s): {preview}{suffix}",
        duration=6.0,
        status=nm.NotificationStatus.WARNING,
    )


def _notify_reachability(reachable_count: int, total: int) -> None:
    if reachable_count == total:
        nm.post_notification(
            f"All {reachable_count} poses are reachable.",
            duration=4.0,
            status=nm.NotificationStatus.INFO,
        )
        return
    nm.post_notification(
        f"{total - reachable_count} of {total} poses are NOT reachable "
        "(highlighted in red).",
        duration=5.0,
        status=nm.NotificationStatus.WARNING,
    )


class IKManager:
    """Manages async IK fetching and reachability checks for pose items.

    One request at a time per pose: a new fetch of a pose, a batch over it,
    refresh_all_ik() and destroy() cancel the request still running for it, so an
    older answer never overwrites a newer one.
    """

    def __init__(
        self,
        pose_model: PoseModel,
        get_api_config: Callable[[], ApiConfiguration | None],
        get_stream_params: Callable[[], tuple[str, str, str] | None],
        get_selected_tcp: Callable[[], str | None],
        get_collision_setup: Callable[[], str | None],
        events: "CommandRoutinePlannerEvents",
        get_tcp_for_item: Callable[[PoseItem], str | None] | None = None,
        get_collision_setups_override: Callable[[str | None], dict | None]
        | None = None,
    ) -> None:
        self._pose_model = pose_model
        self._get_api_config = get_api_config
        self._get_stream_params = get_stream_params
        self._get_selected_tcp = get_selected_tcp
        self._get_collision_setup = get_collision_setup
        self._events = events
        self._get_tcp_for_item = get_tcp_for_item
        self._get_collision_setups_override = get_collision_setups_override

        #: The single-pose fetch running for each pose, by prim path.
        self._pose_tasks: dict[str, asyncio.Task] = {}
        self._batch_task: asyncio.Task | None = None
        self._reachability_task: asyncio.Task | None = None

    @property
    def ik_pending_count(self) -> int:
        """The poses whose IK is being fetched."""
        return sum(1 for item in self._pose_model.motions if item.ik_loading)

    def _tcp_for_item(self, item: PoseItem) -> str | None:
        if item.tcp_name:
            return item.tcp_name
        if self._get_tcp_for_item is not None:
            return self._get_tcp_for_item(item)
        return self._get_selected_tcp()

    def _scene_arguments(self, collision_setup: str | None) -> dict:
        """The routine's own copy replaces the store lookup when it is the scene."""
        override = (
            self._get_collision_setups_override(collision_setup)
            if collision_setup and self._get_collision_setups_override
            else None
        )
        if override:
            return {"collision_setup_name": None, "collision_setups": override}
        return {"collision_setup_name": collision_setup}

    def _collision_setup_for_item(self, item: PoseItem) -> str | None:
        return item.effective_collision_setup(self._get_collision_setup())

    def _group_by_setup(
        self, items: list[PoseItem]
    ) -> dict[tuple[str | None, str | None], list[PoseItem]]:
        """Items sharing a TCP and a collision setup, which is what one IK
        request can serve."""
        groups: dict[tuple[str | None, str | None], list[PoseItem]] = {}
        for item in items:
            key = (self._tcp_for_item(item), self._collision_setup_for_item(item))
            groups.setdefault(key, []).append(item)
        return groups

    def _request_arguments(self) -> dict | None:
        """The API configuration, cell, controller and motion group of a request,
        or None while no motion group is selected."""
        api_config = self._get_api_config()
        params = self._get_stream_params()
        if not api_config or not params:
            return None
        cell, controller, motion_group = params
        return {
            "api_configuration": api_config,
            "cell": cell,
            "controller": controller,
            "motion_group": motion_group,
        }

    def _cancel_pose_task(self, prim_path: str) -> None:
        _cancel(self._pose_tasks.pop(prim_path, None))

    def destroy(self) -> None:
        for prim_path in list(self._pose_tasks):
            self._cancel_pose_task(prim_path)
        _cancel(self._batch_task)
        self._batch_task = None
        _cancel(self._reachability_task)
        self._reachability_task = None

    # -- One pose --------------------------------------------------------------

    def fetch_ik_for_pose(
        self,
        item: PoseItem,
        *,
        silent: bool = False,
        apply_preferred: bool = True,
        keep_joint_values: bool = True,
    ) -> asyncio.Task | None:
        """Fetch the IK solutions of one pose; the task that does it, or None when
        nothing is fetched.

        ``apply_preferred`` re-selects the solution stored on the prim.
        ``keep_joint_values=False`` matches the stored branch only, for a pose
        that has moved since the joint vector was stored. A command that is no
        motion has no pose and is left alone.
        """
        if not item.is_motion:
            return None
        name = item.name_model.get_value_as_string()
        if not self._get_stream_params():
            if not silent:
                nm.post_notification(
                    "Select a motion group first.",
                    duration=3.0,
                    status=nm.NotificationStatus.WARNING,
                )
            carb.log_info(f"IK skipped for '{name}': no motion group selected.")
            return None
        carb.log_info(f"IK fetch started for '{name}'")
        self._cancel_pose_task(item.prim_path)
        item.ik_loading = True
        self._notify_progress()
        task: asyncio.Task = run_coroutine(
            self._fetch_one(item, apply_preferred, keep_joint_values)
        )
        self._pose_tasks[item.prim_path] = task
        return task

    def refresh_ik_for_pose(self, item: PoseItem) -> None:
        item.clear_ik_solutions()
        self.fetch_ik_for_pose(item)

    async def _fetch_one(
        self, item: PoseItem, apply_preferred: bool, keep_joint_values: bool
    ) -> None:
        try:
            await self._solve_one(item, apply_preferred, keep_joint_values)
        finally:
            # A replaced or cancelled fetch leaves the pose to the one after it.
            if self._pose_tasks.get(item.prim_path) is asyncio.current_task():
                del self._pose_tasks[item.prim_path]
                item.ik_loading = False
                self._notify_progress()
        self._events.ik_complete.emit(item)

    async def _solve_one(
        self, item: PoseItem, apply_preferred: bool, keep_joint_values: bool
    ) -> None:
        name = item.name_model.get_value_as_string()
        arguments = self._request_arguments()
        if arguments is None:
            carb.log_warn(f"IK for '{name}' aborted: no API or motion group.")
            item.clear_ik_solutions()
            return
        collision_setup = self._collision_setup_for_item(item)
        try:
            result = await get_command_routine_planner_service().fetch_ik(
                **arguments,
                pose=item.pose,
                tcp_name=self._tcp_for_item(item),
                **self._scene_arguments(collision_setup),
            )
        except IK_ERRORS as exc:
            self._report_ik_failure(item, exc)
            return
        preferred = (
            _read_preferred_from_prim(item)
            if apply_preferred
            else PreferredConfiguration()
        )
        if not keep_joint_values:
            preferred = preferred_branch_only(preferred)
        apply_ik_result(item, result, preferred)
        self._report_ik_result(item, result)

    @staticmethod
    def _report_ik_result(item: PoseItem, result: IKResult) -> None:
        name = item.name_model.get_value_as_string()
        carb.log_info(f"IK result for '{name}': {len(result.joint_configs)} config(s)")
        if not result.joint_configs:
            nm.post_notification(
                f"No IK solution for '{name}'.",
                duration=5.0,
                status=nm.NotificationStatus.WARNING,
            )

    @staticmethod
    def _report_ik_failure(item: PoseItem, exc: Exception) -> None:
        name = item.name_model.get_value_as_string()
        item.clear_ik_solutions()
        item.reachable = False
        if isinstance(exc, CollisionSetupNotFoundError):
            message = f"IK for '{name}' not solved: {exc}"
        else:
            carb.log_warn(f"IK failed for '{name}': {exc}")
            message = f"IK failed for '{name}': no solution found."
        nm.post_notification(
            message, duration=6.0, status=nm.NotificationStatus.WARNING
        )

    # -- Several poses ---------------------------------------------------------

    def refresh_all_ik(self) -> None:
        if not self._get_stream_params():
            nm.post_notification(
                "Select a motion group first.",
                duration=3.0,
                status=nm.NotificationStatus.WARNING,
            )
            carb.log_info("refresh_all_ik: aborted - no motion group selected.")
            return
        items = list(self._pose_model.motions)
        carb.log_info(f"refresh_all_ik: batch IK for {len(items)} poses")
        for item in items:
            item.clear_ik_solutions()
        self._start_batch(items)

    async def fetch_missing_iks(self) -> list[str]:
        """Fetch IK for the poses without solutions; the names still without one.

        Poses that already have solutions keep them and their selection. A later
        refresh_all_ik() may cancel this batch; the poses it did not solve are
        then returned too.
        """
        missing = [item for item in self._pose_model.motions if not item.joint_configs]
        if missing and self._get_stream_params():
            # wait() returns when the batch is cancelled instead of raising.
            await asyncio.wait({self._start_batch(missing)})
        return [
            item.name_model.get_value_as_string()
            for item in missing
            if not item.joint_configs
        ]

    def _start_batch(self, items: list[PoseItem]) -> asyncio.Task:
        """Fetch the IK of *items* in one tracked task, replacing any batch and any
        single fetch of those poses still running."""
        for item in items:
            self._cancel_pose_task(item.prim_path)
            item.ik_loading = True
        self._notify_progress()
        _cancel(self._batch_task)
        self._batch_task = run_coroutine(self._fetch_batch(items))
        return self._batch_task

    async def _fetch_batch(self, items: list[PoseItem]) -> None:
        try:
            _notify_unsolved(await self._solve_groups(items))
        except IK_ERRORS as exc:
            carb.log_warn(f"Batch IK failed: {exc}")
            _notify_missing_scene(exc)
            self._mark_unsolved([item for item in items if item.ik_loading])
        finally:
            # A replaced batch leaves its poses to the batch after it.
            if self._batch_task is asyncio.current_task():
                self._batch_task = None
                self._stop_loading(items)

    async def _solve_groups(self, items: list[PoseItem]) -> list[str]:
        """Solve every pose of *items*; the names of those without a solution."""
        arguments = self._request_arguments()
        if arguments is None:
            carb.log_info("Batch IK aborted: no API or motion group.")
            for item in items:
                item.clear_ik_solutions()
            return []
        unsolved: list[str] = []
        service = get_command_routine_planner_service()
        groups = self._group_by_setup(items)
        for (tcp_name, collision_setup), group_items in groups.items():
            await service.fetch_ik_batch(
                **arguments,
                poses=[item.pose for item in group_items],
                tcp_name=tcp_name,
                **self._scene_arguments(collision_setup),
                on_result=functools.partial(
                    self._on_batch_result, group_items, unsolved
                ),
            )
        return unsolved

    def _on_batch_result(
        self,
        group_items: list[PoseItem],
        unsolved: list[str],
        pose_index: int,
        result: IKResult,
    ) -> None:
        pose_item = group_items[pose_index]
        apply_ik_result(pose_item, result, _read_preferred_from_prim(pose_item))
        pose_item.ik_loading = False
        self._notify_progress()
        if not result.joint_configs:
            unsolved.append(pose_item.name_model.get_value_as_string())
        self._events.ik_complete.emit(pose_item)

    def _mark_unsolved(self, items: list[PoseItem]) -> None:
        for item in items:
            item.ik_loading = False
            item.clear_ik_solutions()
            item.reachable = False
            self._events.ik_complete.emit(item)
        self._notify_progress()

    def _stop_loading(self, items: list[PoseItem]) -> None:
        if not any(item.ik_loading for item in items):
            return
        for item in items:
            item.ik_loading = False
        self._notify_progress()

    # -- Reachability ------------------------------------------------------------

    def check_reachability(self) -> asyncio.Task | None:
        """Check whether every pose has an IK solution; the task that does it, or
        None when there is nothing to check."""
        if not self._pose_model.motions:
            nm.post_notification(
                "No poses to check.",
                duration=3.0,
                status=nm.NotificationStatus.INFO,
            )
            return None
        if not self._get_stream_params():
            nm.post_notification(
                "Select a motion group first.",
                duration=3.0,
                status=nm.NotificationStatus.WARNING,
            )
            return None
        _cancel(self._reachability_task)
        self._reachability_task = run_coroutine(self._check_reachability())
        return self._reachability_task

    async def _check_reachability(self) -> None:
        arguments = self._request_arguments()
        if arguments is None:
            return
        items = list(self._pose_model.motions)
        try:
            reachable_count = await self._count_reachable(items, arguments)
        except IK_ERRORS as exc:
            carb.log_warn(f"Reachability check failed: {exc}")
            _notify_missing_scene(exc)
            for item in items:
                item.reachable = False
                self._pose_model.notify_item_changed(item)
            reachable_count = 0
        finally:
            if self._reachability_task is asyncio.current_task():
                self._reachability_task = None
        self._events.reachability_complete.emit(
            reachable_count, len(items) - reachable_count
        )
        _notify_reachability(reachable_count, len(items))

    async def _count_reachable(self, items: list[PoseItem], arguments: dict) -> int:
        service = get_command_routine_planner_service()
        reachable_count = 0
        groups = self._group_by_setup(items)
        for (tcp_name, collision_setup), group_items in groups.items():
            results = await service.fetch_ik_batch(
                **arguments,
                poses=[item.pose for item in group_items],
                tcp_name=tcp_name,
                **self._scene_arguments(collision_setup),
                on_result=functools.partial(self._on_reachability_result, group_items),
            )
            reachable_count += sum(1 for result in results if result.joint_configs)
        return reachable_count

    def _on_reachability_result(
        self, group_items: list[PoseItem], pose_index: int, result: IKResult
    ) -> None:
        pose_item = group_items[pose_index]
        pose_item.reachable = bool(result.joint_configs)
        self._pose_model.notify_item_changed(pose_item)

    def _notify_progress(self) -> None:
        total = len(self._pose_model.motions)
        self._events.ik_progress.emit(self.ik_pending_count, total)

"""Pose list CRUD operations for the command routine planner TreeView."""

from __future__ import annotations

import asyncio
import sys
from typing import TYPE_CHECKING, Callable

import carb
import omni.kit.clipboard
import omni.kit.notification_manager as nm
import omni.usd
from omni.kit.async_engine import run_coroutine
from pxr import Usd, UsdGeom

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.prims import POSE_READ_ERRORS
from wandelbots.omni.ui.dialogs import PrimSelectDialog
from wandelbots.omni.utils.pose_prim import create_pose_prim
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseItem,
    PoseModel,
)
from wandelbots.omni.utils.pose_prim import (
    is_ghost_object,
    is_pose_prim,
)
from wandelbots.omni.utils.teaching import make_ghost_tcp_matcher

if TYPE_CHECKING:
    from wandelbots.omni.ui.tool.command_routine_planner.events import (
        CommandRoutinePlannerEvents,
    )


class PoseListManager:
    """Manages adding, removing, reordering, and copying poses in a PoseModel."""

    def __init__(
        self,
        pose_model: PoseModel,
        get_planning_pose: Callable[[str], WSPose],
        events: "CommandRoutinePlannerEvents",
        get_nova_tcps: Callable[[], dict] | None = None,
        get_insert_index: Callable[[], int | None] | None = None,
    ) -> None:
        """*get_insert_index* says where new poses go, None appending them."""
        self._get_insert_index = get_insert_index
        self._pose_model = pose_model
        self._get_planning_pose = get_planning_pose
        self._events = events
        self._get_nova_tcps = get_nova_tcps
        self._pose_dialog: PrimSelectDialog | None = None

    def add_pose(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return

        prim_path = create_pose_prim(stage)
        if not prim_path:
            return

        pose_name = stage.GetPrimAtPath(prim_path).GetName()
        pose = WSPose(pose=[0, 0, 0, 0, 0, 0])
        item = self._pose_model.add_pose(
            prim_path=prim_path, name=pose_name, pose=pose, index=self._insert_index()
        )
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            [prim_path], True
        )
        self._events.pose_added.emit(item)

    def add_from_selection(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        selected = omni.usd.get_context().get_selection().get_selected_prim_paths()
        if not selected:
            return
        added_items: list[PoseItem] = []
        index = self._insert_index()
        for prim_path in selected:
            prim = stage.GetPrimAtPath(prim_path)
            if not prim or not prim.IsValid():
                continue
            if not is_pose_prim(prim):
                continue
            item = self._add_pose_prim(prim, index)
            if item is None:
                continue
            added_items.append(item)
            # The next one goes after this one, so the selection keeps its order.
            index = None if index is None else index + 1
        if not added_items and selected:
            nm.post_notification(
                "No valid pose prims in selection. Select prims with type:POSE or GhostObjectAPI.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
        for item in added_items:
            self._events.pose_added.emit(item)

    def pick_poses(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        self._pose_dialog = PrimSelectDialog(
            stage=stage,
            window_title="Select Poses",
            modal_window=True,
        )

        def _on_picked(future):
            try:
                prims = future.result()
                if prims:
                    self._on_poses_picked(prims)
            except (RuntimeError, ValueError, asyncio.CancelledError) as exc:
                carb.log_warn(f"Pose picking failed: {exc}")

        run_coroutine(
            self._pose_dialog.show(sys.maxsize, is_pose_prim)
        ).add_done_callback(_on_picked)

    def _on_poses_picked(self, prims: list[Usd.Prim]) -> None:
        if not prims:
            return
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        index = self._insert_index()
        for prim in prims:
            # The stage may have changed or the prim gone while the dialog was open.
            if not prim or not prim.IsValid() or prim.GetStage() != stage:
                continue
            item = self._add_pose_prim(prim, index)
            if item is None:
                continue
            self._events.pose_added.emit(item)
            index = None if index is None else index + 1

    def _insert_index(self) -> int | None:
        return self._get_insert_index() if self._get_insert_index else None

    def _add_pose_prim(
        self, prim: Usd.Prim, index: int | None = None
    ) -> PoseItem | None:
        """Add *prim* as a pose row; None, with a warning, when its pose cannot be
        read, rather than a row at the world origin."""
        prim_path = prim.GetPath().pathString
        is_ghost = is_ghost_object(prim)
        try:
            pose = self._get_planning_pose(prim_path)
        except POSE_READ_ERRORS as exc:
            nm.post_notification(
                f"{prim_path} is left out: its pose cannot be read ({exc}).",
                duration=6.0,
                status=nm.NotificationStatus.WARNING,
            )
            return None
        tcp_name = self._resolve_ghost_tcp(prim) if is_ghost else None
        item = self._pose_model.add_pose(
            prim_path=prim_path,
            name=prim.GetName(),
            pose=pose,
            is_ghost_object=is_ghost,
            tcp_name=tcp_name,
            index=index,
        )
        # A pose does not take the TCP stored on its prim: a routine plans with the
        # one TCP of its settings, and the list offers no way to change a pose's.
        return item

    def _resolve_ghost_tcp(self, prim: Usd.Prim) -> str | None:
        nova_tcps = self._get_nova_tcps() if self._get_nova_tcps else {}
        matched = make_ghost_tcp_matcher(prim)(nova_tcps) if nova_tcps else None
        carb.log_info(
            f"_resolve_ghost_tcp: matched tcp={matched!r} "
            f"for {prim.GetPath()} (nova_tcps available={bool(nova_tcps)})"
        )
        return matched

    def remove_pose(self, item: PoseItem) -> None:
        # The row, not its prim path: every command that is no motion has an
        # empty path, and a pose can appear more than once.
        self._pose_model.remove_item(item)
        self._events.pose_removed.emit(item)

    def copy_pose(self, item: PoseItem) -> None:
        omni.kit.clipboard.copy(str(item.pose))

    def move_up(self, item: PoseItem) -> None:
        self._pose_model.move_up(item)
        self._events.poses_reordered.emit(item)

    def move_down(self, item: PoseItem) -> None:
        self._pose_model.move_down(item)
        self._events.poses_reordered.emit(item)

    def toggle_visibility(self, item: PoseItem) -> None:
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        prim = stage.GetPrimAtPath(item.prim_path)
        if not prim or not prim.IsValid():
            return
        imageable = UsdGeom.Imageable(prim)
        if item.is_visible:
            imageable.MakeInvisible()
            item.is_visible = False
        else:
            imageable.MakeVisible()
            item.is_visible = True
        self._pose_model.notify_item_changed(item)

    def on_motion_type_changed(self, item: PoseItem, motion_type: str) -> None:
        item.motion_type = motion_type
        carb.log_info(
            f"Motion type stored: '{item.name_model.get_value_as_string()}' = {item.motion_type}"
        )
        self._events.motion_type_changed.emit(item, motion_type)

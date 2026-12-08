"""Coordination logic for a single command routine planner skill instance."""

from __future__ import annotations

import asyncio
import functools
import weakref
from typing import Any, Callable, Coroutine

import aiohttp
import carb
import carb.events
import numpy as np
import omni.kit.notification_manager as nm
import omni.ui as ui
import omni.usd
from omni.kit.async_engine import run_coroutine
from omni.usd import get_watcher
from pxr import Sdf, Usd

import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.exceptions import OpenApiException

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
    get_motion_group_service,
)
from wandelbots.omni.ui.tool.command_routine_planner.cells import (
    MOTION_TYPES_WITH_OPTIONS,
    is_joint_config_editable,
)
from wandelbots.omni.ui.tool.command_routine_planner.segment_settings import (
    SegmentSettings,
)
from wandelbots.omni.core.planning_setup import (
    segment_cycle_times,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_settings_dialog import (
    MotionSettingsDialog,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.pose_action_bar import (
    PoseActionBar,
)
from wandelbots.omni.utils.prims import POSE_READ_ERRORS, PrimPoseWatcher, PrimUtils
from wandelbots.omni.ui.tool.command_routine_planner.events import (
    CommandRoutinePlannerEvents,
)
from wandelbots.omni.ui.tool.command_routine_planner.robot_mover import RobotMover
from wandelbots.omni.ui.tool.command_routine_planner.routine_service import (
    CONNECTION_ERRORS,
)
from wandelbots.omni.ui.tool.command_routine_planner.ik_manager import IKManager
from wandelbots.omni.ui.tool.command_routine_planner.routine_runner import (
    ControllerKey,
    any_routine_running,
)
from wandelbots.omni.ui.tool.command_routine_planner.planning_orchestrator import (
    PlanningOrchestrator,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_list_manager import (
    PoseListManager,
)
from wandelbots.omni.ui.tool.command_routine_planner.commands import (
    SIGNAL_WAITS,
    fixed_wait_seconds,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseDelegate,
    PoseDetailItem,
    PoseItem,
    PoseModel,
    pose_tree_column_widths,
    pose_tree_min_column_widths,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_preview import (
    CommandRoutinePlannerPreview,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_group_setup import (
    MotionGroupSetup,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.rendering_settings_section import (
    RenderingSettingsSection,
)
from wandelbots.omni.ui.widgets.progress_status_bar import (
    ProgressStatusBar,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.settings_section import (
    SettingsSection,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.execution_time_chip import (
    ExecutionTimeChip,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.trajectory_controls import (
    TrajectoryControls,
)
from wandelbots.omni.core.planning_setup import REQUEST_TIMEOUT
from wandelbots.omni.io import IOEntry, list_controllers, list_io_entries
from wandelbots.omni.ui.utils import defer_call, weak_cb
from wandelbots.omni.utils.api import (
    ApiConfiguration,
    describe_api_error,
    get_api_client_from_config,
)
from wandelbots.omni.utils.kinematics import API_ERRORS, weighted_joint_distance
from wandelbots.omni.utils.math import poses_within_tolerance
from wandelbots.omni.utils.pose_prim import set_pose_tcp_name
from wandelbots.omni.utils.teaching import GhostObjectUtils, make_ghost_tcp_matcher
from wandelbots.omni.utils.pose_prim import create_pose_prim

_DEBOUNCE_DELAY = 0.3

# Far below any planning-relevant move, but above the float32 noise of the
# base pose PhysX reports while the timeline plays.
_ROBOT_BASE_TRANSLATION_TOLERANCE_MM = 0.01
_ROBOT_BASE_ROTATION_TOLERANCE_RAD = 1e-5

# Below this a pose counts as not edited, so an echo of our own metadata write
# does not reset its IK.
_POSE_EDIT_TOLERANCE = 1e-6

# How far a created via or control pose is pushed off the straight line between
# the two poses, as a share of their distance, so the arc never degenerates.
_HELPER_POSE_OFFSET_RATIO = 0.25
# Used instead when the two poses coincide.
_HELPER_POSE_MIN_OFFSET_MM = 100.0


def helper_pose_between(start: WSPose, target: WSPose) -> WSPose:
    """World pose for a new via or control pose of the motion start -> target.

    It sits at the middle of the two, pushed sideways so start, helper and
    target are never on one line, and takes the target's orientation.
    """
    start_position = np.array(start.pose[:3], dtype=float)
    target_position = np.array(target.pose[:3], dtype=float)
    chord = target_position - start_position
    length = float(np.linalg.norm(chord))
    if length < 1e-6:
        offset = np.array([_HELPER_POSE_MIN_OFFSET_MM, 0.0, 0.0])
    else:
        up = np.array([0.0, 0.0, 1.0])
        if abs(float(np.dot(chord / length, up))) > 0.99:
            up = np.array([1.0, 0.0, 0.0])
        sideways = np.cross(chord, up)
        sideways /= np.linalg.norm(sideways)
        offset = sideways * length * _HELPER_POSE_OFFSET_RATIO
    position = (start_position + target_position) / 2.0 + offset
    return WSPose(pose=[*position.tolist(), *target.pose[3:6]])


def path_input_missing(item: PoseItem) -> bool:
    """True when the pose's motion type needs an input the pose does not have yet."""
    options = item.path_options
    if item.motion_type == "PathCircle":
        return not options.via_pose_prim_path
    if item.motion_type == "PathCubicSpline":
        return not options.control_pose_prim_paths
    if item.motion_type.startswith("PathDirectionConstrained"):
        return options.direction_constraint is None
    return False


def helper_prim_paths(item: PoseItem) -> list[str]:
    """Via and control pose prims of the pose's path."""
    options = item.path_options
    paths = list(options.control_pose_prim_paths)
    if options.via_pose_prim_path:
        paths.append(options.via_pose_prim_path)
    return paths


class CommandRoutinePlannerController:
    """Wires events to actions for one command routine."""

    def __init__(
        self,
        *,
        events: CommandRoutinePlannerEvents,
        pose_model: PoseModel,
        pose_delegate: PoseDelegate,
        motion_group_setup: MotionGroupSetup,
        settings: SettingsSection,
        rendering_settings: RenderingSettingsSection,
        controls: TrajectoryControls,
        execution_time: ExecutionTimeChip,
        progress: ProgressStatusBar,
        preview: CommandRoutinePlannerPreview,
        planner: PlanningOrchestrator,
        ik_manager: IKManager,
        mover: RobotMover,
        pose_list: PoseListManager,
        on_selection_changed: Callable[[PoseItem | None], None],
        rebuild_fn: Callable[[], None],
        update_poses_title_fn: Callable[[], None],
        get_planning_pose: Callable[..., WSPose],
    ) -> None:
        self._events = events
        self._pose_model = pose_model
        self._pose_delegate = pose_delegate
        self._motion_group_setup = motion_group_setup
        self._settings = settings
        self._rendering_settings = rendering_settings
        self._controls = controls
        self._execution_time = execution_time
        self._progress = progress
        self._preview = preview
        self._planner = planner
        self._ik_manager = ik_manager
        self._mover = mover
        self._pose_list = pose_list
        self._on_selection_changed = on_selection_changed
        self._rebuild_fn = rebuild_fn
        self._update_poses_title_fn = update_poses_title_fn
        self._get_planning_pose = get_planning_pose

        self._selected_pose_item: PoseItem | None = None
        self._syncing_selection: bool = False
        self._persisting_metadata_paths: set[str] = set()
        self._debounce_tasks: dict[str, asyncio.Task] = {}
        #: One subscription per watched prim, however often a pose is added again.
        self._watch_subs: dict[str, object] = {}
        self._helper_watch_paths: set[str] = set()
        # Where each via and control pose stood when last read.
        self._helper_poses: dict[str, WSPose] = {}
        self._segment_dialog: MotionSettingsDialog | None = None
        self._background_tasks: set[asyncio.Task] = set()
        self._stage_event_sub = None
        self._robot_base_watcher: PrimPoseWatcher | None = None
        self._watched_robot_prim_path: str | None = None
        # Base pose the cached IK solutions were solved against. Targets are
        # world poses, so moving the robot leaves them untouched but makes
        # every cached joint config wrong.
        self._cached_robot_base_pose: WSPose | None = None
        # Tool colliders per collision setup name (None = the setup has none),
        # drawn on the ghost of a pose planned with that setup.
        self._cached_tool_colliders: dict[str, dict | None] = {}
        self._tool_collider_fetches: set[str] = set()
        self._motion_group_limits: dict | None = None
        self._last_motion_group_id: tuple | None = None
        # One-shot flag: a config is being restored (load / reopen). It drives a
        # restore-safe motion-group init in on_rebuild that refreshes the tree and
        # selectors without clearing restored joint configs or velocity/accel.
        self._restoring: bool = False
        self._edit_mode: bool = False

        self.tree_view: ui.TreeView | None = None
        self.pose_action_bar: PoseActionBar | None = None
        #: Whether the segment into a row can be baked into poses; the widget
        #: sets it, since the plan lives there.
        self.can_bake: Callable[[PoseItem | None], bool] = lambda _item: False
        #: Whether NOVA is planning or running the routine; the robot is then not to
        #: be moved by Move To or a bake.
        self.routine_active: Callable[[], bool] = lambda: False

        self._subscribe()

    def _subscribe(self) -> None:
        ev = self._events
        ev.motion_group_changed.connect(self._on_motion_group_changed)
        ev.tcp_changed.connect(self._on_tcp_changed)
        ev.collision_setup_changed.connect(self._on_collision_setup_changed)
        ev.payload_changed.connect(self._on_payload_changed)
        ev.setting_changed.connect(self._on_setting_changed)
        ev.go_to_requested.connect(self._on_go_to)
        ev.pose_added.connect(self._on_pose_added)
        ev.pose_removed.connect(self._on_pose_removed)
        ev.poses_reordered.connect(self._on_poses_reordered)
        ev.motion_type_changed.connect(self._on_motion_type_changed)
        ev.inline_config_changed.connect(self._on_inline_config_changed)
        ev.pose_settings_clicked.connect(self._on_pose_settings_clicked)
        ev.command_settings_clicked.connect(self._on_command_settings_clicked)
        ev.command_add_requested.connect(self._on_command_add_requested)
        ev.ik_progress.connect(self._on_ik_progress)
        ev.ik_complete.connect(self._on_ik_complete)
        ev.reachability_complete.connect(self._on_reachability_complete)
        ev.plan_complete.connect(self._on_plan_complete)

    @property
    def edit_mode(self) -> bool:
        return self._edit_mode

    @edit_mode.setter
    def edit_mode(self, value: bool) -> None:
        self._edit_mode = value

    @property
    def selected_pose_item(self) -> PoseItem | None:
        return self._selected_pose_item

    def insert_index(self) -> int | None:
        """Where a new row goes: right after the highlighted one, also when it was
        selected on the stage; None appends it."""
        item = self._pose_delegate.selected_item
        if item is None:
            return None
        position = self._pose_model.get_item_index(item)
        return position + 1 if position >= 0 else None

    def on_rebuild(self) -> None:
        """Call after every widget._rebuild() to refresh controller-owned state."""
        # On restore, drive a one-shot motion-group init now that the tree view +
        # motion group context exist: refreshes the tree (poses show) and the
        # TCP/collision selectors, fetches reference limits - without clearing the
        # restored joint configs or overwriting restored velocity/accel (identity
        # was pre-seeded by begin_restore, so it is treated as unchanged).
        if self._restoring and self._motion_group_setup.mg_config:
            self._on_motion_group_changed(self._motion_group_setup.mg_config)
            self._restoring = False
        if self._motion_group_setup.mg_config:
            self._ensure_tool_colliders(
                self._motion_group_setup.selected_collision_setup
            )
        # A restored trajectory's curve is not redrawn here; the user
        # triggers it with the window's Refresh action.
        self._update_controls()

    def refresh_all(self) -> None:
        """Refetch TCPs, collision setups and limits, then redraw the trajectory."""
        self._cached_tool_colliders.clear()
        self._motion_group_setup.refresh()
        self._track_task(self._fetch_and_apply_auto_limits())
        self.refresh_trajectory()

    def refresh_trajectory(self) -> None:
        """Redraw this skill's restored trajectory curve (window Refresh action)."""
        if self._planner.planned_joint_trajectory is None:
            return
        self._track_task(self._refresh_trajectory_async())

    async def _refresh_trajectory_async(self) -> None:
        await self._planner.visualize_trajectory(
            self._rendering_settings.trajectory_color
        )
        self._update_controls()

    def refresh_tree_view(self) -> None:
        if not self.tree_view:
            return
        self._pose_delegate.release_cells()
        # IK results change the solution labels, so the column is refitted here.
        items = self._pose_model.items
        self.tree_view.column_widths = pose_tree_column_widths(items)
        self.tree_view.min_column_widths = pose_tree_min_column_widths(items)
        self.tree_view.dirty_widgets()

    def select_by_prim_path(self, prim_path: str) -> bool:
        if self._syncing_selection:
            return False
        item = self._pose_model.get_item_by_path(prim_path)
        if item is None or self.tree_view is None:
            return False
        self._syncing_selection = True
        self.tree_view.selection = [item]
        self._syncing_selection = False
        return True

    def clear_selection(self) -> None:
        if self.tree_view:
            self._syncing_selection = True
            self.tree_view.selection = []
            self._syncing_selection = False

    def setup_watcher_for_prim(self, prim_path: str) -> None:
        if prim_path in self._watch_subs:
            return
        watcher = get_watcher()
        sub = watcher.subscribe_to_change_info_path(
            Sdf.Path(prim_path),
            lambda path=None, p=prim_path, ws=weakref.ref(self): (
                ws().pose_prim_changed(p) if ws() else None
            ),
        )
        self._watch_subs[prim_path] = sub
        if self._stage_event_sub is None:
            usd_context = omni.usd.get_context()
            self._stage_event_sub = (
                usd_context.get_stage_event_stream().create_subscription_to_pop(
                    self._on_stage_event,
                    name="CommandRoutinePlannerController.stage_events",
                )
            )

    def teardown_watchers(self) -> None:
        self._watch_subs.clear()
        self._helper_watch_paths.clear()
        self._stage_event_sub = None
        self._robot_base_watcher = None
        for task in self._debounce_tasks.values():
            task.cancel()
        self._debounce_tasks.clear()

    def _track_task(self, coroutine: Coroutine) -> asyncio.Task:
        """Run *coroutine* in the background; destroy() cancels it if still pending."""
        task: asyncio.Task = run_coroutine(coroutine)
        self._background_tasks.add(task)
        task.add_done_callback(self._background_tasks.discard)
        return task

    def destroy(self) -> None:
        self.teardown_watchers()
        for task in list(self._background_tasks):
            task.cancel()
        self._background_tasks.clear()
        if self._segment_dialog is not None:
            self._segment_dialog.close()
            self._segment_dialog = None
        self._events.clear_all()

    def _on_motion_group_changed(self, config: MotionGroupConfiguration | None) -> None:
        self._watch_robot_base(config.prim_path if config else None)
        self._recalculate_all_poses()
        self.refresh_tree_view()
        # Only discard cached IK / joint configs when the motion group actually
        # changes identity. Re-picking the same group (or a transient rebuild)
        # must not wipe restored joint-config selections.
        identity = self._motion_group_identity(config)
        identity_changed = identity != self._last_motion_group_id
        self._last_motion_group_id = identity
        if identity_changed:
            for item in self._pose_model.motions:
                item.clear_ik_solutions()
            # Switching to a different robot invalidates the old plan entirely.
            self._planner.invalidate(remove_visualization=True)
        self._preview.hide()
        if not self._planner.trajectory_planned:
            self._execution_time.show(None)
        self._update_controls()
        if config:
            # During restore, keep the restored velocity/accel (fetch only the
            # reference limits for the override dialog).
            self._track_task(self._fetch_and_apply_auto_limits())
            if identity_changed and self._pose_model.motions:
                self._ik_manager.refresh_all_ik()

    def _watch_robot_base(self, prim_path: str | None) -> None:
        """Follow the robot base so cached IK is dropped when the robot moves.

        The watcher is rebuilt on every motion group change because it
        unsubscribes itself on a stage reload.
        """
        if prim_path != self._watched_robot_prim_path:
            self._watched_robot_prim_path = prim_path
            self._cached_robot_base_pose = None
        self._robot_base_watcher = None
        prim = self._watched_robot_prim()
        if prim is None:
            return
        self._robot_base_watcher = PrimPoseWatcher(
            prim=prim,
            pose_changed_fn=weak_cb(self, "_on_robot_base_changed"),
        )

    def _watched_robot_prim(self) -> Usd.Prim | None:
        if not self._watched_robot_prim_path:
            return None
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return None
        prim = stage.GetPrimAtPath(self._watched_robot_prim_path)
        return prim if prim and prim.IsValid() else None

    def _robot_base_moved(self) -> bool:
        """Whether the base moved since the last call. The first call only
        records the current pose."""
        prim = self._watched_robot_prim()
        if prim is None:
            return False
        current = PrimUtils.get_motion_group_base_world_pose(prim)
        if current is None:
            return False
        previous = self._cached_robot_base_pose
        self._cached_robot_base_pose = current
        if previous is None:
            return False
        return not poses_within_tolerance(
            previous.pose,
            current.pose,
            _ROBOT_BASE_TRANSLATION_TOLERANCE_MM,
            _ROBOT_BASE_ROTATION_TOLERANCE_RAD,
        )

    def _on_robot_base_changed(self, _pose: object = None) -> None:
        key = self._watched_robot_prim_path
        if key is None:
            return
        pending = self._debounce_tasks.get(key)
        if pending is not None:
            pending.cancel()
        self._debounce_tasks[key] = run_coroutine(
            self._debounced_robot_base_update(key)
        )

    async def _debounced_robot_base_update(self, key: str) -> None:
        await asyncio.sleep(_DEBOUNCE_DELAY)
        self._debounce_tasks.pop(key, None)
        if not self._robot_base_moved():
            return
        self._on_robot_base_moved()
        if self._settings.live_update:
            self._trigger_live_update()

    def _on_robot_base_moved(self) -> None:
        for item in self._pose_model.motions:
            self._drop_stale_joint_configs(item)
            self._pose_model.notify_item_changed(item)
            self._refetch_ik_by_branch(item)
        self._planner.invalidate()
        defer_call(self.refresh_tree_view)
        self._update_controls()

    def _stream_target(
        self,
    ) -> tuple[ApiConfiguration, MotionStreamConfiguration] | None:
        """API configuration and stream of the selected motion group, none without one."""
        api_config = self._motion_group_setup.get_api_configuration()
        motion_group_config = self._motion_group_setup.mg_config
        if not api_config or not motion_group_config:
            return None
        return api_config, motion_group_config.motion_stream_configuration

    @staticmethod
    def _motion_group_identity(config: MotionGroupConfiguration | None) -> tuple | None:
        """Stable identity for a motion group config (cell, controller, group)."""
        if not config:
            return None
        stream = getattr(config, "motion_stream_configuration", None)
        if stream is None:
            return None
        return (stream.cell, stream.controller, stream.motion_group)

    def begin_restore(self) -> None:
        """Mark that a restored config's motion group is set.

        Pre-seeds the identity so the restore-time motion-group init (run in
        on_rebuild) is treated as *unchanged* - it refreshes the tree/selectors
        and fetches limit references without clearing the restored joint configs
        or overwriting restored velocity/accel.
        """
        self._restoring = True
        self._last_motion_group_id = self._motion_group_identity(
            self._motion_group_setup.mg_config
        )

    def _on_tcp_changed(self, tcp_name: str | None) -> None:
        self._resolve_ghost_tcp_names()
        self._preview.hide()
        self._execution_time.show(None)
        if self._pose_model.motions:
            # Go stale instead of re-fetching IK now; the next Plan fetches it.
            self._mark_ik_stale(self._pose_model.motions)
        else:
            self._planner.invalidate()
            self._update_controls()

    def _resolve_ghost_tcp_names(self) -> None:
        """Retroactively set tcp_name on ghost items using offset matching."""
        nova_tcps = self._motion_group_setup.nova_tcps
        if not nova_tcps:
            return
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        for item in self._pose_model.items:
            if not item.is_ghost_object or item.tcp_name:
                continue
            prim = stage.GetPrimAtPath(item.prim_path)
            if not prim or not prim.IsValid():
                continue
            matched = make_ghost_tcp_matcher(prim)(nova_tcps)
            if matched:
                item.tcp_name = matched
        self._pose_model.notify_item_changed(None)

    async def _fetch_and_apply_auto_limits(self) -> None:
        """Robot limits and cycle time shown as the defaults of the settings."""
        target = self._stream_target()
        if target is None:
            return
        api_config, stream = target
        motion_group_config = self._motion_group_setup.mg_config
        try:
            async with get_api_client_from_config(api_config) as api_client:
                motion_group_api = wb_v2.MotionGroupApi(api_client)
                description = await motion_group_api.get_motion_group_description(
                    cell=stream.cell,
                    controller=stream.controller,
                    motion_group=stream.motion_group,
                )
            # The user may have picked another robot while the request ran.
            if self._motion_group_identity(
                self._motion_group_setup.mg_config
            ) != self._motion_group_identity(motion_group_config):
                return
            auto_limits = getattr(
                getattr(description, "operation_limits", None), "auto_limits", None
            )
            self._motion_group_limits = {"cycle_time": description.cycle_time}
            if auto_limits and auto_limits.tcp:
                self._motion_group_limits.update(
                    {
                        "tcp_velocity": auto_limits.tcp.velocity,
                        "tcp_acceleration": auto_limits.tcp.acceleration,
                        "tcp_orientation_velocity": auto_limits.tcp.orientation_velocity,
                        "tcp_orientation_acceleration": (
                            auto_limits.tcp.orientation_acceleration
                        ),
                    }
                )
            if auto_limits and auto_limits.joints:
                self._motion_group_limits["joint_velocity_limits"] = [
                    joint.velocity for joint in auto_limits.joints
                ]
                self._motion_group_limits["joint_acceleration_limits"] = [
                    joint.acceleration for joint in auto_limits.joints
                ]
                self._motion_group_limits["joint_torque_limits"] = [
                    joint.torque for joint in auto_limits.joints
                ]
            self._settings.set_motion_group_limits(self._motion_group_limits)
        except (OpenApiException, ValueError, *CONNECTION_ERRORS) as exc:
            carb.log_info(f"Could not fetch auto_limits for settings defaults: {exc}")

    def _on_collision_setup_changed(self, setup: str | None) -> None:
        self.apply_collision_scene(setup)
        # NOVA filters IK by the scene, so solutions found for the old one go.
        if self._pose_model.motions:
            self._mark_ik_stale(self._pose_model.motions)
        else:
            self._planner.invalidate()
        self._ensure_tool_colliders(setup)
        defer_call(self._rebuild_fn)

    def apply_collision_scene(self, setup: str | None) -> None:
        """A selected scene means collision-free planning; every view of the
        mode follows the scene, there is no separate switch."""
        self._pose_delegate.default_collision_setup = setup
        self._pose_model.default_collision_setup = setup
        self._settings.set_collision_scene_selected(setup is not None)

    def _on_payload_changed(self, payload_name: str | None) -> None:
        # The payload changes the timing of every segment but neither the poses
        # nor their IK, and no other control depends on it: no rebuild needed.
        self._planner.invalidate()
        self._update_controls()
        if self._settings.live_update:
            self._trigger_live_update()

    def redraw_trajectory(self) -> None:
        """Draw the current plan again; nothing to draw before the first plan."""
        if self._planner.planned_joint_trajectory:
            self._track_task(
                self._planner.visualize_trajectory(
                    self._rendering_settings.trajectory_color
                )
            )

    def _on_setting_changed(self, key: str, value: object) -> None:
        if key == "live_update":
            if value:
                self._trigger_live_update()
            return
        if key == "overlay_color":
            return
        if key == "trajectory_color":
            self._recolor_trajectory()
            return
        if key == "mounting":
            # The curve only moves; its poses stay, so no new request to NOVA.
            if not self._planner.move_trajectory_to_placement():
                self.redraw_trajectory()
            return
        if key in ("velocity_coloring", "reference_frame"):
            # The speed gradient is recomputed from FK and times, and a new
            # reference frame moves the curve under another prim.
            self.redraw_trajectory()
            return
        self._on_plan_invalidated()

    def _recolor_trajectory(self) -> None:
        if self._planner.planned_joint_trajectory:
            self._planner.update_trajectory_color(
                self._rendering_settings.trajectory_color
            )

    def _on_pose_added(self, item: PoseItem) -> None:
        self.setup_watcher_for_prim(item.prim_path)
        self._planner.invalidate()
        self._ik_manager.fetch_ik_for_pose(item, silent=True)
        self._update_poses_title_fn()
        self._update_controls()

    def adopt_baked_rows(self, rows: list[PoseItem]) -> None:
        """Take the rows a bake inserted or changed. Their joints are the planned
        ones, so no IK is fetched for them."""
        for row in rows:
            self.setup_watcher_for_prim(row.prim_path)
        self._planner.invalidate()
        defer_call(self._rebuild_fn)
        self._update_poses_title_fn()
        self._update_controls()

    def _on_pose_removed(self, item: PoseItem) -> None:
        # item is already removed from pose_model by PoseListManager
        self._planner.invalidate()
        defer_call(self._rebuild_fn)

    def _on_poses_reordered(self, item: PoseItem) -> None:
        # The move already happened (up/down button or drag-and-drop); the model
        # emitted its own item-changed so the row order is current. Refresh the
        # tree in place instead of rebuilding the whole skill frame -- a frame
        # rebuild is what made the list flicker and re-render every cell.
        #
        # Reordering changes only the trajectory order, never per-pose IK or
        # reachability (those depend on the pose alone, not its position in the
        # list), so we deliberately do NOT re-run check_reachability / re-fetch
        # IK here. Only the plan is order-dependent, so re-plan on live update.
        self._planner.invalidate()
        self._selected_pose_item = item
        defer_call(lambda: self._reselect_after_reorder(item))
        if self._settings.live_update and len(self._pose_model.motions) >= 2:
            self._events.plan_requested.emit()

    def _on_motion_type_changed(self, item: PoseItem, motion_type: str) -> None:
        self._planner.invalidate()
        self._pose_model.notify_item_changed(item)
        if motion_type in MOTION_TYPES_WITH_OPTIONS and path_input_missing(item):
            # The new path cannot be planned without its via pose, control
            # poses or constraint, so ask for them right away.
            self._on_pose_settings_clicked(item)
            return
        if self._settings.live_update:
            self._trigger_live_update()

    def _persist_pose_metadata(self, item: PoseItem) -> None:
        """Store the pose's selected TCP/joint config on its prim so the planner
        recognizes them on reload. Ghost objects persist via their own schema."""
        if item.is_ghost_object:
            return

        # This write lands on the same prim the change-info watcher below is
        # subscribed to; suppress it so our own metadata write isn't mistaken
        # for an external pose edit and doesn't reset the joint config it just set.
        self._persisting_metadata_paths.add(item.prim_path)
        try:
            stage = omni.usd.get_context().get_stage()
            prim = stage.GetPrimAtPath(item.prim_path) if stage else None
            set_pose_tcp_name(prim, item.tcp_name)
            if prim and item.selected_joint_config:
                GhostObjectUtils.set_preferred_joint_values(
                    prim,
                    item.selected_joint_config,
                    item.selected_kinematic_configuration,
                )
        finally:
            self._persisting_metadata_paths.discard(item.prim_path)

    def _refetch_ik_by_branch(self, item: PoseItem) -> None:
        """New IK for a pose whose joints are stale because it or the robot
        moved. The stored joint vector cannot match any more, so only the
        stored kinematic branch decides which solution is selected."""
        self._ik_manager.fetch_ik_for_pose(
            item, silent=True, apply_preferred=True, keep_joint_values=False
        )

    def _mark_ik_stale(self, items: list[PoseItem]) -> None:
        """Discard cached IK results for *items* without re-fetching.

        Used when a TCP or collision scene change invalidates the cached joint
        configs; the next Plan fetches the missing ones. The plan goes too, so
        a trajectory planned under the old setup cannot be executed.
        """
        for item in items:
            item.clear_ik_solutions()
            item.reachable = None
        self._planner.invalidate(remove_visualization=True)
        defer_call(self.refresh_tree_view)
        self._update_controls()

    def _on_inline_config_changed(self, item: PoseItem, config_idx: int) -> None:
        item.selected_config_idx = config_idx

        # Only the expanded joint_config detail row needs rebuilding to show the
        # updated joint values label. Notifying the parent PoseItem row would cause
        # omni.ui to destroy and recreate the combo box widget, causing a flicker.
        joint_config_detail = next(
            (
                child
                for child in item._detail_children
                if child.detail_type == "joint_config"
            ),
            None,
        )
        if joint_config_detail:
            self._pose_model.notify_item_changed(joint_config_detail)

        # Move the ghost preview to reflect the newly selected config.
        if item.selected_joint_config:
            self.show_preview(item.selected_joint_config)
        self._persist_pose_metadata(item)

        # The chosen seed config affects planning; any cached result is stale.
        self._planner.invalidate()
        self._update_controls()
        if self._settings.live_update:
            self._trigger_live_update()

    def _on_command_settings_clicked(self, item: PoseItem) -> None:
        """Open the parameter dialog for one overlay command."""
        from wandelbots.omni.ui.tool.command_routine_planner.widgets.command_settings_dialog import (
            CommandSettingsDialog,
        )

        def _on_apply(config: dict) -> None:
            item.command_config = config
            self._pose_model.notify_item_changed(item)
            # The command is part of the program, so an edited one invalidates the
            # plan the same way a moved waypoint does.
            self._planner.invalidate()
            if self._settings.live_update:
                self._trigger_live_update()

        CommandSettingsDialog(
            command_type=item.command_type,
            config=item.command_config,
            on_apply=_on_apply,
            io_catalog=self._build_io_catalog(),
        )

    def _on_command_add_requested(
        self, command_type: str, defaults: dict, index: int | None
    ) -> None:
        """Fill a new command in before it joins the list.

        Adding first and editing after put a half-configured command into the program
        -- a Set I/O with no signal -- and left it there if the dialog was cancelled.
        """
        from wandelbots.omni.ui.tool.command_routine_planner.widgets.command_settings_dialog import (
            CommandSettingsDialog,
        )
        from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
            COMMAND_LABELS,
        )

        def _on_apply(config: dict) -> None:
            item = self._pose_model.add_command(command_type, config, index)
            self._events.poses_reordered.emit(item)
            defer_call(self._rebuild_fn)

        label = COMMAND_LABELS.get(command_type, command_type)
        CommandSettingsDialog(
            command_type=command_type,
            config=defaults,
            on_apply=_on_apply,
            io_catalog=self._build_io_catalog(),
            title=f"Add Command - {label}",
        )

    def _build_io_catalog(self):
        """Let the dialog browse the cell's signals, when there is a cell to ask.

        Without a motion group there is no cell and no controller, and the dialog
        falls back to a plain name field.
        """
        from wandelbots.omni.ui.tool.command_routine_planner.widgets.command_settings_dialog import (
            IOCatalog,
        )

        target = self._stream_target()
        if target is None:
            return None
        api_config, stream = target

        def load_controllers(on_done: Callable[[list[str]], None]) -> None:
            run_coroutine(
                _deliver(
                    list_controllers(api_config, stream.cell, REQUEST_TIMEOUT), on_done
                )
            )

        def load_ios(
            origin: str,
            controller: str | None,
            on_done: Callable[[list[IOEntry]], None],
        ) -> None:
            run_coroutine(
                _deliver(
                    list_io_entries(
                        api_config, stream.cell, origin, controller, REQUEST_TIMEOUT
                    ),
                    on_done,
                )
            )

        return IOCatalog(
            load_controllers=load_controllers,
            load_ios=load_ios,
            default_controller=stream.controller,
        )

    def _on_pose_settings_clicked(self, item: PoseItem) -> None:
        # The dialog's widgets only hold weak references to it; the controller
        # keeps the current one alive until the next dialog replaces it.
        self._segment_dialog = MotionSettingsDialog(
            title=f"Segment Settings - {item.name_model.get_value_as_string()}",
            settings=self._segment_settings_of(item),
            on_apply=functools.partial(self._apply_segment_settings, item),
            motion_group_limits=self._motion_group_limits or {},
            joint_count=self._joint_count(),
            default_tcp_name=self._motion_group_setup.selected_tcp,
            tcp_choices=self._motion_group_setup.tcp_names,
            default_collision_setup=self._motion_group_setup.selected_collision_setup,
            collision_setup_choices=self._motion_group_setup.collision_choices(),
            default_payload_name=self._motion_group_setup.selected_payload_name,
            payload_choices=self._motion_group_setup.payload_choices(),
            stage=omni.usd.get_context().get_stage(),
            create_helper_pose_fn=functools.partial(self._create_helper_pose, item),
        )

    @staticmethod
    def _segment_settings_of(item: PoseItem) -> SegmentSettings:
        return SegmentSettings(
            motion_type=item.motion_type,
            path_options=item.path_options.model_copy(deep=True),
            blending=item.blending,
            limits_override=item.limits_override,
            tcp_name=item.tcp_name,
            collision_setup=item.collision_setup,
            collision_check=item.collision_check,
            payload_name=item.payload_name,
        )

    def _joint_count(self) -> int:
        joint_limits = (self._motion_group_limits or {}).get("joint_velocity_limits")
        return len(joint_limits) if joint_limits else 6

    def _apply_segment_settings(
        self, item: PoseItem, settings: SegmentSettings
    ) -> None:
        # IK filters against the TCP and the collision setup; the rest of the
        # settings only change the plan.
        ik_stale = (
            settings.tcp_name != item.tcp_name
            or settings.collision_setup != item.collision_setup
            or settings.collision_check != item.collision_check
        )
        item.motion_type = settings.motion_type
        item.path_options = settings.path_options
        item.blending = settings.blending
        item.limits_override = settings.limits_override
        item.tcp_name = settings.tcp_name
        item.collision_setup = settings.collision_setup
        item.collision_check = settings.collision_check
        item.payload_name = settings.payload_name
        self.watch_helper_prims(item)
        self._persist_pose_metadata(item)
        self._pose_model.notify_item_changed(item)
        if ik_stale:
            self._mark_ik_stale([item])
        self._planner.invalidate()
        self._update_controls()
        if self._settings.live_update:
            self._trigger_live_update()

    def watch_helper_prims(self, item: PoseItem) -> None:
        """Replan when a via or control pose of *item* moves."""
        for prim_path in helper_prim_paths(item):
            self._watch_helper_prim(prim_path)

    def _watch_helper_prim(self, prim_path: str) -> None:
        if prim_path in self._helper_watch_paths:
            return
        self._helper_watch_paths.add(prim_path)
        self.setup_watcher_for_prim(prim_path)

    def _helper_moved(self, prim_path: str) -> bool:
        """Whether the via or control pose at *prim_path* stands elsewhere than
        when it was last read; a change of its description moves nothing."""
        stage = omni.usd.get_context().get_stage()
        if stage is None or not stage.GetPrimAtPath(prim_path):
            return True
        try:
            pose = PrimUtils.get_prim_pose(
                prim_path=prim_path, coordinate_system="world", stage=stage
            )
        except POSE_READ_ERRORS:
            return True
        last = self._helper_poses.get(prim_path)
        self._helper_poses[prim_path] = pose
        return last is None or not poses_within_tolerance(
            last.pose, pose.pose, _POSE_EDIT_TOLERANCE, _POSE_EDIT_TOLERANCE
        )

    def _is_helper_prim(self, prim_path: str) -> bool:
        return any(
            prim_path in helper_prim_paths(item) for item in self._pose_model.items
        )

    def _create_helper_pose(self, item: PoseItem, kind: str) -> str | None:
        """Create a via or control pose for the motion into *item* and select it."""
        stage = omni.usd.get_context().get_stage()
        # The previous waypoint, not the previous row: a command between the
        # two poses has no prim to measure the chord from.
        index = self._pose_model.motion_index(item)
        if stage is None or index <= 0:
            return None
        previous = self._pose_model.motions[index - 1]
        item_path = Sdf.Path(item.prim_path)
        parent_path = item_path.GetParentPath().pathString
        prim_path = create_pose_prim(
            stage, parent_path=parent_path, name=f"{item_path.name}_{kind}"
        )
        if prim_path is None:
            return None
        self._set_world_pose(
            prim_path, helper_pose_between(previous.pose, item.pose), parent_path, stage
        )
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            [prim_path], True
        )
        self._watch_helper_prim(prim_path)
        return prim_path

    @staticmethod
    def _set_world_pose(
        prim_path: str, world_pose: WSPose, parent_path: str, stage: Usd.Stage
    ) -> None:
        # set_prim_pose writes the local transform, so the world pose has to be
        # expressed in the parent's frame first.
        try:
            local = PrimUtils.pose_below(parent_path, world_pose, stage)
        except ValueError:
            local = list(world_pose.pose)
        PrimUtils.set_prim_pose(prim_path, WSPose(pose=local), stage=stage)

    def _on_plan_invalidated(self) -> None:
        self._planner.invalidate()
        self._preview.hide()
        self._update_controls()

    def _on_ik_progress(self, pending: int, total: int) -> None:
        if pending > 0:
            done = total - pending
            progress = done / total if total > 0 else 0.0
            self._progress.show(progress)
            self._progress.set_hint(f"Computing IK for {pending} pose(s)...")
        else:
            self._progress.hide()
        self._update_controls()

    def _on_ik_complete(self, item: PoseItem) -> None:
        self._pose_model.notify_item_changed(item)
        if item is self._selected_pose_item and item.selected_joint_config:
            self.show_preview(item.selected_joint_config)
        if self._ik_manager.ik_pending_count == 0:
            self.refresh_tree_view()
        self._update_controls()

    def _on_reachability_complete(self, reachable: int, unreachable: int) -> None:
        self._progress.hide()
        self.refresh_tree_view()

    def _validate_motion_group(self) -> bool:
        """Warn (and return False) when no motion group is selected or connected.

        A motion group is "connected" while its prim carries the MotionGroupAPI;
        disconnecting removes that API (see MotionGroupService.remove_motion_group),
        so we query the shared service for the current state.
        """
        motion_group_config = self._motion_group_setup.mg_config
        if motion_group_config is None:
            nm.post_notification(
                "No motion group selected.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return False
        service = get_motion_group_service()
        connected = False
        if service is not None:
            connected = service.has_motion_group(motion_group_config.prim_path)
        if not connected:
            nm.post_notification(
                "Motion group is not connected.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return False
        return True

    def _selected_controller(self) -> ControllerKey | None:
        target = self._stream_target()
        if target is None:
            return None
        api_config, stream = target
        return (api_config.host, stream.cell, stream.controller)

    def _on_go_to(self, item: PoseItem) -> None:
        # Another card's run may drive the same robot.
        if self.routine_active() or any_routine_running(self._selected_controller()):
            nm.post_notification(
                "The robot belongs to the routine while NOVA plans or runs it.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return
        if not self._validate_motion_group():
            return
        joints = item.selected_joint_config
        if not joints:
            nm.post_notification(
                "No joint configuration available for this pose.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return
        self._mover.go_to(joints)

    def _on_plan_complete(self, joint_trajectory: wb_v2_models.JointTrajectory) -> None:
        commands = [
            (item.command_type, item.command_config) for item in self._pose_model.items
        ]
        duration = None
        if joint_trajectory.times:
            # The trajectory holds only the motions; a wait stops between them.
            duration = (
                joint_trajectory.times[-1]
                - joint_trajectory.times[0]
                + fixed_wait_seconds(commands)
            )
        self._execution_time.show(
            duration,
            waits_for_signals=any(kind in SIGNAL_WAITS for kind, _ in commands),
        )

        # Waypoints, because a location numbers motion commands: with an overlay in
        # the list the row index no longer names the pose the location belongs to.
        items = self._pose_model.motions
        if joint_trajectory.times and joint_trajectory.locations and items:
            locations = joint_trajectory.locations
            positions = joint_trajectory.joint_positions
            default_scene = self._motion_group_setup.selected_collision_setup
            cycle_times = segment_cycle_times(joint_trajectory, len(items))
            for i, item in enumerate(items):
                indices = [j for j, loc in enumerate(locations) if int(loc) == i]
                item.cycle_time_s = cycle_times[i]
                # For poses whose config the planner derives (read-only label), select
                # the IK solution nearest to the joints the planner actually used at
                # that pose's arrival waypoint.
                if (
                    indices
                    and item.joint_configs
                    and not is_joint_config_editable(
                        i, item.motion_type, item.planned_collision_free(default_scene)
                    )
                ):
                    planned = positions[indices[0]]
                    # min() runs the key here, so the loop variables are still
                    # the ones this iteration binds.
                    item.selected_config_idx = min(
                        range(len(item.joint_configs)),
                        key=lambda k: weighted_joint_distance(
                            planned, item.joint_configs[k]
                        ),
                    )
        else:
            for item in items:
                item.cycle_time_s = None

        for item in self._pose_model.motions:
            if item.joint_configs and not item.selected_joint_config:
                item.selected_config_idx = 0

        self._pose_model.notify_item_changed(None)
        self.refresh_tree_view()
        self._update_controls()

        # Keep the progress bar up while the curve renders; hide it only once the
        # trajectory has finished drawing.
        self._progress.update(1.0)
        self._progress.set_hint("Rendering trajectory...")
        self._track_task(self._visualize_then_hide())
        nm.post_notification(
            f"Trajectory planned ({len(joint_trajectory.joint_positions)} waypoints).",
            duration=4.0,
            status=nm.NotificationStatus.INFO,
        )

    async def _visualize_then_hide(self) -> None:
        try:
            await self._planner.visualize_trajectory(
                self._rendering_settings.trajectory_color
            )
        finally:
            self._progress.hide()
        self._update_controls()

    def show_preview(self, joint_positions: list[float]) -> None:
        motion_group_config = self._motion_group_setup.mg_config
        if not motion_group_config or not motion_group_config.prim_path:
            return
        color = list(self._rendering_settings.overlay_color) + [0.3]
        self._preview.show(
            motion_group_config.prim_path,
            joint_positions,
            color=color,
            tool_colliders=self._tool_colliders_for(self._selected_pose_item),
            filled=False,
        )

    def hide_preview(self) -> None:
        self._preview.hide()

    def _tool_colliders_for(self, item: PoseItem | None) -> dict | None:
        """Tool colliders of the setup *item* is planned with, the skill default
        without an item. Starts the fetch when they are not cached yet, so the
        ghost gets them on its next show."""
        default = self._motion_group_setup.selected_collision_setup
        setup_name = item.effective_collision_setup(default) if item else default
        if not setup_name:
            return None
        self._ensure_tool_colliders(setup_name)
        return self._cached_tool_colliders.get(setup_name)

    def _ensure_tool_colliders(self, setup_name: str | None) -> None:
        if not setup_name or not self._motion_group_setup.mg_config:
            return
        if setup_name in self._cached_tool_colliders:
            return
        if setup_name in self._tool_collider_fetches:
            return
        self._tool_collider_fetches.add(setup_name)
        self._track_task(self._do_fetch_tool_colliders(setup_name))

    async def _do_fetch_tool_colliders(self, setup_name: str) -> None:
        target = self._stream_target()
        if target is None:
            self._tool_collider_fetches.discard(setup_name)
            return
        api_config, stream = target
        own = self._motion_group_setup.collision_setups_override(setup_name)
        try:
            if own:
                # The routine's own copy carries its tool; nothing to fetch.
                setup = next(iter(own.values()))
            else:
                async with get_api_client_from_config(api_config) as api_client:
                    setup = await wb_v2.StoreCollisionSetupsApi(
                        api_client
                    ).get_stored_collision_setup(cell=stream.cell, setup=setup_name)
            self._cached_tool_colliders[setup_name] = setup.tool or None
        except API_ERRORS as error:
            carb.log_warn(
                f"Failed to fetch tool colliders of '{setup_name}': "
                f"{describe_api_error(error)}"
            )
            # Cached as none so a failing setup is asked for once, not per ghost.
            self._cached_tool_colliders[setup_name] = None
        finally:
            self._tool_collider_fetches.discard(setup_name)
        item = self._selected_pose_item
        if item and item.selected_joint_config:
            self.show_preview(item.selected_joint_config)

    def _highlight_selected(self, selection: list[PoseItem]) -> None:
        """The delegate draws the selected row, so the stripe never lies on top of
        it; only the rows that change are drawn again."""
        item = selection[0] if selection else None
        if isinstance(item, PoseDetailItem):
            item = item.parent
        previous = self._pose_delegate.selected_item
        if item is previous:
            return
        self._pose_delegate.selected_item = item
        for changed in (previous, item):
            if changed is not None:
                self._pose_model.notify_item_changed(changed)

    def on_tree_selection_changed(self, selection: list[PoseItem]) -> None:
        # Before the guard: a selection set from the stage is highlighted too.
        self._highlight_selected(selection)
        if self._syncing_selection:
            return
        if not selection:
            self._selected_pose_item = None
            self.refresh_pose_actions()
            self._on_selection_changed(None)
            self._preview.hide()
            return

        item = selection[0]
        if isinstance(item, PoseDetailItem):
            item = item.parent

        self._selected_pose_item = item
        self.refresh_pose_actions()
        self._on_selection_changed(item)

        if not item.is_motion:
            # An I/O write, a wait or a marker has no pose: nothing to solve, show
            # or select on the stage.
            self._preview.hide()
            return
        if item.selected_joint_config:
            self.show_preview(item.selected_joint_config)
        else:
            self._preview.hide()
            if not item.joint_configs and not item.ik_loading:
                self._ik_manager.fetch_ik_for_pose(item)

        self._syncing_selection = True
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            [item.prim_path], False
        )
        self._syncing_selection = False

    def refresh_pose_actions(self) -> None:
        if self.pose_action_bar is None:
            return
        item = self._selected_pose_item
        index = self._pose_model.get_item_index(item) if item is not None else -1
        self.pose_action_bar.update(
            # The segment settings describe the motion into the pose; the
            # start pose has none.
            can_edit=index > 0,
            can_move_to=item is not None
            and item.selected_joint_config is not None
            and not self.routine_active(),
            # Asked first: can_bake compares the whole routine with its plan.
            can_bake=not self.routine_active() and self.can_bake(item),
        )

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type != int(omni.usd.StageEventType.HIERARCHY_CHANGED):
            return
        self._check_deleted_prims()

    def _check_deleted_prims(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        removed = [
            item.prim_path
            for item in self._pose_model.motions
            if not stage.GetPrimAtPath(item.prim_path)
            or not stage.GetPrimAtPath(item.prim_path).IsValid()
        ]
        if removed:
            for prim_path in removed:
                self._pose_model.remove_pose(prim_path)
            self._planner.invalidate()
            defer_call(self.refresh_tree_view)

    def pose_prim_changed(self, prim_path: str) -> None:
        """The pose prim at *prim_path*, or a prim above it, changed on the stage.
        After a short wait the pose is read again; a real move resets its IK."""
        if prim_path in self._persisting_metadata_paths:
            # Our own metadata write, not an external pose edit - ignore.
            return
        pending = self._debounce_tasks.get(prim_path)
        if pending is not None:
            pending.cancel()
        self._debounce_tasks[prim_path] = run_coroutine(
            self._debounced_update(prim_path)
        )

    async def _debounced_update(self, prim_path: str) -> None:
        await asyncio.sleep(_DEBOUNCE_DELAY)
        self._debounce_tasks.pop(prim_path, None)
        # Only a move replans: a description or other data on the prim does not.
        if self._refresh_pose(prim_path) and self._settings.live_update:
            self._trigger_live_update()

    def _refresh_pose(self, prim_path: str) -> bool:
        """Read the pose at *prim_path* again. Whether the plan no longer fits it."""
        if not self._pose_model.get_items_by_path(prim_path):
            if self._is_helper_prim(prim_path) and self._helper_moved(prim_path):
                # A moved via or control pose changes the path, never any IK.
                self._planner.invalidate()
                return True
            return False
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return False
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            self._pose_model.remove_pose(prim_path)
            self._planner.invalidate()
            defer_call(self.refresh_tree_view)
            return True
        try:
            pose = self._get_planning_pose(prim_path, stage)
        except POSE_READ_ERRORS as exc:
            carb.log_warn(f"Failed to refresh pose for {prim_path}: {exc}")
            return False
        moved = False
        for item in self._pose_model.get_items_by_path(prim_path):
            # A notice without a move, such as our own metadata write or a new
            # description, keeps the IK and the plan.
            if poses_within_tolerance(
                item.pose.pose, pose.pose, _POSE_EDIT_TOLERANCE, _POSE_EDIT_TOLERANCE
            ):
                continue
            moved = True
            item.update_pose(pose)
            self._drop_stale_joint_configs(item)
            self._pose_model.notify_item_changed(item)
            self._refetch_ik_by_branch(item)
        if not moved:
            return False
        self._planner.invalidate()
        defer_call(self.refresh_tree_view)
        self._update_controls()
        return True

    def _update_controls(self) -> None:
        self.refresh_pose_actions()

    def _drop_stale_joint_configs(self, item: PoseItem) -> None:
        """Forget IK that no longer places the TCP on this pose, after the
        pose or the robot moved. The preference stored on the prim stays:
        its joint vector is stale, but its kinematic branch is what the
        fresh IK re-selects (see _refetch_ik_by_branch)."""
        item.clear_ik_solutions()
        item.reachable = None
        if item is self._selected_pose_item:
            self._preview.hide()

    def _recalculate_all_poses(self) -> None:
        # Planning runs right after this and re-solves IK only for poses
        # without joint configs, so anything stale has to be dropped here.
        base_moved = self._robot_base_moved()
        for item in self._pose_model.motions:
            try:
                pose = self._get_planning_pose(item.prim_path)
                if base_moved or not poses_within_tolerance(
                    item.pose.pose,
                    pose.pose,
                    _POSE_EDIT_TOLERANCE,
                    _POSE_EDIT_TOLERANCE,
                ):
                    self._drop_stale_joint_configs(item)
                item.update_pose(pose)
                item.reachable = None
            except POSE_READ_ERRORS as exc:
                carb.log_warn(f"Failed to recalculate pose for {item.prim_path}: {exc}")
        self._pose_model.notify_item_changed(None)

    def _trigger_live_update(self) -> None:
        items = self._pose_model.motions
        if not items or not self._motion_group_setup.mg_config:
            return
        self._ik_manager.check_reachability()
        if len(items) >= 2:
            # Planned on NOVA like the Plan button; the widget routes the request.
            self._events.plan_requested.emit()

    def _reselect_after_reorder(self, item: PoseItem) -> None:
        """Refreshes the tree widgets (recomputes per-row index state such as the
        up/down button enablement) without clearing the skill frame, which would
        flicker, then keeps the moved pose selected and its preview shown.
        """
        self.refresh_tree_view()
        if self.tree_view and item in self._pose_model.items:
            self._syncing_selection = True
            self.tree_view.selection = [item]
            self._syncing_selection = False
        if item.selected_joint_config:
            self.show_preview(item.selected_joint_config)
        else:
            self._preview.hide()


async def _deliver(
    coro: Coroutine[Any, Any, list[Any]], on_done: Callable[[list[Any]], None]
) -> None:
    """Hand an API result to the UI, and an empty one when the cell cannot answer.

    The dialog stays usable either way: the name field is always there, so a cell
    that is unreachable costs the picker, not the command.
    """
    try:
        result = await coro
    except (OpenApiException, aiohttp.ClientError, asyncio.TimeoutError) as exc:
        carb.log_warn(f"Could not read the cell's I/O signals: {exc}")
        on_done([])
        return
    on_done(result)

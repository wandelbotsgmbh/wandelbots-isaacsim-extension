"""Command routine planner widget - builds UI, serializes state, provides public API."""

from __future__ import annotations

import asyncio
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any, Callable, Sequence

import carb
import omni.kit.notification_manager as nm
import omni.ui as ui
import omni.usd
from omni.kit.async_engine import run_coroutine
from pxr import Sdf, Tf, Usd
from pydantic import BaseModel

import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.tool.command_routine_planner.events import (
    CommandRoutinePlannerEvents,
)
from wandelbots.omni.ui.tool.command_routine_planner.robot_mover import RobotMover
from wandelbots.omni.utils.prims import POSE_READ_ERRORS
from wandelbots.omni.ui.tool.command_routine_planner.ik_manager import IKManager
from wandelbots.omni.ui.tool.command_routine_planner.planning_orchestrator import (
    PlanningOrchestrator,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_list_manager import (
    PoseListManager,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseDelegate,
    PoseItem,
    PoseModel,
    pose_tree_column_widths,
    pose_tree_min_column_widths,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_controller import (
    CommandRoutinePlannerController,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_preview import (
    CommandRoutinePlannerPreview,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    COMMAND_LABELS,
    OVERLAY_COMMAND_TYPES,
    PlannedTrajectoryConfig,
    PoseConfig,
    CommandRoutinePlannerConfig,
    routine_entry_label,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_group_setup import (
    MotionGroupSetup,
)
from wandelbots.omni.ui.tool.command_routine_planner.motion_profile import (
    MotionProfile,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_profile_panel import (
    MotionProfilePanel,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.pose_action_bar import (
    PoseActionBar,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.routine_name_editor import (
    RoutineNameEditor,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.rendering_settings_section import (
    RenderingSettingsSection,
)
from wandelbots.omni.ui.tool.command_routine_planner.path_baking import PathBaker
from wandelbots.omni.ui.tool.command_routine_planner.routine_runner import RoutineRunner
from wandelbots.omni.ui.tool.command_routine_planner.routine_service import (
    routines_api_available,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.path_length_chip import (
    PathLengthChip,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.execution_time_chip import (
    ExecutionTimeChip,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.trajectory_controls import (
    TrajectoryControls,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.trajectory_scrubber import (
    PlannedJoints,
    TrajectoryScrubber,
)
from wandelbots.omni.ui.widgets.progress_status_bar import (
    ProgressStatusBar,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.settings_section import (
    SettingsSection,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CARD_GAP,
    CARD_PADDING,
    COMMAND_TABLE_STYLE,
    CONTROL_HEIGHT,
    LARGE_BUTTON_HEIGHT,
    LARGE_PRIMARY_BUTTON_STYLE,
    LARGE_SECONDARY_BUTTON_STYLE,
    ROW_GAP,
    SECONDARY_BUTTON_STYLE,
    TABLE_PADDING,
)
from wandelbots.omni.ui.wb_theme import (
    MENU_STYLE,
    SPACING_MD,
    TOOLTIP_STYLE,
    build_tooltip,
)
from wandelbots.omni.ui.widgets.section_divider import section_divider
from wandelbots.omni.ui.utils import get_icon, weak_cb
from wandelbots.omni.ui.widgets.icon_button import IconButton
from wandelbots.omni.utils.api import ApiConfiguration
from wandelbots.omni.utils.kinematics import (
    kinematic_configurations_from_dicts,
    kinematic_configurations_to_dicts,
)
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import make_ghost_tcp_matcher

#: The sections inside a routine card.
_SECTION_LOOK: dict[str, Any] = {
    "card_padding": CARD_PADDING,
    "margin": 0,
    "header_color": NOVAColor.BACKGROUND_ELEVATION_3,
}
#: The divider under the command list, the line in its middle.
DIVIDER_HEIGHT = 2 * ROW_GAP
#: The routine card's header row, which the close button sits in.
_ROUTINE_HEADER_HEIGHT = CONTROL_HEIGHT
_ROUTINE_ARROW_SIZE = 20
_ROUTINE_PREFIX_STYLE = {"color": NOVAColor.TEXT_DISABLED.color}


def poses_moved_by(
    changed_paths: Sequence[Sdf.Path], pose_paths: Sequence[str]
) -> list[str]:
    """The *pose_paths* a stage edit at *changed_paths* may have moved: the pose
    prim itself or a prim above it. A transform edit arrives as a property path such
    as ``/World/p0.xformOp:translate``; any other property, such as a description,
    moves nothing."""
    changed_prims = {
        path.GetPrimPath()
        for path in changed_paths
        if not path.IsPropertyPath() or path.name.startswith("xformOp")
    }
    return [
        pose_path
        for pose_path in pose_paths
        if any(Sdf.Path(pose_path).HasPrefix(prim) for prim in changed_prims)
    ]


def _to_xyz(values: list[float]) -> tuple[float, float, float] | None:
    """The stored mounting values as the three components the planner takes."""
    if len(values) != 3:
        return None
    x, y, z = values
    return x, y, z


class CommandRoutinePlannerWidget:
    """Orchestrates sub-components for a single command routine planner skill."""

    def __init__(
        self,
        name: str,
        on_delete: Callable[["CommandRoutinePlannerWidget"], None],
        on_selection_changed: Callable[
            ["CommandRoutinePlannerWidget", PoseItem | None], None
        ],
        on_export: Callable[["CommandRoutinePlannerWidget"], None] | None = None,
        on_renamed: Callable[["CommandRoutinePlannerWidget", str], None] | None = None,
    ) -> None:
        self._name = name
        self._former_names: list[str] = []
        self._on_renamed = on_renamed
        self._name_editor = RoutineNameEditor(name, weak_cb(self, "rename"))
        self._on_delete = on_delete
        self._on_selection_changed = on_selection_changed
        self._on_export = on_export
        # Export needs a planned routine whose prim holds what is on screen; the
        # window decides, since it keeps the two in line.

        self._init_view_state()

        # Shared event bus - one instance per skill
        self._events = CommandRoutinePlannerEvents()

        # Data model
        self._pose_model = PoseModel()
        # Drag reorder routes through the same event as the up/down buttons so
        # the plan is invalidated and the tree refreshed flicker-free.
        self._pose_model.on_reordered = self._events.poses_reordered.emit
        self._pose_model.on_external_drop = self._on_prim_dropped

        self._objects_changed_sub: Tf.Listener | None = None
        self._user_edit = False

        self._create_sections(name)
        self._create_services(name)
        self._create_controller()
        # A pose follows its prim: moving the prim, or a prim above it, moves the
        # waypoint. The controller watches each pose prim itself; this catches the
        # moves of the prims above. Registered last, as it reports to the controller.
        self._objects_changed_sub = self._watch_stage_edits()

    def _init_view_state(self) -> None:
        self._frame: ui.Frame | None = None
        self._collapsed: bool = False
        self._poses_collapsed: bool = False
        self._general_collapsed: bool = False
        self._skill_section: CollapsibleSection | None = None
        self._tree_view: ui.TreeView | None = None
        self._live_update_btn: ui.Button | None = None
        self._edit_mode_btn: ui.Button | None = None
        self._poses_section: CollapsibleSection | None = None
        self._widget_visible: bool = False
        # Commands whose pose prim is missing, with their place in the list. They
        # have no row, but stay in the routine and come back with the prim.
        self._commands_without_prim: list[tuple[int, PoseConfig]] = []
        self._reuse_config = False
        self._config_of_sweep: CommandRoutinePlannerConfig | None = None

    def _create_sections(self, name: str) -> None:
        # Delegate wires directly to pose_list / events (no widget callbacks)
        self._pose_delegate = PoseDelegate(
            visibility_fn=lambda item: self._pose_list.toggle_visibility(item),
            remove_fn=lambda item: self._pose_list.remove_pose(item),
            copy_fn=lambda item: self._pose_list.copy_pose(item),
            move_up_fn=lambda item: self._pose_list.move_up(item),
            move_down_fn=lambda item: self._pose_list.move_down(item),
            motion_type_changed_fn=lambda item, mt: (
                self._events.motion_type_changed.emit(item, mt)
            ),
            joint_config_changed_fn=weak_cb(self, "_on_posture_picked"),
            refresh_ik_fn=lambda item: self._ik_manager.refresh_ik_for_pose(item),
            command_settings_fn=lambda item: self._events.command_settings_clicked.emit(
                item
            ),
            get_selected_tcp=lambda: self._mg_setup.selected_tcp,
        )

        # Sub-components - emit through the events bus instead of callbacks
        self._mg_setup = MotionGroupSetup(
            on_motion_group_changed=self._events.motion_group_changed.emit,
            on_tcp_changed=self._events.tcp_changed.emit,
            on_collision_setup_changed=self._events.collision_setup_changed.emit,
            on_payload_changed=self._events.payload_changed.emit,
        )

        self._settings = SettingsSection(
            on_setting_changed=self._events.setting_changed.emit,
        )

        self._rendering_settings = RenderingSettingsSection(
            on_setting_changed=self._events.setting_changed.emit,
        )

        self._motion_profile_panel = MotionProfilePanel()
        self._progress = ProgressStatusBar(name=name)

        self._controls = TrajectoryControls(
            on_plan=self._events.plan_requested.emit,
            on_execute=weak_cb(self, "_execute_on_nova"),
            on_stop=weak_cb(self, "_stop_on_nova"),
            on_export=weak_cb(self, "_export_clicked"),
        )
        self._execution_time = ExecutionTimeChip()
        self._path_length = PathLengthChip()
        # The run's progress owns the progress bar while a run lasts.
        self._showing_run_progress = False

        self._pose_action_bar = PoseActionBar(
            on_add=weak_cb(self, "_show_add_command_menu"),
            on_edit=weak_cb(self, "_edit_selected_pose"),
            on_move_to=weak_cb(self, "_move_to_selected_pose"),
            on_bake=weak_cb(self, "_bake_selected_path"),
        )

    def _create_services(self, name: str) -> None:
        self._pose_list = PoseListManager(
            pose_model=self._pose_model,
            get_planning_pose=self._get_planning_pose,
            events=self._events,
            get_nova_tcps=lambda: self._mg_setup.nova_tcps,
            get_insert_index=lambda: self._controller.insert_index(),
        )

        self._ik_manager = IKManager(
            pose_model=self._pose_model,
            get_api_config=self._get_api_configuration,
            get_stream_params=self._get_stream_params,
            get_selected_tcp=lambda: self._mg_setup.selected_tcp,
            get_collision_setup=lambda: self._mg_setup.selected_collision_setup,
            events=self._events,
            get_tcp_for_item=self._get_tcp_for_pose_item,
            get_collision_setups_override=self._mg_setup.collision_setups_override,
        )

        self._planner = PlanningOrchestrator(
            pose_model=self._pose_model,
            get_api_config=self._get_api_configuration,
            get_stream_params=self._get_stream_params,
            get_mg_prim_path=lambda: (
                self._mg_setup.mg_config.prim_path if self._mg_setup.mg_config else None
            ),
            get_selected_tcp=lambda: self._mg_setup.selected_tcp,
            get_settings=self._get_planning_settings,
            events=self._events,
            get_mounting_offset=lambda: _to_xyz(
                self._rendering_settings.mounting_offset
            ),
            get_mounting_rotation=lambda: _to_xyz(
                self._rendering_settings.mounting_rotation
            ),
            get_reference_frame_path=lambda: (
                self._rendering_settings.reference_frame_path
            ),
            on_motion_profile=weak_cb(self, "_show_motion_profile"),
        )
        self._planner.set_skill_name(name)

        self._runner = RoutineRunner(
            get_config=weak_cb(self, "to_config"),
            get_api_configuration=self._get_api_configuration,
            get_stream_parameters=self._get_stream_params,
            on_planned=self._planner.adopt_plan,
            on_changed=weak_cb(self, "refresh_run_controls"),
            fetch_missing_iks=self._ik_manager.fetch_missing_iks,
        )
        self._bake_task: asyncio.Task | None = None
        self._baker = PathBaker(
            pose_model=self._pose_model,
            generated_path_into=self._runner.generated_path_into,
            get_api_configuration=self._get_api_configuration,
            get_stream_parameters=self._get_stream_params,
            get_tcp_for_item=self._get_tcp_for_pose_item,
            get_motion_group_prim_path=lambda: (
                self._mg_setup.mg_config.prim_path if self._mg_setup.mg_config else None
            ),
            on_baked=weak_cb(self, "_adopt_baked_rows"),
            report=self._runner.report,
        )
        # Plan, Load and live update all ask for a plan through this event.
        self._events.plan_requested.connect(weak_cb(self, "_plan_on_nova"))
        self._scrubber = TrajectoryScrubber(
            on_scrub=weak_cb(self, "_show_moment"),
            on_move_robot=weak_cb(self, "_move_robot"),
        )
        self._events.plan_complete.connect(weak_cb(self, "_on_plan_shown"))
        self._events.plan_invalidated.connect(weak_cb(self, "_on_plan_dropped"))

        self._mover = RobotMover(
            get_api_configuration=self._get_api_configuration,
            get_stream_parameters=self._get_stream_params,
        )

    def _create_controller(self) -> None:
        self._preview = CommandRoutinePlannerPreview()

        # Controller owns all coordination logic
        self._controller = CommandRoutinePlannerController(
            events=self._events,
            pose_model=self._pose_model,
            pose_delegate=self._pose_delegate,
            motion_group_setup=self._mg_setup,
            settings=self._settings,
            rendering_settings=self._rendering_settings,
            controls=self._controls,
            execution_time=self._execution_time,
            progress=self._progress,
            preview=self._preview,
            planner=self._planner,
            ik_manager=self._ik_manager,
            mover=self._mover,
            pose_list=self._pose_list,
            on_selection_changed=weak_cb(self, "_forward_selection_changed"),
            rebuild_fn=weak_cb(self, "_rebuild"),
            update_poses_title_fn=weak_cb(self, "_update_poses_section_title"),
            get_planning_pose=self._get_planning_pose,
        )

    @property
    def name(self) -> str:
        return self._name

    @property
    def former_names(self) -> list[str]:
        return list(self._former_names)

    def rename(self, name: str) -> None:
        """Call the routine *name*. An empty or unchanged name keeps the old one.

        The old name is kept, so the next export replaces the dataset routine
        published under it instead of adding a second one.
        """
        name = name.strip()
        if not name or name == self._name:
            return
        former_name = self._name
        self._former_names = [
            known for known in [*self._former_names, former_name] if known != name
        ]
        self._name = name
        self._name_editor.name = name
        if self._on_renamed is not None:
            self._on_renamed(self, former_name)

    @property
    def is_planned(self) -> bool:
        """Whether a trajectory was planned and nothing changed since."""
        return self._planner.trajectory_planned and not self._planner.trajectory_stale

    def _on_posture_picked(self, item: PoseItem, config_index: int) -> None:
        # The plan picks postures too; only this pick is the user's own.
        self._user_edit = True
        self._events.inline_config_changed.emit(item, config_index)

    def take_user_edit(self) -> bool:
        """Whether the user changed something the sync would otherwise take for the
        planner's work, such as a posture picked by hand. Asking resets it."""
        user_edit, self._user_edit = self._user_edit, False
        return user_edit

    def routine_active(self) -> bool:
        """NOVA plans or runs the routine, or a run may still go on."""
        return self._runner.busy or self._runner.running

    def hide_preview(self) -> None:
        """Take down the robot ghost this card shows."""
        self._preview.hide()

    @property
    def path_length_chip(self) -> PathLengthChip:
        """The length of the tool's planned path in the Commands header."""
        return self._path_length

    @property
    def execution_time_chip(self) -> ExecutionTimeChip:
        """The routine's expected execution time in the Commands header."""
        return self._execution_time

    def _build_commands_header(self, _section: CollapsibleSection) -> None:
        # The command list is inset by TABLE_PADDING inside the section; the same
        # inset here ends the chip where the rows end.
        with ui.HStack(width=0, spacing=0):
            self._path_length.build()
            ui.Spacer(width=SPACING_MD)
            self._execution_time.build()
            ui.Spacer(width=TABLE_PADDING)

    def set_routine_path(self, prim_path: str) -> None:
        """Name the curve after the routine's prim: two routines may share a name, but
        never a prim. A plan drawn under the old name is drawn again."""
        name = Sdf.Path(prim_path).name
        renamed = self._planner.skill_name not in ("", name)
        self._planner.set_skill_name(name)
        if renamed:
            self._controller.redraw_trajectory()

    def set_export_enabled(self, enabled: bool) -> None:
        self._controls.set_export_enabled(enabled)

    @property
    def pose_model(self) -> PoseModel:
        return self._pose_model

    @property
    def tree_view(self) -> ui.TreeView | None:
        return self._tree_view

    @property
    def selected_tcp(self) -> str | None:
        return self._mg_setup.selected_tcp

    def refresh_all(self) -> None:
        """Refetch this skill's NOVA data and redraw its trajectory (header refresh)."""
        self._controller.refresh_all()

    def plan(self) -> None:
        """Plan the routine on NOVA, as the Plan button does."""
        self._events.plan_requested.emit()

    def refresh_run_controls(self) -> None:
        """Follow the runner; Execute also goes off once the routine changed."""
        self._controller.refresh_pose_actions()
        self._controls.set_run_state(
            self._runner.can_plan(),
            self._runner.can_execute(),
            self._runner.running,
            self._runner.status,
            routines_api_available(),
            self._runner.status_kind,
        )
        self._show_run_progress(self._runner.progress)
        # The robot is NOVA's while it plans or runs.
        self._scrubber.set_robot_movable(
            self._runner.robot_placeable and not self._runner.busy
        )

    def _show_run_progress(self, progress: float | None) -> None:
        """The run's progress in the card's bar; the bar goes when it ends."""
        if progress is not None:
            if self._progress.visible:
                self._progress.update(progress)
            else:
                self._progress.show(progress)
            self._showing_run_progress = True
        elif self._showing_run_progress:
            self._progress.hide()
            self._showing_run_progress = False

    def _on_plan_shown(self, joint_trajectory: PlannedJoints | None) -> None:
        self._scrubber.set_trajectory(joint_trajectory)

    def _on_plan_dropped(self) -> None:
        self._scrubber.set_trajectory(None)

    def _show_moment(self, joint_positions: list[float]) -> None:
        """The robot ghost where the planned motion is at the slider's time."""
        self._controller.show_preview(joint_positions)

    def _show_motion_profile(self, profile: MotionProfile | None) -> None:
        self._motion_profile_panel.update(profile)
        self._path_length.show(
            profile.distance[-1][1]
            if profile is not None and profile.distance
            else None
        )
        self._rendering_settings.set_legend_top_speed(
            profile.color_top_speed if profile is not None else None
        )
        # The slider runs along the tool's path, as the Distance plot shows it.
        self._scrubber.set_path(profile.distance if profile is not None else None)

    def _move_robot(self, joint_positions: list[float]) -> None:
        """The robot itself where the planned motion is at the slider's time; the
        ghost goes, so the two never stand side by side."""
        self._controller.hide_preview()
        self._runner.place_robot(joint_positions)

    def _plan_on_nova(self) -> None:
        self._runner.plan()

    def _execute_on_nova(self) -> None:
        self._runner.execute()

    def _stop_on_nova(self) -> None:
        self._runner.stop()

    def get_api_context(self):
        """Return (ApiConfiguration, cell) if a motion group is connected, else None."""
        api_config = self._mg_setup.get_api_configuration()
        mg = self._mg_setup.mg_config
        if not api_config or not mg:
            return None
        stream = getattr(mg, "motion_stream_configuration", None)
        return (api_config, stream.cell) if stream is not None else None

    @property
    def start_joint_position(self) -> list[float] | None:
        items = self._pose_model.motions
        if items and items[0].selected_joint_config:
            return items[0].selected_joint_config
        return None

    def build(self, parent_frame: ui.Frame) -> None:
        self._frame = parent_frame
        self._rebuild()

    def set_visible(self, visible: bool) -> None:
        if visible == self._widget_visible:
            return
        self._widget_visible = visible

    def select_by_prim_path(self, prim_path: str) -> bool:
        return self._controller.select_by_prim_path(prim_path)

    def clear_selection(self) -> None:
        self._controller.clear_selection()

    def _on_prim_dropped(self, prim_path: str, index: int) -> None:
        """Add a prim dragged in from the stage as a waypoint at the drop position.

        Only a reference is stored: the pose is read from the prim now and re-read
        whenever the stage changes it, so moving the prim moves the waypoint.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            carb.log_warn(f"Dropped prim '{prim_path}' is not on the stage.")
            return
        try:
            pose = self._get_planning_pose(prim_path, stage)
        except POSE_READ_ERRORS as exc:
            carb.log_warn(f"Dropped prim '{prim_path}' has no readable pose: {exc}")
            return
        item = self._pose_model.add_pose(
            prim_path=prim_path, name=prim.GetName(), pose=pose
        )
        position = self._pose_model.get_item_index(item)
        if position >= 0 and index != position:
            self._pose_model.move_item(item, index)
        self._controller.setup_watcher_for_prim(prim_path)
        self._events.poses_reordered.emit(item)
        self._rebuild()

    def _command_count_text(self) -> str:
        return f"Command lines: {len(self._pose_model.items)}"

    def _show_add_command_menu(self) -> None:
        """A motion opens the pose picker; the other types open their dialog."""
        self._add_command_menu = ui.Menu("Add command", style=MENU_STYLE)
        with self._add_command_menu:
            ui.MenuItem(
                COMMAND_LABELS["motion_command"],
                triggered_fn=weak_cb(self, "_pick_poses"),
            )
            ui.Separator()
            for command_type, model in OVERLAY_COMMAND_TYPES.items():
                ui.MenuItem(
                    COMMAND_LABELS.get(command_type, command_type),
                    triggered_fn=weak_cb(
                        self, "_add_overlay_command", command_type, model
                    ),
                )
        self._add_command_menu.show()

    def _add_overlay_command(self, command_type: str, model: type[BaseModel]) -> None:
        """Offer a new overlay for editing, to be inserted after the selected row.

        After the selection rather than at the end because the list is the execution
        order: a gripper close belongs right after the move that reached the part.
        """
        defaults = model().model_dump(exclude={"type"})
        index = self._controller.insert_index()
        self._events.command_add_requested.emit(command_type, defaults, index)

    def _command_from_item(self, item):
        """One list row as its stored command.

        The row order is the execution order, so the list is written out as it stands
        rather than motion commands first and overlays somewhere else.
        """
        if not item.is_motion:
            return OVERLAY_COMMAND_TYPES[item.command_type].model_validate(
                {"type": item.command_type, **item.command_config}
            )
        return PoseConfig(
            prim_path=item.prim_path,
            motion_type=item.motion_type,
            selected_joint_config=item.selected_joint_config,
            joint_configs=item.joint_configs,
            selected_config_idx=item.selected_config_idx,
            kinematic_configurations=kinematic_configurations_to_dicts(
                item.kinematic_configurations
            ),
            selected_kinematic_configuration=(
                item.selected_kinematic_configuration.to_dict()
                if item.selected_kinematic_configuration is not None
                else None
            ),
            is_ghost_object=item.is_ghost_object,
            tcp_name=item.tcp_name,
            blending=item.blending,
            limits_override=item.limits_override,
            collision_setup=item.collision_setup,
            collision_check=item.collision_check,
            payload_name=item.payload_name,
            path_options=item.path_options.model_copy(deep=True),
        )

    @contextmanager
    def one_config_per_sweep(self) -> Iterator[None]:
        """Inside the block to_config() builds the config once and hands it out again.

        The window's sweep asks for it several times per card and edits nothing in
        between; building it copies every IK solution and the planned trajectory.
        """
        self._reuse_config = True
        try:
            yield
        finally:
            self._reuse_config = False
            self._config_of_sweep = None

    def to_config(self) -> CommandRoutinePlannerConfig:
        if not self._reuse_config:
            return self._build_config()
        if self._config_of_sweep is None:
            self._config_of_sweep = self._build_config()
        return self._config_of_sweep

    def _build_config(self) -> CommandRoutinePlannerConfig:
        commands = [self._command_from_item(item) for item in self._pose_model.items]
        for index, command in self._commands_without_prim:
            commands.insert(min(index, len(commands)), command)
        planned_trajectory = None
        jt = self._planner.planned_joint_trajectory
        if jt:
            planned_trajectory = PlannedTrajectoryConfig(
                joint_positions=jt.joint_positions,
                locations=jt.locations,
                times=jt.times or [],
                collision_free=self._mg_setup.selected_collision_setup is not None,
                via_joint_positions=self._planner.planned_via_joint_positions,
            )
        return CommandRoutinePlannerConfig(
            name=self._name,
            robot_prim_path=(
                self._mg_setup.robot_prim.GetPath().pathString
                if self._mg_setup.robot_prim
                else None
            ),
            tcp_name=self._mg_setup.selected_tcp,
            collision_setup=self._mg_setup.selected_collision_setup,
            commands=commands,
            live_update=self._settings.live_update,
            overlay_color=list(self._rendering_settings.overlay_color),
            trajectory_color=list(self._rendering_settings.trajectory_color),
            velocity_coloring=self._rendering_settings.velocity_coloring,
            global_limits=self._settings.global_limits,
            torque_limits=self._settings.torque_limits,
            global_blending=self._settings.global_blending,
            payload_name=self._mg_setup.selected_payload_name,
            routine_collision_setup=self._mg_setup.collision_setup_to_save(),
            segment_collision_setups=self._mg_setup.segment_collision_setups,
            routine_payload=self._mg_setup.payload_to_save(),
            singularity_handling=self._settings.singularity_handling,
            cycle_time=self._settings.cycle_time,
            cf_max_iterations=self._settings.cf_max_iterations,
            cf_step_size=self._settings.cf_step_size,
            collapsed=self._collapsed,
            poses_collapsed=self._poses_collapsed,
            planned_trajectory=planned_trajectory,
            reference_frame_path=self._rendering_settings.reference_frame_path,
            mounting_offset=list(self._rendering_settings.mounting_offset),
            mounting_rotation=list(self._rendering_settings.mounting_rotation),
            former_names=list(self._former_names),
        )

    def apply_config(self, config: CommandRoutinePlannerConfig) -> None:
        self._name = config.name
        self._former_names = list(config.former_names)
        self._name_editor.name = config.name
        self._collapsed = config.collapsed
        self._poses_collapsed = config.poses_collapsed

        self._settings.live_update = config.live_update
        self._rendering_settings.overlay_color = list(config.overlay_color)
        self._rendering_settings.trajectory_color = list(config.trajectory_color)
        self._rendering_settings.velocity_coloring = config.velocity_coloring
        self._settings.global_limits = (
            dict(config.global_limits) if config.global_limits else None
        )
        self._settings.torque_limits = (
            list(config.torque_limits) if config.torque_limits else None
        )
        self._settings.global_blending = config.global_blending
        self._settings.singularity_handling = config.singularity_handling
        self._settings.cycle_time = config.cycle_time
        # The routine's own copies are its defaults; a stored entry of the same
        # name stays listed beside them and is not touched.
        self._mg_setup.set_routine_entries(
            config.routine_collision_setup,
            config.routine_payload,
            config.segment_collision_setups,
        )
        self._mg_setup.set_payload_name(
            routine_entry_label(config.routine_payload.get("name", ""))
            if config.routine_payload
            else config.payload_name
        )
        self._settings.cf_max_iterations = config.cf_max_iterations
        self._settings.cf_step_size = config.cf_step_size

        scene = (
            routine_entry_label(config.routine_collision_setup.name)
            if config.routine_collision_setup
            else config.collision_setup
        )
        self._mg_setup.set_collision_setup(scene)
        self._controller.apply_collision_scene(scene)
        self._rendering_settings.set_reference_frame(config.reference_frame_path)
        self._rendering_settings.set_mounting_offset(config.mounting_offset)
        self._rendering_settings.set_mounting_rotation(config.mounting_rotation)

        robot_resolved = False
        if config.robot_prim_path:
            stage = omni.usd.get_context().get_stage()
            if stage:
                prim = stage.GetPrimAtPath(config.robot_prim_path)
                if prim.IsValid():
                    self._mg_setup.set_robot_prim(prim)
                    robot_resolved = True
        if robot_resolved:
            # Notify the controller of the restored motion group so it refreshes
            # the tree + selectors on the next rebuild without wiping restored
            # state (see CommandRoutinePlannerController.begin_restore).
            self._controller.begin_restore()

        if config.robot_prim_path and not robot_resolved:
            self._warn_about_missing_prims(config.name, "its motion group was")
        if not self._restore_commands(config.commands):
            self._warn_about_missing_prims(
                config.name,
                "some poses are not shown until their prims are back, they were",
            )

        if config.planned_trajectory and config.planned_trajectory.joint_positions:
            pt = config.planned_trajectory
            self._planner.restore_trajectory(
                wb_v2_models.JointTrajectory(
                    joint_positions=pt.joint_positions,
                    locations=pt.locations,
                    times=[*pt.times] if pt.times else [],
                ),
                via_joint_positions=pt.via_joint_positions,
            )

        self._mg_setup.set_pending_tcp(config.tcp_name)

    def _restore_commands(self, commands: list) -> bool:
        """Add a row per command; False when a pose was left out for want of its prim.

        The rows do not wait for the motion group: a card without rows would be
        written back over the routine as soon as the user picks one.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return not commands
        complete = True
        self._commands_without_prim = []
        for index, command in enumerate(commands):
            if not isinstance(command, PoseConfig):
                # Overlays carry no prim; they keep their slot in the list.
                overlay = command.model_dump(exclude={"type"})
                self._pose_model.add_command(command.type, overlay)
                continue
            prim = stage.GetPrimAtPath(command.prim_path)
            if not prim.IsValid():
                complete = False
                self._commands_without_prim.append((index, command))
                continue
            self._restore_pose(command, prim, stage)
        return complete

    def missing_poses_are_back(self) -> bool:
        """Whether a pose prim that was missing when the card was built exists now,
        after an undo or a loaded payload for example."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False
        return any(
            stage.GetPrimAtPath(command.prim_path).IsValid()
            for _index, command in self._commands_without_prim
        )

    def _restore_pose(
        self, pose_config: PoseConfig, prim: Usd.Prim, stage: Usd.Stage
    ) -> None:
        item = self._pose_model.add_pose(
            prim_path=pose_config.prim_path,
            name=prim.GetName(),
            pose=self._get_planning_pose(pose_config.prim_path, stage),
            is_ghost_object=pose_config.is_ghost_object,
        )
        item.motion_type = pose_config.motion_type
        item.set_ik_solutions(
            pose_config.joint_configs,
            kinematic_configurations_from_dicts(pose_config.kinematic_configurations),
        )
        item.selected_config_idx = pose_config.selected_config_idx
        item.tcp_name = pose_config.tcp_name
        item.blending = pose_config.blending
        item.limits_override = pose_config.limits_override
        item.collision_setup = pose_config.collision_setup
        item.collision_check = pose_config.collision_check
        item.payload_name = pose_config.payload_name
        item.path_options = pose_config.path_options.model_copy(deep=True)
        if item.joint_configs:
            item.reachable = True
        self._controller.setup_watcher_for_prim(pose_config.prim_path)
        self._controller.watch_helper_prims(item)

    @staticmethod
    def _warn_about_missing_prims(routine_name: str, what: str) -> None:
        message = f"Loaded '{routine_name}', but {what} not found in the current stage."
        carb.log_warn(message)
        nm.post_notification(
            message, duration=6.0, status=nm.NotificationStatus.WARNING
        )

    def _watch_stage_edits(self) -> Tf.Listener | None:
        """Subscribe to USD object changes of the open stage; None without one."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return None
        return Tf.Notice.Register(
            Usd.Notice.ObjectsChanged, self._on_objects_changed, stage
        )

    def _on_objects_changed(
        self, notice: Usd.Notice.ObjectsChanged, _stage: Usd.Stage
    ) -> None:
        """Hand every listed pose a stage edit moved to the controller, which reads
        it again and resets its IK; a pose updated here would look unchanged there.

        A transform arrives as a property path such as ``/World/p0.xformOp:translate``,
        so prims are compared, and a moved parent moves the poses below it.
        """
        changed = [*notice.GetChangedInfoOnlyPaths(), *notice.GetResyncedPaths()]
        if not changed:
            return
        pose_paths = [
            item.prim_path for item in self._pose_model.items if item.prim_path
        ]
        for prim_path in poses_moved_by(changed, pose_paths):
            self._controller.pose_prim_changed(prim_path)

    def destroy(self) -> None:
        self._objects_changed_sub = None
        if self._bake_task is not None:
            self._bake_task.cancel()
            self._bake_task = None
        self._runner.destroy()
        self._controller.destroy()
        self._preview.hide()
        self._preview.destroy()
        self._ik_manager.destroy()
        self._planner.destroy()
        self._mover.destroy()
        self._pose_model.clear()
        self._tree_view = None
        self._frame = None
        self._skill_section = None

    def _forward_selection_changed(self, item: PoseItem | None) -> None:
        self._on_selection_changed(self, item)

    def _rebuild(self) -> None:
        if self._frame is None:
            return
        if self._mg_setup.selected_tcp:
            self._mg_setup.set_pending_tcp(self._mg_setup.selected_tcp)

        prev_state = (
            self._progress.visible,
            self._progress.value,
            self._progress.hint_text,
            self._progress.hint_visible,
        )

        self._frame.clear()
        with self._frame:
            with ui.VStack(spacing=0, height=0, style=TOOLTIP_STYLE):
                # One card for the header and the body; the sections inside lay
                # their own lighter overlay on it.
                # The name is drawn by the leading builder, where a click renames
                # the routine; a click on the section title folds the card.
                self._skill_section = CollapsibleSection(
                    title="",
                    collapsed=self._collapsed,
                    header_color=NOVAColor.BACKGROUND_ELEVATION_2,
                    build_leading_fn=weak_cb(self, "_build_routine_name"),
                    build_header_fn=weak_cb(self, "_build_header_buttons"),
                    on_collapsed_changed=weak_cb(self, "_on_collapsed_changed"),
                    card_padding=CARD_PADDING,
                    arrow_size=_ROUTINE_ARROW_SIZE,
                    margin=0,
                )
                with self._skill_section.body:
                    self._build_body()

        self._progress.restore_state(*prev_state)

        self._controller.tree_view = self._tree_view
        self._controller.pose_action_bar = self._pose_action_bar
        self._controller.can_bake = self._baker.can_bake
        self._controller.routine_active = weak_cb(self, "routine_active")
        self._controller.on_rebuild()

    def _build_routine_name(self, _section: CollapsibleSection) -> None:
        ui.Label(
            "Routine:",
            width=0,
            alignment=ui.Alignment.LEFT_CENTER,
            style=_ROUTINE_PREFIX_STYLE,
        )
        self._name_editor.build()

    def _build_header_buttons(self, section: CollapsibleSection) -> None:
        with ui.VStack(width=0, height=_ROUTINE_HEADER_HEIGHT):
            ui.Spacer()
            IconButton(
                icon="close.svg",
                tooltip="Delete the routine from the stage. Undo brings it back.",
                clicked_fn=weak_cb(self, "_delete_self"),
            )
            ui.Spacer()

    def _delete_self(self) -> None:
        self._on_delete(self)

    def _build_body(self) -> None:
        with ui.VStack(spacing=CARD_GAP, height=0):
            general_section = CollapsibleSection(
                "General Settings",
                collapsed=self._general_collapsed,
                on_collapsed_changed=weak_cb(self, "_on_general_collapsed_changed"),
                **_SECTION_LOOK,
            )
            with general_section.body:
                with ui.VStack(spacing=ROW_GAP, height=0):
                    self._mg_setup.build()

            self._poses_section = CollapsibleSection(
                title="Commands",
                # The count covers waits and I/O writes as well as waypoints: it is
                # how many steps will run.
                subtitle=self._command_count_text(),
                collapsed=self._poses_collapsed,
                on_collapsed_changed=weak_cb(self, "_on_poses_collapsed_changed"),
                # On the right of the header, so it shows with the list collapsed.
                build_header_fn=weak_cb(self, "_build_commands_header"),
                **_SECTION_LOOK,
            )
            with self._poses_section.body:
                self._build_command_table()

            self._motion_profile_panel.build()
            self._settings.build()
            self._rendering_settings.build()
            with ui.VStack(spacing=0, height=0):
                self._controls.build(
                    live_update_widget_fn=self._build_live_update_controls,
                    leading_widget_fn=self._scrubber.build,
                )
                self._progress.build()

    def _build_command_table(self) -> None:
        """The commands in a padded table, a divider, then the action bar."""
        ui.Spacer(height=TABLE_PADDING - ROW_GAP // 2)
        with ui.HStack(height=0):
            ui.Spacer(width=TABLE_PADDING)
            self._tree_view = ui.TreeView(
                self._pose_model,
                delegate=self._pose_delegate,
                root_visible=False,
                header_visible=False,
                height=0,
                columns_resizable=False,
                drop_between_items=True,
                selection_changed_fn=weak_cb(
                    self._controller, "on_tree_selection_changed"
                ),
                column_widths=pose_tree_column_widths(self._pose_model.items),
                min_column_widths=pose_tree_min_column_widths(self._pose_model.items),
                style=COMMAND_TABLE_STYLE,
            )
            ui.Spacer(width=TABLE_PADDING)
        ui.Spacer(height=TABLE_PADDING - ROW_GAP // 2 + ROW_GAP)
        with ui.VStack(height=DIVIDER_HEIGHT):
            ui.Spacer()
            section_divider(inset=0)
            ui.Spacer()
        ui.Spacer(height=ROW_GAP)
        self._pose_action_bar.build(
            build_leading_fn=weak_cb(self, "_build_edit_list_button")
        )

    def _export_clicked(self) -> None:
        if self._on_export is not None:
            self._on_export(self)

    def _build_live_update_controls(self) -> None:
        """Build live-update link/unlink toggle, called inside the controls row."""
        active = self._settings.live_update
        self._live_update_btn = ui.Button(
            "",
            width=LARGE_BUTTON_HEIGHT,
            height=ui.Fraction(1),
            image_url=get_icon("link.svg" if active else "unlink.svg"),
            tooltip_fn=lambda: build_tooltip(
                "Apply changes automatically: re-plan when poses are moved."
            ),
            clicked_fn=weak_cb(self, "_toggle_live_update"),
            style=LARGE_PRIMARY_BUTTON_STYLE
            if active
            else LARGE_SECONDARY_BUTTON_STYLE,
        )

    def _toggle_live_update(self) -> None:
        self._on_live_update_toggled(not self._settings.live_update)

    def _on_live_update_toggled(self, enabled: bool) -> None:
        self._settings.set_live_update(enabled)
        if self._live_update_btn:
            self._live_update_btn.image_url = get_icon(
                "link.svg" if enabled else "unlink.svg"
            )
            self._live_update_btn.set_style(
                LARGE_PRIMARY_BUTTON_STYLE if enabled else LARGE_SECONDARY_BUTTON_STYLE
            )

    def _get_api_configuration(self) -> ApiConfiguration | None:
        return self._mg_setup.get_api_configuration()

    def _get_tcp_for_pose_item(self, item: PoseItem) -> str | None:
        if item.tcp_name:
            return item.tcp_name
        matched = self._ghost_tcp(item) if item.is_ghost_object else None
        if not matched:
            return self._mg_setup.selected_tcp
        # Remembered on the row, so the next lookup skips the stage.
        item.tcp_name = matched
        return matched

    def _ghost_tcp(self, item: PoseItem) -> str | None:
        nova_tcps = self._mg_setup.nova_tcps
        stage = omni.usd.get_context().get_stage()
        if not nova_tcps or not stage:
            return None
        prim = stage.GetPrimAtPath(item.prim_path)
        if not prim or not prim.IsValid():
            return None
        return make_ghost_tcp_matcher(prim)(nova_tcps)

    def _get_stream_params(self) -> tuple[str, str, str] | None:
        mg = self._mg_setup.mg_config
        if not mg:
            return None
        msc = mg.motion_stream_configuration
        return msc.cell, msc.controller, msc.motion_group

    def _get_planning_settings(self) -> dict:
        # The effective TCP limits (robot values under the overrides) also feed
        # the motion profile's reference lines and the velocity coloring.
        limits = self._settings.effective_global_limits()
        return {
            "tcp_velocity": limits.get("velocity"),
            "tcp_acceleration": limits.get("acceleration"),
            "global_limits": self._settings.global_limits,
            "global_blending": self._settings.global_blending,
            "payload_name": self._mg_setup.selected_payload_name,
            "singularity_handling": self._settings.singularity_handling,
            "cycle_time": self._settings.cycle_time,
            "cf_max_iterations": self._settings.cf_max_iterations,
            "cf_step_size": self._settings.cf_step_size,
            "velocity_coloring": self._rendering_settings.velocity_coloring,
        }

    def _get_planning_pose(
        self, prim_path: str, stage: Usd.Stage | None = None
    ) -> WSPose:
        """World pose of a target prim (mm plus rotation vector).

        Planning and IK requests carry world-frame poses plus the mounting,
        so a target is simply the prim's world transform. That stays correct
        when the robot base moves; only the IK cached for it goes stale.
        """
        if stage is None:
            stage = omni.usd.get_context().get_stage()
        pose = PrimUtils.get_prim_pose(
            prim_path=prim_path,
            coordinate_system="world",
            rotation_type="cartesian",
            stage=stage,
        )
        if not isinstance(pose, WSPose):
            raise ValueError(f"Prim {prim_path} returned a non-rotation-vector pose")
        return pose

    def _build_edit_list_button(self) -> None:
        self._edit_mode_btn = ui.Button(
            "Done" if self._controller.edit_mode else "Edit list",
            width=0,
            height=CONTROL_HEIGHT,
            tooltip_fn=lambda: build_tooltip(
                "Toggle edit mode (reorder, hide, delete)"
            ),
            clicked_fn=weak_cb(self, "_toggle_edit_mode"),
            style=SECONDARY_BUTTON_STYLE,
        )

    def _on_collapsed_changed(self, collapsed: bool) -> None:
        self._collapsed = collapsed

    def _on_general_collapsed_changed(self, collapsed: bool) -> None:
        self._general_collapsed = collapsed

    def _on_poses_collapsed_changed(self, collapsed: bool) -> None:
        self._poses_collapsed = collapsed

    def _toggle_edit_mode(self) -> None:
        self._controller.edit_mode = not self._controller.edit_mode
        self._pose_delegate.edit_mode = self._controller.edit_mode
        self._pose_model.edit_mode = self._controller.edit_mode
        if self._edit_mode_btn:
            self._edit_mode_btn.text = (
                "Done" if self._controller.edit_mode else "Edit list"
            )
        self._controller.refresh_tree_view()

    def _pick_poses(self) -> None:
        self._pose_list.pick_poses()

    def _edit_selected_pose(self) -> None:
        item = self._controller.selected_pose_item
        if item is not None:
            self._events.pose_settings_clicked.emit(item)

    def _bake_selected_path(self) -> None:
        item = self._controller.selected_pose_item
        if item is None:
            return
        if self._bake_task is not None and not self._bake_task.done():
            return
        self._bake_task = run_coroutine(self._baker.bake(item))

    def _adopt_baked_rows(self, rows: list[PoseItem]) -> None:
        self._controller.adopt_baked_rows(rows)

    def _move_to_selected_pose(self) -> None:
        item = self._controller.selected_pose_item
        if item is not None:
            self._events.go_to_requested.emit(item)

    def _update_poses_section_title(self) -> None:
        if self._poses_section:
            self._poses_section.subtitle = self._command_count_text()

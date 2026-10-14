import asyncio
import carb.events
import carb.settings
from typing import Any, Callable, cast
import weakref
from attr import dataclass
from pxr import Usd
import omni.kit.actions.core
import omni.ui as ui
import omni.kit.app
import omni.kit.viewport.utility
from wandelbots.omni.constants import EXTENSION_ID, EXTENSION_WINDOW_MENU_ROOT
from wandelbots.omni.instances.events import (
    subscribe_to_motion_group_connection_changed,
    push_open_instances_panel,
)
from .widgets.ghost_object_selector import GhostObjectSelector
from omni.kit.async_engine import run_coroutine
import omni.kit.menu.utils
from wandelbots.omni.utils.teaching import (
    CARB_SETTINGS_PREFIX,
    GhostObjectUtils,
    GhostObject,
    make_ghost_tcp_matcher,
)
from wandelbots.omni.utils.kinematics import (
    fetch_joint_configs_for_pose,
    InverseKinematicsResult,
    kinematic_configuration_label,
    resolve_configured_joint_position,
)
from wandelbots.omni.utils.teaching import PreferredConfiguration
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.teaching.ghost_teaching_follow_service import (
    GhostTeachingFollowService,
)

from wandelbots.omni.manipulators import (
    MotionStreamConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.manipulators.utils import get_link_0_from_motion_group_prim
import omni.kit.notification_manager as nm
import omni.usd
from wandelbots.omni.ui.widgets import TcpSelector
from wandelbots.omni.ui.utils import get_icon, weak_cb
from wandelbots.omni.ui.colors import NOVAColor
from .widgets.ghost_teaching_settings_window import (
    GhostTeachingSettingsWindow,
    SettingsModel,
    apply_ghost_teaching_carb_settings,
    load_ghost_teaching_carb_settings,
    save_ghost_teaching_carb_settings,
)
from .widgets.move_to_button import MoveToButton, MoveToExecuteSettings
import wandelbots_api_client.v2.models as wb_models
import wandelbots.omni.ui.tool.planner_utils as planner_utils
from .utils import GhostObjectsSubscription
from .widgets.joint_config_selector import JointConfigSelector
import wandelbots.omni.ui.overlay as overlay

WINDOW_MENU_ROOT = "Tools"


class GhostTeachingToolBar:
    def __init__(self):
        self._tool_bar: ui.ToolBar = None
        self._ghost_objects: dict[str, GhostObject] = {}
        self._motion_group_prim: Usd.Prim = None
        self._selected_ghost_object: GhostObject | None = None
        self._move_to_settings: MoveToExecuteSettings | None = None
        self._move_to_button: MoveToButton | None = None
        self._settings_model: SettingsModel = load_ghost_teaching_carb_settings()
        self._settings_window: GhostTeachingSettingsWindow | None = None
        self._tcp_selector: TcpSelector | None = None
        self._ghost_object_selector: GhostObjectSelector | None = None
        self._deferred_build_task: asyncio.Task | None = None
        self._connectivity_check_task: asyncio.Task | None = None
        self._motion_group_reachable: bool | None = None
        self._follow_button: ui.Button = None
        self._joint_config_selector: JointConfigSelector | None = None
        self._selected_ghost_object_path: str | None = None
        self._ghost_objects_subscription: GhostObjectsSubscription = (
            GhostObjectsSubscription(
                ghost_object_changed_fn=weak_cb(self, "_ghost_object_changed_fn")
            )
        )

        self._tcp_selection_cache: dict[
            str, str
        ] = {}  # "motion_group_prim_path": "tcp_name"
        self._follow_service: GhostTeachingFollowService | None = None
        self._follow_button_model: ui.SimpleBoolModel = ui.SimpleBoolModel(False)

        self._stage_event_subscription = (
            cast(
                omni.usd.UsdContext,
                omni.usd.get_context(),
            )
            .get_stage_event_stream()
            .create_subscription_to_pop(
                lambda event, weak_self=weakref.proxy(self): weak_self._on_stage_event(
                    event
                ),
                name="ghost_teaching_stage_event",
            )
        )

        self._motion_group_connection_sub = (
            subscribe_to_motion_group_connection_changed(
                lambda payload, weak_self=weakref.ref(self): (
                    weak_self()._on_motion_group_connection_changed(payload)
                    if weak_self()
                    else None
                )
            )
        )

        self._settings_model.property_changed_fn = weak_cb(
            self, "_on_settings_property_changed"
        )

        # The Preferences page writes carb directly. Without this the next move
        # would use the old model, and the next save would write it back.
        # One flag for both directions: carb fires synchronously for every
        # key a save writes, changed or not.
        self._syncing_carb_settings = False
        self._carb_settings_sub = (
            carb.settings.get_settings().subscribe_to_tree_change_events(
                CARB_SETTINGS_PREFIX,
                lambda _tree, _changed, _event, weak_self=weakref.ref(self): (
                    weak_self()._on_carb_settings_changed() if weak_self() else None
                ),
            )
        )

        # Select the motion group if a ghost object is already selected in the scene while this windows is being build
        self._select_motion_group_from_stage_selection()

    def __del__(self):
        carb.log_verbose("Destroying GhostTeachingToolBar")

    def _build_ui(self):
        if self._tool_bar is None:
            carb.log_verbose("GhostTeachingToolBar is already destroyed")
            return
        motion_group_config = (
            get_motion_group_configuration_from_prim(self._motion_group_prim)
            if self._motion_group_prim
            else None
        )
        stream_config = (
            motion_group_config.motion_stream_configuration
            if motion_group_config is not None
            else None
        )

        with self._tool_bar.frame:
            with ui.ScrollingFrame(
                height=ui.Pixel(25),
                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
            ):
                with ui.HStack(spacing=4):
                    if self._motion_group_prim is not None and stream_config is None:
                        ui.Spacer(width=ui.Pixel(10))
                        ui.Label(
                            self._motion_group_prim.GetPath().pathString,
                            style={"color": NOVAColor.TEXT_SECONDARY.color},
                        )
                        ui.Label(
                            "Robot not configured",
                            style={"color": NOVAColor.TEXT_SECONDARY.color},
                        )
                        ui.Spacer(width=ui.Fraction(1))
                        ui.Button(
                            "Open connector",
                            clicked_fn=push_open_instances_panel,
                            width=ui.Pixel(110),
                            height=ui.Fraction(1),
                            style={
                                "margin": 0,
                                "background_color": NOVAColor.PRIMARY_MAIN.color,
                                "color": NOVAColor.PRIMARY_CONTRAST_TEXT.color,
                                ":hovered": {
                                    "background_color": NOVAColor.PRIMARY_LIGHT.color,
                                },
                            },
                        )
                        return
                    if stream_config is None:
                        ui.Label("Select a ghost object from the scene", height=30)
                        return

                    ui.Spacer(width=ui.Pixel(10))
                    ui.Label(
                        f"{stream_config.cell}/{stream_config.motion_group}",
                        style={"color": NOVAColor.TEXT_SECONDARY.color},
                    )

                    if self._motion_group_reachable is None:
                        ui.Label(
                            "Checking connection...",
                            style={"color": NOVAColor.TEXT_SECONDARY.color},
                        )
                        return
                    if not self._motion_group_reachable:
                        ui.Label(
                            "Not connected",
                            style={"color": NOVAColor.TEXT_SECONDARY.color},
                        )
                        ui.Spacer(width=ui.Fraction(1))
                        ui.Button(
                            "Open connector",
                            clicked_fn=push_open_instances_panel,
                            width=ui.Pixel(110),
                            height=ui.Fraction(1),
                            style={
                                "margin": 0,
                                "background_color": NOVAColor.PRIMARY_MAIN.color,
                                "color": NOVAColor.PRIMARY_CONTRAST_TEXT.color,
                                ":hovered": {
                                    "background_color": NOVAColor.PRIMARY_LIGHT.color,
                                },
                            },
                        )
                        return

                    ui.Spacer(width=ui.Fraction(1))

                    with ui.HStack(width=ui.Pixel(200)):
                        selected_ghost = (
                            self._selected_ghost_object
                            or GhostObjectUtils.get_selected_ghost_object_from_scene(
                                self._ghost_objects
                            )
                        )
                        ghost_prim_path = (
                            selected_ghost.prim_path if selected_ghost else None
                        )
                        cached_tcp = (
                            self._tcp_selection_cache.get(ghost_prim_path)
                            if ghost_prim_path
                            else None
                        )

                        def cache_tcp_selection(
                            tcp_name: str,
                            obj: GhostTeachingToolBar = weakref.proxy(self),
                            path: str | None = ghost_prim_path,
                        ) -> None:
                            if path is not None:
                                obj._tcp_selection_cache[path] = tcp_name
                            ghost_overlay = overlay.get_overlay_registry().get_overlay(
                                overlay.GHOST_TEACHING_OVERLAY_NAME
                            )
                            if isinstance(ghost_overlay, overlay.GhostTeachingOverlay):
                                run_coroutine(ghost_overlay.update_tcp_offset(tcp_name))

                        if cached_tcp is not None:
                            self._tcp_selector = TcpSelector(
                                api_configuration=stream_config.get_api_configuration(),
                                cell=stream_config.cell,
                                controller=stream_config.controller,
                                motion_group=stream_config.motion_group,
                                selected_tcp=cached_tcp,
                                tcp_changed_fn=cache_tcp_selection,
                            )
                        else:
                            ghost_stage = omni.usd.get_context().get_stage()
                            ghost_prim = (
                                ghost_stage.GetPrimAtPath(ghost_prim_path)
                                if ghost_prim_path
                                else None
                            )
                            matcher = (
                                make_ghost_tcp_matcher(ghost_prim)
                                if ghost_prim and ghost_prim.IsValid()
                                else None
                            )
                            self._tcp_selector = TcpSelector(
                                api_configuration=stream_config.get_api_configuration(),
                                cell=stream_config.cell,
                                controller=stream_config.controller,
                                motion_group=stream_config.motion_group,
                                tcp_matcher=matcher,
                                fallback_tcp="flange",
                                tcp_changed_fn=cache_tcp_selection,
                            )

                    # Refresh ghost objects in case it moved

                    if len(self._ghost_objects) > 0:

                        def ghost_object_changed_fn(
                            ghost_object: GhostObject,
                            obj: GhostTeachingToolBar = weakref.proxy(self),
                        ) -> None:
                            obj._assign_ghost_object(ghost_object)

                        with ui.VStack(width=ui.Pixel(300)):
                            self._ghost_object_selector = GhostObjectSelector(
                                list(self._ghost_objects.values()),
                                GhostObjectUtils.get_selected_ghost_object_from_scene(
                                    self._ghost_objects
                                ),
                                ghost_object_changed_fn=ghost_object_changed_fn,
                                can_select_in_scene=self._settings_model.select_ghost_object_in_scene,
                                can_select_from_scene=True,
                            )

                    # Joint config selector
                    selected_ghost = (
                        GhostObjectUtils.get_selected_ghost_object_from_scene(
                            self._ghost_objects
                        )
                    )
                    if selected_ghost:
                        stage = omni.usd.get_context().get_stage()
                        ghost_prim = stage.GetPrimAtPath(selected_ghost.prim_path)
                        if ghost_prim and ghost_prim.IsValid():
                            ghost_overlay = overlay.get_overlay_registry().get_overlay(
                                overlay.GHOST_TEACHING_OVERLAY_NAME
                            )
                            # Lines keep the start configuration, so the selector
                            # only applies to point-to-point commands.
                            with ui.HStack(
                                width=ui.Pixel(200),
                                visible=self.settings.motion_command
                                in ("joint_p2p", "cartesian_p2p"),
                            ):
                                self._joint_config_selector = JointConfigSelector(
                                    ghost_object_prim=ghost_prim,
                                    initial_joint_configs=[],
                                    initial_joint_limits=[],
                                )
                            if isinstance(ghost_overlay, overlay.GhostTeachingOverlay):
                                ghost_overlay.joint_configs_changed_fn = (
                                    self._joint_config_selector.update_joint_configs
                                )
                                if ghost_overlay.cached_joints:
                                    self._joint_config_selector.update_joint_configs(
                                        InverseKinematicsResult(
                                            joint_configs=ghost_overlay.cached_joints,
                                            joint_limits=ghost_overlay.cached_joint_limits,
                                            kinematic_configurations=(
                                                ghost_overlay.cached_kinematic_configurations
                                            ),
                                        )
                                    )
                                elif ghost_overlay.is_loading:
                                    self._joint_config_selector.set_loading()

                    # Recreating the button would lead to losing the move to task and blocking the motion group control so we recycle the existing one
                    if self._move_to_button is None:
                        self._move_to_button = MoveToButton(
                            configure_execution_fn=weak_cb(
                                self, "_get_planning_configuration"
                            ),
                        )
                    else:
                        self._move_to_button._build_ui()

                    # Disable move_to_button when following is active
                    self._move_to_button.enabled = not self._follow_button_model.as_bool

                    # Follow button
                    self._follow_button = ui.Button(
                        image_url=get_icon(
                            "link.svg"
                            if self._follow_button_model.as_bool
                            else "unlink.svg"
                        ),
                        width=ui.Pixel(30),
                        height=ui.Fraction(1),
                        clicked_fn=lambda obj=weakref.proxy(self): obj._toggle_follow(),
                        style={
                            "margin": 0,
                            "color": NOVAColor.PRIMARY_CONTRAST_TEXT.color
                            if self._follow_button_model.as_bool
                            else NOVAColor.TEXT_PRIMARY.color,
                            "background_color": NOVAColor.PRIMARY_MAIN.color
                            if self._follow_button_model.as_bool
                            else NOVAColor.BACKGROUND_PAPER.color,
                            ":hovered": {
                                "background_color": NOVAColor.PRIMARY_LIGHT.color
                                if self._follow_button_model.as_bool
                                else NOVAColor.BACKGROUND_DEFAULT.color
                            },
                        },
                    )

                    ui.Button(
                        image_url=get_icon("settings.svg"),
                        width=ui.Pixel(30),
                        height=ui.Fraction(1),
                        mouse_pressed_fn=lambda x, y, button, modifier, obj=weakref.proxy(self): (
                            obj._on_settings_button_mouse_pressed(
                                x, y, button, modifier
                            )
                        ),
                        style={
                            "margin": 0,
                            "background_color": "transparent",
                            "color": NOVAColor.PRIMARY_CONTRAST_TEXT.color,
                            ":hovered": {
                                "background_color": NOVAColor.BACKGROUND_PAPER.color
                            },
                        },
                    )

    def _deferred_build_ui(self):
        async def _build_ui_async():
            await omni.kit.app.get_app().next_update_async()
            self._build_ui()

        if self._deferred_build_task and not self._deferred_build_task.done():
            self._deferred_build_task.cancel()
        self._deferred_build_task = asyncio.ensure_future(_build_ui_async())

    def _on_settings_button_mouse_pressed(
        self, x: float, y: float, button: int, modifier: int
    ) -> None:
        if self._settings_window is None:
            return
        self._settings_window.show(x, y)

    def _assign_ghost_object(self, ghost_object: GhostObject) -> None:
        self._selected_ghost_object = ghost_object
        stage: Usd.Stage = omni.usd.get_context().get_stage()

        # If following is active, we'll restart it with the new target after UI rebuild
        was_following = self._follow_button_model.as_bool

        self._assign_motion_group_prim(
            stage.GetPrimAtPath(ghost_object.robot_prim_path)
        )
        self._deferred_build_ui()

        # Log the target change if following
        if was_following:
            carb.log_info(f"Follow mode: switching target to {ghost_object.prim_path}")

    def _toggle_follow(self):
        """Toggle follow button state."""
        new_state = not self._follow_button_model.as_bool
        self._follow_button_model.set_value(new_state)
        if new_state:
            self._start_follow_service()
        else:
            self._stop_follow_service()

        # Update button appearance directly
        if self._follow_button:
            self._follow_button.image_url = get_icon(
                "link.svg" if new_state else "unlink.svg"
            )
            self._follow_button.set_style(
                {
                    "margin": 0,
                    "color": NOVAColor.PRIMARY_CONTRAST_TEXT.color
                    if self._follow_button_model.as_bool
                    else NOVAColor.TEXT_PRIMARY.color,
                    "background_color": NOVAColor.PRIMARY_MAIN.color
                    if self._follow_button_model.as_bool
                    else NOVAColor.BACKGROUND_PAPER.color,
                    ":hovered": {
                        "background_color": NOVAColor.PRIMARY_LIGHT.color
                        if self._follow_button_model.as_bool
                        else NOVAColor.BACKGROUND_DEFAULT.color
                    },
                },
            )

        # Update move_to_button enabled state and text
        if self._move_to_button:
            self._move_to_button.enabled = not new_state
            self._move_to_button.is_following = new_state

    def _on_follow_toggled(self, model: ui.SimpleBoolModel) -> None:
        """Handle follow button toggle."""
        if model.as_bool:
            self._start_follow_service()
        else:
            self._stop_follow_service()

    def _start_follow_service(self):
        """Start the follow service for the selected ghost object."""
        self._selected_ghost_object = (
            GhostObjectUtils.get_selected_ghost_object_from_scene(self._ghost_objects)
        )
        if not self._selected_ghost_object:
            carb.log_warn("No ghost object selected for follow")
            self._follow_button_model.set_value(False)
            return

        self._stop_follow_service()
        self._follow_service = GhostTeachingFollowService(
            prim_path=self._selected_ghost_object.prim_path,
            configure_execution_fn=weak_cb(self, "_get_planning_configuration"),
            delay_seconds=0.1,
        )
        self._follow_service.start()
        carb.log_info(
            f"Started follow service for {self._selected_ghost_object.prim_path}"
        )

    def _stop_follow_service(self):
        """Stop and cleanup the follow service."""
        if self._follow_service:
            self._follow_service.destroy()
            self._follow_service = None
            carb.log_info("Stopped follow service")

    def _get_planning_configuration(self) -> MoveToExecuteSettings | None:
        motion_group = get_motion_group_configuration_from_prim(self._motion_group_prim)
        carb.log_info(
            f"Get motion group from {self._motion_group_prim} with {motion_group}"
        )
        if motion_group is None:
            nm.post_notification(
                f"Ghost object robot {self._motion_group_prim} has no motion group configured",
                duration=5.0,
            )
            return None

        motion_stream_configuration = motion_group.motion_stream_configuration

        self._refresh_ghost_objects()
        selected_ghost_object = GhostObjectUtils.get_selected_ghost_object_from_scene(
            self._ghost_objects
        )
        if selected_ghost_object is None:
            carb.log_error("No ghost object selected, nothing to move to")
            return None

        self._selected_ghost_object_path = selected_ghost_object.prim_path
        if self._selected_ghost_object_path not in self._ghost_objects:
            carb.log_error(
                f"Selected ghost object {self._selected_ghost_object_path} not found"
            )
            return None
        target_pose = self._ghost_objects[self._selected_ghost_object_path].pose

        ghost_prim = (
            omni.usd.get_context()
            .get_stage()
            .GetPrimAtPath(self._selected_ghost_object_path)
        )
        preferred = GhostObjectUtils.read_preferred_configuration(ghost_prim)

        cmd_type = self.settings.motion_command

        # The selected TCP names both the IK offset and the TCP the move executes on.
        tcp_name = self._tcp_selector.selected_tcp if self._tcp_selector else None
        if tcp_name is None:
            carb.log_error("No TCP selected, cannot move to the ghost object")
            return None

        motion_command: wb_models.MotionCommand | None

        # Cartesian commands need only the target pose - no IK needed.
        if cmd_type == "cartesian_p2p":
            motion_command = self._build_cartesian_p2p_command(
                target_pose, preferred.kinematic_configuration
            )
        elif cmd_type == "line":
            motion_command = self._build_line_command(target_pose)
        else:
            motion_command = self._build_joint_p2p_command(
                motion_stream_configuration, target_pose, preferred
            )

        if motion_command is None:
            carb.log_error(
                f"Could not build motion command for '{cmd_type}': no joint position for the ghost pose"
            )
            return None

        return MoveToExecuteSettings(
            motion_stream_configuration=motion_stream_configuration,
            tcp=tcp_name,
            motion_command=motion_command,
            auto_play_simulation=self.settings.auto_play_simulation,
            velocity=self.settings.velocity,
            acceleration=self.settings.acceleration,
        )

    @staticmethod
    def _build_cartesian_p2p_command(
        target_pose: WSPose,
        kinematic_configuration: wb_models.KinematicConfiguration | None,
    ) -> wb_models.MotionCommand:
        # Without a configuration NOVA keeps the start branch; the stored one
        # makes the move end in the arm shape the user picked.
        return wb_models.MotionCommand(
            path=wb_models.MotionCommandPath(
                wb_models.PathCartesianPTP(
                    target_pose=target_pose.to_nova_pose(),
                    kinematic_configuration=kinematic_configuration,
                    path_definition_name="PathCartesianPTP",
                )
            )
        )

    @staticmethod
    def _build_line_command(target_pose: WSPose) -> wb_models.MotionCommand:
        return wb_models.MotionCommand(
            path=wb_models.MotionCommandPath(
                wb_models.PathLine(
                    target_pose=target_pose.to_nova_pose(),
                    path_definition_name="PathLine",
                )
            )
        )

    def _build_joint_p2p_command(
        self,
        motion_stream_configuration: MotionStreamConfiguration,
        target_pose: WSPose,
        preferred: PreferredConfiguration,
    ) -> wb_models.MotionCommand | None:
        tcp_offset = self._selected_tcp_offset(motion_stream_configuration)
        if preferred.kinematic_configuration is not None:
            target_joints = self._resolve_preferred_joint_position(
                motion_stream_configuration,
                target_pose,
                tcp_offset,
                preferred.kinematic_configuration,
            )
        else:
            target_joints = self._nearest_ik_solution(
                motion_stream_configuration,
                target_pose,
                tcp_offset,
                preferred.joint_values,
            )
        if target_joints is None:
            return None
        return wb_models.MotionCommand(
            path=wb_models.MotionCommandPath(
                wb_models.PathJointPTP(
                    target_joint_position=target_joints,
                    path_definition_name="PathJointPTP",
                )
            )
        )

    def _selected_tcp_offset(
        self, motion_stream_configuration: MotionStreamConfiguration
    ) -> WSPose | None:
        """Offset of the TCP picked in the dropdown, looked up by name on NOVA."""
        tcp_name = self._tcp_selector.selected_tcp if self._tcp_selector else None
        if not tcp_name:
            return None
        tcp_offset = asyncio.get_event_loop().run_until_complete(
            planner_utils.get_tcp_offset_by_name(motion_stream_configuration, tcp_name)
        )
        pose = tcp_offset.pose if tcp_offset else None
        if pose is None or not pose.position or not pose.orientation:
            return None
        return WSPose(pose=[*pose.position, *pose.orientation])

    @staticmethod
    def _resolve_preferred_joint_position(
        motion_stream_configuration: MotionStreamConfiguration,
        target_pose: WSPose,
        tcp_offset: WSPose | None,
        configuration: wb_models.KinematicConfiguration,
    ) -> list[float] | None:
        result = asyncio.get_event_loop().run_until_complete(
            resolve_configured_joint_position(
                stream_config=motion_stream_configuration,
                pose=target_pose,
                tcp_offset=tcp_offset,
                configuration=configuration,
            )
        )
        if result.joint_position is None:
            label = kinematic_configuration_label(configuration, "selected")
            nm.post_notification(
                f"Configuration {label} is not reachable at the ghost pose: "
                f"{result.failure}",
                duration=6.0,
                status=nm.NotificationStatus.WARNING,
            )
        return result.joint_position

    @staticmethod
    def _nearest_ik_solution(
        motion_stream_configuration: MotionStreamConfiguration,
        target_pose: WSPose,
        tcp_offset: WSPose | None,
        preferred_joint_values: list[float] | None,
    ) -> list[float] | None:
        ik_result = asyncio.get_event_loop().run_until_complete(
            fetch_joint_configs_for_pose(
                stream_config=motion_stream_configuration,
                pose=target_pose,
                tcp_offset=tcp_offset,
                preferred_joint_values=preferred_joint_values,
            )
        )
        return ik_result.joint_configs[0] if ik_result.joint_configs else None

    def _refresh_ghost_objects(self):
        if self._motion_group_prim is None:
            self._ghost_objects = {}
            self._selected_ghost_object_path = None
            return

        motion_group_path = self._motion_group_prim.GetPath().pathString
        reference_prim = get_link_0_from_motion_group_prim(self._motion_group_prim)
        if reference_prim is None:
            self._ghost_objects = {}
            self._selected_ghost_object_path = None
            return

        reference_prim_path = reference_prim.GetPath().pathString

        self._ghost_objects = {
            ghost_object.prim_path: ghost_object
            for ghost_object in GhostObjectUtils.get_ghost_objects(
                relative_to_prim=reference_prim_path
            )
            if ghost_object.robot_prim_path == motion_group_path
        }
        carb.log_verbose(
            f"Refresh found ghost objects: {list(self._ghost_objects.keys())} {len(self._ghost_objects)}"
        )

        if self._selected_ghost_object_path not in self._ghost_objects:
            self._selected_ghost_object_path = None

    def _assign_motion_group_prim(self, motion_group_prim: Usd.Prim) -> None:
        if self._motion_group_prim == motion_group_prim:
            return
        self._motion_group_prim = motion_group_prim
        self._motion_group_reachable = None

        motion_group = get_motion_group_configuration_from_prim(self._motion_group_prim)
        carb.log_info(
            f"Get motion group from {self._motion_group_prim} with {motion_group}"
        )
        if motion_group is None:
            nm.post_notification(
                f"Ghost object robot {self._motion_group_prim} has no motion group configured",
                duration=5.0,
            )
            self._deferred_build_ui()
            return

        if self.visible:
            self._settings_window = GhostTeachingSettingsWindow(
                self._settings_model,
                motion_group.motion_stream_configuration,
            )

        self._refresh_ghost_objects()
        self._deferred_build_ui()

        if self._connectivity_check_task and not self._connectivity_check_task.done():
            self._connectivity_check_task.cancel()
        self._connectivity_check_task = run_coroutine(
            self._check_motion_group_connectivity()
        )

    def _ghost_object_changed_fn(self):
        self._refresh_ghost_objects()
        self._deferred_build_ui()

    async def _check_motion_group_connectivity(self):
        config = get_motion_group_configuration_from_prim(self._motion_group_prim)
        if config is None:
            return
        try:
            await config.check_connection()
            self._motion_group_reachable = True
        except Exception as exception:
            carb.log_verbose(
                f"Motion group {config.motion_stream_configuration.cell}/{config.motion_stream_configuration.motion_group} not reachable: {exception}"
            )
            self._motion_group_reachable = False
        self._deferred_build_ui()

    def _on_motion_group_connection_changed(self, payload: dict) -> None:
        if self._motion_group_prim is None:
            return

        event_prim_path = payload.get("prim_path")
        if not event_prim_path:
            return

        # Disconnecting removes the MotionGroupAPI, so match on prim_path instead
        # of the (possibly gone) config. _motion_group_prim may be the ghost prim
        # when unconfigured, so resolve its linked motion group in that case.
        if GhostObjectUtils.is_ghost_object(self._motion_group_prim):
            linked_prim = GhostObjectUtils.get_linked_motion_group_to_ghost_object_prim(
                self._motion_group_prim
            )
            tracked_prim_path = (
                linked_prim.GetPath().pathString if linked_prim else None
            )
        else:
            tracked_prim_path = self._motion_group_prim.GetPath().pathString

        if tracked_prim_path != event_prim_path:
            return

        if payload.get("action") != "connected":
            self._motion_group_reachable = False
            self._deferred_build_ui()
            return

        stage: Usd.Stage = omni.usd.get_context().get_stage()
        robot_prim = stage.GetPrimAtPath(event_prim_path)
        if self._motion_group_prim != robot_prim:
            # Switch from the ghost prim to the now-configured robot prim.
            self._assign_motion_group_prim(robot_prim)
        else:
            self._motion_group_reachable = True
            self._deferred_build_ui()

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type == int(omni.usd.StageEventType.SELECTION_CHANGED):
            self._select_motion_group_from_stage_selection()
            if (
                self._motion_group_prim is None
                and not self._settings_model.stay_open
                and self.visible
            ):
                self.hide()

        elif event.type == int(omni.usd.StageEventType.CLOSED):
            self._reset_selection()
        elif event.type == int(omni.usd.StageEventType.OPENED):
            self._reset_selection()

    def _select_motion_group_from_stage_selection(self):
        selection = cast(omni.usd.Selection, omni.usd.get_context().get_selection())
        stage: Usd.Stage = omni.usd.get_context().get_stage()
        selected_prim_paths = selection.get_selected_prim_paths()
        if len(selected_prim_paths) > 1 or len(selected_prim_paths) == 0:
            return
        selected_prim = stage.GetPrimAtPath(selected_prim_paths[0])
        if not GhostObjectUtils.is_ghost_object(selected_prim):
            if not self.settings.stay_open:
                self.hide()
            return

        # Get motion group to determine reference frame
        motion_group_prim = (
            GhostObjectUtils.get_linked_motion_group_to_ghost_object_prim(selected_prim)
        )
        if not motion_group_prim:
            # Ghost prim exists but its linked motion group could not be resolved —
            # show "Robot not configured" in the toolbar
            self._motion_group_prim = selected_prim
            self._motion_group_reachable = None
            self._deferred_build_ui()
            if not self.visible and self.settings.open_with_ghost_object:
                self.show()
            return

        reference_prim = get_link_0_from_motion_group_prim(
            motion_group_prim, fallback_to_motion_group=False
        )
        reference_prim_path = (
            reference_prim.GetPath().pathString if reference_prim else None
        )

        ghost_object = GhostObjectUtils.get_ghost_object_from_prim(
            selected_prim, reference_prim_path
        )

        if not ghost_object:
            # motion group prim found but ghost could not be resolved
            self._motion_group_prim = motion_group_prim
            self._motion_group_reachable = None
            self._deferred_build_ui()
            if not self.visible and self.settings.open_with_ghost_object:
                self.show()
            return

        current_config = (
            get_motion_group_configuration_from_prim(self._motion_group_prim)
            if self._motion_group_prim
            else None
        )
        if (
            self._motion_group_prim
            and self._motion_group_prim.GetPath().pathString
            == ghost_object.robot_prim_path
            and current_config is not None
        ):
            return

        self._assign_motion_group_prim(
            stage.GetPrimAtPath(ghost_object.robot_prim_path)
        )

        if not self.visible and self.settings.open_with_ghost_object:
            self.show()

    def _reset_selection(self):
        self._selected_ghost_object_path = None
        self._ghost_objects = {}
        self._motion_group_prim = None

    def show(self):
        if self._tool_bar is None:
            self._tool_bar = ui.ToolBar("Ghost Teaching Actions")
            self._refresh_ghost_objects()
            self._build_ui()
            run_coroutine(self.dock())

        if self._motion_group_prim and not self._settings_window:
            motion_group_config = get_motion_group_configuration_from_prim(
                self._motion_group_prim
            )
            if motion_group_config is not None:
                self._settings_window = GhostTeachingSettingsWindow(
                    self._settings_model,
                    motion_group_config.motion_stream_configuration,
                )
        self._tool_bar.visible = True
        omni.kit.menu.utils.refresh_menu_items(WINDOW_MENU_ROOT)

    def hide(self):
        carb.log_verbose(
            f"Hiding GhostTeachingToolBar {self._tool_bar} {self._settings_window}"
        )
        self._stop_follow_service()
        self._follow_button_model.set_value(False)
        self._reset_selection()
        if self._connectivity_check_task and not self._connectivity_check_task.done():
            self._connectivity_check_task.cancel()
            self._connectivity_check_task = None
        if self._settings_window:
            self._settings_model = self._settings_window.model
            self._settings_window.visible = False
            self._settings_window.frame.clear()
            self._settings_window.destroy()
            self._settings_window = None
        if self._tool_bar is not None:
            self._tool_bar.undock()
            self._tool_bar.visible = False
            self._tool_bar.frame.clear()
            self._tool_bar.destroy()
            self._tool_bar = None
        omni.kit.menu.utils.refresh_menu_items(WINDOW_MENU_ROOT)

    async def dock(self):
        await omni.kit.app.get_app().next_update_async()
        active_viewport: ui.WindowHandle = (
            omni.kit.viewport.utility.get_active_viewport_window()
        )
        if not active_viewport or not self._tool_bar:
            return
        viewport_window = ui.Workspace.get_window(active_viewport.title)
        if not viewport_window:
            return
        self._tool_bar.dock_in(viewport_window, ui.DockPosition.BOTTOM, 0.1)
        viewport_window.dock_tab_bar_visible = False

    def _on_carb_settings_changed(self):
        if self._syncing_carb_settings:
            # Our own save is writing. Reading carb back now would revert the
            # field the save has not reached yet.
            return
        self._syncing_carb_settings = True
        try:
            apply_ghost_teaching_carb_settings(self.settings)
        finally:
            self._syncing_carb_settings = False

    def destroy(self):
        self.hide()
        if self._carb_settings_sub is not None:
            carb.settings.get_settings().unsubscribe_to_change_events(
                self._carb_settings_sub
            )
            self._carb_settings_sub = None

    def _on_settings_property_changed(
        self, property_name: str, old: Any, new: Any
    ) -> None:
        carb.log_verbose(f"Settings changed: {property_name} from {old} to {new}")
        if "select_ghost_object_in_scene" == property_name:
            if self._ghost_object_selector:
                self._ghost_object_selector.can_select_in_scene = (
                    self.settings.select_ghost_object_in_scene
                )
        if property_name == "motion_command":
            self._deferred_build_ui()
        # A change that came from carb is already there; saving the whole
        # model now would overwrite fields carb has not been read for yet.
        if self._syncing_carb_settings:
            return
        self._syncing_carb_settings = True
        try:
            save_ghost_teaching_carb_settings(self._settings_model)
        finally:
            self._syncing_carb_settings = False

    @property
    def visible(self):
        return self._tool_bar.visible if self._tool_bar else False

    @property
    def settings(self) -> SettingsModel:
        # The model gets updated once the settings window is closed until then the window model is the source of truth
        return (
            self._settings_window.model
            if self._settings_window
            else self._settings_model
        )


@dataclass
class ToolBarSubscription:
    toolbar: GhostTeachingToolBar | None = None
    menu_subscriptions: list | None = None

    def __del__(self):
        # Need to explicitly hide the toolbar because the docking causes issues on deletion
        if self.toolbar:
            self.toolbar.destroy()

        # Dropping the menu items is not enough we need to explicitly remove them
        omni.kit.menu.utils.remove_menu_items(self.menu_subscriptions, WINDOW_MENU_ROOT)


def register_ghost_teaching_tool_bar():
    carb.log_verbose("Registering Ghost Teaching Tool Bar")
    toolbar = GhostTeachingToolBar()

    def toggle_visibility():
        if toolbar.visible:
            toolbar.hide()
        else:
            toolbar.show()

    def _is_visible(
        toolbar: Callable[[], GhostTeachingToolBar | None] = weakref.ref(toolbar),
    ) -> bool:
        tool_bar_instance = toolbar()
        return tool_bar_instance.visible if tool_bar_instance else False

    ext_id = EXTENSION_ID
    name = "Ghost Teaching Tool Bar"
    action_name = "toggle_ghost_teaching_tool_bar"
    action_unique = f"{ext_id}_{name}_{action_name}"
    action_registry = omni.kit.actions.core.get_action_registry()
    action_registry.deregister_action(ext_id, action_unique)
    action_registry.register_action(
        ext_id, action_unique, toggle_visibility, display_name=name, tag="MenuItem"
    )
    return ToolBarSubscription(
        toolbar,
        omni.kit.menu.utils.add_menu_items(
            [
                omni.kit.menu.utils.MenuItemDescription(
                    name=EXTENSION_WINDOW_MENU_ROOT,
                    sub_menu=[
                        omni.kit.menu.utils.MenuItemDescription(
                            name=name,
                            onclick_action=(ext_id, action_unique),
                            ticked_fn=_is_visible,
                        )
                    ],
                )
            ],
            WINDOW_MENU_ROOT,
        ),
    )

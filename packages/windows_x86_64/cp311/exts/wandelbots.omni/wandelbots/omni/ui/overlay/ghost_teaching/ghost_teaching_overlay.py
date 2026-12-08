import asyncio
import weakref
from typing import Callable, cast

import carb
import carb.dictionary
import carb.events
import carb.settings
import omni.kit.notification_manager as nm
import omni.ui as ui
import omni.ui_scene as ui_scene
import omni.usd
from omni.usd import get_watcher
import wandelbots_api_client.v2 as wb
from omni.kit.app import SettingChangeSubscription
from omni.kit.async_engine import run_coroutine
from omni.kit.viewport.window import ViewportWindow
from pxr import Gf, Usd, UsdGeom, Vt

import wandelbots.omni.ui.colors as color_utils
import wandelbots.omni.ui.overlay as overlay
from wandelbots.omni.core.collision import get_collision_export_service
from wandelbots.omni.datatypes import Pose, WSPose
from wandelbots.omni.ui.overlay.manipulators import MotionGroupMesh
from wandelbots.omni.ui.overlay.overlay import ViewportOverlay
from wandelbots.omni.utils.kinematics import (
    InverseKinematicsResult,
    fetch_joint_configs_for_pose,
    find_preferred_configuration_index,
    sort_solutions_by_proximity,
)
from wandelbots.omni.utils.api import get_api_client_from_config
from wandelbots.omni.manipulators import (
    MotionStreamConfiguration,
    get_motion_group_current_joint_positions,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.utils.prims import PrimPoseWatcher
from wandelbots.omni.instances.events import (
    subscribe_to_motion_group_connection_changed,
)
from wandelbots.omni.utils.pose_prim import (
    create_pose_prim_watcher,
    is_pose_prim,
    resolve_motion_group_prim,
    resolve_tcp_name,
    tcp_offset_from_stage,
)
from wandelbots.omni.utils.teaching import (
    CARB_SETTINGS_PREFIX,
    PREFERRED_JOINT_VALUES_ATTR,
    PREFERRED_KINEMATIC_CONFIGURATION_ATTR,
    GhostObjectUtils,
)


CARB_OVERLAY_VISIBLE = f"{CARB_SETTINGS_PREFIX}/overlay_visible"
CARB_OVERLAY_COLOR = f"{CARB_SETTINGS_PREFIX}/overlay_color"
CARB_MAX_JOINT_CONFIGS = f"{CARB_SETTINGS_PREFIX}/max_joint_configs"

GHOST_TEACHING_OVERLAY_NAME = "GhostTeachingOverlay"

EXPERIMENTAL_COLLISION_SETUP_INTEGRATION = False


class GhostTeachingOverlay(ViewportOverlay):
    def __init__(self, name: str):
        self.name = name
        self._viewport: ViewportWindow | None = None
        self._view_vstack: ui.VStack | None = None
        self._scene_view: ui_scene.SceneView | None = None
        self._motion_group_colliders: dict[str, list[MotionGroupMesh]] = {}
        self._pose_watcher: PrimPoseWatcher | None = None
        self._selected_pose_prim: Usd.Prim | None = self._get_selected_pose_prim()
        self._cached_joints: list[list[float]] = []
        self._cached_joint_limits: list[tuple[float, float]] = []
        self._cached_kinematic_configurations: list[
            wb.models.KinematicConfiguration | None
        ] = []
        # Pose changes overlap while dragging; only the newest request may paint.
        self._pose_request_sequence = 0
        self._cached_description: wb.models.MotionGroupDescription | None = None
        self._active_colliders: list[MotionGroupMesh] = []
        self._stream_config: MotionStreamConfiguration | None = None
        self._motion_group_prim_path: str | None = None
        self._tcp_offset: WSPose | None = None
        # When the Command Routine Planner window is open it shows its own preview
        # overlay; suppress this ghost-teaching overlay so the two don't render at
        # once. Toggled via set_suppressed() from the planner window.
        self._suppressed: bool = False
        self._collision_setups: dict[str, wb.models.CollisionSetup] = {}
        self._load_task: asyncio.Task | None = None
        self.joint_configs_changed_fn: (
            Callable[[InverseKinematicsResult], None] | None
        ) = None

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
                name="ghost_teaching_overlay_stage_event",
            )
        )

        def on_visibility_changed(
            value: bool,
            change_type: carb.settings.ChangeEventType,
            weak_self: "weakref.ref[GhostTeachingOverlay]" = weakref.ref(self),
        ) -> None:
            self_instance = weak_self()
            if not self_instance:
                return
            if self_instance._scene_view is None:
                return
            if change_type == carb.settings.ChangeEventType.CHANGED:
                self_instance._scene_view.visible = value

        self._visible_setting_subscription = SettingChangeSubscription(
            CARB_OVERLAY_VISIBLE,
            on_visibility_changed,
        )

        def on_color_changed(
            value: carb.dictionary.Item,
            change_type: carb.settings.ChangeEventType,
            weak_self: "weakref.ref[GhostTeachingOverlay]" = weakref.ref(self),
        ) -> None:
            self_instance = weak_self()
            if not self_instance:
                return
            if change_type == carb.settings.ChangeEventType.CHANGED:
                dict = carb.dictionary.acquire_dictionary_interface()
                color = color_utils.hex_to_float_array(dict.get_as_string(value))
                for meshes in self_instance._motion_group_colliders.values():
                    for mesh in meshes:
                        mesh.color = color

        self._color_setting_subscription = SettingChangeSubscription(
            CARB_OVERLAY_COLOR,
            on_color_changed,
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

    def _on_motion_group_connection_changed(self, payload: dict) -> None:
        if self._selected_pose_prim is None:
            return
        if self._stream_config is not None:
            if (
                payload.get("cell") != self._stream_config.cell
                or payload.get("motion_group") != self._stream_config.motion_group
            ):
                return
        elif self._motion_group_prim_path is not None:
            if payload.get("prim_path") != self._motion_group_prim_path:
                return
        else:
            return
        self._motion_group_colliders.clear()
        self._clear_cached_solutions()
        self._cached_description = None
        self._stream_config = None
        if self.joint_configs_changed_fn:
            self.joint_configs_changed_fn(InverseKinematicsResult())
        if payload.get("action") == "connected":
            self._schedule_load_scene_models()

    def reload_selected_pose(self) -> None:
        """Load again for the current selection.

        The load runs on a selection change. A pose prim selected before it had
        a robot found no motion group then, so the toolbar calls this after it
        wrote the robot onto the prim.
        """
        if self._selected_pose_prim is None:
            return
        self._schedule_load_scene_models()

    def _schedule_load_scene_models(self) -> None:
        self._cancel_load()
        self._load_task = run_coroutine(self.load_scene_models())

    def _cancel_load(self) -> None:
        if self._load_task and not self._load_task.done():
            self._load_task.cancel()

    @property
    def is_loading(self) -> bool:
        return self._load_task is not None and not self._load_task.done()

    def attach_to_viewport(self, viewport: ViewportWindow) -> None:
        self._viewport = viewport
        if not self._viewport:
            carb.log_warn(
                f"Overlay '{self.name}' could not be attached to viewport: No viewport provided."
            )
            return
        carb.log_info(f"Overlay '{self.name}' attached to viewport.")

        self.initialize_scene(viewport)
        self._schedule_load_scene_models()

    def initialize_scene(self, viewport: ViewportWindow) -> None:
        with viewport.get_frame(self.name):
            self._view_vstack = ui.VStack(content_clipping=False)
            with self._view_vstack:
                self._scene_view = ui_scene.SceneView()
                with self._scene_view.scene:
                    pass
        self._scene_view.visible = self.visible
        viewport.viewport_api.add_scene_view(self._scene_view)

    async def load_scene_models(self):
        if self._selected_pose_prim is None:
            return
        # The watcher of the previous ghost may point at a deleted prim, and
        # current_pose raises on that; nothing may read it while this loads.
        self._pose_watcher = None

        # A stage selection can schedule a load before the overlay is attached
        # to a viewport, and there is nothing to draw into until then.
        if self._scene_view is None:
            carb.log_verbose(
                f"Overlay '{self.name}' is not attached to a viewport yet."
            )
            return

        stage: Usd.Stage = omni.usd.get_context().get_stage()

        motion_group_prim = resolve_motion_group_prim(self._selected_pose_prim)
        if not motion_group_prim:
            carb.log_verbose(
                f"No motion group for the pose prim at {self._selected_pose_prim.GetPath()}"
            )
            return

        motion_group_config = get_motion_group_configuration_from_prim(
            motion_group_prim
        )
        if motion_group_config is None:
            carb.log_verbose(
                f"Motion group {motion_group_prim.GetPath()} has no configuration, skipping overlay load"
            )
            return
        try:
            await motion_group_config.check_connection()
        except Exception as exception:
            carb.log_verbose(
                f"Motion group not reachable, skipping overlay load: {exception}"
            )
            return

        pose_prim = self._selected_pose_prim
        if pose_prim is None or not pose_prim.IsValid():
            # Deleted during the connection check, before the hierarchy
            # change that cancels this load has been delivered.
            carb.log_verbose("Pose prim went away while its overlay loaded.")
            return

        self._active_colliders = await self._fetch_motion_group_colliders(
            stage, motion_group_prim
        )
        if len(self._active_colliders) == 0:
            return

        carb.log_verbose("Loading motion group collider meshes...")

        if motion_group_prim.GetPath().pathString not in self._motion_group_colliders:
            if self.visible:
                nm.post_notification(
                    text=f"Loading {motion_group_prim.GetPath().pathString} collider mesh",
                )
            with self._scene_view.scene:
                for mesh in self._active_colliders:
                    await mesh.load_meshes()
            self._motion_group_colliders[motion_group_prim.GetPath().pathString] = (
                self._active_colliders
            )
        else:
            for mesh in self._motion_group_colliders[
                motion_group_prim.GetPath().pathString
            ]:
                with self._scene_view.scene:
                    for _, _, child in mesh._link_meshes:
                        child.invalidate()

        carb.log_verbose("Motion group collider meshes loaded.")

        for meshes in self._motion_group_colliders.values():
            for mesh in meshes:
                mesh.visible = False

        self._stream_config = self._active_colliders[
            0
        ].motion_group_configuration.motion_stream_configuration
        self._motion_group_prim_path = motion_group_prim.GetPath().pathString

        # Fetch and cache the motion group description once per selection so it
        # does not need to be re-fetched on every IK call as the ghost is moved.
        try:
            api_config = self._stream_config.get_api_configuration()
            async with get_api_client_from_config(api_config) as api_client:
                self._cached_description = await wb.MotionGroupApi(
                    api_client
                ).get_motion_group_description(
                    cell=self._stream_config.cell,
                    controller=self._stream_config.controller,
                    motion_group=self._stream_config.motion_group,
                )
        except Exception as e:
            carb.log_warn(f"Could not pre-fetch motion group description: {e}")
            self._cached_description = None

        self._tcp_offset = self._initial_tcp_offset(pose_prim)

        self._collision_setups = {}
        if EXPERIMENTAL_COLLISION_SETUP_INTEGRATION:
            collision_world_overlay = overlay.get_overlay_registry().get_overlay(
                overlay.COLLISION_WORLD_OVERLAY_NAME
            )
            selection = (
                collision_world_overlay.selection
                if isinstance(collision_world_overlay, overlay.CollisionWorldOverlay)
                else None
            )
            if selection:
                collision_setup = (
                    await get_collision_export_service().get_collision_setup_by_cell(
                        cell=selection.cell,
                        api_configuration=selection.api_configuration,
                        setup_name=selection.collision_setup_name,
                    )
                )
                if collision_setup:
                    self._collision_setups["ghost_teaching"] = collision_setup

        self._clear_cached_solutions()

        self._preferred_values_sub = get_watcher().subscribe_to_change_info_path(
            self._selected_pose_prim.GetPath(),
            lambda path=None, weak_self=weakref.ref(self): (
                weak_self()._on_pose_prim_changed(path) if weak_self() else None
            ),
        )

        self._max_joint_configs_sub = SettingChangeSubscription(
            CARB_MAX_JOINT_CONFIGS,
            lambda value, change_type, weak_self=weakref.ref(self): (
                weak_self()._apply_joint_configs()
                if weak_self() and change_type == carb.settings.ChangeEventType.CHANGED
                else None
            ),
        )

        # The watcher outlives this overlay, so it must not hold a strong
        # reference back to it.
        def on_pose_changed(
            pose: Pose,
            weak_self: "weakref.ref[GhostTeachingOverlay]" = weakref.ref(self),
        ) -> None:
            self_instance = weak_self()
            if self_instance is None:
                return
            run_coroutine(self_instance._on_pose_changed(pose))

        self._pose_watcher = create_pose_prim_watcher(
            self._selected_pose_prim, pose_changed_fn=on_pose_changed
        )
        if self._pose_watcher is None:
            # The pose prim went away during the fetches above.
            return

        await self._on_pose_changed(self._pose_watcher.current_pose)

    async def update_tcp_offset(self, tcp_name: str) -> None:
        """Re-fetch the TCP offset by name and re-run IK for the current pose."""
        if not self._stream_config:
            return
        tcp_offset = self._tcp_offset_from_description(tcp_name)
        if tcp_offset is None:
            return
        self._tcp_offset = tcp_offset
        # The toolbar calls this from its TCP list, which does not know whether
        # the ghost still exists; a deleted ghost leaves a watcher whose
        # current_pose raises.
        if self._pose_watcher is None or not self._pose_watcher.is_valid:
            return
        await self._on_pose_changed(self._pose_watcher.current_pose)

    def _initial_tcp_offset(self, prim: Usd.Prim) -> WSPose:
        """The offset to solve IK with before the toolbar picks a TCP.

        A ghost object carries it in its geometry. A pose prim only names its
        TCP, so the offset comes from the description, and a pose without a
        known TCP is solved at the flange.
        """
        tcp_offset = tcp_offset_from_stage(prim)
        if tcp_offset is None:
            tcp_offset = self._tcp_offset_from_description(resolve_tcp_name(prim))
        if tcp_offset is None:
            carb.log_verbose(
                f"No TCP offset for {prim.GetPath()}; solving IK at the flange."
            )
            return WSPose(pose=[0.0] * 6)
        return tcp_offset

    def _tcp_offset_from_description(self, tcp_name: str | None) -> WSPose | None:
        if tcp_name is None or self._cached_description is None:
            return None
        tcp_offset = (self._cached_description.tcps or {}).get(tcp_name)
        if tcp_offset is None:
            carb.log_warn(f"TCP '{tcp_name}' not found in motion group description")
            return None
        pose = tcp_offset.pose
        if pose.position is None or pose.orientation is None:
            carb.log_warn(f"TCP '{tcp_name}' has no complete pose in NOVA")
            return None
        return WSPose(
            pose=[float(value) for value in [*pose.position, *pose.orientation]]
        )

    def _clear_cached_solutions(self) -> None:
        self._cached_joints.clear()
        self._cached_joint_limits.clear()
        self._cached_kinematic_configurations.clear()

    def _cached_result(self) -> InverseKinematicsResult:
        return InverseKinematicsResult(
            joint_configs=list(self._cached_joints),
            joint_limits=list(self._cached_joint_limits),
            kinematic_configurations=list(self._cached_kinematic_configurations),
        )

    def _is_still_selected(self, pose_prim: Usd.Prim) -> bool:
        # A new selection, even of the same path, stores a new prim object. A
        # deleted ghost is still the selected object until the hierarchy
        # change reaches the overlay, so it has to be checked on its own.
        return bool(pose_prim.IsValid()) and self._selected_pose_prim is pose_prim

    async def _on_pose_changed(self, pose: Pose) -> None:
        pose_prim = self._selected_pose_prim
        if not self._stream_config or pose_prim is None:
            return
        # The pose watcher reports world poses as rotation vectors, which is
        # what NOVA's inverse kinematics takes; a quaternion pose would have to
        # be converted first.
        if not isinstance(pose, WSPose):
            carb.log_warn(f"Ignoring ghost pose in an unsupported format: {pose}")
            return
        self._pose_request_sequence += 1
        request_sequence = self._pose_request_sequence
        preferred = GhostObjectUtils.get_preferred_joint_values(pose_prim)

        description = self._cached_description
        if description is not None and (
            description.operation_limits is None
            or description.operation_limits.auto_limits is None
        ):
            try:
                api_config = self._stream_config.get_api_configuration()
                async with get_api_client_from_config(api_config) as api_client:
                    description = await wb.MotionGroupApi(
                        api_client
                    ).get_motion_group_description(
                        cell=self._stream_config.cell,
                        controller=self._stream_config.controller,
                        motion_group=self._stream_config.motion_group,
                    )
                self._cached_description = description
            except Exception as e:
                carb.log_verbose(f"Could not refresh motion group description: {e}")
            # Watcher-driven updates run as their own tasks, which a reset
            # does not cancel.
            if not self._is_still_selected(pose_prim):
                return

        # A ghost object's offset is re-read from its geometry on every change,
        # since its linked TCP may have moved. A pose prim has no geometry
        # offset and keeps the one picked by name.
        tcp_offset = tcp_offset_from_stage(pose_prim) or self._tcp_offset

        ik_result = await fetch_joint_configs_for_pose(
            stream_config=self._stream_config,
            pose=pose,
            tcp_offset=tcp_offset,
            preferred_joint_values=preferred,
            collision_setups=self._collision_setups or None,
            description=description,
        )
        # A newer pose request supersedes this one; its result would overwrite
        # the fresher solutions.
        if request_sequence != self._pose_request_sequence:
            return
        if not self._is_still_selected(pose_prim):
            return

        # Colour the ghost object by reachability: green if the gripper TCP can reach
        # this pose, red if not - updated live as the object is dragged.
        self._set_ghost_reachability_color(reachable=len(ik_result.joint_configs) > 0)

        if len(ik_result.joint_configs) == 0:
            carb.log_warn(
                "No inverse kinematics solution found for pose prim "
                f"'{pose_prim.GetPath()}' at pose {pose} - the "
                "pose may be unreachable with the linked TCP, or the motion group "
                "description was not ready yet."
            )
            # The solutions of the last reachable pose must not survive here:
            # a later repaint would draw them again, and the toolbar's
            # dropdown would still offer them.
            self._clear_cached_solutions()
            for mesh in self._active_colliders:
                mesh.visible = False
            if self.joint_configs_changed_fn:
                self.joint_configs_changed_fn(InverseKinematicsResult())
            return

        if len(ik_result.joint_configs) > len(self._active_colliders):
            carb.log_warn(
                f"IK returned {len(ik_result.joint_configs)} configs but only {len(self._active_colliders)} meshes available."
            )

        self._cached_joints[:] = ik_result.joint_configs
        self._cached_joint_limits = list(ik_result.joint_limits)
        self._cached_kinematic_configurations[:] = ik_result.kinematic_configurations

        if self._motion_group_prim_path:
            mg_prim = (
                omni.usd.get_context()
                .get_stage()
                .GetPrimAtPath(self._motion_group_prim_path)
            )
            current_positions = get_motion_group_current_joint_positions(mg_prim)
            (
                self._cached_joints[:],
                self._cached_kinematic_configurations[:],
            ) = sort_solutions_by_proximity(
                self._cached_joints,
                self._cached_kinematic_configurations,
                current_positions,
            )

        self._apply_joint_configs()
        if self.joint_configs_changed_fn:
            self.joint_configs_changed_fn(self._cached_result())

    # Reachability tint. Green when the gripper TCP can reach the current pose, red
    # when it cannot. Applied as primvars:displayColor on every Gprim under the ghost
    # object so it reads at a glance while dragging.
    _REACHABLE_COLOR = Gf.Vec3f(0.15, 0.8, 0.25)
    _UNREACHABLE_COLOR = Gf.Vec3f(0.9, 0.15, 0.15)

    def _set_ghost_reachability_color(self, reachable: bool) -> None:
        pose_prim = self._selected_pose_prim
        if not pose_prim or not pose_prim.IsValid():
            return
        color = self._REACHABLE_COLOR if reachable else self._UNREACHABLE_COLOR
        try:
            for prim in Usd.PrimRange(pose_prim):
                gprim = UsdGeom.Gprim(prim)
                if not gprim:
                    continue
                gprim.GetDisplayColorAttr().Set(Vt.Vec3fArray([color]))
        except Exception as e:
            carb.log_verbose(f"Could not set ghost reachability color: {e}")

    def _on_pose_prim_changed(self, path=None):
        if not path:
            return
        preferred_attributes = (
            PREFERRED_JOINT_VALUES_ATTR,
            PREFERRED_KINEMATIC_CONFIGURATION_ATTR,
        )
        if not any(name in path.pathString for name in preferred_attributes):
            return
        self._apply_joint_configs()
        if self.joint_configs_changed_fn:
            self.joint_configs_changed_fn(self._cached_result())

    def set_suppressed(self, suppressed: bool) -> None:
        """Hide (or restore) the ghost overlay while another overlay owns the view.

        Called by the Command Routine Planner window so that only its own preview shows
        while it is open. Restoring re-renders the current selection's IK configs.
        """
        if suppressed == self._suppressed:
            return
        self._suppressed = suppressed
        if suppressed:
            for meshes in self._motion_group_colliders.values():
                for mesh in meshes:
                    mesh.visible = False
            for mesh in self._active_colliders:
                mesh.visible = False
        elif self._selected_pose_prim and self._selected_pose_prim.IsValid():
            self._apply_joint_configs()

    def _apply_joint_configs(self):
        if self._suppressed:
            for mesh in self._active_colliders:
                mesh.visible = False
            return
        joints = self._cached_joints
        colliders = self._active_colliders
        if not joints:
            for mesh in colliders:
                mesh.visible = False
            return

        max_display = (
            carb.settings.get_settings().get_as_int(CARB_MAX_JOINT_CONFIGS) or 9
        )
        preferred = GhostObjectUtils.read_preferred_configuration(
            self._selected_pose_prim
        )
        preferred_idx = find_preferred_configuration_index(
            joints,
            self._cached_kinematic_configurations,
            preferred.joint_values,
            preferred.kinematic_configuration,
        )
        base_color = color_utils.hex_to_float_array(self.overlay_color)

        usable_count = min(len(joints), len(colliders), max_display)
        usable = list(joints[:usable_count])

        if (
            preferred_idx is not None
            and preferred_idx >= usable_count
            and preferred_idx < len(joints)
        ):
            usable[-1] = joints[preferred_idx]
            preferred_idx = usable_count - 1

        order = list(range(len(usable)))
        if preferred_idx is not None and preferred_idx < len(usable):
            order.remove(preferred_idx)
            order.append(preferred_idx)

        for mesh_slot, joint_idx in enumerate(order):
            colliders[mesh_slot].set_joint_values(usable[joint_idx])
            colliders[mesh_slot].visible = True
            colliders[mesh_slot].color = base_color
            colliders[mesh_slot].filled = joint_idx == preferred_idx

        for idx in range(len(usable), len(colliders)):
            colliders[idx].set_joint_values(
                [0.0 for _ in range(colliders[idx].joint_count)]
            )
            colliders[idx].visible = False

    async def _fetch_motion_group_colliders(
        self, stage: Usd.Stage, motion_group_prim: Usd.Prim
    ) -> list[MotionGroupMesh]:
        try:
            return self._motion_group_colliders.get(
                motion_group_prim.GetPath().pathString,
                [
                    MotionGroupMesh(
                        motion_group_prim=stage.GetPrimAtPath(
                            motion_group_prim.GetPath().pathString
                        ),
                        color=color_utils.hex_to_float_array(self.overlay_color),
                        filled=False,
                    )
                    for _ in range(9)
                ],
            )
        except Exception as e:
            carb.log_warn(
                f"Failed to fetch motion group colliders for motion group at {motion_group_prim.GetPath().pathString}: {e}"
            )
            return []

    def __del__(self):
        carb.log_verbose(f"Overlay '{self.name}' detached from viewport.")
        if self._viewport and self._scene_view:
            self._viewport.viewport_api.remove_scene_view(self._scene_view)
            self._viewport = None
            self._scene_view = None

    def _reset_selection(self):
        # A load still running for the old selection would resume on a
        # selection that is gone.
        self._cancel_load()
        self._selected_pose_prim = None
        self._pose_watcher = None
        self._cached_description = None
        self._stream_config = None
        self._clear_cached_solutions()
        for meshes in self._motion_group_colliders.values():
            for mesh in meshes:
                mesh.visible = False

    def _get_selected_pose_prim(self) -> Usd.Prim | None:
        prim_paths: list[str] = (
            omni.usd.get_context().get_selection().get_selected_prim_paths()
        )

        prims: list[Usd.Prim] = [
            omni.usd.get_context().get_stage().GetPrimAtPath(prim_path)
            for prim_path in prim_paths
        ]

        pose_prims = [prim for prim in prims if is_pose_prim(prim)]

        if not pose_prims:
            return None
        return pose_prims[0]

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type == int(omni.usd.StageEventType.SELECTION_CHANGED):
            prim = self._get_selected_pose_prim()
            if not prim:
                self._reset_selection()
                return
            self._selected_pose_prim = prim
            self._schedule_load_scene_models()
        elif event.type == int(omni.usd.StageEventType.HIERARCHY_CHANGED):
            # Once the selected ghost is deleted there is nothing left to
            # show, whether or not a selection change follows.
            if (
                self._selected_pose_prim is not None
                and not self._selected_pose_prim.IsValid()
            ):
                self._reset_selection()
        elif event.type == int(omni.usd.StageEventType.CLOSED):
            self._reset_selection()
        elif event.type == int(omni.usd.StageEventType.OPENED):
            self._reset_selection()

    @property
    def cached_joints(self) -> list[list[float]]:
        return list(self._cached_joints)

    @property
    def cached_joint_limits(self) -> list[tuple[float, float]]:
        return list(self._cached_joint_limits)

    @property
    def cached_kinematic_configurations(
        self,
    ) -> list[wb.models.KinematicConfiguration | None]:
        return list(self._cached_kinematic_configurations)

    @property
    def visible(self) -> bool:
        settings: carb.settings.ISettings = carb.settings.get_settings()
        if settings.get(CARB_OVERLAY_VISIBLE) is None:
            return True
        setting_visible: bool = settings.get_as_bool(CARB_OVERLAY_VISIBLE)
        return setting_visible

    @property
    def overlay_color(self) -> str:
        settings: carb.settings.ISettings = carb.settings.get_settings()
        setting_color: str = settings.get_as_string(CARB_OVERLAY_COLOR)
        if not setting_color or setting_color == "":
            return "#A936DA16"
        return setting_color

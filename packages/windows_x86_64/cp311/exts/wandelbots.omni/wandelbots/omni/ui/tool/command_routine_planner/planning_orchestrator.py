"""Drawing and profiling of the trajectory NOVA planned for a skill."""

from __future__ import annotations

import asyncio
from typing import TYPE_CHECKING, Callable

import carb
import numpy as np

if TYPE_CHECKING:
    from wandelbots.omni.ui.tool.command_routine_planner.events import (
        CommandRoutinePlannerEvents,
    )
import omni.kit.app
import omni.usd
from omni.kit.async_engine import run_coroutine
from pxr import Tf

import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.ui.tool.command_routine_planner.joint_torques import (
    joint_torques,
)
from wandelbots.omni.ui.tool.command_routine_planner.motion_profile import (
    MotionProfile,
    compute_motion_profile,
)
from wandelbots.omni.core.planning_setup import (
    CollisionSetupNotFoundError,
    segment_boundary_times,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
    PoseModel,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_service import (
    CONNECTION_ERRORS,
)
from wandelbots.omni.ui.tool.command_routine_planner.service import (
    CommandRoutinePlannerService,
    get_command_routine_planner_service,
)
from wandelbots.omni.manipulators.utils import get_link_0_from_motion_group_prim
from wandelbots.omni.utils.api import ApiConfiguration
from wandelbots.omni.utils.math import euler_to_rotvec, rotvec_to_matrix
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.visualization import get_trajectory_builder
from wandelbots.omni.visualization.models import (
    PatchTrajectoryData,
    SpherePrim,
    TrajectoryData,
    TrajectoryMarker,
    TrajectoryOptions,
)

#: What a NOVA request fails with: a refusal, an answer the client cannot read, no
#: connection, or a collision setup the store does not have.
SERVICE_ERRORS = (
    ApiException,
    ValueError,
    CollisionSetupNotFoundError,
    *CONNECTION_ERRORS,
)
#: What the trajectory builder fails with: an unknown curve or unusable poses.
CURVE_ERRORS = (KeyError, ValueError)

# Amber spheres on the curve where the collision-free planner inserted a via
# point; distinct from the user's pose gizmos and the trajectory colors.
_VIA_POINT_MARKER = SpherePrim(type="sphere", radius=15.0, color=(255, 191, 0))


_MAX_PREVIEW_POINTS = 2000


def decimate_indices(
    item_count: int, max_points: int = _MAX_PREVIEW_POINTS
) -> list[int]:
    """Indices of a uniform sample of *item_count* items, always keeping first and
    last.

    Returned so callers can sample parallel arrays (e.g. joint positions and the
    matching ``times``) with the exact same indices.
    """
    if item_count <= 0:
        return []
    if item_count <= max_points:
        return list(range(item_count))
    step = (item_count - 1) / (max_points - 1)
    sampled = {int(round(index * step)) for index in range(max_points)}
    return sorted(sampled | {0, item_count - 1})


def speeds_to_colors(
    speeds: list[float], reference_speed: float | None = None
) -> list[tuple[int, int, int]]:
    """Map per-segment speeds to a red(slow)->green(fast) RGB gradient.

    Normalizes by ``reference_speed`` when given and positive (so colors are
    comparable across plans, e.g. the TCP velocity limit), otherwise by the max
    observed speed. Returns one (r, g, b) tuple per speed.
    """
    if not speeds:
        return []
    denominator = (
        reference_speed if (reference_speed and reference_speed > 0) else max(speeds)
    )
    colors: list[tuple[int, int, int]] = []
    for speed in speeds:
        ratio = 0.0 if denominator <= 0 else max(0.0, min(1.0, speed / denominator))
        colors.append((int(round(255 * (1 - ratio))), int(round(255 * ratio)), 0))
    return colors


def _solid_color(trajectory_color: list[float]) -> tuple[int, int, int]:
    """The 0..1 RGB kept in the settings as the 0..255 triple a curve takes."""
    red, green, blue = (int(channel * 255) for channel in trajectory_color[:3])
    return red, green, blue


class PlanningOrchestrator:
    """Holds the planned trajectory of a skill and draws it."""

    def __init__(
        self,
        pose_model: PoseModel,
        get_api_config: Callable[[], ApiConfiguration | None],
        get_stream_params: Callable[[], tuple[str, str, str] | None],
        get_mg_prim_path: Callable[[], str | None],
        get_selected_tcp: Callable[[], str | None],
        get_settings: Callable[[], dict],
        events: "CommandRoutinePlannerEvents",
        get_mounting_offset: Callable[[], tuple[float, float, float] | None]
        | None = None,
        get_mounting_rotation: Callable[[], tuple[float, float, float] | None]
        | None = None,
        get_reference_frame_path: Callable[[], str | None] | None = None,
        on_motion_profile: Callable[[MotionProfile | None], None] | None = None,
    ) -> None:
        self._pose_model = pose_model
        self._get_api_config = get_api_config
        self._get_stream_params = get_stream_params
        self._get_motion_group_prim_path = get_mg_prim_path
        self._get_selected_tcp = get_selected_tcp
        self._get_settings = get_settings
        self._events = events
        self._get_mounting_offset = get_mounting_offset
        self._get_mounting_rotation = get_mounting_rotation
        self._get_reference_frame_path = get_reference_frame_path
        self._on_motion_profile = on_motion_profile

        self._visualize_task: asyncio.Task | None = None
        self._trajectory_planned: bool = False
        self._planned_joint_trajectory: wb_v2_models.JointTrajectory | None = None
        self._planned_via_joint_positions: list[list[float]] | None = None
        self._planned_tcp: str | None = None
        self._planned_start_payload_name: str | None = None
        self._trajectory_name: str | None = None
        # The curve prims stay on the stage while hidden so a replan can rewrite
        # them in place; these remember what exists and under which parent.
        self._drawn_trajectory_name: str | None = None
        self._visualization_parent: str | None = None
        self._skill_name: str = ""
        # An edit keeps the drawn curve and only marks it stale; the next plan
        # rewrites it. See invalidate().
        self._trajectory_stale: bool = False
        # Last per-segment color list applied to the curve (velocity gradient),
        # re-applied by update_trajectory_color so a solid-color patch doesn't
        # clobber the gradient.
        self._last_color_list: list | None = None

    @property
    def trajectory_planned(self) -> bool:
        return self._trajectory_planned

    @property
    def planned_joint_trajectory(self) -> wb_v2_models.JointTrajectory | None:
        return self._planned_joint_trajectory

    @property
    def planned_via_joint_positions(self) -> list[list[float]] | None:
        """Via points the collision-free planner inserted into the last plan."""
        return self._planned_via_joint_positions

    @property
    def planned_tcp(self) -> str | None:
        """TCP name used for the last successful plan."""
        return self._planned_tcp

    @property
    def planned_start_payload_name(self) -> str | None:
        """Payload the first segment of the last successful plan carries."""
        return self._planned_start_payload_name

    @property
    def trajectory_name(self) -> str | None:
        return self._trajectory_name

    @property
    def skill_name(self) -> str:
        return self._skill_name

    def set_skill_name(self, name: str) -> None:
        """Name the curve after *name*. A renamed routine hides the curve drawn under
        the old name and forgets it: a new routine may take that name and its curve."""
        if name != self._skill_name and self._drawn_trajectory_name:
            self._hide_trajectory_visualization()
            self._drawn_trajectory_name = None
        self._skill_name = name

    def move_trajectory_to_placement(self) -> bool:
        """Put the drawn curve where the mounting offset and rotation say now,
        without asking NOVA for its poses again.

        False when that is not enough: nothing is drawn, or the reference frame
        changed, which moves the curve under another prim and needs a redraw.
        """
        name = self._drawn_trajectory_name
        parent_path = self._visualization_parent_path()
        if name is None or parent_path != self._visualization_parent:
            return False
        container_pose = self._container_pose()
        if parent_path is None or container_pose is None:
            return False
        return bool(
            get_trajectory_builder().set_container_pose(
                parent_path, name, container_pose
            )
        )

    def destroy(self) -> None:
        """Hide the curve, never remove it: a card is also closed to be built again,
        for an undo say, while the simulation may play. The curve lives in the
        session layer, so nothing of it is saved, and the next card of this routine
        draws it again in place."""
        self._cancel_visualize_task()
        self._hide_trajectory_visualization()
        self._drawn_trajectory_name = None
        self._visualization_parent = None

    def _cancel_visualize_task(self) -> None:
        """Stop any in-flight visualize_trajectory() build.

        Called whenever something else is about to authoritatively clear or
        replace the visualization (a fresh plan, an explicit invalidate, or
        teardown) so a stale build can't keep authoring USD after the caller
        has moved on to newer data.
        """
        if self._visualize_task is not None:
            self._visualize_task.cancel()
            self._visualize_task = None

    def adopt_plan(self, joint_trajectory: wb_v2_models.JointTrajectory) -> None:
        """Take a trajectory NOVA's routines service planned as this skill's plan.

        From here it is drawn, profiled and saved like a local plan.
        """
        self._planned_joint_trajectory = joint_trajectory
        self._planned_via_joint_positions = None
        self._planned_start_payload_name = None
        self._trajectory_planned = True
        self._trajectory_stale = False
        self._events.plan_complete.emit(joint_trajectory)

    def invalidate(self, remove_visualization: bool = False) -> None:
        carb.log_info(
            f"invalidate() called, was_planned={self._trajectory_planned}, "
            f"remove_visualization={remove_visualization}"
        )
        # By default keep the drawn curve and the planned trajectory in memory;
        # just mark them stale so the user still sees the last result until they
        # re-plan. Only an explicit request hides the curve.
        if remove_visualization:
            if self._trajectory_planned:
                self._trajectory_planned = False
                self._planned_joint_trajectory = None
                self._planned_via_joint_positions = None
            self._trajectory_stale = False
            self._cancel_visualize_task()
            self._hide_trajectory_visualization()
            self._publish_motion_profile(None)
        elif self._trajectory_planned:
            self._trajectory_stale = True
        for item in self._pose_model.items:
            item.reachable = None
            item.planned = None
        self._events.plan_invalidated.emit()

    def set_planned(self, planned: bool) -> None:
        self._trajectory_planned = planned

    def restore_trajectory(
        self,
        joint_trajectory: wb_v2_models.JointTrajectory,
        via_joint_positions: list[list[float]] | None = None,
    ) -> None:
        self._planned_joint_trajectory = joint_trajectory
        self._planned_via_joint_positions = via_joint_positions or None
        self._trajectory_planned = True
        self._trajectory_stale = False

    @property
    def trajectory_stale(self) -> bool:
        return self._trajectory_stale

    @staticmethod
    def _motion_profile(
        tcp_poses: list[list[float]],
        preview_times: list[float] | None,
        settings: dict,
        segment_boundaries: list[float] | None = None,
        preview_joints: list[list[float]] | None = None,
        preview_torques: list[list[float]] | None = None,
    ) -> MotionProfile | None:
        """Distance, speed and acceleration of the preview samples, and the
        joints they came from, or None when the plan carries no timing."""
        if not preview_times or len(tcp_poses) != len(preview_times):
            return None
        if len(tcp_poses) < 2:
            return None
        return compute_motion_profile(
            tcp_poses,
            preview_times,
            velocity_limit=settings.get("tcp_velocity"),
            acceleration_limit=settings.get("tcp_acceleration"),
            segment_boundaries=segment_boundaries,
            joint_positions_rad=preview_joints,
            joint_torques_nm=preview_torques,
        )

    async def _preview_torques(
        self,
        api_config: ApiConfiguration,
        params: tuple[str, str, str],
        trajectory: wb_v2_models.JointTrajectory,
        preview_indices: list[int],
    ) -> list[list[float]]:
        """The torques at the samples of the preview. Estimated on every sample
        of the plan and cut afterwards: the differences of a thinned-out
        trajectory flatten the acceleration peaks."""
        if not trajectory.times or len(trajectory.times) != len(
            trajectory.joint_positions
        ):
            return []
        torques = await self._estimated_torques(
            api_config, params, trajectory.joint_positions, trajectory.times
        )
        if len(torques) != len(trajectory.joint_positions):
            return []
        return [torques[index] for index in preview_indices]

    @staticmethod
    async def _estimated_torques(
        api_config: ApiConfiguration,
        params: tuple[str, str, str],
        joints: list[list[float]],
        times: list[float] | None,
    ) -> list[list[float]]:
        """The joint torques along the preview, estimated from the robot's dynamic
        model; none when the instance has no such model or the plan no timing."""
        if not times:
            return []
        cell, controller, motion_group = params
        try:
            (
                dh_parameters,
                bodies,
            ) = await get_command_routine_planner_service().joint_dynamics(
                api_config, cell, controller, motion_group
            )
        except SERVICE_ERRORS as exc:
            # Older instances have no dynamic model; the plot then stays empty.
            carb.log_warn(f"No joint torques for the motion profile: {exc}")
            return []
        # One Newton-Euler pass per sample; off the main thread, so Kit keeps drawing.
        return await asyncio.get_running_loop().run_in_executor(
            None, joint_torques, dh_parameters, bodies, joints, times
        )

    def _publish_motion_profile(self, profile: MotionProfile | None) -> None:
        if self._on_motion_profile:
            self._on_motion_profile(profile)

    def _mounting_offset(self) -> tuple[float, float, float] | None:
        """Visualization-only XYZ translation (mm) from the widget, or None
        when not wired."""
        if self._get_mounting_offset is None:
            return None
        return self._get_mounting_offset()

    def _mounting_rotation(self) -> tuple[float, float, float] | None:
        """Visualization-only XYZ rotation (degrees, extrinsic) from the
        widget, or None when not wired."""
        if self._get_mounting_rotation is None:
            return None
        return self._get_mounting_rotation()

    def _visualization_parent_path(self) -> str | None:
        """Prim the trajectory visualization is anchored to: the user-picked
        reference frame when set and valid, otherwise the motion group prim.
        Visualization only - never changes the planning request."""
        motion_group_prim_path = self._get_motion_group_prim_path()
        if self._get_reference_frame_path is None:
            return motion_group_prim_path
        reference_frame_path = self._get_reference_frame_path()
        if not reference_frame_path:
            return motion_group_prim_path
        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(reference_frame_path) if stage else None
        if prim and prim.IsValid():
            return reference_frame_path
        return motion_group_prim_path

    def _container_pose(self) -> list[float] | None:
        """Visualization-only local transform for the trajectory container.

        The curve waypoints are in the robot link_0 frame; the container is parented
        at ``_visualization_parent_path()`` (reference frame or motion group prim), so
        it must carry the pose of link_0 *relative to* that parent for the curve to
        land correctly. The mounting offset (translation, mm; rotation, degrees) is
        composed in the link_0 frame - rotation is applied first, then translation.
        Returns ``None`` only when the motion group / stage is unavailable.
        """
        motion_group_prim_path = self._get_motion_group_prim_path()
        stage = omni.usd.get_context().get_stage()
        if not motion_group_prim_path or stage is None:
            return None
        parent_path = self._visualization_parent_path()
        if parent_path is None:
            return None
        motion_group_prim = stage.GetPrimAtPath(motion_group_prim_path)
        link0 = (
            get_link_0_from_motion_group_prim(motion_group_prim)
            if motion_group_prim and motion_group_prim.IsValid()
            else None
        )
        link0_path = link0.GetPath().pathString if link0 else motion_group_prim_path

        # inv(parent_world) @ link0_world - the parent-relative pose of link_0.
        base = PrimUtils.get_relative_prim_pose(parent_path, link0_path)
        base_pose: list[float] = list(base.pose)

        offset = self._mounting_offset()
        rotation = self._mounting_rotation()
        if not offset and not rotation:
            return base_pose
        # Compose the mounting offset in the link_0 frame: rotate first, then
        # translate (mounting_matrix = T @ R).
        matrix = PrimUtils.pose_to_matrix(base_pose)
        mounting_matrix = np.eye(4)
        if rotation:
            rotation_vector = euler_to_rotvec(list(rotation), order="xyz", degrees=True)
            mounting_matrix[:3, :3] = rotvec_to_matrix(*rotation_vector)
        if offset:
            mounting_matrix[0, 3], mounting_matrix[1, 3], mounting_matrix[2, 3] = offset
        mounted_pose: list[float] = PrimUtils.matrix_to_pose(
            matrix @ mounting_matrix
        ).tolist()
        return mounted_pose

    async def visualize_trajectory(self, trajectory_color: list[float]) -> bool:
        """Render the trajectory curve. Returns True when the curve was drawn.

        Auto-visualize after planning, the window's Refresh action and the
        velocity-coloring toggle can all call this at once for the same curve. A
        call cancels the build in flight and starts its own in the same step, and
        that build waits for the cancelled one to unwind first, so two builds never
        write the curve together. A superseded call returns False; a caller that is
        cancelled itself gets the cancellation.
        """
        previous = self._visualize_task
        task: asyncio.Task[bool] = run_coroutine(
            self._visualize_after(previous, trajectory_color)
        )
        self._visualize_task = task
        if previous is not None:
            carb.log_info("visualize_trajectory(): cancelling the build in flight.")
            previous.cancel()
        try:
            return await task
        except asyncio.CancelledError:
            current = asyncio.current_task()
            if current is not None and current.cancelling():
                raise
            return False
        finally:
            if self._visualize_task is task:
                self._visualize_task = None

    async def _visualize_after(
        self, previous: asyncio.Task | None, trajectory_color: list[float]
    ) -> bool:
        if previous is not None:
            # wait() returns once the cancelled build is done, without raising.
            await asyncio.wait({previous})
        return await self._do_visualize_trajectory(trajectory_color)

    def _preview_samples(
        self, joint_trajectory: wb_v2_models.JointTrajectory
    ) -> tuple[list[int], list[list[float]], list[float] | None]:
        """The indices, joints and times of the curve's samples.

        Only the preview is thinned out; execution uses the full trajectory. FK and
        the curve build of many thousands of points block the main thread, and a
        sampled curve looks the same. The same indices sample the times, so the
        velocity gradient stays aligned.
        """
        joint_positions = joint_trajectory.joint_positions
        preview_indices = decimate_indices(len(joint_positions))
        preview_joints = [joint_positions[index] for index in preview_indices]
        times = joint_trajectory.times
        preview_times = (
            [times[index] for index in preview_indices]
            if times and len(times) == len(joint_positions)
            else None
        )
        return preview_indices, preview_joints, preview_times

    @staticmethod
    def _curve_color(
        trajectory_color: list[float], settings: dict, profile: MotionProfile | None
    ) -> tuple[int, int, int] | list[tuple[int, int, int]]:
        """Green for fast and red for slow when velocity coloring is on and the plan
        has timing; the solid color otherwise."""
        if not settings.get("velocity_coloring", False) or profile is None:
            return _solid_color(trajectory_color)
        # The legend in the rendering settings reads the same top speed.
        return speeds_to_colors(
            [speed for _, speed in profile.velocity], profile.color_top_speed
        )

    async def _do_visualize_trajectory(self, trajectory_color: list[float]) -> bool:
        api_config = self._get_api_config()
        params = self._get_stream_params()
        motion_group_prim_path = self._get_motion_group_prim_path()
        parent_prim_path = self._visualization_parent_path()
        joint_trajectory = self._planned_joint_trajectory
        if (
            not api_config
            or not params
            or not motion_group_prim_path
            or not parent_prim_path
            or not joint_trajectory
        ):
            carb.log_warn(
                f"visualize_trajectory: skipping - "
                f"api_config={bool(api_config)}, params={bool(params)}, "
                f"motion_group_prim_path={motion_group_prim_path}, "
                f"has_trajectory={joint_trajectory is not None}"
            )
            return False
        try:
            await self._build_curve(
                api_config, params, joint_trajectory, parent_prim_path, trajectory_color
            )
        except asyncio.CancelledError:
            carb.log_info(
                f"visualize_trajectory('{self._trajectory_name}') cancelled - "
                "superseded by a newer call."
            )
            raise
        except (*SERVICE_ERRORS, *CURVE_ERRORS) as exc:
            carb.log_warn(f"Trajectory visualization failed: {exc}")
            return False
        return True

    async def _build_curve(
        self,
        api_config: ApiConfiguration,
        params: tuple[str, str, str],
        joint_trajectory: wb_v2_models.JointTrajectory,
        parent_prim_path: str,
        trajectory_color: list[float],
    ) -> None:
        cell, controller, motion_group = params
        service = get_command_routine_planner_service()
        tcp_name = self._planned_tcp or self._get_selected_tcp()
        preview_indices, preview_joints, preview_times = self._preview_samples(
            joint_trajectory
        )
        tcp_poses = await service.forward_kinematics(
            api_configuration=api_config,
            cell=cell,
            controller=controller,
            motion_group=motion_group,
            joint_positions=preview_joints,
            tcp_name=tcp_name,
        )
        self._delete_visualizations_if_reparented(parent_prim_path)
        safe_name = Tf.MakeValidIdentifier(self._skill_name.replace(" ", "_"))
        self._trajectory_name = f"{safe_name}_trajectory"
        self._drawn_trajectory_name = self._trajectory_name
        carb.log_info(
            f"Creating trajectory '{self._trajectory_name}' under "
            f"{parent_prim_path} with {len(tcp_poses)} poses"
        )
        settings = self._get_settings()
        profile = self._motion_profile(
            tcp_poses,
            preview_times,
            settings,
            segment_boundary_times(joint_trajectory, len(self._pose_model.motions)),
            preview_joints,
            await self._preview_torques(
                api_config, params, joint_trajectory, preview_indices
            ),
        )
        self._publish_motion_profile(profile)
        color = self._curve_color(trajectory_color, settings, profile)
        self._last_color_list = color if isinstance(color, list) else None
        # Async build: yields to the Kit update loop between phases so a large
        # curve doesn't freeze the UI after planning.
        await get_trajectory_builder().create_trajectory_async(
            TrajectoryData(
                name=self._trajectory_name,
                parent_prim_path=parent_prim_path,
                poses=tcp_poses,
                options=TrajectoryOptions(color=color, width=10.0),
                container_pose=self._container_pose(),
            )
        )
        await self._draw_via_point_markers(service, api_config, params, tcp_name)

    async def _draw_via_point_markers(
        self,
        service: CommandRoutinePlannerService,
        api_config: ApiConfiguration,
        params: tuple[str, str, str],
        tcp_name: str | None,
    ) -> None:
        """Mark where the collision-free planner inserted via points on the curve.

        Markers are children of the trajectory prim, so they follow the reference
        frame and mounting offset and are removed together with the curve. They are
        decoration only: a failure here must not block Execute, which is gated on
        the curve having been drawn.
        """
        if not self._trajectory_name:
            return
        if not self._planned_via_joint_positions:
            # The markers of an earlier collision-free plan would stay otherwise.
            self._hide_via_point_markers()
            return
        cell, controller, motion_group = params
        try:
            via_poses = await service.forward_kinematics(
                api_configuration=api_config,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                joint_positions=self._planned_via_joint_positions,
                tcp_name=tcp_name,
            )
            get_trajectory_builder().create_marker(
                self._trajectory_name,
                TrajectoryMarker(prim=_VIA_POINT_MARKER, poses=via_poses),
            )
        except (*SERVICE_ERRORS, *CURVE_ERRORS) as exc:
            carb.log_warn(f"Failed to mark collision-free via points: {exc}")

    def _hide_via_point_markers(self) -> None:
        try:
            get_trajectory_builder().hide_markers(self._trajectory_name)
        except CURVE_ERRORS as exc:
            carb.log_warn(f"Failed to hide collision-free via points: {exc}")

    def update_trajectory_color(self, trajectory_color: list[float]) -> None:
        """Update the color of the existing trajectory visualization without re-computing FK."""
        if not self._trajectory_name:
            return
        try:
            trajectory_builder = get_trajectory_builder()
            # Preserve the velocity gradient: when the curve was drawn with a
            # per-segment color list, re-apply it rather than collapsing it to a
            # single solid color picked in settings.
            color: tuple[int, int, int] | list[tuple[int, int, int]] = (
                self._last_color_list
                if self._last_color_list is not None
                else _solid_color(trajectory_color)
            )
            trajectory_builder.update_trajectory(
                self._trajectory_name,
                PatchTrajectoryData(
                    options=TrajectoryOptions(color=color),
                ),
            )
        except CURVE_ERRORS as exc:
            carb.log_warn(f"Failed to update trajectory color: {exc}")

    # -- curve prims -------------------------------------------------------------
    #
    # Hiding and rewriting in place instead of removing and defining prims is
    # what keeps a replan from faulting PhysX on the GPU (CUDA error 700 in
    # Isaac Sim 6.1 while the scene is alive). Prims are only deleted on
    # teardown and when the parent prim changes, which happens on a reference
    # frame change, not on a replan.

    def _hide_trajectory_visualization(self) -> None:
        self._last_color_list = None
        self._trajectory_name = None
        if self._drawn_trajectory_name:
            self._set_curve_visible(self._drawn_trajectory_name, False)

    def _delete_trajectory_visualization(self) -> None:
        self._last_color_list = None
        self._trajectory_name = None
        name, self._drawn_trajectory_name = self._drawn_trajectory_name, None
        if name:
            self._remove_curve(name)

    def _delete_visualizations(self) -> None:
        self._delete_trajectory_visualization()
        self._visualization_parent = None

    def _delete_visualizations_if_reparented(self, parent_prim_path: str) -> None:
        """Prims cannot move to another parent in place, so a new reference
        frame is the one case that still deletes and redraws."""
        if self._visualization_parent not in (None, parent_prim_path):
            self._delete_visualizations()
        self._visualization_parent = parent_prim_path

    @staticmethod
    def _set_curve_visible(name: str, visible: bool) -> None:
        try:
            get_trajectory_builder().set_trajectory_visible(name, visible)
        except CURVE_ERRORS as exc:
            carb.log_verbose(f"Curve '{name}' visibility not changed: {exc}")

    @staticmethod
    def _remove_curve(name: str) -> None:
        try:
            get_trajectory_builder().remove_trajectory(name)
        except CURVE_ERRORS as exc:
            carb.log_verbose(f"Curve '{name}' not removed: {exc}")

import contextlib
from collections.abc import Iterator
from typing import Annotated, Any, TypeVar, Union, overload
import omni.usd
from pxr import Tf, Usd, UsdGeom, Gf, Sdf
from pydantic import conlist
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.visualization.models import (
    ColorInput,
    CustomPrim,
    GizmoPrim,
    SpherePrim,
    TrajectoryData,
    TrajectoryObject,
    TrajectoryOptions,
    PatchTrajectoryData,
    TrajectoryMarker,
)


@contextlib.contextmanager
def _session_edit_target(stage: Usd.Stage) -> Iterator[None]:
    """Temporarily redirect USD writes to the session layer.

    The session layer is not persisted to disk, so anything written here
    disappears when the stage is closed or the application restarts.
    """
    prev = stage.GetEditTarget()
    stage.SetEditTarget(stage.GetSessionLayer())
    try:
        yield
    finally:
        stage.SetEditTarget(prev)


# Type variable for generic helper methods
DataT = TypeVar("DataT")

MARKER_PREFIX = "marker_"


def _set_visibility(prim: Usd.Prim, visible: bool) -> None:
    token = UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible
    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(token)


def _marker_index(prim: Usd.Prim) -> int | None:
    name = prim.GetName()
    if not name.startswith(MARKER_PREFIX):
        return None
    try:
        return int(name[len(MARKER_PREFIX) :])
    except ValueError:
        return None


def _read_attribute(prim: Usd.Prim, name: str, default: Any) -> Any:
    attribute = prim.GetAttribute(name)
    return attribute.Get() if attribute.IsValid() else default


def _to_rgb_bytes(color: Gf.Vec3f) -> tuple[int, int, int]:
    return (int(color[0] * 255), int(color[1] * 255), int(color[2] * 255))


def _read_poses(trajectory_prim: Usd.Prim) -> list[list[float]]:
    pose_values = _read_attribute(trajectory_prim, "trajectory:poses", [])
    if not pose_values:
        return []
    # TrajectoryObject.poses is a list of 6-value lists; zip yields
    # tuples, which pydantic was quietly converting.
    return [list(pose) for pose in zip(*[iter(pose_values)] * 6)]


def _read_color(trajectory_prim: Usd.Prim) -> ColorInput:
    if _read_attribute(trajectory_prim, "trajectory:color_per_segment", False):
        colors = _read_attribute(trajectory_prim, "trajectory:color", [])
        return [_to_rgb_bytes(color) for color in colors] or [(255, 255, 255)]
    return _to_rgb_bytes(
        _read_attribute(trajectory_prim, "trajectory:color", Gf.Vec3f(1.0, 1.0, 1.0))
    )


def _read_width(trajectory_prim: Usd.Prim) -> float | list[float]:
    default = (
        [20.0]
        if _read_attribute(trajectory_prim, "trajectory:width_per_segment", False)
        else 20.0
    )
    width: float | list[float] = _read_attribute(
        trajectory_prim, "trajectory:width", default
    )
    return width


class TrajectoryBuilder:
    """Draws trajectories as BasisCurves under ``<parent>/trajectories/<name>``.

    Every prim is written in place and hidden instead of removed while it may
    be drawn again: PhysX on the GPU faults (CUDA error 700, Isaac Sim 6.1)
    when a prim is removed and defined again while its scene is alive, and a
    replan draws while the robot runs. Only remove_trajectory() and
    remove_markers() delete prims.
    """

    #: Where each trajectory was drawn, shared by every builder because
    #: get_trajectory_builder() makes a new one per call. A path is checked
    #: against the prim's name before use, so a stale entry costs one walk.
    _trajectory_paths_by_name: dict[str, str] = {}

    def draw_curve(
        self,
        curve_path: str,
        waypoints: list[tuple[float, float, float]],
        width: Union[float, list[float]],
        color: Union[Gf.Vec3f, list[Gf.Vec3f]],
    ) -> None:
        """Author the curve at *curve_path*, rewriting an existing prim in place."""
        stage = omni.usd.get_context().get_stage()
        curve = UsdGeom.BasisCurves.Define(stage, curve_path)
        curve.CreatePointsAttr().Set(waypoints)
        curve.CreateCurveVertexCountsAttr().Set([len(waypoints)])
        curve.CreateTypeAttr().Set(UsdGeom.Tokens.linear)
        vertex_widths = (
            self._map_segments_to_vertices(width, len(waypoints))
            if isinstance(width, list)
            else [width] * len(waypoints)
        )
        curve.CreateWidthsAttr().Set(
            [SceneUtils.millimeters_to_stage_value(w, stage) for w in vertex_widths]
        )
        self._set_display_color(curve, color, len(waypoints))
        trajectory_prim = curve.GetPrim().GetParent()
        if trajectory_prim.IsValid():
            # The trajectory Xform is the selection group of its curve.
            trajectory_prim.SetMetadata("kind", "group")

    def _set_display_color(
        self,
        curve: UsdGeom.BasisCurves,
        color: Union[Gf.Vec3f, list[Gf.Vec3f]],
        vertex_count: int,
    ) -> None:
        # One primvar for both cases, so a redraw can switch between a gradient
        # and a single color without leaving stale values behind.
        primvar = UsdGeom.PrimvarsAPI(curve.GetPrim()).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray
        )
        if isinstance(color, list):
            primvar.Set(self._map_segments_to_vertices(color, vertex_count))
            primvar.SetInterpolation(UsdGeom.Tokens.vertex)
            return
        primvar.Set([color])
        primvar.SetInterpolation(UsdGeom.Tokens.constant)

    @staticmethod
    def _curve_waypoints(
        stage: Usd.Stage, poses: list[list[float]]
    ) -> list[tuple[float, float, float]]:
        def stage_value(value: float) -> float:
            return SceneUtils.millimeters_to_stage_value(value, stage)

        return [
            (stage_value(pose[0]), stage_value(pose[1]), stage_value(pose[2]))
            for pose in poses
        ]

    def rgb_to_vec3f(self, rgb: tuple[int, int, int]) -> Gf.Vec3f:
        return Gf.Vec3f(rgb[0] / 255.0, rgb[1] / 255.0, rgb[2] / 255.0)

    def _map_segments_to_vertices(self, segment_data: list, num_vertices: int) -> list:
        """Map per-segment data to per-vertex data for USD curves.

        OpenUSD BasisCurves require per-vertex data for properties like colors and widths,
        but trajectory data is naturally per-segment (the line between two points).
        This method converts N-1 segment values to N vertex values for USD compatibility.

        Example: Triangle with 4 vertices [A,B,C,A] has 3 segments [A→B, B→C, C→A]
        - Input: 3 segment colors [red, green, blue]
        - Output: 4 vertex colors [red, red, green, blue]
        - Result: USD interpolates smoothly between vertices creating gradient effects

        Args:
            segment_data: list of per-segment values (colors, widths, etc.)
                        Length should be num_vertices - 1 for closed curves
            num_vertices: Number of vertices in the curve (points in trajectory)

        Returns:
            list of per-vertex values mapped from segment data
            Length equals num_vertices for direct USD consumption

        USD Technical Note:
            - Uses vertex interpolation (not constant per-segment)
            - First vertex gets first segment data
            - Last vertex gets last segment data
            - Middle vertices get data from the segment they initiate
            - This creates smooth transitions when USD interpolates between vertices
        """
        vertex_data = []
        for i in range(num_vertices):
            if i == 0:
                # First vertex uses first segment data
                vertex_data.append(segment_data[0])
            elif i == num_vertices - 1:
                # Last vertex uses last segment data
                vertex_data.append(
                    segment_data[min(len(segment_data) - 1, num_vertices - 2)]
                )
            else:
                # Middle vertices use the data of the segment they start
                vertex_data.append(segment_data[min(i - 1, len(segment_data) - 1)])
        return vertex_data

    @overload
    def _normalize_segment_list(
        self, data: list[DataT], target_length: int, default_value: DataT
    ) -> list[DataT]: ...

    @overload
    def _normalize_segment_list(
        self, data: DataT, target_length: int, default_value: DataT
    ) -> DataT: ...

    def _normalize_segment_list(
        self,
        data: Union[DataT, list[DataT]],
        target_length: int,
        default_value: DataT,
    ) -> Union[DataT, list[DataT]]:
        """Normalize segment data to match the required number of segments.

        Handles the common pattern of ensuring a list has exactly the right number
        of elements by padding with defaults or truncating excess items.

        Args:
            data: Single value or list of values
            target_length: Required number of segments (list length)
            default_value: Value to use for padding if too few elements

        Returns:
            Single value (if input was single) or list with exactly target_length items

        Examples:
            _normalize_segment_list([1, 2], 4, 0) -> [1, 2, 0, 0]  # pad with defaults
            _normalize_segment_list([1, 2, 3, 4, 5], 3, 0) -> [1, 2, 3]  # truncate excess
            _normalize_segment_list([1, 2, 3], 3, 0) -> [1, 2, 3]  # exact match
            _normalize_segment_list(42, 3, 0) -> 42  # single value unchanged
        """
        # Single value case - return as-is
        if not isinstance(data, list):
            return data

        # list case - normalize length
        if len(data) < target_length:
            # Too few values - pad with defaults
            return data + [default_value] * (target_length - len(data))
        elif len(data) > target_length:
            # Too many values - truncate to required length
            return data[:target_length]
        else:
            # Exact match - return as-is
            return data

    def _process_trajectory_options(
        self, options: TrajectoryOptions, num_segments: int
    ) -> tuple[Union[float, list[float]], Union[Gf.Vec3f, list[Gf.Vec3f]]]:
        """Process trajectory options to handle both single values and per-segment lists"""

        # Process width using the extracted helper method
        width = self._normalize_segment_list(options.width, num_segments, 10.0)

        # Process color using the same helper method, then convert to Vec3f
        if isinstance(options.color, list):
            # Normalize the color list first, then convert each RGB to Vec3f
            normalized_colors = self._normalize_segment_list(
                options.color, num_segments, (255, 255, 255)
            )
            color = [self.rgb_to_vec3f(rgb) for rgb in normalized_colors]
        else:
            # Single color case - convert directly
            color = self.rgb_to_vec3f(options.color)

        return width, color

    def _register_trajectory(
        self,
        name: str,
        trajectory_path: str,
        poses: list[Annotated[list[float], conlist(float, min_length=6, max_length=6)]],
        trajectory_options: TrajectoryOptions,
    ) -> None:
        stage = omni.usd.get_context().get_stage()
        trajectory_prim = stage.GetPrimAtPath(trajectory_path)
        self._trajectory_paths_by_name[name] = trajectory_path

        self._set_attribute(
            trajectory_prim, "trajectory:name", Sdf.ValueTypeNames.String, name
        )
        self._set_attribute(
            trajectory_prim,
            "trajectory:poses",
            Sdf.ValueTypeNames.FloatArray,
            [value for pose in poses for value in pose],
        )

        color = trajectory_options.color
        if isinstance(color, list):
            self._set_attribute(
                trajectory_prim,
                "trajectory:color",
                Sdf.ValueTypeNames.Float3Array,
                [self.rgb_to_vec3f(rgb) for rgb in color],
            )
        else:
            self._set_attribute(
                trajectory_prim,
                "trajectory:color",
                Sdf.ValueTypeNames.Float3,
                self.rgb_to_vec3f(color),
            )
        self._set_attribute(
            trajectory_prim,
            "trajectory:color_per_segment",
            Sdf.ValueTypeNames.Bool,
            isinstance(color, list),
        )

        width = trajectory_options.width
        self._set_attribute(
            trajectory_prim,
            "trajectory:width",
            Sdf.ValueTypeNames.FloatArray
            if isinstance(width, list)
            else Sdf.ValueTypeNames.Float,
            width,
        )
        self._set_attribute(
            trajectory_prim,
            "trajectory:width_per_segment",
            Sdf.ValueTypeNames.Bool,
            isinstance(width, list),
        )

    @staticmethod
    def _set_attribute(
        prim: Usd.Prim, name: str, type_name: Sdf.ValueTypeName, value: object
    ) -> None:
        # A gradient and a single color store as different types; on a redraw
        # the old attribute has to go before the new type can be created.
        attribute = prim.GetAttribute(name)
        if attribute and attribute.GetTypeName() != type_name:
            prim.RemoveProperty(name)
        prim.CreateAttribute(name, type_name).Set(value)

    @staticmethod
    def _apply_container_pose(
        stage: Usd.Stage, trajectory_path: str, container_pose: list[float] | None
    ) -> None:
        """Author a visualization-only local transform on the trajectory container.

        The curve waypoints are in the robot link_0 frame, so the container is given
        the pose of link_0 relative to its parent prim (plus any external-axis
        offset). ``set_prim_pose`` handles the mm->stage-unit scaling, but only writes
        ops that already exist, so the translate/orient ops are ensured first."""
        if not container_pose:
            return
        xform = UsdGeom.Xform.Get(stage, trajectory_path)
        if not xform:
            return
        prim = xform.GetPrim()
        if not prim.HasAttribute("xformOp:translate"):
            xform.AddTranslateOp()
        if not prim.HasAttribute("xformOp:orient"):
            xform.AddOrientOp()
        PrimUtils.set_prim_pose(
            trajectory_path, WSPose(pose=list(container_pose)), stage=stage
        )

    @staticmethod
    def _container_path(parent_prim_path: str, name: str) -> str:
        return f"{parent_prim_path}/trajectories/{Tf.MakeValidIdentifier(name)}"

    @staticmethod
    def _trajectory_paths(trajectory_data: TrajectoryData) -> tuple[str, str, str]:
        """The sanitized name, the container path and the curve path."""
        name = Tf.MakeValidIdentifier(trajectory_data.name)
        trajectory_path = TrajectoryBuilder._container_path(
            trajectory_data.parent_prim_path, name
        )
        return name, trajectory_path, f"{trajectory_path}/curve"

    def set_container_pose(
        self, parent_prim_path: str, name: str, container_pose: list[float]
    ) -> bool:
        """Move a drawn trajectory, its curve and markers, to *container_pose*
        (mm and rotation vector, relative to *parent_prim_path*) without drawing it
        again. False when no trajectory of that name hangs from that prim."""
        stage = omni.usd.get_context().get_stage()
        path = self._container_path(parent_prim_path, name)
        if stage is None or not stage.GetPrimAtPath(path).IsValid():
            return False
        with _session_edit_target(stage):
            self._apply_container_pose(stage, path, container_pose)
        return True

    @staticmethod
    def _require_two_poses(trajectory_data: TrajectoryData) -> None:
        if len(trajectory_data.poses) < 2:
            raise ValueError("Trajectory must have at least 2 poses")

    def _author_container(
        self, stage: Usd.Stage, trajectory_data: TrajectoryData, trajectory_path: str
    ) -> None:
        stage.DefinePrim(f"{trajectory_data.parent_prim_path}/trajectories", "Scope")
        container = UsdGeom.Xform.Define(stage, trajectory_path)
        # A container hidden by set_trajectory_visible() comes back with its new curve.
        _set_visibility(container.GetPrim(), True)
        self._apply_container_pose(
            stage, trajectory_path, trajectory_data.container_pose
        )

    def _author_curve(
        self, stage: Usd.Stage, trajectory_data: TrajectoryData, curve_path: str
    ) -> None:
        width, color = self._process_trajectory_options(
            trajectory_data.options, len(trajectory_data.poses) - 1
        )
        self.draw_curve(
            curve_path=curve_path,
            waypoints=self._curve_waypoints(stage, trajectory_data.poses),
            width=width,
            color=color,
        )

    def create_trajectory(self, trajectory_data: TrajectoryData) -> None:
        """Create a new trajectory; a trajectory of that name must not exist yet."""
        stage = omni.usd.get_context().get_stage()
        name, trajectory_path, curve_path = self._trajectory_paths(trajectory_data)
        if stage.GetPrimAtPath(curve_path):
            raise ValueError(f"Trajectory '{name}' already exists")
        self.draw_trajectory(trajectory_data)

    def draw_trajectory(self, trajectory_data: TrajectoryData) -> None:
        """Create the trajectory, or rewrite the one of that name in place."""
        stage = omni.usd.get_context().get_stage()
        name, trajectory_path, curve_path = self._trajectory_paths(trajectory_data)
        self._require_two_poses(trajectory_data)
        with _session_edit_target(stage):
            self._author_container(stage, trajectory_data, trajectory_path)
            self._author_curve(stage, trajectory_data, curve_path)
            self._register_trajectory(
                name=name,
                trajectory_path=trajectory_path,
                poses=trajectory_data.poses,
                trajectory_options=trajectory_data.options,
            )

    async def create_trajectory_async(self, trajectory_data: TrajectoryData) -> None:
        """Build a trajectory curve without blocking the main thread.

        Same result as ``draw_trajectory`` but yields to the Kit update loop
        between phases so the viewport/UI stays responsive while a large curve is
        authored. The visible geometry is drawn before the (non-visual)
        persistence metadata so the curve appears as early as possible.
        """
        import omni.kit.app

        stage = omni.usd.get_context().get_stage()
        name, trajectory_path, curve_path = self._trajectory_paths(trajectory_data)
        self._require_two_poses(trajectory_data)

        # Yield first so the UI (e.g. the progress bar) updates before any
        # authoring work starts on the main thread.
        await omni.kit.app.get_app().next_update_async()

        with _session_edit_target(stage):
            self._author_container(stage, trajectory_data, trajectory_path)
        await omni.kit.app.get_app().next_update_async()

        with _session_edit_target(stage):
            self._author_curve(stage, trajectory_data, curve_path)
        await omni.kit.app.get_app().next_update_async()

        with _session_edit_target(stage):
            self._register_trajectory(
                name=name,
                trajectory_path=trajectory_path,
                poses=trajectory_data.poses,
                trajectory_options=trajectory_data.options,
            )

    def update_trajectory(
        self, name: str, trajectory_data: PatchTrajectoryData
    ) -> None:
        is_valid, error_msg = self.is_trajectory_valid(name)
        if not is_valid:
            raise KeyError(error_msg or f"Trajectory '{name}' not created yet")

        trajectory = self.get_trajectory(name)
        trajectory_path = trajectory.path

        options = trajectory_data.options
        color_rgb = (
            options.color
            if options and options.color is not None
            else trajectory.options.color
        )
        width = (
            options.width
            if options and options.width is not None
            else trajectory.options.width
        )
        poses = (
            trajectory_data.poses
            if trajectory_data.poses is not None
            else trajectory.poses
        )

        num_segments = len(poses) - 1
        if num_segments < 1:
            raise ValueError("Trajectory must have at least 2 poses")

        updated_options = TrajectoryOptions(color=color_rgb, width=width)
        processed_width, processed_color = self._process_trajectory_options(
            updated_options, num_segments
        )

        stage = omni.usd.get_context().get_stage()
        with _session_edit_target(stage):
            curve_path = f"{trajectory_path}/curve"
            self.draw_curve(
                curve_path=curve_path,
                waypoints=self._curve_waypoints(stage, poses),
                width=processed_width,
                color=processed_color,
            )
            self._register_trajectory(
                name=name,
                trajectory_path=trajectory_path,
                poses=poses,
                trajectory_options=updated_options,
            )

    def list_trajectories(self) -> list[TrajectoryObject]:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            # A closed stage took its curves with it.
            return []
        trajectories = []
        processed_names = set()  # Track processed trajectory names to avoid duplicates

        for prim in stage.Traverse():
            if prim.GetTypeName() != "BasisCurves":
                continue
            # A trajectory curve is a direct child of its trajectory Xform.
            trajectory = self._read_trajectory(prim.GetParent())
            if trajectory is None or trajectory.name in processed_names:
                continue
            processed_names.add(trajectory.name)
            trajectories.append(trajectory)
        return trajectories

    @staticmethod
    def _read_trajectory(trajectory_prim: Usd.Prim) -> TrajectoryObject | None:
        """The trajectory the Xform holds, or None for a prim that holds none."""
        if not trajectory_prim or not trajectory_prim.IsValid():
            return None
        name = _read_attribute(trajectory_prim, "trajectory:name", None)
        if not name:
            return None
        return TrajectoryObject(
            name=name,
            path=trajectory_prim.GetPath().pathString,
            poses=_read_poses(trajectory_prim),
            options=TrajectoryOptions(
                color=_read_color(trajectory_prim), width=_read_width(trajectory_prim)
            ),
        )

    def remove_trajectory(self, name: str) -> None:
        trajectory_path = self.trajectory_path(name)
        stage = omni.usd.get_context().get_stage()
        with _session_edit_target(stage):
            stage.RemovePrim(trajectory_path)
        self._trajectory_paths_by_name.pop(name, None)

    def set_trajectory_visible(self, name: str, visible: bool) -> None:
        """Hide or show a drawn trajectory with its markers, keeping its prims."""
        trajectory_path = self.trajectory_path(name)
        stage = omni.usd.get_context().get_stage()
        with _session_edit_target(stage):
            _set_visibility(stage.GetPrimAtPath(trajectory_path), visible)

    def trajectory_path(self, name: str) -> str:
        """The prim path of the trajectory, without reading its poses."""
        # The path it was drawn at first: walking the whole stage runs on every
        # replan, hide and recolour of every card.
        stage = omni.usd.get_context().get_stage()
        known_path = self._trajectory_paths_by_name.get(name)
        if stage is not None and known_path:
            known_prim = stage.GetPrimAtPath(known_path)
            if known_prim and known_prim.GetAttribute("trajectory:name").Get() == name:
                return known_path
        trajectory = next((t for t in self.list_trajectories() if t.name == name), None)
        if trajectory is None:
            raise KeyError(f"Trajectory '{name}' not found")
        self._trajectory_paths_by_name[name] = trajectory.path
        return trajectory.path

    def get_trajectory(self, name: str) -> TrajectoryObject:
        stage = omni.usd.get_context().get_stage()
        trajectory = self._read_trajectory(
            stage.GetPrimAtPath(self.trajectory_path(name))
        )
        if trajectory is None:
            raise KeyError(f"Trajectory '{name}' not found")
        return trajectory

    def create_marker(self, name: str, marker_data: TrajectoryMarker) -> None:
        """Place one marker per pose, reusing the marker prims of an earlier
        call and hiding the ones no longer needed.

        A marker keeps the kind it was first drawn with; call remove_markers()
        before switching between gizmo, custom and sphere markers.
        """
        stage = omni.usd.get_context().get_stage()
        markers_base_path = f"{self.trajectory_path(name)}/markers"
        with _session_edit_target(stage):
            if not marker_data.poses and not stage.GetPrimAtPath(markers_base_path):
                return
            UsdGeom.Xform.Define(stage, markers_base_path)
            for index, pose in enumerate(marker_data.poses):
                self._author_marker(
                    stage,
                    f"{markers_base_path}/{MARKER_PREFIX}{index}",
                    marker_data.prim,
                    pose,
                )
            self._hide_markers_from(stage, markers_base_path, len(marker_data.poses))

    def _author_marker(
        self,
        stage: Usd.Stage,
        marker_path: str,
        marker_prim: GizmoPrim | CustomPrim | SpherePrim,
        pose: list[float],
    ) -> None:
        is_new = not stage.GetPrimAtPath(marker_path)
        if is_new and marker_prim.type == "gizmo":
            # Local import to avoid a circular import: the command_routine_planner UI
            # package imports this visualization layer (planning_orchestrator).
            from wandelbots.omni.utils.pose_prim import (
                embed_gizmo,
            )

            # The gizmo replaces the prim spec, so it goes in before the xformOps.
            embed_gizmo(stage, marker_path)

        xform = UsdGeom.Xform.Define(stage, marker_path)
        _set_visibility(xform.GetPrim(), True)
        ops = {op.GetOpName() for op in xform.GetOrderedXformOps()}
        if "xformOp:translate" not in ops:
            xform.AddTranslateOp()
        if "xformOp:orient" not in ops:
            xform.AddOrientOp()
        if "xformOp:scale" not in ops:
            xform.AddScaleOp()

        PrimUtils.set_prim_pose(marker_path, WSPose(pose=list(pose)))
        if is_new and marker_prim.type == "custom":
            xform.GetPrim().GetReferences().AddInternalReference(
                Sdf.Path(marker_prim.custom_prim_path)
            )
        if marker_prim.type == "sphere":
            self._define_marker_sphere(stage, marker_path, marker_prim)

    @staticmethod
    def _hide_markers_from(
        stage: Usd.Stage, markers_base_path: str, count: int
    ) -> None:
        base = stage.GetPrimAtPath(markers_base_path)
        if not base:
            return
        for child in base.GetChildren():
            index = _marker_index(child)
            if index is not None and index >= count:
                _set_visibility(child, False)

    def hide_markers(self, name: str) -> None:
        """Hide every marker of the trajectory, keeping the prims for reuse."""
        markers_path = f"{self.trajectory_path(name)}/markers"
        stage = omni.usd.get_context().get_stage()
        with _session_edit_target(stage):
            self._hide_markers_from(stage, markers_path, 0)

    def _define_marker_sphere(
        self, stage: Usd.Stage, marker_path: str, sphere_prim: SpherePrim
    ) -> None:
        sphere = UsdGeom.Sphere.Define(stage, f"{marker_path}/sphere")
        # The curve widths in this file divide by 1000, which only holds on a
        # metre stage. Going through SceneUtils keeps the marker visible on a
        # centimetre or millimetre stage too.
        radius = SceneUtils.millimeters_to_stage_value(sphere_prim.radius)
        sphere.CreateRadiusAttr(radius)
        sphere.CreateExtentAttr([(-radius, -radius, -radius), (radius, radius, radius)])
        sphere.CreateDisplayColorAttr([self.rgb_to_vec3f(sphere_prim.color)])

    def remove_markers(self, name: str) -> None:
        markers_path = f"{self.trajectory_path(name)}/markers"
        stage = omni.usd.get_context().get_stage()
        with _session_edit_target(stage):
            stage.RemovePrim(markers_path)

    def is_trajectory_valid(self, name: str) -> tuple[bool, str | None]:
        """Check if a trajectory exists and is valid.

        Args:
            name: Name of the trajectory to check

        Returns:
            Tuple of (is_valid, error_message)
            - is_valid: True if trajectory exists and is valid, False otherwise
            - error_message: None if valid, error description if invalid
        """
        try:
            self.trajectory_path(name)
            return True, None
        except KeyError as e:
            return False, str(e)


def get_trajectory_builder():
    return TrajectoryBuilder()

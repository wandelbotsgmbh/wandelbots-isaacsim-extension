from typing import Any

import omni.ui.scene as sc
import wandelbots_api_client.v2 as wb
from wandelbots.omni.utils.mesh import MeshUtils
import wandelbots.omni.ui.colors as color_utils


class ManipulatorMesh(sc.Manipulator):
    def __init__(
        self,
        transform: sc.Transform,
        vertices: list[tuple[float, float, float]],
        color: color_utils.ColorRGBA = [1.0, 1.0, 1.0, 0.15],
        filled: bool = False,
        **kwargs: Any,
    ) -> None:
        super().__init__(**kwargs)
        self._angle = 0
        self._transform = transform
        self._vertices = vertices
        self._face_boundaries = MeshUtils.get_boundary_edges_from_triangles(
            self._vertices
        )
        self._triangle_count = len(self._vertices) // 3
        self._color = color
        self._filled = filled
        self._rendered = False
        self._scene_transform: sc.Transform | None = None

    def on_build(self):
        with sc.Transform(transform=self._transform) as self._scene_transform:
            if self._filled:
                # Filled faces come from the triangles themselves. A merged
                # face is only an outline, and filling it is wrong wherever
                # it is not flat and convex.
                corner_count = 3 * self._triangle_count
                sc.PolygonMesh(
                    positions=self._vertices[:corner_count],
                    colors=[self._color] * corner_count,
                    vertex_counts=[3] * self._triangle_count,
                    vertex_indices=list(range(corner_count)),
                )
            else:
                # Render each face boundary as wireframe edges
                for boundary_vertices in self._face_boundaries:
                    for i in range(len(boundary_vertices)):
                        v1 = boundary_vertices[i]
                        v2 = boundary_vertices[(i + 1) % len(boundary_vertices)]
                        sc.Line(v1, v2, color=self._color)

        # Redraw all
        if not self._rendered:
            self.invalidate()
            self._rendered = True

    def set_transform(self, transform: sc.Matrix44) -> None:
        self._transform = transform
        self.invalidate()

    @property
    def color(self) -> color_utils.ColorRGBA:
        return self._color

    @color.setter
    def color(self, value: color_utils.ColorRGBA) -> None:
        self._color = value
        self.invalidate()

    @property
    def filled(self) -> bool:
        return self._filled

    @filled.setter
    def filled(self, value: bool) -> None:
        self._filled = value
        self.invalidate()


def collider_pose_values(collider: wb.models.Collider) -> list[float]:
    """The collider's offset from its reference frame as NOVA sends it:
    position in millimeters followed by a rotation vector in radians. A
    collider without a pose sits at the frame's origin."""
    pose = collider.pose
    if pose is None:
        return [0.0] * 6
    position = pose.position if pose.position else [0.0, 0.0, 0.0]
    orientation = pose.orientation if pose.orientation else [0.0, 0.0, 0.0]
    return [float(value) for value in list(position) + list(orientation)]


def collider_shape_type(collider: wb.models.Collider) -> str:
    """The shape discriminator, for log messages. NOVA can send a shape this
    client version does not know, which leaves no instance to read it from."""
    shape = collider.shape.actual_instance
    if shape is None:
        return "unknown"
    return shape.shape_type


def create_from_collider(
    collider: wb.models.Collider,
    transform: sc.Transform,
    color: color_utils.ColorRGBA = [1.0, 1.0, 1.0, 0.15],
    filled: bool = False,
    visible: bool = True,
) -> ManipulatorMesh | None:
    if isinstance(collider.shape.actual_instance, wb.models.ConvexHull):
        convex_hull = collider.shape.actual_instance

        # Triangulate the convex hull vertices
        vertices, faces, _ = MeshUtils.triangulate_convex_hull(convex_hull.vertices)

        # Convert indexed faces to flat vertex list for rendering
        triangulated_vertices: list[tuple[float, float, float]] = []
        for face in faces:
            for idx in face:
                x, y, z = vertices[idx]
                triangulated_vertices.append((x, y, z))

        return ManipulatorMesh(
            transform=transform,
            vertices=triangulated_vertices,
            color=color,
            filled=filled,
            visible=visible,
        )

    return None

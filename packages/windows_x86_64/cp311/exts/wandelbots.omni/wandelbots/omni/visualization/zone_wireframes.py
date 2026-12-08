"""The lines a safety zone is drawn with in wireframe mode.

Everything is in millimetres in the frame of the zone part, the same points the
solid is made of, so the wire and the block always meet.
"""

from __future__ import annotations

import numpy as np

__all__ = [
    "capsule_outline",
    "cylinder_outline",
    "lozenge_outline",
    "mesh_edges",
    "sphere_outline",
]

# Edges between faces that bend by less than this are not edges of the shape
# but the seam of a triangulated flat face.
_COPLANAR_COSINE = float(np.cos(np.radians(0.5)))
# A ring or an arc of a round shape; smooth enough to read as a circle.
_SEGMENTS = 48
_CORNER_SEGMENTS = 12

Polyline = np.ndarray


def mesh_edges(vertices: np.ndarray, faces: list[list[int]]) -> list[Polyline]:
    """The edges of a mesh as two-point lines, each one once.

    An edge between two faces that lie in one plane is left out: a box made of
    triangles shows its twelve edges, not the diagonals of its sides.
    """
    points = np.asarray(vertices, dtype=float)
    normals = [_face_normal(points, face) for face in faces]
    sides: dict[tuple[int, int], list[int]] = {}
    for index, face in enumerate(faces):
        for start, end in zip(face, [*face[1:], face[0]]):
            sides.setdefault((min(start, end), max(start, end)), []).append(index)
    return [
        np.array([points[start], points[end]])
        for (start, end), owners in sides.items()
        if _is_edge(normals, owners)
    ]


def sphere_outline(radius: float) -> list[Polyline]:
    """Three great circles, one in each coordinate plane."""
    return [
        _circle(radius, (0, 1)),
        _circle(radius, (0, 2)),
        _circle(radius, (1, 2)),
    ]


def cylinder_outline(radius: float, height: float) -> list[Polyline]:
    """The ring at each end and a line down each side, along z."""
    half = height / 2.0
    sides = [
        np.array([[x, y, -half], [x, y, half]])
        for x, y in ((radius, 0.0), (-radius, 0.0), (0.0, radius), (0.0, -radius))
    ]
    return [_circle(radius, (0, 1), -half), _circle(radius, (0, 1), half), *sides]


def capsule_outline(radius: float, cylinder_height: float) -> list[Polyline]:
    """The ring at each end of the cylinder part and the outline of the capsule
    seen along x and along y."""
    half = cylinder_height / 2.0
    return [
        _circle(radius, (0, 1), -half),
        _circle(radius, (0, 1), half),
        _stadium(radius, half, length_axis=2, width_axis=0),
        _stadium(radius, half, length_axis=2, width_axis=1),
    ]


def lozenge_outline(radius: float, half_x: float, half_y: float) -> list[Polyline]:
    """A slab with rounded corners: the outline at mid height and the outline of
    the section along x and along y."""
    return [
        _rounded_rectangle(radius, half_x, half_y),
        _stadium(radius, half_x, length_axis=0, width_axis=2),
        _stadium(radius, half_y, length_axis=1, width_axis=2),
    ]


def _face_normal(points: np.ndarray, face: list[int]) -> np.ndarray:
    """Newell's normal, which also holds for a polygon that is not convex."""
    corners = points[face]
    following = np.roll(corners, -1, axis=0)
    normal = np.array(
        [
            np.sum(
                (corners[:, 1] - following[:, 1]) * (corners[:, 2] + following[:, 2])
            ),
            np.sum(
                (corners[:, 2] - following[:, 2]) * (corners[:, 0] + following[:, 0])
            ),
            np.sum(
                (corners[:, 0] - following[:, 0]) * (corners[:, 1] + following[:, 1])
            ),
        ]
    )
    length = float(np.linalg.norm(normal))
    return normal / length if length > 0.0 else normal


def _is_edge(normals: list[np.ndarray], owners: list[int]) -> bool:
    if len(owners) != 2:
        return True
    return float(np.dot(normals[owners[0]], normals[owners[1]])) < _COPLANAR_COSINE


def _circle(
    radius: float, axes: tuple[int, int], offset: float = 0.0, start: float = 0.0
) -> Polyline:
    """A closed ring in the plane of two coordinate axes, at *offset* along the
    third."""
    return _arc(radius, axes, offset, start, 2.0 * np.pi)


def _arc(
    radius: float,
    axes: tuple[int, int],
    offset: float,
    start: float,
    sweep: float,
    centre: tuple[float, float] = (0.0, 0.0),
    count: int = _SEGMENTS,
) -> Polyline:
    angles = start + np.linspace(0.0, sweep, count + 1)
    points = np.full((count + 1, 3), offset, dtype=float)
    points[:, axes[0]] = centre[0] + radius * np.cos(angles)
    points[:, axes[1]] = centre[1] + radius * np.sin(angles)
    return points


def _stadium(
    radius: float, half_length: float, length_axis: int, width_axis: int
) -> Polyline:
    """A closed outline of two straight lines joined by half circles, in the
    plane of two coordinate axes: the section of a capsule."""
    plane = (length_axis, width_axis)
    top = np.array([[-half_length, radius], [half_length, radius]])
    bottom = np.array([[half_length, -radius], [-half_length, -radius]])
    far = _arc_in_plane(radius, np.pi / 2.0, -np.pi, (half_length, 0.0))
    near = _arc_in_plane(radius, -np.pi / 2.0, -np.pi, (-half_length, 0.0))
    # The arcs start where the straight lines end, so their end points are shared.
    flat = np.vstack([top, far[1:-1], bottom, near[1:]])
    points = np.zeros((len(flat), 3))
    points[:, plane[0]] = flat[:, 0]
    points[:, plane[1]] = flat[:, 1]
    return points


def _rounded_rectangle(radius: float, half_x: float, half_y: float) -> Polyline:
    """The outline at mid height of a rectangle grown by *radius*, counter-clockwise."""
    corners = [
        (half_x, half_y),
        (-half_x, half_y),
        (-half_x, -half_y),
        (half_x, -half_y),
    ]
    loop = []
    for index, centre in enumerate(corners):
        loop.append(
            _arc_in_plane(
                radius, index * np.pi / 2.0, np.pi / 2.0, centre, _CORNER_SEGMENTS
            )
        )
    flat = np.vstack([*loop, loop[0][:1]])
    points = np.zeros((len(flat), 3))
    points[:, :2] = flat
    return points


def _arc_in_plane(
    radius: float,
    start: float,
    sweep: float,
    centre: tuple[float, float],
    count: int = _SEGMENTS // 2,
) -> np.ndarray:
    """Points of an arc as (u, v) pairs; the first and the last are on it."""
    angles = start + np.linspace(0.0, sweep, count + 1)
    return np.column_stack(
        [centre[0] + radius * np.cos(angles), centre[1] + radius * np.sin(angles)]
    )

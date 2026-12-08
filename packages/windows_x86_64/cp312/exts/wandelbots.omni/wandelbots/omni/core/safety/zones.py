"""The safety zones a robot controller enforces, and whether points lie inside them.

Everything here is in millimetres, in the frame NOVA expresses the zones in: the
controller world, which is the robot base turned back by the motion group's
``mounting``.
"""

from __future__ import annotations

import enum
import itertools
import re
from dataclasses import dataclass, replace
from typing import Any, Iterable, Optional, Sequence, Union

import numpy as np
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.utils.math import matrix_to_pose, pose_to_matrix, quat_to_rotvec
from wandelbots.omni.utils.mesh import MeshUtils

__all__ = [
    "Prism",
    "SafetyZone",
    "ZoneAlert",
    "ZoneStatus",
    "collider_shape",
    "count_motion_group_zones",
    "count_safety_zones",
    "is_flat",
    "is_violation",
    "merge_virtual_controller_zones",
    "motion_group_uid",
    "parts_from_safety_geometry",
    "prism_mesh",
    "shape_vertices",
    "zone_alert",
    "zone_status",
    "zones_from_description",
]

# The description splits a zone into parts keyed ``<id>_<name>_<index>``, with
# ``_<face>`` appended for the faces of a keep-in prism. An unnamed zone gives
# ``<id>__<index>``.
_PART_KEY = re.compile(
    r"^(?P<id>[^_]+)_(?P<name>.*?)_(?P<part>\d+(?:_[a-z]+(?:_\d+)?)?)$"
)
# Thinner than this along one axis, a hull is a face, not a volume.
_FLAT_TOLERANCE_MM = 1e-3
# A plane has no size in NOVA; this is how much of it gets drawn.
PLANE_DRAW_SIZE_MM = 4000.0
# Coordinate systems refer to each other; deeper chains than this are a cycle.
_MAX_FRAME_CHAIN = 16
# A point this close to a prism's outline is on it; the boundary counts as inside,
# like the faces of a box or a hull do.
_BOUNDARY_TOLERANCE_MM = 1e-3
# A point this close to a face plane is on it.
_PLANE_CONTACT_TOLERANCE_MM = 1e-4
# Unit face normals this close to parallel, or to perpendicular, are treated as such.
_AXIS_TOLERANCE = 1e-6
_OPEN_WALLS_NOTE = (
    "Its faces do not close a prism, so the zone is drawn but not checked."
)
_PLANE_NOTE = (
    "NOVA does not say which side of a plane is restricted, so it is drawn but "
    "not checked."
)


class ZoneStatus(enum.Enum):
    INSIDE = "inside"
    OUTSIDE = "outside"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class Prism:
    """A polygon extruded along z, kept as it is so a concave outline stays
    concave. ``frame`` places it in the controller world, as a row-major 4x4."""

    outline: tuple[tuple[float, float], ...]
    bottom: float
    top: float
    frame: tuple[float, ...] = tuple(np.eye(4).ravel())

    @property
    def matrix(self) -> np.ndarray:
        return np.asarray(self.frame, dtype=float).reshape(4, 4)


class ZoneAlert(enum.Enum):
    """What a zone shows in the scene beyond its own look."""

    NONE = "none"
    ENTERED = "entered"
    VIOLATED = "violated"


@dataclass(frozen=True)
class SafetyZone:
    """One zone of the controller, made of one or more collider parts.

    ``restricted``, ``inverted`` and ``active`` are only known for a virtual
    controller; NOVA does not report them for a physical one. A ``prism``, where
    known, stands for the zone instead of its parts. A zone with a
    ``status_note`` is listed but never judged, and one that is not
    ``drawable`` has no geometry the stage can show.
    """

    zone_id: str
    name: str
    parts: tuple[wb_v2_models.Collider, ...]
    restricted: Optional[bool] = None
    inverted: Optional[bool] = None
    active: Optional[bool] = None
    prism: Optional[Prism] = None
    status_note: Optional[str] = None
    drawable: bool = True

    @property
    def keep_in(self) -> bool:
        """Whether the robot has to stay inside the zone rather than out of it.

        A physical controller does not say. NOVA describes a keep-in zone as the
        faces of its boundary, so a zone made only of faces counts as keep-in.
        """
        if self.inverted is not None:
            return self.inverted
        return len(self.parts) > 1 and all(is_flat(part) for part in self.parts)

    @property
    def label(self) -> str:
        return (
            f"{self.zone_id} {self.name}".strip()
            if self.name
            else f"Zone {self.zone_id}"
        )


def zones_from_description(
    safety_zones: Optional[dict[str, wb_v2_models.Collider]],
) -> list[SafetyZone]:
    """Group the parts of ``MotionGroupDescription.safety_zones`` into zones."""
    grouped: dict[str, tuple[str, list[wb_v2_models.Collider]]] = {}
    for key, collider in sorted((safety_zones or {}).items()):
        match = _PART_KEY.match(key)
        zone_id, name = (match["id"], match["name"]) if match else (key, "")
        grouped.setdefault(zone_id, (name, []))[1].append(collider)
    return [
        _described_zone(zone_id, name, tuple(parts))
        for zone_id, (name, parts) in sorted(grouped.items(), key=_zone_order)
    ]


def count_safety_zones(description: wb_v2_models.MotionGroupDescription) -> int:
    return len(zones_from_description(description.safety_zones))


def count_motion_group_zones(
    description: wb_v2_models.MotionGroupDescription,
    controller_zones: Optional[Iterable[wb_v2_models.SafetyZone]],
    motion_group: str,
) -> int:
    """Zones of a motion group, counting the monitoring zones only a virtual
    controller reports."""
    zones = zones_from_description(description.safety_zones)
    if controller_zones is None:
        return len(zones)
    return len(
        merge_virtual_controller_zones(
            zones, controller_zones, motion_group=motion_group
        )
    )


def motion_group_uid(motion_group: str) -> Optional[int]:
    """The controller's number of a motion group id like ``0@kuka-kr150``."""
    number = motion_group.split("@", 1)[0]
    return int(number) if number.isdigit() else None


def merge_virtual_controller_zones(
    zones: list[SafetyZone],
    controller_zones: Iterable[wb_v2_models.SafetyZone],
    motion_group: Optional[str] = None,
    coordinate_systems: Optional[dict[str, wb_v2_models.CoordinateSystem]] = None,
) -> list[SafetyZone]:
    """Add what only a virtual controller reports: name, the zone's flags, and
    the zones the description leaves out.

    The description only carries zones that restrict the robot, so a zone that
    only monitors is built from the controller's own geometry. That geometry is
    expressed in the zone's reference coordinate system, unlike the description,
    which is in the controller world already. The endpoint lists the zones of
    every motion group of the controller; only those of *motion_group* stay.
    """
    uid = motion_group_uid(motion_group) if motion_group else None
    by_id = {
        str(zone.id): zone
        for zone in controller_zones
        if uid is None or zone.mg_uid is None or zone.mg_uid == uid
    }
    frames = coordinate_systems or {}
    merged = []
    for zone in zones:
        source = by_id.pop(zone.zone_id, None)
        if source is None:
            merged.append(zone)
            continue
        zone = _with_controller_details(zone, source)
        frame = _reference_frame(source.uid_ref_cs, frames)
        prism = _prism_from_geometry(source.geometry, frame)
        merged.append(
            zone if prism is None else replace(zone, prism=prism, status_note=None)
        )
    for zone_id, source in by_id.items():
        built = _zone_from_controller(zone_id, source, frames)
        if built is not None:
            merged.append(_with_controller_details(built, source))
    return sorted(merged, key=lambda zone: _zone_order((zone.zone_id, zone)))


def _reference_frame(
    coordinate_system: Optional[str],
    coordinate_systems: dict[str, wb_v2_models.CoordinateSystem],
) -> Optional[np.ndarray]:
    """The controller-world transform of a coordinate system, None when unknown.

    An empty id is the world. A coordinate system may be given relative to
    another one, which is followed down to the world.
    """
    matrix = np.eye(4)
    current = coordinate_system or ""
    for _ in range(_MAX_FRAME_CHAIN):
        if not current:
            return matrix
        entry = coordinate_systems.get(current)
        if entry is None:
            return None
        local = pose_to_matrix(
            list(entry.position or [0, 0, 0]) + list(entry.orientation or [0, 0, 0])
        )
        matrix = local @ matrix
        current = entry.reference_coordinate_system or ""
    return None


def parts_from_safety_geometry(
    geometry: wb_v2_models.SafetyGeometry,
) -> tuple[wb_v2_models.Collider, ...]:
    """A controller zone geometry as the collider parts the description uses."""
    if geometry.sphere is not None:
        return (
            _collider(
                wb_v2_models.Sphere(shape_type="sphere", radius=geometry.sphere.radius),
                geometry.sphere.center,
            ),
        )
    if geometry.capsule is not None:
        return (_capsule_collider(geometry.capsule),)
    if geometry.lozenge is not None:
        return (_lozenge_collider(geometry.lozenge),)
    if geometry.box is not None:
        corner = np.asarray(geometry.box.center, dtype=float)
        # Despite its name, ``center`` is a corner and the neighbours are the
        # three corners next to it.
        edges = np.asarray(geometry.box.neighbour, dtype=float).reshape(3, 3) - corner
        vertices = [
            corner + sum(edge for edge, use in zip(edges, mask) if use)
            for mask in _CORNER_MASKS
        ]
        return (_hull_collider(vertices),)
    if geometry.prism is not None:
        outline = _polygon_outline(geometry.prism.point)
        vertices = [
            [x, y, z]
            for z in (geometry.prism.bottom, geometry.prism.top)
            for x, y in outline
        ]
        return (_hull_collider(vertices),)
    if geometry.plane is not None:
        points = np.asarray(geometry.plane.point, dtype=float).reshape(-1, 3)
        return (_hull_collider(points),)
    return ()


def zone_status(zone: SafetyZone, points_mm: np.ndarray) -> ZoneStatus:
    """Whether the robot, sampled at *points_mm*, is inside *zone*.

    A keep-out zone counts as entered when any point is inside it; a keep-in
    zone counts as left when any point is outside it.
    """
    if len(points_mm) == 0 or zone.status_note:
        return ZoneStatus.UNKNOWN
    inside = _inside_zone(zone, np.asarray(points_mm, dtype=float))
    if inside is None:
        return ZoneStatus.UNKNOWN
    if zone.keep_in:
        return ZoneStatus.INSIDE if inside.all() else ZoneStatus.OUTSIDE
    return ZoneStatus.INSIDE if inside.any() else ZoneStatus.OUTSIDE


def is_violation(zone: SafetyZone, status: ZoneStatus) -> bool:
    """Whether *status* breaks the zone: inside a keep-out, outside a keep-in.

    A zone the controller does not restrict only monitors, so it is never
    violated.
    """
    if zone.restricted is False or zone.active is False:
        return False
    if zone.keep_in:
        return status is ZoneStatus.OUTSIDE
    return status is ZoneStatus.INSIDE


def zone_alert(zone: SafetyZone, status: ZoneStatus) -> ZoneAlert:
    """The alert *status* raises for *zone*.

    A broken restriction is a violation. A zone the controller only monitors is
    entered when the robot is in it, which is worth showing but breaks nothing.
    Being inside a keep-in zone is the normal state, and an unknown status says
    nothing, so neither raises an alert.
    """
    if is_violation(zone, status):
        return ZoneAlert.VIOLATED
    if zone.restricted is False and zone.active is not False:
        if status is ZoneStatus.INSIDE:
            return ZoneAlert.ENTERED
    return ZoneAlert.NONE


def collider_shape(collider: wb_v2_models.Collider) -> Any:
    """The concrete shape model behind the ``ColliderShape`` union."""
    shape = collider.shape
    return getattr(shape, "actual_instance", shape)


def is_flat(collider: wb_v2_models.Collider) -> bool:
    """Whether the part has no volume, like a face of a keep-in boundary."""
    shape = collider_shape(collider)
    if shape.shape_type in ("rectangle", "plane"):
        return True
    if shape.shape_type != "convex_hull":
        return False
    points = np.asarray(shape.vertices, dtype=float)
    if len(points) < 4:
        return True
    centered = points - points.mean(axis=0)
    return bool(np.linalg.svd(centered, compute_uv=False)[-1] < _FLAT_TOLERANCE_MM)


def shape_vertices(
    collider: wb_v2_models.Collider, with_margin: bool = False
) -> Optional[np.ndarray]:
    """Corner points of a polyhedral or flat part, in the part's own frame.

    *with_margin* grows a volume by the collider's margin: a box and a hull both
    exactly, by moving every face out.
    """
    shape = collider_shape(collider)
    margin = float(collider.margin or 0.0) if with_margin else 0.0
    if shape.shape_type == "convex_hull":
        vertices = np.asarray(shape.vertices, dtype=float)
        if margin <= 0.0 or is_flat(collider):
            return vertices
        return _offset_hull(vertices, margin)
    if shape.shape_type == "box":
        half = np.array([shape.size_x, shape.size_y, shape.size_z]) / 2.0 + margin
        return _box_corners(half)
    if shape.shape_type in ("rectangle", "plane"):
        if shape.shape_type == "plane":
            half_x = half_y = PLANE_DRAW_SIZE_MM / 2.0
        else:
            half_x, half_y = shape.size_x / 2.0, shape.size_y / 2.0
        return np.array(
            [
                [-half_x, -half_y, 0],
                [half_x, -half_y, 0],
                [half_x, half_y, 0],
                [-half_x, half_y, 0],
            ],
            dtype=float,
        )
    return None


_CORNER_MASKS = [(a, b, c) for a in (0, 1) for b in (0, 1) for c in (0, 1)]


def _with_controller_details(
    zone: SafetyZone, source: wb_v2_models.SafetyZone
) -> SafetyZone:
    return replace(
        zone,
        name=zone.name or (source.name or ""),
        restricted=source.restricted,
        inverted=source.geometry.inverted if source.geometry else None,
        active=source.active,
    )


def _polygon_outline(flat_points: Sequence[float]) -> list[tuple[float, float]]:
    """Pairs of a flat x, y list.

    A controller export fills the outline up to a fixed length with origin
    points. One origin point at the end is a real corner; a run of them can only
    be that filling, since an outline never repeats a corner.
    """
    pairs = [(float(x), float(y)) for x, y in zip(flat_points[0::2], flat_points[1::2])]
    trailing = 0
    while trailing < len(pairs) and pairs[-1 - trailing] == (0.0, 0.0):
        trailing += 1
    if trailing >= 2 and len(pairs) - trailing >= 3:
        pairs = pairs[: len(pairs) - trailing]
    return pairs


def prism_mesh(prism: Prism) -> tuple[np.ndarray, list[list[int]]]:
    """Points and faces of a closed prism in its own frame, caps cut into
    triangles so a concave outline is drawn as it is."""
    outline = _counter_clockwise(list(prism.outline))
    count = len(outline)
    bottom = [[x, y, prism.bottom] for x, y in outline]
    top = [[x, y, prism.top] for x, y in outline]
    triangles = _ear_clip(outline)
    faces = [[c, b, a] for a, b, c in triangles]
    faces += [[a + count, b + count, c + count] for a, b, c in triangles]
    faces += [
        [index, (index + 1) % count, (index + 1) % count + count, index + count]
        for index in range(count)
    ]
    return np.asarray(bottom + top, dtype=float), faces


def _described_zone(
    zone_id: str, name: str, parts: tuple[wb_v2_models.Collider, ...]
) -> SafetyZone:
    zone = SafetyZone(zone_id=zone_id, name=name, parts=parts)
    if any(collider_shape(part).shape_type == "plane" for part in parts):
        return replace(zone, status_note=_PLANE_NOTE)
    if zone.keep_in:
        # NOVA describes a keep-in prism as its faces; the side walls give back
        # the outline, which the hull of the corners would fill where concave.
        # Faces that close no prism cannot be judged: their hull may be a
        # different, larger volume.
        prism = _prism_from_walls(parts)
        if prism is None:
            return replace(zone, status_note=_OPEN_WALLS_NOTE)
        return replace(zone, prism=prism)
    return zone


def _zone_from_controller(
    zone_id: str,
    source: wb_v2_models.SafetyZone,
    coordinate_systems: dict[str, wb_v2_models.CoordinateSystem],
) -> Optional[SafetyZone]:
    geometry = source.geometry
    if geometry is None:
        return None
    frame = _reference_frame(source.uid_ref_cs, coordinate_systems)
    if frame is None:
        return SafetyZone(
            zone_id=zone_id,
            name="",
            parts=(),
            drawable=False,
            status_note=(
                f"Its reference coordinate system '{source.uid_ref_cs}' is not "
                "known to NOVA, so it is neither drawn nor checked."
            ),
        )
    prism = _prism_from_geometry(geometry, frame)
    if prism is not None:
        return SafetyZone(zone_id=zone_id, name="", parts=(), prism=prism)
    parts = tuple(_placed(part, frame) for part in parts_from_safety_geometry(geometry))
    if not parts:
        return None
    note = _PLANE_NOTE if geometry.plane is not None else None
    return SafetyZone(zone_id=zone_id, name="", parts=parts, status_note=note)


def _prism_from_geometry(
    geometry: Optional[wb_v2_models.SafetyGeometry], frame: Optional[np.ndarray]
) -> Optional[Prism]:
    if geometry is None or geometry.prism is None or frame is None:
        return None
    return Prism(
        outline=tuple(_polygon_outline(geometry.prism.point)),
        bottom=float(geometry.prism.bottom),
        top=float(geometry.prism.top),
        frame=tuple(float(value) for value in frame.ravel()),
    )


def _prism_from_walls(parts: Sequence[wb_v2_models.Collider]) -> Optional[Prism]:
    """The prism whose faces *parts* are, or None when they do not close one.

    The two caps are the faces perpendicular to every other face, which gives the
    axis of the prism even when it is tilted; the outline is read in a frame with
    that axis as z.
    """
    faces = [_to_zone_frame(part, shape_vertices(part)) for part in parts]
    if any(face is None for face in faces):
        return None
    placed = [face for face in faces if face is not None]
    frame = _wall_frame(placed)
    if frame is None:
        return None
    rotation, origin = frame
    local_faces = [(face - origin) @ rotation for face in placed]
    corners = np.vstack(local_faces)
    bottom, top = float(corners[:, 2].min()), float(corners[:, 2].max())
    if top - bottom < _FLAT_TOLERANCE_MM:
        return None
    edges = []
    for face in local_faces:
        if np.ptp(face[:, 2]) < _FLAT_TOLERANCE_MM:
            continue
        foot = {
            _corner_key(vertex)
            for vertex in face
            if abs(vertex[2] - bottom) < _FLAT_TOLERANCE_MM
        }
        if len(foot) != 2:
            return None
        edges.append(tuple(sorted(foot)))
    outline = _chain(edges)
    if outline is None:
        return None
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = origin
    return Prism(
        outline=tuple(outline),
        bottom=bottom,
        top=top,
        frame=tuple(float(value) for value in matrix.ravel()),
    )


def _wall_frame(faces: list[np.ndarray]) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Rotation (columns are the frame axes) and origin of a frame whose z axis
    is the axis of the prism *faces* close, or None when they close none.

    Either two caps are perpendicular to every other face, or only the side
    walls are given and the axis is the direction they are all parallel to.
    """
    normals = [_face_normal(face) for face in faces]
    if any(normal is None for normal in normals):
        return None
    known = [normal for normal in normals if normal is not None]
    for axis in _axis_candidates(known):
        alignment = [abs(float(normal @ axis)) for normal in known]
        caps = sum(1 for value in alignment if value > 1.0 - _AXIS_TOLERANCE)
        sides = sum(1 for value in alignment if value < _AXIS_TOLERANCE)
        if caps not in (0, 2) or caps + sides != len(known):
            continue
        if abs(axis[2]) > 1.0 - 1e-9:
            return np.eye(3), np.zeros(3)
        reference = np.array([1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0])
        x_axis = np.cross(axis, reference)
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(axis, x_axis)
        rotation = np.column_stack([x_axis, y_axis, axis])
        return rotation, np.vstack(faces).mean(axis=0)
    return None


def _axis_candidates(normals: list[np.ndarray]) -> list[np.ndarray]:
    """Directions a prism's axis can be: a cap normal, or what two side walls
    are both parallel to. Those closest to world z come first, so an upright
    prism keeps the identity frame."""
    candidates = list(normals)
    for other in normals[1:]:
        common = np.cross(normals[0], other)
        length = float(np.linalg.norm(common))
        if length > _AXIS_TOLERANCE:
            candidates.append(common / length)
    return sorted(candidates, key=lambda axis: -abs(float(axis[2])))


def _face_normal(face: np.ndarray) -> Optional[np.ndarray]:
    """Unit normal of a planar set of corners, None when they span no plane."""
    _, singular_values, directions = np.linalg.svd(face - face.mean(axis=0))
    if len(singular_values) < 2 or singular_values[1] < _FLAT_TOLERANCE_MM:
        return None
    normal: np.ndarray = directions[2]
    return normal


def _corner_key(vertex: np.ndarray) -> tuple[float, float]:
    return (round(float(vertex[0]), 3), round(float(vertex[1]), 3))


def _chain(
    edges: list[tuple[tuple[float, float], ...]],
) -> Optional[list[tuple[float, float]]]:
    """The one closed loop the edges form, or None for anything else."""
    if len(edges) < 3:
        return None
    neighbours: dict[tuple[float, float], list[tuple[float, float]]] = {}
    for start, end in edges:
        neighbours.setdefault(start, []).append(end)
        neighbours.setdefault(end, []).append(start)
    if any(len(linked) != 2 for linked in neighbours.values()):
        return None
    first = edges[0][0]
    loop = [first]
    previous, current = first, neighbours[first][0]
    while current != first:
        loop.append(current)
        following = [corner for corner in neighbours[current] if corner != previous]
        previous, current = current, following[0]
        if len(loop) > len(neighbours):
            return None
    return loop if len(loop) == len(neighbours) else None


def _placed(
    collider: wb_v2_models.Collider, frame: np.ndarray
) -> wb_v2_models.Collider:
    """*collider* with its pose moved from a reference frame into the world."""
    pose = matrix_to_pose(frame @ _part_matrix(collider))
    return collider.model_copy(
        update={"pose": wb_v2_models.Pose(position=pose[:3], orientation=pose[3:])}
    )


def _signed_area(outline: list[tuple[float, float]]) -> float:
    return 0.5 * sum(
        x0 * y1 - x1 * y0
        for (x0, y0), (x1, y1) in zip(outline, outline[1:] + outline[:1])
    )


def _counter_clockwise(
    outline: list[tuple[float, float]],
) -> list[tuple[float, float]]:
    return outline if _signed_area(outline) >= 0 else outline[::-1]


def _ear_clip(outline: list[tuple[float, float]]) -> list[tuple[int, int, int]]:
    """Triangles of a simple counter-clockwise polygon, by cutting off ears."""
    points = np.asarray(outline, dtype=float)
    remaining = list(range(len(outline)))
    triangles: list[tuple[int, int, int]] = []
    while len(remaining) > 3:
        for position, current in enumerate(remaining):
            previous = remaining[position - 1]
            following = remaining[(position + 1) % len(remaining)]
            if _is_ear(points, remaining, previous, current, following):
                triangles.append((previous, current, following))
                remaining.pop(position)
                break
        else:
            # Not simple after all; a fan still closes the cap.
            break
    if len(remaining) == 3:
        triangles.append((remaining[0], remaining[1], remaining[2]))
    elif len(remaining) > 3:
        triangles += [
            (remaining[0], remaining[i], remaining[i + 1])
            for i in range(1, len(remaining) - 1)
        ]
    return triangles


def _is_ear(
    points: np.ndarray,
    remaining: list[int],
    previous: int,
    current: int,
    following: int,
) -> bool:
    a, b, c = points[previous], points[current], points[following]
    if _cross(a, b, c) <= 0.0:
        return False
    corner = np.array([a, b, c])
    others = [
        index for index in remaining if index not in (previous, current, following)
    ]
    return not any(_in_triangle(points[index], corner) for index in others)


def _cross(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def _in_triangle(point: np.ndarray, triangle: np.ndarray) -> bool:
    a, b, c = triangle
    return (
        _cross(a, b, point) >= 0.0
        and _cross(b, c, point) >= 0.0
        and _cross(c, a, point) >= 0.0
    )


def _inside_prism(prism: Prism, points: np.ndarray) -> np.ndarray:
    """Point in the outline by counting edge crossings, and between the caps."""
    inverse = np.linalg.inv(prism.matrix)
    local = points @ inverse[:3, :3].T + inverse[:3, 3]
    x, y = local[:, 0], local[:, 1]
    inside = np.zeros(len(local), dtype=bool)
    on_outline = np.zeros(len(local), dtype=bool)
    outline = list(prism.outline)
    for (x0, y0), (x1, y1) in zip(outline, outline[1:] + outline[:1]):
        straddles = (y0 > y) != (y1 > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            crossing = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
        inside ^= straddles & (x < crossing)
        on_outline |= _near_segment(x, y, (x0, y0), (x1, y1))
    # The crossing count leaves out one side of the outline; a point on it is
    # inside, as it is on the faces of a box.
    inside |= on_outline
    within_caps = (local[:, 2] >= prism.bottom - _FLAT_TOLERANCE_MM) & (
        local[:, 2] <= prism.top + _FLAT_TOLERANCE_MM
    )
    return np.asarray(inside & within_caps, dtype=bool)


def _near_segment(
    x: np.ndarray, y: np.ndarray, start: tuple[float, float], end: tuple[float, float]
) -> np.ndarray:
    """Which of the points (x, y) lie within the boundary tolerance of a segment."""
    delta = np.array(end) - np.array(start)
    length_squared = float(delta @ delta)
    if length_squared == 0.0:
        along = np.zeros(len(x))
    else:
        along = np.clip(
            ((x - start[0]) * delta[0] + (y - start[1]) * delta[1]) / length_squared,
            0.0,
            1.0,
        )
    distance = np.hypot(
        x - (start[0] + along * delta[0]), y - (start[1] + along * delta[1])
    )
    return np.asarray(distance <= _BOUNDARY_TOLERANCE_MM, dtype=bool)


def _offset_hull(vertices: np.ndarray, margin: float) -> np.ndarray:
    """Corners of a convex hull with every face moved out by *margin*.

    These are the corners of the volume _inside_hull checks against, so what
    is drawn ends where containment does. Each corner of the offset volume lies
    on three of the face planes that met at one corner of the hull, so those are
    the only triples tried.

    The planes are worked out around the hull's centre and kept at full
    precision: a plane written with rounded values misses the vertices that lie
    on it by more than the contact tolerance as soon as the hull sits far from
    the origin.
    """
    centre = vertices.mean(axis=0)
    centred = vertices - centre
    _, faces, normals = MeshUtils.triangulate_convex_hull(centred.tolist())
    if not faces:
        return vertices
    directions_list: list[np.ndarray] = []
    offsets_list: list[float] = []
    for face, normal in zip(faces, normals):
        unit = np.asarray(normal, dtype=float)
        unit = unit / np.linalg.norm(unit)
        offset = float(unit @ centred[face[0]])
        # Coplanar triangles of one face give the same plane.
        if any(
            np.allclose(unit, known, atol=_AXIS_TOLERANCE)
            and abs(offset - known_offset) < _PLANE_CONTACT_TOLERANCE_MM
            for known, known_offset in zip(directions_list, offsets_list)
        ):
            continue
        directions_list.append(unit)
        offsets_list.append(offset)
    directions, offsets = np.array(directions_list), np.array(offsets_list)
    corners = []
    for vertex in centred:
        incident = np.flatnonzero(
            np.abs(directions @ vertex - offsets) < _PLANE_CONTACT_TOLERANCE_MM
        )
        for triple in itertools.combinations(incident, 3):
            basis = directions[list(triple)]
            if abs(np.linalg.det(basis)) < _AXIS_TOLERANCE:
                continue
            corner = np.linalg.solve(basis, offsets[list(triple)] + margin)
            if np.all(
                directions @ corner <= offsets + margin + _PLANE_CONTACT_TOLERANCE_MM
            ):
                corners.append(corner)
    if not corners:
        return vertices
    unique = _unique_points(np.array(corners))
    offset_corners: np.ndarray = unique + centre
    return offset_corners


def _unique_points(points: np.ndarray) -> np.ndarray:
    """The points without repeats; two that are within a micrometre are one."""
    kept: list[np.ndarray] = []
    for point in points:
        if not any(np.linalg.norm(point - other) < 1e-3 for other in kept):
            kept.append(point)
    return np.array(kept)


def _collider(
    shape: Any,
    position: Sequence[float],
    orientation: Sequence[float] = (0.0, 0.0, 0.0),
) -> wb_v2_models.Collider:
    return wb_v2_models.Collider(
        shape=wb_v2_models.ColliderShape(shape),
        pose=wb_v2_models.Pose(
            position=[float(v) for v in position],
            orientation=[float(v) for v in orientation],
        ),
    )


def _hull_collider(vertices: Iterable[Iterable[float]]) -> wb_v2_models.Collider:
    points = [[float(v) for v in vertex] for vertex in vertices]
    return _collider(
        wb_v2_models.ConvexHull(shape_type="convex_hull", vertices=points),
        (0.0, 0.0, 0.0),
    )


def _capsule_collider(capsule: Any) -> wb_v2_models.Collider:
    """NOVA's capsule runs along z around its centre; the controller gives the ends."""
    top = np.asarray(capsule.top, dtype=float)
    bottom = np.asarray(capsule.bottom, dtype=float)
    axis = top - bottom
    length = float(np.linalg.norm(axis))
    shape = wb_v2_models.Capsule(
        shape_type="capsule", radius=capsule.radius, cylinder_height=length
    )
    return _collider(
        shape,
        (top + bottom) / 2.0,
        _rotation_from_z(axis / length if length else np.array([0.0, 0.0, 1.0])),
    )


def _lozenge_collider(lozenge: Any) -> wb_v2_models.Collider:
    centre = lozenge.center
    shape = wb_v2_models.RectangularCapsule(
        shape_type="rectangular_capsule",
        radius=lozenge.radius,
        sphere_center_distance_x=lozenge.x_dimension,
        sphere_center_distance_y=lozenge.y_dimension,
    )
    return _collider(
        shape,
        (centre.x, centre.y, centre.z),
        quat_to_rotvec(centre.qx, centre.qy, centre.qz, centre.qw),
    )


def _rotation_from_z(direction: np.ndarray) -> list[float]:
    """Rotation vector that turns the z axis onto *direction*."""
    z_axis = np.array([0.0, 0.0, 1.0])
    cross = np.cross(z_axis, direction)
    sine = float(np.linalg.norm(cross))
    angle = float(np.arctan2(sine, float(np.dot(z_axis, direction))))
    if sine < 1e-9:
        return [np.pi, 0.0, 0.0] if angle > np.pi / 2 else [0.0, 0.0, 0.0]
    return [float(value) for value in cross / sine * angle]


def _zone_order(item: tuple[str, object]) -> tuple[int, str]:
    zone_id = item[0]
    return (int(zone_id), "") if zone_id.isdigit() else (1 << 30, zone_id)


def _inside_zone(zone: SafetyZone, points: np.ndarray) -> Optional[np.ndarray]:
    if zone.prism is not None:
        return _inside_prism(zone.prism, points)
    if zone.keep_in and zone.parts and all(is_flat(part) for part in zone.parts):
        # The faces enclose the zone; their corners span its volume.
        corners = [_to_zone_frame(part, shape_vertices(part)) for part in zone.parts]
        known_corners = [corner for corner in corners if corner is not None]
        if len(known_corners) < len(corners):
            return None
        return _inside_hull(np.vstack(known_corners), points)
    results = [_inside_part(part, points) for part in zone.parts]
    known = [result for result in results if result is not None]
    if not known:
        return None
    return np.asarray(np.logical_or.reduce(known), dtype=bool)


def _inside_part(
    collider: wb_v2_models.Collider, points: np.ndarray
) -> Optional[np.ndarray]:
    inside = _inside_part_shape(collider, _to_part_frame(collider, points))
    return None if inside is None else np.asarray(inside, dtype=bool)


def _inside_part_shape(collider: wb_v2_models.Collider, local: np.ndarray) -> Any:
    shape = collider_shape(collider)
    margin = float(collider.margin or 0.0)
    kind = shape.shape_type
    if kind == "sphere":
        return np.linalg.norm(local, axis=1) <= shape.radius + margin
    if kind == "capsule":
        half = shape.cylinder_height / 2.0
        axis_point = np.clip(local[:, 2], -half, half)
        offset = local - np.column_stack(
            [np.zeros(len(local)), np.zeros(len(local)), axis_point]
        )
        return np.linalg.norm(offset, axis=1) <= shape.radius + margin
    if kind == "cylinder":
        radial = np.linalg.norm(local[:, :2], axis=1)
        return (radial <= shape.radius + margin) & (
            np.abs(local[:, 2]) <= shape.height / 2.0 + margin
        )
    if kind == "rectangular_capsule":
        half = (
            np.array([shape.sphere_center_distance_x, shape.sphere_center_distance_y])
            / 2.0
        )
        nearest = np.clip(local[:, :2], -half, half)
        offset = np.column_stack([local[:, :2] - nearest, local[:, 2]])
        return np.linalg.norm(offset, axis=1) <= shape.radius + margin
    if kind == "box":
        half = np.array([shape.size_x, shape.size_y, shape.size_z]) / 2.0 + margin
        return np.all(np.abs(local) <= half, axis=1)
    if kind == "convex_hull":
        if is_flat(collider):
            return np.zeros(len(local), dtype=bool)
        return _inside_hull(np.asarray(shape.vertices, dtype=float), local, margin)
    if kind == "rectangle":
        return np.zeros(len(local), dtype=bool)
    return None


def _inside_hull(
    vertices: np.ndarray, points: np.ndarray, margin: float = 0.0
) -> np.ndarray:
    """Point-in-convex-hull through the hull's face planes, each pushed out by
    *margin*. Near the corners this reaches a little beyond the rounded shell a
    margin really adds, so it errs on the side of inside."""
    _, faces, normals = MeshUtils.triangulate_convex_hull(vertices.tolist())
    if not faces:
        return np.zeros(len(points), dtype=bool)
    inside = np.ones(len(points), dtype=bool)
    for face, normal in zip(faces, normals):
        offset = (points - vertices[face[0]]) @ np.asarray(normal, dtype=float)
        inside &= offset <= margin + _FLAT_TOLERANCE_MM
    return inside


def _part_matrix(collider: wb_v2_models.Collider) -> np.ndarray:
    pose = collider.pose
    if pose is None:
        return np.eye(4)
    return pose_to_matrix(
        list(pose.position or [0, 0, 0]) + list(pose.orientation or [0, 0, 0])
    )


def _to_part_frame(collider: wb_v2_models.Collider, points: np.ndarray) -> np.ndarray:
    inverse = np.linalg.inv(_part_matrix(collider))
    local: np.ndarray = points @ inverse[:3, :3].T + inverse[:3, 3]
    return local


def _to_zone_frame(
    collider: wb_v2_models.Collider, local: Optional[np.ndarray]
) -> Optional[np.ndarray]:
    if local is None:
        return None
    matrix = _part_matrix(collider)
    placed: np.ndarray = local @ matrix[:3, :3].T + matrix[:3, 3]
    return placed


def _box_corners(half: Union[Sequence[float], np.ndarray]) -> np.ndarray:
    signs = np.array(
        [[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)],
        dtype=float,
    )
    corners: np.ndarray = signs * np.asarray(half, dtype=float)
    return corners

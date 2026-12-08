"""Safety zones drawn in the stage below the robot they belong to.

The zones sit in a ``SafetyZones`` xform under the motion group prim, never under
``link_0``: prims below an articulation link can make PhysX parse the robot
again. The xform is placed where NOVA's controller world lies, the robot base
turned back by the mounting, so the zone parts keep the poses NOVA gives them.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional

import carb
import numpy as np
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.core.safety.zones import (
    Prism,
    SafetyZone,
    ZoneAlert,
    collider_shape,
    is_flat,
    prism_mesh,
    shape_vertices,
)
from wandelbots.omni.manipulators.utils import (
    get_link_0_from_motion_group_prim,
    get_scene_motion_group_prim_paths,
)
from wandelbots.omni.usd.tcp_utils import TcpUtils
from wandelbots.omni.utils.math import pose_to_matrix
from wandelbots.omni.utils.mesh import MeshUtils
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.visualization.materials import (
    define_translucent_material,
    set_translucent_material_color,
)
from wandelbots.omni.visualization.shadows import disable_shadow_casting
from wandelbots.omni.visualization.visibility import set_own_visibility
from wandelbots.omni.visualization.zone_display import ZoneDisplay, zone_display
from wandelbots.omni.visualization.zone_wireframes import (
    capsule_outline,
    cylinder_outline,
    lozenge_outline,
    mesh_edges,
    sphere_outline,
)
from wandelbots.omni.visualization.overlay_colors import (
    KEEP_IN,
    KEEP_OUT,
    MONITOR,
    ZONE_ENTERED,
    ZONE_VIOLATED,
    overlay_color_rgb,
)

__all__ = [
    "SAFETY_ZONES_GROUP",
    "author_safety_zones",
    "apply_zone_display",
    "controller_frame",
    "recolor_safety_zones",
    "robot_points_in_zone_frame",
    "safety_zones_owner",
    "safety_zones_path",
    "safety_zones_visible",
    "set_safety_zones_visible",
    "set_zone_alerts",
    "set_zone_display",
    "set_zone_visible",
    "sync_safety_zones_frame",
    "wire_width_mm",
    "zone_path",
    "zone_visible",
]

SAFETY_ZONES_GROUP = "SafetyZones"
# Custom data that marks the prims this module owns.
_MARKER_KEY = "wandelbots"
_GROUP_TYPE = "SAFETY_ZONES"
_ZONE_TYPE = "SAFETY_ZONE"

# Translucent enough to see the robot through the zone it is in. A keep-in zone
# usually encloses the whole robot, so it stays lighter than the zones the robot
# is kept out of, which must stand out against the scene.
_OPACITY = {
    "KeepOut": 0.45,
    "Monitor": 0.40,
    "KeepIn": 0.28,
    "Entered": 0.80,
    "Violated": 0.80,
}
# The looks a zone takes while the robot is in it, and how much they glow: they
# have to catch the eye in a scene full of other things.
_ALERT_LOOK = {ZoneAlert.ENTERED: "Entered", ZoneAlert.VIOLATED: "Violated"}
_ALERT_LOOKS = frozenset(_ALERT_LOOK.values())
_GLOW = {"Entered": 2.0, "Violated": 2.0}
# The wireframe is a thin tube whose width grows with the part it outlines: a
# zone around a whole cell is looked at from across it and needs a line that
# does not shrink below a pixel, a small zone is looked at up close and would
# drown in the same line. It glows so it stays visible in the shade of the robot.
_WIRE_WIDTH_PER_SIZE = 0.002
_WIRE_WIDTH_MIN_MM = 2.0
_WIRE_WIDTH_MAX_MM = 8.0
_WIRE_SUFFIX = "Wire"
_WIRE_GLOW = {"Entered": 3.0, "Violated": 3.0}
_DEFAULT_WIRE_GLOW = 1.5
# Segments of the sphere ends of a lozenge; enough for a smooth outline.
_LOZENGE_SEGMENTS = 12
# A simulated base jitters by less than this while it stands still; following
# that would edit the stage on every status update. The turn has a tolerance of
# its own: a stage-length one would swallow a half degree on a centimetre stage.
_FRAME_TOLERANCE_MM = 0.1
_FRAME_TOLERANCE_DEGREES = 0.01


def safety_zones_path(motion_group_path: str) -> str:
    return f"{motion_group_path}/{SAFETY_ZONES_GROUP}"


def zone_path(motion_group_path: str, zone_id: str) -> str:
    return f"{safety_zones_path(motion_group_path)}/{Tf.MakeValidIdentifier(f'Zone_{zone_id}')}"


def controller_frame(
    stage: Usd.Stage, motion_group_path: str, mounting: Optional[wb_v2_models.Pose]
) -> Optional[Gf.Matrix4d]:
    """World transform of NOVA's controller world for this robot, in stage units."""
    motion_group = stage.GetPrimAtPath(motion_group_path)
    base = get_link_0_from_motion_group_prim(motion_group)
    if base is None or not base.IsValid():
        return None
    base_world = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    )
    return _pose_matrix(stage, mounting).GetInverse() * base_world


def author_safety_zones(
    stage: Usd.Stage,
    motion_group_path: str,
    zone_set: SafetyZoneSet,
    owner: str = "",
    display: Optional[ZoneDisplay] = None,
) -> Optional[str]:
    """Write the zones below the robot, replacing an earlier set in place.

    *owner* names the connection the zones were read from, so a robot connected
    to another controller later gets its own zones. A zone that was hidden stays
    hidden; a new zone starts visible. A ``SafetyZones`` prim this module did not
    write is left alone, and nothing is drawn. *display* says whether blocks,
    wires or both are visible; it is the setting unless given.
    """
    frame = controller_frame(stage, motion_group_path, zone_set.mounting)
    if frame is None:
        return None
    group_path = safety_zones_path(motion_group_path)
    existing = stage.GetPrimAtPath(group_path)
    if existing and not _is_owned(existing, _GROUP_TYPE):
        carb.log_warn(
            f"{group_path} is not a safety zone group of the extension; the zones "
            "are not drawn so its content stays as it is."
        )
        return None

    group = UsdGeom.Xform.Define(stage, group_path)
    _set_transform(group, frame * _world(stage, motion_group_path).GetInverse())
    group.GetPrim().SetCustomDataByKey(
        _MARKER_KEY, {"type": _GROUP_TYPE, "owner": owner}
    )

    materials = _define_materials(stage, group_path)
    drawn = {
        zone_path(motion_group_path, zone.zone_id)
        for zone in zone_set.zones
        if zone.drawable
    }
    _deactivate_stale_zones(group.GetPrim(), drawn)
    for zone in zone_set.zones:
        if not zone.drawable:
            continue
        # Drawing again must not hide that the robot is in the zone right now.
        previous = _bound_look(
            stage.GetPrimAtPath(zone_path(motion_group_path, zone.zone_id))
        )
        prim = _define_zone(stage, motion_group_path, zone)
        look = previous if previous in _ALERT_LOOKS else _zone_style(zone)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[look])
        for wire in _wires(prim):
            UsdShade.MaterialBindingAPI.Apply(wire).Bind(materials[_wire_look(look)])
    disable_shadow_casting(group.GetPrim())
    _show_display(group.GetPrim(), display or zone_display())
    return group_path


def set_zone_alerts(
    stage: Usd.Stage, motion_group_path: str, alerts: Mapping[str, ZoneAlert]
) -> bool:
    """Give each drawn zone the look of its alert, and the look of its kind when
    it has none. Returns whether the stage changed.

    Only a zone whose look differs is written, so a robot that stands still
    causes no edits. Hidden zones stay hidden: only the material changes.
    """
    group = stage.GetPrimAtPath(safety_zones_path(motion_group_path))
    if not group or not _is_owned(group, _GROUP_TYPE):
        return False
    looks = f"{group.GetPath()}/Looks"
    changed = False
    for zone_prim in group.GetChildren():
        data = zone_prim.GetCustomDataByKey(_MARKER_KEY)
        if not data or data.get("type") != _ZONE_TYPE:
            continue
        alert = alerts.get(str(data.get("zoneId")), ZoneAlert.NONE)
        look = _ALERT_LOOK.get(alert) or str(data.get("style", "KeepOut"))
        material = stage.GetPrimAtPath(f"{looks}/{look}")
        if not material or _bound_look(zone_prim) == look:
            continue
        UsdShade.MaterialBindingAPI.Apply(zone_prim).Bind(UsdShade.Material(material))
        wire_material = stage.GetPrimAtPath(f"{looks}/{_wire_look(look)}")
        for wire in _wires(zone_prim):
            if wire_material:
                UsdShade.MaterialBindingAPI.Apply(wire).Bind(
                    UsdShade.Material(wire_material)
                )
        changed = True
    return changed


def safety_zones_owner(stage: Usd.Stage, motion_group_path: str) -> Optional[str]:
    """The connection the drawn zones were read from; None while none are drawn."""
    prim = stage.GetPrimAtPath(safety_zones_path(motion_group_path))
    if not prim or not _is_owned(prim, _GROUP_TYPE):
        return None
    return str(prim.GetCustomDataByKey(_MARKER_KEY).get("owner", ""))


def sync_safety_zones_frame(
    stage: Usd.Stage, motion_group_path: str, frame: Gf.Matrix4d
) -> bool:
    """Move the drawn zones to *frame* when the robot base moved since drawing.

    The status is computed in the frame of the base as it stands now, so the
    drawing follows it to show the zones the status speaks about. Returns
    whether the stage changed.
    """
    prim = stage.GetPrimAtPath(safety_zones_path(motion_group_path))
    if not prim or not _is_owned(prim, _GROUP_TYPE):
        return False
    wanted = frame * _world(stage, motion_group_path).GetInverse()
    current = UsdGeom.Xformable(prim).GetLocalTransformation(Usd.TimeCode.Default())
    if not _frame_differs(stage, current, wanted):
        return False
    _set_transform(UsdGeom.Xformable(prim), wanted)
    return True


def _frame_differs(stage: Usd.Stage, current: Gf.Matrix4d, wanted: Gf.Matrix4d) -> bool:
    shift = SceneUtils.value_to_millimeters(
        (wanted.ExtractTranslation() - current.ExtractTranslation()).GetLength(), stage
    )
    turn = (
        wanted.ExtractRotation() * current.ExtractRotation().GetInverse()
    ).GetAngle()
    return bool(shift > _FRAME_TOLERANCE_MM or turn > _FRAME_TOLERANCE_DEGREES)


def recolor_safety_zones(stage: Usd.Stage) -> None:
    """Paint every zone set that is drawn in the colors of the settings."""
    colors = _zone_colors()
    for motion_group_path in get_scene_motion_group_prim_paths():
        group = stage.GetPrimAtPath(safety_zones_path(motion_group_path))
        if not group or not _is_owned(group, _GROUP_TYPE):
            continue
        for name, color in colors.items():
            for look in (name, _wire_look(name)):
                set_translucent_material_color(
                    stage, f"{group.GetPath()}/Looks/{look}", color
                )


def set_zone_display(
    stage: Usd.Stage, motion_group_path: str, display: ZoneDisplay
) -> bool:
    """Show the drawn zones of one robot as blocks, wires or both. Returns False
    while none are drawn.

    Only the visibility of the parts and wires changes, so zones the user hid
    stay hidden and nothing is drawn again.
    """
    group = stage.GetPrimAtPath(safety_zones_path(motion_group_path))
    if not group or not _is_owned(group, _GROUP_TYPE):
        return False
    _show_display(group, display)
    return True


def apply_zone_display(stage: Usd.Stage) -> list[str]:
    """Show every drawn zone set the way the setting says; returns the motion
    group prim paths of the sets that were drawn."""
    display = zone_display()
    return [
        path
        for path in get_scene_motion_group_prim_paths()
        if set_zone_display(stage, path, display)
    ]


def safety_zones_visible(stage: Usd.Stage, motion_group_path: str) -> Optional[bool]:
    """Whether the robot's zones are shown; None while none are drawn."""
    return _visible(stage, safety_zones_path(motion_group_path))


def zone_visible(
    stage: Usd.Stage, motion_group_path: str, zone_id: str
) -> Optional[bool]:
    return _visible(stage, zone_path(motion_group_path, zone_id))


def set_safety_zones_visible(
    stage: Usd.Stage, motion_group_path: str, visible: bool
) -> bool:
    return _set_visible(stage, safety_zones_path(motion_group_path), visible)


def set_zone_visible(
    stage: Usd.Stage, motion_group_path: str, zone_id: str, visible: bool
) -> bool:
    return _set_visible(stage, zone_path(motion_group_path, zone_id), visible)


def robot_points_in_zone_frame(
    stage: Usd.Stage, motion_group_path: str, frame: Gf.Matrix4d
) -> np.ndarray:
    """The robot's joints and TCPs, in millimetres in the zone frame.

    A sample of the robot, not its volume: a link that crosses a zone between
    two joints is not caught. Joints are taken where the joint sits, not at the
    link prim, whose origin a robot asset can place far from its joint.
    """
    motion_group = stage.GetPrimAtPath(motion_group_path)
    if not motion_group:
        return np.zeros((0, 3))
    to_zone_frame = frame.GetInverse()
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    points = []
    prims = iter(Usd.PrimRange(motion_group))
    for prim in prims:
        if prim.GetName() == SAFETY_ZONES_GROUP:
            # The zones are not the robot, and nothing below them is worth walking.
            prims.PruneChildren()
            continue
        world = _joint_position(stage, cache, prim)
        if world is None and TcpUtils.is_tcp(prim):
            world = cache.GetLocalToWorldTransform(prim).ExtractTranslation()
        if world is not None:
            points.append(list(to_zone_frame.Transform(world)))
    if not points:
        return np.zeros((0, 3))
    return SceneUtils.value_to_millimeters(np.asarray(points, dtype=float), stage)


def _joint_position(
    stage: Usd.Stage, cache: UsdGeom.XformCache, prim: Usd.Prim
) -> Optional[Gf.Vec3d]:
    """World position of a joint's anchor on its first body."""
    if not prim.IsA(UsdPhysics.Joint):
        return None
    joint = UsdPhysics.Joint(prim)
    bodies = joint.GetBody0Rel().GetTargets()
    body = stage.GetPrimAtPath(bodies[0]) if bodies else None
    if body is None or not body.IsValid():
        return None
    anchor = joint.GetLocalPos0Attr().Get() or Gf.Vec3f(0.0)
    return cache.GetLocalToWorldTransform(body).Transform(Gf.Vec3d(anchor))


def _world(stage: Usd.Stage, path: str) -> Gf.Matrix4d:
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    )


def _is_owned(prim: Usd.Prim, prim_type: str) -> bool:
    marker = prim.GetCustomDataByKey(_MARKER_KEY)
    return isinstance(marker, dict) and marker.get("type") == prim_type


def _set_transform(xformable: UsdGeom.Xformable, matrix: Gf.Matrix4d) -> None:
    """Set one matrix op, reusing an op a weaker layer or an earlier draw made.

    Adding a second ``xformOp:transform`` raises, and ``RemovePrim`` cannot
    take away what a sublayer or a reference contributes.
    """
    attribute = xformable.GetPrim().GetAttribute("xformOp:transform")
    if attribute and attribute.IsValid():
        operation = UsdGeom.XformOp(attribute)
    else:
        operation = xformable.AddTransformOp()
    xformable.SetXformOpOrder([operation])
    operation.Set(matrix)


def _deactivate_stale_zones(group: Usd.Prim, keep: set[str]) -> None:
    """Switch off owned zones no longer in the set; deactivation also hides
    zones a weaker layer brought, which removing could not."""
    for child in group.GetAllChildren():
        if not _is_owned(child, _ZONE_TYPE):
            continue
        child.SetActive(child.GetPath().pathString in keep)


def _visible(stage: Usd.Stage, path: str) -> Optional[bool]:
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsActive():
        return None
    return bool(
        UsdGeom.Imageable(prim).GetVisibilityAttr().Get() != UsdGeom.Tokens.invisible
    )


def _set_visible(stage: Usd.Stage, path: str, visible: bool) -> bool:
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return False
    set_own_visibility(prim, visible)
    return True


def _pose_matrix(stage: Usd.Stage, pose: Optional[wb_v2_models.Pose]) -> Gf.Matrix4d:
    """A NOVA pose (millimetres, rotation vector) as a USD matrix in stage units."""
    if pose is None:
        return Gf.Matrix4d(1.0)
    matrix = pose_to_matrix(
        list(pose.position or [0, 0, 0]) + list(pose.orientation or [0, 0, 0])
    )
    matrix[:3, 3] = SceneUtils.millimeters_to_stage_value(matrix[:3, 3], stage)
    # USD multiplies row vectors, so its matrices are the transpose.
    return Gf.Matrix4d(matrix.T.tolist())


def _zone_style(zone: SafetyZone) -> str:
    if zone.restricted is False:
        return "Monitor"
    return "KeepIn" if zone.keep_in else "KeepOut"


def _define_materials(
    stage: Usd.Stage, group_path: str
) -> dict[str, UsdShade.Material]:
    looks = f"{group_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)
    materials = {}
    for name, color in _zone_colors().items():
        materials[name] = define_translucent_material(
            stage, f"{looks}/{name}", color, _OPACITY[name], _GLOW.get(name, 0.0)
        )
        wire = _wire_look(name)
        materials[wire] = define_translucent_material(
            stage,
            f"{looks}/{wire}",
            color,
            1.0,
            _WIRE_GLOW.get(name, _DEFAULT_WIRE_GLOW),
        )
    return materials


def _zone_colors() -> dict[str, tuple[float, float, float]]:
    return {
        "KeepOut": overlay_color_rgb(KEEP_OUT),
        "KeepIn": overlay_color_rgb(KEEP_IN),
        "Monitor": overlay_color_rgb(MONITOR),
        "Entered": overlay_color_rgb(ZONE_ENTERED),
        "Violated": overlay_color_rgb(ZONE_VIOLATED),
    }


def _bound_look(prim: Usd.Prim) -> str:
    """The name of the material a zone prim is bound to; empty without one."""
    if not prim:
        return ""
    targets = UsdShade.MaterialBindingAPI(prim).GetDirectBindingRel().GetTargets()
    return targets[0].name if targets else ""


def _wire_look(look: str) -> str:
    return f"{look}{_WIRE_SUFFIX}"


def _wires(zone_prim: Usd.Prim) -> list[Usd.Prim]:
    return [
        child
        for child in zone_prim.GetChildren()
        if child.GetName().startswith("Wire_")
    ]


def _show_display(group: Usd.Prim, display: ZoneDisplay) -> None:
    """Make the parts and the wires of every zone visible as *display* says.

    A zone without wires, as an earlier version drew it, keeps its block even in
    wireframe mode: it would otherwise disappear until it is drawn again.
    """
    for zone_prim in group.GetChildren():
        if not _is_owned(zone_prim, _ZONE_TYPE):
            continue
        wires = _wires(zone_prim)
        for child in zone_prim.GetChildren():
            if child.GetName().startswith("Part_"):
                set_own_visibility(child, display.shows_solid or not wires)
        for wire in wires:
            set_own_visibility(wire, display.shows_wire)


def _define_zone(
    stage: Usd.Stage, motion_group_path: str, zone: SafetyZone
) -> Usd.Prim:
    path = zone_path(motion_group_path, zone.zone_id)
    prim = UsdGeom.Xform.Define(stage, path).GetPrim()
    prim.SetActive(True)
    prim.SetCustomDataByKey(
        _MARKER_KEY,
        {
            "type": _ZONE_TYPE,
            "zoneId": zone.zone_id,
            "name": zone.name,
            "style": _zone_style(zone),
        },
    )
    if zone.prism is not None:
        _define_prism(stage, path, zone.prism)
        count = 1
    else:
        for index, part in enumerate(zone.parts):
            _define_part(stage, path, index, part)
        count = len(zone.parts)
    drawn = {
        f"{path}/{kind}_{index}" for kind in ("Part", "Wire") for index in range(count)
    }
    for child in prim.GetAllChildren():
        if child.GetName().startswith(("Part_", "Wire_")):
            child.SetActive(child.GetPath().pathString in drawn)
    return prim


def _define_prism(stage: Usd.Stage, zone_path_: str, prism: Prism) -> None:
    vertices, faces = prism_mesh(prism)
    mesh, outline = _mesh_with_outline(stage, f"{zone_path_}/Part_0", vertices, faces)
    frame = prism.matrix.copy()
    frame[:3, 3] = SceneUtils.millimeters_to_stage_value(frame[:3, 3], stage)
    # USD multiplies row vectors, so its matrices are the transpose.
    matrix = Gf.Matrix4d(frame.T.tolist())
    _set_transform(mesh, matrix)
    mesh.CreateDoubleSidedAttr(True)
    _define_wire(stage, f"{zone_path_}/Wire_0", outline, matrix)


def _define_part(
    stage: Usd.Stage, zone_path_: str, index: int, collider: wb_v2_models.Collider
) -> None:
    path = f"{zone_path_}/Part_{index}"
    shape = collider_shape(collider)
    margin = float(collider.margin or 0.0)

    def stage_value(millimeters: float) -> float:
        return float(SceneUtils.millimeters_to_stage_value(millimeters, stage))

    kind = shape.shape_type
    if kind == "sphere":
        gprim = UsdGeom.Sphere.Define(stage, path)
        gprim.CreateRadiusAttr(stage_value(shape.radius + margin))
        outline = sphere_outline(shape.radius + margin)
    elif kind == "capsule":
        gprim = UsdGeom.Capsule.Define(stage, path)
        gprim.CreateAxisAttr(UsdGeom.Tokens.z)
        gprim.CreateRadiusAttr(stage_value(shape.radius + margin))
        gprim.CreateHeightAttr(stage_value(shape.cylinder_height))
        outline = capsule_outline(shape.radius + margin, shape.cylinder_height)
    elif kind == "cylinder":
        gprim = UsdGeom.Cylinder.Define(stage, path)
        gprim.CreateAxisAttr(UsdGeom.Tokens.z)
        gprim.CreateRadiusAttr(stage_value(shape.radius + margin))
        gprim.CreateHeightAttr(stage_value(shape.height + 2 * margin))
        outline = cylinder_outline(shape.radius + margin, shape.height + 2 * margin)
    elif kind == "rectangular_capsule":
        vertices = _lozenge_points(shape, margin)
        gprim = _define_mesh(stage, path, vertices, _hull_faces(vertices))
        outline = lozenge_outline(
            shape.radius + margin,
            shape.sphere_center_distance_x / 2.0,
            shape.sphere_center_distance_y / 2.0,
        )
    else:
        corners = shape_vertices(collider, with_margin=True)
        if corners is None:
            return
        if is_flat(collider):
            vertices, faces = _polygon_face(corners)
        else:
            vertices, faces = corners, _hull_faces(corners)
        gprim, outline = _mesh_with_outline(stage, path, vertices, faces)
    matrix = _pose_matrix(stage, collider.pose)
    _set_transform(gprim, matrix)
    gprim.CreateDoubleSidedAttr(True)
    _define_wire(stage, f"{zone_path_}/Wire_{index}", outline, matrix)


def _mesh_with_outline(
    stage: Usd.Stage, path: str, vertices_mm: np.ndarray, faces: list[list[int]]
) -> tuple[UsdGeom.Mesh, list[np.ndarray]]:
    return _define_mesh(stage, path, vertices_mm, faces), mesh_edges(vertices_mm, faces)


def _hull_faces(vertices_mm: np.ndarray) -> list[list[int]]:
    _, faces, _ = MeshUtils.triangulate_convex_hull(vertices_mm.tolist())
    return faces


def _polygon_face(vertices_mm: np.ndarray) -> tuple[np.ndarray, list[list[int]]]:
    """One face from coplanar corners, ordered around their centre."""
    centre = vertices_mm.mean(axis=0)
    _, _, axes = np.linalg.svd(vertices_mm - centre)
    in_plane = (vertices_mm - centre) @ axes[:2].T
    order = np.argsort(np.arctan2(in_plane[:, 1], in_plane[:, 0]))
    return vertices_mm[order], [list(range(len(order)))]


def _define_wire(
    stage: Usd.Stage, path: str, lines_mm: list[np.ndarray], matrix: Gf.Matrix4d
) -> None:
    """Draw *lines_mm* as one set of thin linear curves in the frame of the part."""
    curves = UsdGeom.BasisCurves.Define(stage, path)
    curves.CreateTypeAttr(UsdGeom.Tokens.linear)
    curves.CreateWrapAttr(UsdGeom.Tokens.nonperiodic)
    points_mm = np.vstack(lines_mm).astype(float)
    points = SceneUtils.millimeters_to_stage_value(points_mm, stage)
    width = float(
        SceneUtils.millimeters_to_stage_value(wire_width_mm(points_mm), stage)
    )
    curves.CreateCurveVertexCountsAttr([len(line) for line in lines_mm])
    curves.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    curves.CreateWidthsAttr(Vt.FloatArray([width]))
    curves.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    curves.CreateExtentAttr(
        [
            Gf.Vec3f(*(points.min(axis=0) - width / 2.0)),
            Gf.Vec3f(*(points.max(axis=0) + width / 2.0)),
        ]
    )
    _set_transform(curves, matrix)


def wire_width_mm(points_mm: np.ndarray) -> float:
    """The width of the outline of a part with corners *points_mm*: a share of
    its diagonal, kept between a line that still reads and one that stays thin."""
    diagonal = float(np.linalg.norm(points_mm.max(axis=0) - points_mm.min(axis=0)))
    return float(
        np.clip(diagonal * _WIRE_WIDTH_PER_SIZE, _WIRE_WIDTH_MIN_MM, _WIRE_WIDTH_MAX_MM)
    )


def _define_mesh(
    stage: Usd.Stage, path: str, vertices_mm: np.ndarray, faces: list[list[int]]
) -> UsdGeom.Mesh:
    mesh = UsdGeom.Mesh.Define(stage, path)
    points = SceneUtils.millimeters_to_stage_value(
        np.asarray(vertices_mm, dtype=float), stage
    )
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr([len(face) for face in faces])
    mesh.CreateFaceVertexIndicesAttr([int(index) for face in faces for index in face])
    mesh.CreateExtentAttr(
        [Gf.Vec3f(*points.min(axis=0)), Gf.Vec3f(*points.max(axis=0))]
    )
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    return mesh


def _lozenge_points(shape: Any, margin: float) -> np.ndarray:
    """Points on a rounded rectangle slab: spheres at the four corners."""
    radius = shape.radius + margin
    half_x = shape.sphere_center_distance_x / 2.0
    half_y = shape.sphere_center_distance_y / 2.0
    angles = np.linspace(0.0, 2.0 * np.pi, _LOZENGE_SEGMENTS, endpoint=False)
    heights = np.linspace(-np.pi / 2.0, np.pi / 2.0, _LOZENGE_SEGMENTS // 2 + 1)
    sphere = (
        np.array(
            [
                [np.cos(h) * np.cos(a), np.cos(h) * np.sin(a), np.sin(h)]
                for h in heights
                for a in angles
            ]
        )
        * radius
    )
    corners = [(sx * half_x, sy * half_y, 0.0) for sx in (-1, 1) for sy in (-1, 1)]
    points: np.ndarray = np.unique(
        np.vstack([sphere + corner for corner in corners]).round(6), axis=0
    )
    return points

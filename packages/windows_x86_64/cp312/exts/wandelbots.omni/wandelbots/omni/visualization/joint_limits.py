"""Joint limits drawn in the stage next to the robot they belong to.

Each rotary joint gets a translucent band around its axis that spans the range
the joint may move in, two bars that mark the limits and a needle at its
current angle. The ring and the needle change their look near a limit and past
it, so a glance at the viewport tells where the joint stands. They sit in a
``JointLimits`` xform under the motion group prim, never below the robot's
links: prims below an articulation link can make PhysX parse the robot again.
Because they are not children of the links, ``update_joint_limits`` moves each
ring onto its joint frame whenever the robot moves.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from collections.abc import Iterator
from typing import Optional, Sequence

import numpy as np
from pxr import Gf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from wandelbots.omni.core.joint_limits.limits import JointLimit, LimitState
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.manipulators.utils import get_scene_motion_group_prim_paths
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.visualization.materials import (
    define_translucent_material,
    set_translucent_material_color,
)
from wandelbots.omni.visualization.shadows import disable_shadow_casting
from wandelbots.omni.visualization.visibility import set_own_visibility
from wandelbots.omni.visualization.overlay_colors import (
    JOINT_ALLOWED,
    JOINT_NEAR,
    JOINT_PAST,
    overlay_color_rgb,
)

__all__ = [
    "JOINT_LABELS_SETTING",
    "JOINT_LIMITS_GROUP",
    "JointLabelPlacement",
    "author_joint_limits",
    "joint_label_color",
    "joint_label_placements",
    "joint_limit_visible",
    "joint_limits_owner",
    "joint_limits_path",
    "joint_limits_visible",
    "read_joint_angle",
    "read_joint_position",
    "recolor_joint_limits",
    "set_joint_limit_visible",
    "set_joint_limits_visible",
    "update_joint_limits",
]

JOINT_LIMITS_GROUP = "JointLimits"
# Whether the joints are named in the viewport; a setting, so it also shows on
# the Preferences page and is kept between sessions.
JOINT_LABELS_SETTING = "/persistent/exts/wandelbots.omni/joint_limits/show_labels"
# Custom data that marks the prims this module owns.
_MARKER_KEY = "wandelbots"
_GROUP_TYPE = "JOINT_LIMITS"
_JOINT_TYPE = "JOINT_LIMIT"

# A ring wider than the link around the joint, so it is not hidden inside it.
_RING_INNER_MM = 280.0
_RING_OUTER_MM = 340.0
_NEEDLE_INNER_MM = 270.0
_NEEDLE_OUTER_MM = 365.0
_NEEDLE_HALF_WIDTH_MM = 4.0
# The limit bars reach past both edges of the ring, so they read as a boundary
# of the ring and not as part of it.
_BOUNDARY_INNER_MM = 265.0
_BOUNDARY_OUTER_MM = 355.0
_BOUNDARY_HALF_WIDTH_MM = 2.0
# Lifted off the ring's plane so the translucent faces do not flicker against
# each other.
_BOUNDARY_LIFT_MM = 1.0
_NEEDLE_LIFT_MM = 2.0
# What a joint prim holds now. Anything else below it was drawn by an earlier
# version, such as the blocked ring.
_JOINT_PARTS = frozenset({"Allowed", "Boundary", "Needle"})
# Materials an earlier version wrote that nothing is bound to any more.
_RETIRED_LOOKS = ("Blocked",)
_ARC_STEP_RAD = math.radians(5.0)
# A range this close to a full turn has no ends to mark.
_FULL_TURN_TOLERANCE_RAD = 1e-6
# The measured joint state and the bodies must agree within this to be the same
# reading.
_STATE_AGREEMENT_RAD = math.radians(1.0)
_WINDING_TOLERANCE_RAD = 1e-6
_MEASURED_STATE_ATTRIBUTE = "state:angular:physics:position"
# What stands out against the rings and the floor: white.
_CONTRAST_COLOR = NOVAColor.TEXT_PRIMARY_CONTRAST.rgb
_ALLOWED_OPACITY = 0.85
_NEEDLE_OPACITY = 1.0
# Near and past the limit the ring and the needle glow, to catch the eye.
_STATE_GLOW = 2.0
# The look of the ring and of the needle for each state of the joint.
_STATE_LOOKS = {
    LimitState.WITHIN: ("Allowed", "Needle"),
    LimitState.NEAR: ("AllowedNear", "NeedleNear"),
    LimitState.OUTSIDE: ("AllowedPast", "NeedlePast"),
    LimitState.UNKNOWN: ("Allowed", "Needle"),
}
# A needle that moves less than this is left alone, so a resting robot causes
# no stage writes.
# How far outside the ring a joint's name floats.
_LABEL_GAP_MM = 40.0
_ANGLE_TOLERANCE_RAD = math.radians(0.05)
_MATRIX_TOLERANCE = 1e-9
# Rotation that maps the rings' z axis onto each USD joint axis.
_AXIS_ROTATION = {
    "X": Gf.Rotation(Gf.Vec3d(0, 1, 0), 90.0),
    "Y": Gf.Rotation(Gf.Vec3d(1, 0, 0), -90.0),
    "Z": Gf.Rotation(Gf.Vec3d(0, 0, 1), 0.0),
}
_AXIS_VECTOR = {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0), "Z": Gf.Vec3d(0, 0, 1)}


@dataclass(frozen=True)
class _Materials:
    allowed: UsdShade.Material
    needle: UsdShade.Material
    boundary: UsdShade.Material


def joint_limits_path(motion_group_path: str) -> str:
    return f"{motion_group_path}/{JOINT_LIMITS_GROUP}"


def author_joint_limits(
    stage: Usd.Stage,
    motion_group_path: str,
    joint_paths: Sequence[str],
    limits: Sequence[JointLimit],
    owner: str = "",
) -> Optional[str]:
    """Write one ring and needle per rotary joint, replacing an earlier set in
    place.

    *owner* names the connection the limits belong to, so a later reader can tell
    a set that was drawn for another one. Returns None when nothing was drawn:
    the group path belongs to something else, or none of the joints is rotary.
    The group keeps its visibility. Prims that came with a reference or a weaker
    layer cannot be removed, so they are reused and the ones no longer needed are
    deactivated.
    """
    group_path = joint_limits_path(motion_group_path)
    existing = stage.GetPrimAtPath(group_path)
    if existing and not _owned(existing, _GROUP_TYPE):
        return None
    drawable = [
        (index, joint_path, limit)
        for index, (joint_path, limit) in enumerate(zip(joint_paths, limits))
        if _revolute_joint(stage, joint_path) is not None
    ]
    if not drawable:
        return None

    group = UsdGeom.Xform.Define(stage, group_path)
    group.GetPrim().SetActive(True)
    group.GetPrim().SetCustomDataByKey(
        _MARKER_KEY, {"type": _GROUP_TYPE, "owner": owner}
    )

    looks = f"{group_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)
    allowed = define_translucent_material(
        stage, f"{looks}/Allowed", overlay_color_rgb(JOINT_ALLOWED), _ALLOWED_OPACITY
    )
    needle = define_translucent_material(
        stage, f"{looks}/Needle", _CONTRAST_COLOR, _NEEDLE_OPACITY
    )
    boundary = define_translucent_material(
        stage, f"{looks}/Boundary", _CONTRAST_COLOR, _NEEDLE_OPACITY
    )
    for name in _RETIRED_LOOKS:
        _retire(stage.GetPrimAtPath(f"{looks}/{name}"))
    for name, color in _state_colors().items():
        define_translucent_material(
            stage,
            f"{looks}/{name}",
            color,
            _ALLOWED_OPACITY if name.startswith("Allowed") else _NEEDLE_OPACITY,
            _STATE_GLOW,
        )
    for index, joint_path, limit in drawable:
        _define_joint(
            stage,
            group_path,
            index,
            joint_path,
            limit,
            _Materials(allowed=allowed, needle=needle, boundary=boundary),
        )
    _deactivate_stale_joints(group.GetPrim(), {index for index, _, _ in drawable})
    disable_shadow_casting(group.GetPrim())
    update_joint_limits(stage, motion_group_path)
    return group_path


def joint_limits_owner(stage: Usd.Stage, motion_group_path: str) -> Optional[str]:
    """The owner the drawn joint limits were written for; None while none are."""
    prim = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
    if not prim or not _owned(prim, _GROUP_TYPE):
        return None
    return str(prim.GetCustomDataByKey(_MARKER_KEY).get("owner", ""))


def recolor_joint_limits(stage: Usd.Stage) -> None:
    """Paint every joint limit set that is drawn in the colors of the settings."""
    colors = {
        "Allowed": overlay_color_rgb(JOINT_ALLOWED),
        **_state_colors(),
    }
    for motion_group_path in get_scene_motion_group_prim_paths():
        group = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
        if not group or not _owned(group, _GROUP_TYPE):
            continue
        for name, color in colors.items():
            set_translucent_material_color(
                stage, f"{group.GetPath()}/Looks/{name}", color
            )


def joint_limits_visible(stage: Usd.Stage, motion_group_path: str) -> Optional[bool]:
    """Whether the robot's joint limits are shown; None while none are drawn."""
    prim = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
    if not prim or not _owned(prim, _GROUP_TYPE):
        return None
    return bool(
        UsdGeom.Imageable(prim).GetVisibilityAttr().Get() != UsdGeom.Tokens.invisible
    )


def set_joint_limits_visible(
    stage: Usd.Stage, motion_group_path: str, visible: bool
) -> bool:
    prim = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
    if not prim or not _owned(prim, _GROUP_TYPE):
        return False
    set_own_visibility(prim, visible)
    return True


def joint_limit_visible(
    stage: Usd.Stage, motion_group_path: str, index: int
) -> Optional[bool]:
    """Whether the limit of joint *index* is shown on its own, whatever the
    group does; None while that joint is not drawn."""
    prim = _joint_prim(stage, motion_group_path, index)
    return None if prim is None else _shown(prim)


def set_joint_limit_visible(
    stage: Usd.Stage, motion_group_path: str, index: int, visible: bool
) -> bool:
    """Show or hide the limit of one joint without touching the group around it.

    Returns False when that joint is not drawn.
    """
    prim = _joint_prim(stage, motion_group_path, index)
    if prim is None:
        return False
    set_own_visibility(prim, visible)
    return True


def update_joint_limits(
    stage: Usd.Stage,
    motion_group_path: str,
    angles: Optional[Sequence[Optional[float]]] = None,
) -> list[Optional[float]]:
    """Move every ring onto its joint and turn its needle to the joint's angle.

    *angles* are the joint positions in radians in the order of the joints given
    to ``author_joint_limits``; a joint without one is read from the stage.
    A joint that is hidden is left where it is: nobody sees it, and it is moved
    when it is shown again. Returns the angle each moved joint has, indexed like
    *angles*.
    """
    group = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
    if not group or not _owned(group, _GROUP_TYPE):
        return []
    motion_group_world = _world(stage.GetPrimAtPath(motion_group_path))
    drawn: dict[int, Optional[float]] = {}
    for child, data in _joint_children(group):
        if not _shown(child):
            continue
        index = int(data["index"])
        joint = _revolute_joint(stage, data["jointPath"])
        if joint is None:
            continue
        limit = _limit_of(data)
        frame = _joint_frame_world(stage, joint)
        if frame is None:
            continue
        _set_matrix(
            child,
            _axis_matrix(_axis_token(joint)) * frame * motion_group_world.GetInverse(),
        )
        angle = angles[index] if angles and index < len(angles) else None
        if angle is None:
            angle = read_joint_position(stage, joint.GetPath().pathString, limit)
        _turn_needle(child, angle)
        _show_state(stage, child, limit.state(angle))
        drawn[index] = angle
    size = max(drawn) + 1 if drawn else 0
    return [drawn.get(index) for index in range(size)]


@dataclass(frozen=True)
class JointLabelPlacement:
    """Where a joint's name goes in the stage and what state the joint is in."""

    name: str
    position: tuple[float, float, float]
    state: LimitState


def joint_label_placements(
    stage: Usd.Stage,
    motion_group_path: str,
    angles: Sequence[Optional[float]],
) -> list[JointLabelPlacement]:
    """A label for each joint limit that is visible in the viewport.

    A joint is skipped when it, its group or the robot above is hidden. The
    label floats beside the middle of the joint's allowed range, so it stays
    clear of the needle and the white bars at the limits. *angles* are indexed
    like those of ``update_joint_limits``.
    """
    group = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
    if not group or not _owned(group, _GROUP_TYPE):
        return []
    radius = float(
        SceneUtils.millimeters_to_stage_value(_RING_OUTER_MM + _LABEL_GAP_MM, stage)
    )
    placements = []
    for child, data in _joint_children(group):
        if not _in_view(child):
            continue
        index = int(data["index"])
        limit = _limit_of(data)
        middle = limit.lower + min(max(limit.span, 0.0), 2.0 * math.pi) / 2.0
        position = _world(child).Transform(
            Gf.Vec3d(radius * math.cos(middle), radius * math.sin(middle), 0.0)
        )
        angle = angles[index] if index < len(angles) else None
        placements.append(
            JointLabelPlacement(
                limit.name, (position[0], position[1], position[2]), limit.state(angle)
            )
        )
    return placements


def joint_label_color(state: LimitState) -> tuple[float, float, float]:
    """The sRGB color a joint's name is written in: the colors of the ring."""
    if state is LimitState.NEAR:
        return overlay_color_rgb(JOINT_NEAR)
    if state is LimitState.OUTSIDE:
        return overlay_color_rgb(JOINT_PAST)
    return _CONTRAST_COLOR


def read_joint_angle(stage: Usd.Stage, joint_path: str) -> Optional[float]:
    """Angle of a revolute joint in radians, from where its two bodies sit.

    Works with the timeline stopped, which an articulation view does not.
    """
    joint = _revolute_joint(stage, joint_path)
    if joint is None:
        return None
    frame0 = _joint_frame_world(stage, joint)
    frame1 = _joint_frame_world(stage, joint, second_body=True)
    if frame0 is None or frame1 is None:
        return None
    relative = frame1 * frame0.GetInverse()
    quaternion = Gf.Transform(relative).GetRotation().GetQuat()
    axis = _AXIS_VECTOR[_axis_token(joint)]
    angle = 2.0 * math.atan2(
        Gf.Dot(Gf.Vec3d(quaternion.GetImaginary()), axis), quaternion.GetReal()
    )
    return math.atan2(math.sin(angle), math.cos(angle))


def read_joint_position(
    stage: Usd.Stage,
    joint_path: str,
    limit: Optional[JointLimit] = None,
    trust_joint_state: bool = False,
) -> Optional[float]:
    """Where a revolute joint stands in radians, with its winding, or None when
    the winding cannot be told.

    The bodies only give the angle modulo a turn, so a position past half a turn
    in either direction cannot be read off them. It counts as known only when
    something else establishes the winding, best first:

    - the joint state the simulation measured, when *trust_joint_state* says the
      simulation runs and the bodies agree with it (left over from an earlier
      run, it would be wrong);
    - the asset's own limits, when exactly one winding of the angle fits them.

    A reading before is no evidence: nothing says the joint was watched
    in between, so a turn made unobserved would be taken for a short one.

    *limit* only decides what the position means (inside or outside the range
    NOVA plans with); it never picks a winding, because a joint that is outside
    its range would then be read as inside.
    """
    wrapped = read_joint_angle(stage, joint_path)
    joint = _revolute_joint(stage, joint_path)
    if wrapped is None or joint is None:
        return None
    if trust_joint_state:
        measured = _measured_position(joint)
        if measured is not None and _same_turn(measured, wrapped):
            return measured
    windings = _asset_windings(joint, wrapped)
    if len(windings) == 1:
        return windings[0]
    return None


def _measured_position(joint: UsdPhysics.RevoluteJoint) -> Optional[float]:
    attribute = joint.GetPrim().GetAttribute(_MEASURED_STATE_ATTRIBUTE)
    if not attribute or not attribute.HasAuthoredValue():
        return None
    value = attribute.Get()
    return None if value is None else math.radians(float(value))


def _same_turn(measured: float, wrapped: float) -> bool:
    difference = math.atan2(math.sin(measured - wrapped), math.cos(measured - wrapped))
    return abs(difference) < _STATE_AGREEMENT_RAD


def _asset_windings(joint: UsdPhysics.RevoluteJoint, wrapped: float) -> list[float]:
    """The angles equal to *wrapped* modulo a turn that the asset's own joint
    limits allow. None are listed when the asset states no limits, because then
    any winding could be real."""
    lower, upper = joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()
    if lower is None or upper is None:
        return []
    low, high = math.radians(float(lower)), math.radians(float(upper))
    return [
        candidate
        for candidate in (wrapped + 2.0 * math.pi * turn for turn in range(-4, 5))
        if low - _WINDING_TOLERANCE_RAD <= candidate <= high + _WINDING_TOLERANCE_RAD
    ]


def _revolute_joint(stage: Usd.Stage, joint_path: str) -> Optional[UsdPhysics.Joint]:
    prim = stage.GetPrimAtPath(joint_path)
    if not prim or not prim.IsA(UsdPhysics.RevoluteJoint):
        return None
    return UsdPhysics.RevoluteJoint(prim)


def _axis_token(joint: UsdPhysics.RevoluteJoint) -> str:
    axis = joint.GetAxisAttr().Get()
    return axis if axis in _AXIS_VECTOR else "X"


def _joint_frame_world(
    stage: Usd.Stage, joint: UsdPhysics.RevoluteJoint, second_body: bool = False
) -> Optional[Gf.Matrix4d]:
    """World transform of the joint frame on one of its bodies.

    The frame is oriented like the joint, not like the ring: z is not the axis.
    """
    body_rel = joint.GetBody1Rel() if second_body else joint.GetBody0Rel()
    targets = body_rel.GetTargets()
    body = stage.GetPrimAtPath(targets[0]) if targets else None
    if body is None or not body.IsValid():
        return None
    position = (
        joint.GetLocalPos1Attr() if second_body else joint.GetLocalPos0Attr()
    ).Get()
    rotation = (
        joint.GetLocalRot1Attr() if second_body else joint.GetLocalRot0Attr()
    ).Get()
    local = Gf.Matrix4d(1.0)
    if rotation is not None:
        local.SetRotateOnly(
            Gf.Rotation(Gf.Quatd(rotation.GetReal(), Gf.Vec3d(rotation.GetImaginary())))
        )
    if position is not None:
        local.SetTranslateOnly(Gf.Vec3d(position))
    return local * _world(body)


def _world(prim: Usd.Prim) -> Gf.Matrix4d:
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def _define_joint(
    stage: Usd.Stage,
    group_path: str,
    index: int,
    joint_path: str,
    limit: JointLimit,
    materials: _Materials,
) -> None:
    path = f"{group_path}/{Tf.MakeValidIdentifier(f'Joint_{index}')}"
    prim = UsdGeom.Xform.Define(stage, path).GetPrim()
    prim.SetCustomDataByKey(
        _MARKER_KEY,
        {
            "type": _JOINT_TYPE,
            "index": index,
            "jointPath": joint_path,
            "name": limit.name,
            "lower": limit.lower,
            "upper": limit.upper,
        },
    )
    prim.SetActive(True)
    if not UsdGeom.Xformable(prim).GetOrderedXformOps():
        UsdGeom.Xformable(prim).AddTransformOp()

    def stage_value(millimeters: float) -> float:
        return float(SceneUtils.millimeters_to_stage_value(millimeters, stage))

    # The rings and the needle are drawn around z; update_joint_limits turns z
    # onto the joint axis through the transform of the joint prim.
    inner, outer = stage_value(_RING_INNER_MM), stage_value(_RING_OUTER_MM)
    span = min(max(limit.span, 0.0), 2.0 * math.pi)
    allowed = _define_mesh(
        stage,
        f"{path}/Allowed",
        *_ring_mesh(limit.lower, limit.lower + span, inner, outer),
    )
    UsdShade.MaterialBindingAPI.Apply(allowed.GetPrim()).Bind(materials.allowed)
    boundary_path = f"{path}/Boundary"
    if span < 2.0 * math.pi - _FULL_TURN_TOLERANCE_RAD:
        boundary = _define_mesh(
            stage,
            boundary_path,
            *_boundary_mesh(
                limit,
                stage_value(_BOUNDARY_INNER_MM),
                stage_value(_BOUNDARY_OUTER_MM),
                stage_value(_BOUNDARY_HALF_WIDTH_MM),
                stage_value(_BOUNDARY_LIFT_MM),
            ),
        )
        boundary.GetPrim().SetActive(True)
        UsdShade.MaterialBindingAPI.Apply(boundary.GetPrim()).Bind(materials.boundary)
    elif stage.GetPrimAtPath(boundary_path):
        stage.GetPrimAtPath(boundary_path).SetActive(False)
    needle_prim = UsdGeom.Xform.Define(stage, f"{path}/Needle")
    if not needle_prim.GetOrderedXformOps():
        needle_prim.AddRotateZOp().Set(0.0)
    needle = _define_mesh(
        stage,
        f"{path}/Needle/Bar",
        *_needle_mesh(
            stage_value(_NEEDLE_INNER_MM),
            stage_value(_NEEDLE_OUTER_MM),
            stage_value(_NEEDLE_HALF_WIDTH_MM),
            stage_value(_NEEDLE_LIFT_MM),
        ),
    )
    UsdShade.MaterialBindingAPI.Apply(needle.GetPrim()).Bind(materials.needle)
    for child in prim.GetAllChildren():
        if child.GetName() not in _JOINT_PARTS:
            _retire(child)


def _retire(prim: Usd.Prim) -> None:
    """Take a prim an earlier version drew out of the viewport.

    It is hidden first and then deactivated: a prim that came with a reference
    or a weaker layer cannot be removed, but both opinions can be written over
    it.
    """
    if not prim:
        return
    if prim.IsA(UsdGeom.Imageable):
        set_own_visibility(prim, False)
    prim.SetActive(False)


def _deactivate_stale_joints(group: Usd.Prim, drawn: set[int]) -> None:
    for child, data in _joint_children(group, include_inactive=True):
        child.SetActive(int(data["index"]) in drawn)


def _joint_children(
    group: Usd.Prim, include_inactive: bool = False
) -> Iterator[tuple[Usd.Prim, dict]]:
    """The joint prims of a group with the data each was drawn from."""
    for child in group.GetAllChildren() if include_inactive else group.GetChildren():
        data = child.GetCustomDataByKey(_MARKER_KEY)
        if data and data.get("type") == _JOINT_TYPE:
            yield child, data


def _joint_prim(
    stage: Usd.Stage, motion_group_path: str, index: int
) -> Optional[Usd.Prim]:
    group = stage.GetPrimAtPath(joint_limits_path(motion_group_path))
    if not group or not _owned(group, _GROUP_TYPE):
        return None
    for child, data in _joint_children(group):
        if int(data["index"]) == index:
            return child
    return None


def _limit_of(data: dict) -> JointLimit:
    return JointLimit(
        str(data.get("name", "")),
        float(data.get("lower", -math.pi)),
        float(data.get("upper", math.pi)),
    )


def _shown(prim: Usd.Prim) -> bool:
    """Whether the prim itself is not hidden, whatever sits above it."""
    return bool(
        UsdGeom.Imageable(prim).GetVisibilityAttr().Get() != UsdGeom.Tokens.invisible
    )


def _in_view(prim: Usd.Prim) -> bool:
    """Whether the prim is visible once everything above it is taken in."""
    return bool(
        UsdGeom.Imageable(prim).ComputeVisibility(Usd.TimeCode.Default())
        != UsdGeom.Tokens.invisible
    )


def _axis_matrix(axis_token: str) -> Gf.Matrix4d:
    matrix = Gf.Matrix4d(1.0)
    matrix.SetRotateOnly(_AXIS_ROTATION[axis_token])
    return matrix


def _set_matrix(prim: Usd.Prim, matrix: Gf.Matrix4d) -> None:
    operation = UsdGeom.Xformable(prim).GetOrderedXformOps()[0]
    current = operation.Get()
    if current is not None and np.allclose(
        np.array(current), np.array(matrix), atol=_MATRIX_TOLERANCE
    ):
        return
    operation.Set(matrix)


def _turn_needle(joint_prim: Usd.Prim, angle: Optional[float]) -> None:
    """Turn the needle to *angle*; without a position the needle is hidden, since
    the angle it showed last would read as the joint's position."""
    needle_prim = joint_prim.GetChild("Needle")
    set_own_visibility(needle_prim, angle is not None)
    if angle is None:
        return
    needle = UsdGeom.Xformable(needle_prim)
    operation = needle.GetOrderedXformOps()[0]
    degrees = math.degrees(angle)
    current = operation.Get()
    if (
        current is not None
        and abs(math.radians(degrees - current)) < _ANGLE_TOLERANCE_RAD
    ):
        return
    operation.Set(degrees)


def _ring_mesh(
    start: float, end: float, inner: float, outer: float
) -> tuple[Vt.Vec3fArray, list[int], list[int]]:
    """A ring between two radii from angle *start* to *end*, around z."""
    steps = max(int(math.ceil((end - start) / _ARC_STEP_RAD)), 1)
    points = []
    for step in range(steps + 1):
        angle = start + (end - start) * step / steps
        direction = Gf.Vec3f(math.cos(angle), math.sin(angle), 0.0)
        points += [direction * inner, direction * outer]
    indices: list[int] = []
    for step in range(steps):
        first = 2 * step
        indices += [first, first + 1, first + 3, first + 2]
    return Vt.Vec3fArray(points), [4] * steps, indices


def _needle_mesh(
    inner: float, outer: float, half_width: float, lift: float
) -> tuple[Vt.Vec3fArray, list[int], list[int]]:
    """A thin bar along +x, turned about z to the joint angle."""
    points = Vt.Vec3fArray(
        [
            Gf.Vec3f(inner, -half_width, lift),
            Gf.Vec3f(outer, -half_width, lift),
            Gf.Vec3f(outer, half_width, lift),
            Gf.Vec3f(inner, half_width, lift),
        ]
    )
    return points, [4], [0, 1, 2, 3]


def _boundary_mesh(
    limit: JointLimit, inner: float, outer: float, half_width: float, lift: float
) -> tuple[Vt.Vec3fArray, list[int], list[int]]:
    """Two thin bars across the ring, one at each limit."""
    points = []
    for angle in (limit.lower, limit.upper):
        along = Gf.Vec3f(math.cos(angle), math.sin(angle), 0.0)
        across = Gf.Vec3f(-math.sin(angle), math.cos(angle), 0.0)
        lifted = Gf.Vec3f(0.0, 0.0, lift)
        points += [
            along * inner - across * half_width + lifted,
            along * outer - across * half_width + lifted,
            along * outer + across * half_width + lifted,
            along * inner + across * half_width + lifted,
        ]
    return Vt.Vec3fArray(points), [4, 4], [0, 1, 2, 3, 4, 5, 6, 7]


def _state_colors() -> dict[str, tuple[float, float, float]]:
    near, past = overlay_color_rgb(JOINT_NEAR), overlay_color_rgb(JOINT_PAST)
    return {
        "AllowedNear": near,
        "AllowedPast": past,
        "NeedleNear": near,
        "NeedlePast": past,
    }


def _show_state(stage: Usd.Stage, joint_prim: Usd.Prim, state: LimitState) -> None:
    """Give the ring and the needle the look of the joint's state."""
    ring, needle = _STATE_LOOKS[state]
    looks = f"{joint_prim.GetParent().GetPath()}/Looks"
    _bind_look(stage, joint_prim.GetChild("Allowed"), f"{looks}/{ring}")
    needle_bar = joint_prim.GetChild("Needle").GetChild("Bar")
    _bind_look(stage, needle_bar, f"{looks}/{needle}")


def _bind_look(stage: Usd.Stage, prim: Usd.Prim, material_path: str) -> None:
    """Bind *prim* to a material, writing only when it is another one. A group
    drawn before a look existed lacks the material; it keeps what it has."""
    material = stage.GetPrimAtPath(material_path)
    if not prim or not material:
        return
    binding = UsdShade.MaterialBindingAPI(prim)
    targets = binding.GetDirectBindingRel().GetTargets()
    if targets and targets[0] == material.GetPath():
        return
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(UsdShade.Material(material))


def _define_mesh(
    stage: Usd.Stage,
    path: str,
    points: Vt.Vec3fArray,
    counts: list[int],
    indices: list[int],
) -> UsdGeom.Mesh:
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    return mesh


def _owned(prim: Usd.Prim, expected_type: str) -> bool:
    data = prim.GetCustomDataByKey(_MARKER_KEY)
    return bool(data) and data.get("type") == expected_type

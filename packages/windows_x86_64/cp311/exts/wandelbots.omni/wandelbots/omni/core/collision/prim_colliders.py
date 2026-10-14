"""Turn one USD prim into the NOVA colliders that stand for it.

NOVA's collision world is convex only. A prim is exported as a NOVA primitive
when it has an exact equivalent, and as a convex hull enclosing the authored
geometry otherwise, so a collider never reports less than it covers.
"""

import carb
import omni.physx.bindings._physx as physx_bindings
from pxr import PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics, UsdUtils

import wandelbots.omni.core.collision.shapes as collision_shapes
from wandelbots.omni.core.collision.authored_geometry import (
    authored_approximation,
    collision_enabled,
    expand_collider_prims,
)

# Stands for the primitive shapes, which carry no authored approximation.
UNKNOWN_APPROXIMATION = "unknown"

# Mesh approximations PhysX cooks into convex hulls.
_COOKED_APPROXIMATIONS = ("convexHull", "convexDecomposition")

# Mesh approximations built from the authored points alone, without PhysX.
# They enclose the mesh exactly, so exporting them is not a fallback.
_BOUNDING_APPROXIMATIONS = ("boundingCube", "boundingSphere")

# Prim types NOVA has a parametric collider for.
_PARAMETRIC_SHAPE_BUILDERS = {
    "Sphere": collision_shapes.sphere_to_collider,
    "Cylinder": collision_shapes.cylinder_to_collider,
    "Capsule": collision_shapes.capsule_to_collider,
    "Cube": collision_shapes.cube_to_collider,
    "Plane": collision_shapes.plane_to_collider,
}


def prim_colliders(
    prim: Usd.Prim, physx_cooking: physx_bindings.PhysXCooking
) -> list[collision_shapes.Collider]:
    """The colliders for a prim, or an empty list when it has none to export."""
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        carb.log_verbose(f"Prim {prim.GetPath()} has no collision API.")
        return []

    if not collision_enabled(prim):
        carb.log_verbose(f"Collider disabled for export {prim.GetPath()}")
        return []

    time = Usd.TimeCode.Default()
    approximation = authored_approximation(prim, time) or UNKNOWN_APPROXIMATION
    carb.log_verbose(
        f"Collider path={prim.GetPath()} type={prim.GetTypeName()} "
        f"approx={approximation}"
    )

    if prim.IsA(UsdGeom.Gprim):
        return _geometry_prim_colliders(prim, approximation, physx_cooking)

    # CollisionAPI on an Xform or Scope, such as Isaac Sim's Colliders Preset
    # applied to a group, makes every geometry prim below it a collider.
    colliders: list[collision_shapes.Collider] = []
    for geometry_prim, own_approximation in expand_collider_prims([prim], time):
        colliders.extend(
            _geometry_prim_colliders(
                geometry_prim, own_approximation or approximation, physx_cooking
            )
        )
    if not colliders:
        carb.log_warn(
            f"Collider {prim.GetPath()} ({prim.GetTypeName()}) has no geometry "
            "prims in its subtree to export."
        )
    return colliders


def _geometry_prim_colliders(
    prim: Usd.Prim, approximation: str, physx_cooking: physx_bindings.PhysXCooking
) -> list[collision_shapes.Collider]:
    """Convert one geometry prim, falling back to a hull when NOVA has no
    primitive for it. `approximation` is the prim's own or the one inherited
    from the CollisionAPI prim it was expanded from."""
    build_parametric_shape = _PARAMETRIC_SHAPE_BUILDERS.get(prim.GetTypeName())
    if build_parametric_shape:
        collider = build_parametric_shape(prim)
        if collider is not None:
            return [collider]
        reason = "its axis or scale is not expressible as a NOVA primitive"
    elif approximation in _COOKED_APPROXIMATIONS:
        cooked_colliders = _cooked_convex_colliders(prim, physx_cooking)
        if cooked_colliders:
            return cooked_colliders
        reason = "PhysX cooking returned no hulls"
    elif approximation in _BOUNDING_APPROXIMATIONS:
        reason = ""  # An exact fit, so no warning.
    else:
        reason = f"NOVA has no equivalent for '{prim.GetTypeName()}/{approximation}'"
    return _hull_collider(prim, approximation, reason)


def _cooked_convex_colliders(
    prim: Usd.Prim, physx_cooking: physx_bindings.PhysXCooking
) -> list[collision_shapes.Collider]:
    """Convex hulls PhysX cooked for the prim, empty when cooking yields none."""
    stage_id: int = UsdUtils.StageCache.Get().GetId(prim.GetStage()).ToLongInt()
    prim_id = PhysicsSchemaTools.sdfPathToInt(prim.GetPath())
    cooked_colliders = collision_shapes.get_convex_hull_colliders(
        physx_cooking, stage_id, prim, prim_id
    )
    return list(cooked_colliders.values())


def _hull_collider(
    prim: Usd.Prim, approximation: str, reason: str
) -> list[collision_shapes.Collider]:
    """Export the authored geometry as a convex hull enclosing it. An empty
    `reason` means the hull is an exact fit and needs no warning."""
    collider = collision_shapes.points_hull_collider(prim, approximation)
    if collider is None:
        carb.log_warn(
            f"Unsupported collider {prim.GetPath()} with type "
            f"'{prim.GetTypeName()}/{approximation}' for export"
            f"{f': {reason}' if reason else ''}."
        )
        return []
    if not reason:
        carb.log_info(
            f"Collider {prim.GetPath()} exported as its '{approximation}' hull."
        )
        return [collider]
    carb.log_warn(f"Collider {prim.GetPath()} exported as a convex hull: {reason}.")
    return [collider]

"""One description for the two prims a robot can be taught to reach.

A pose prim is either a ghost object or a pose marker. A ghost object carries
``GhostObjectAPI`` and links its robot through the source TCP relationship. A
pose marker is an Xform tagged ``type: POSE`` in its ``wandelbots`` customData
and, when it belongs to a robot, names the motion group prim in a second
customData key. The helpers here hide that difference, so a tool asks the same
question of either kind.
"""

from __future__ import annotations

from itertools import chain, count
from typing import Callable, Iterable, cast

import carb
import isaacsim.core.utils.stage as stage_utils
import omni.usd
from pxr import Sdf, Usd, UsdGeom

import wandelbots.usd as wb_schema
from wandelbots.omni.datatypes import GIZMO_USD_FILE, PosePrim, PosePrimKind, WSPose
from wandelbots.omni.manipulators.utils import get_link_0_from_motion_group_prim
from wandelbots.omni.usd import SchemaUtils
from wandelbots.omni.usd.layer_specs import (
    has_internal_reference_to,
    remove_prim_spec,
    remove_prim_spec_if_empty,
    repoint_internal_references,
)
from wandelbots.omni.usd.nova_scope import NOVA_SCOPE_PATH
from wandelbots.omni.usd.text_attribute import get_text, set_text
from wandelbots.omni.utils.prims import POSE_READ_ERRORS, PrimPoseWatcher, PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils, make_ghost_tcp_matcher

POSE_CUSTOM_DATA_KEY = "wandelbots"
POSE_TYPE = "POSE"
POSE_TCP_NAME_KEY = "tcp_name"
#: A pose prim usually lives beside its robot rather than under it, so the
#: stage layout cannot say which robot it belongs to. The dataset import and
#: the teaching toolbar write the motion group prim path here instead. USD
#: nests the key below ``wandelbots`` at the colon, next to the pose tag.
MOTION_GROUP_PRIM_PATH_KEY = "wandelbots:motion_group_prim_path"
#: A real attribute rather than customData, so the Property window can edit it.
POSE_DESCRIPTION_ATTRIBUTE = "wandelbots:nova:pose:description"


def _pose_custom_data(prim: Usd.Prim) -> dict:
    return dict(prim.GetCustomDataByKey(POSE_CUSTOM_DATA_KEY) or {})


def is_pose_marker(prim: Usd.Prim | None) -> bool:
    """A prim tagged ``type: POSE``: the gizmo pose, never a ghost object."""
    if prim is None or not prim.IsValid():
        return False
    try:
        return _pose_custom_data(prim).get("type") == POSE_TYPE
    except POSE_READ_ERRORS as error:
        carb.log_warn(f"Cannot read the pose tag of {prim.GetPath()}: {error}")
        return False


def pose_prim_kind(prim: Usd.Prim | None) -> PosePrimKind | None:
    if prim is None or not prim.IsValid():
        return None
    try:
        if GhostObjectUtils.is_ghost_object(prim):
            return PosePrimKind.GHOST_OBJECT
    except POSE_READ_ERRORS as error:
        carb.log_warn(f"Cannot check {prim.GetPath()} for GhostObjectAPI: {error}")
        return None
    if is_pose_marker(prim):
        return PosePrimKind.MARKER
    return None


def is_pose_prim(prim: Usd.Prim | None) -> bool:
    """A ghost object or a pose marker: what every pose picker in the extension lists."""
    return pose_prim_kind(prim) is not None


def is_ghost_object(prim: Usd.Prim | None) -> bool:
    return pose_prim_kind(prim) is PosePrimKind.GHOST_OBJECT


def mark_as_pose_marker(prim: Usd.Prim) -> None:
    """Tag the prim ``type: POSE``, keeping any other pose metadata it carries."""
    custom_data = _pose_custom_data(prim)
    custom_data["type"] = POSE_TYPE
    prim.SetCustomDataByKey(POSE_CUSTOM_DATA_KEY, custom_data)


def get_pose_tcp_name(prim: Usd.Prim | None) -> str | None:
    if prim is None or not prim.IsValid():
        return None
    return _pose_custom_data(prim).get(POSE_TCP_NAME_KEY)


def set_pose_tcp_name(prim: Usd.Prim | None, tcp_name: str | None) -> None:
    """Remember the NOVA TCP a pose marker is reached with; ``None`` forgets it."""
    if prim is None or not prim.IsValid():
        return
    custom_data = _pose_custom_data(prim)
    if tcp_name is None:
        custom_data.pop(POSE_TCP_NAME_KEY, None)
    else:
        custom_data[POSE_TCP_NAME_KEY] = tcp_name
    prim.SetCustomDataByKey(POSE_CUSTOM_DATA_KEY, custom_data)


def get_motion_group_prim_path(prim: Usd.Prim | None) -> str | None:
    if prim is None or not prim.IsValid():
        return None
    stamped = prim.GetCustomDataByKey(MOTION_GROUP_PRIM_PATH_KEY)
    return str(stamped) if stamped else None


def set_motion_group_prim_path(
    prim: Usd.Prim | None, motion_group_prim_path: str | None
) -> None:
    """Link a pose marker to its robot; ``None`` makes it a world pose again."""
    if prim is None or not prim.IsValid():
        return
    if motion_group_prim_path is None:
        prim.ClearCustomDataByKey(MOTION_GROUP_PRIM_PATH_KEY)
        return
    prim.SetCustomDataByKey(MOTION_GROUP_PRIM_PATH_KEY, motion_group_prim_path)


def get_pose_description(prim: Usd.Prim | None) -> str | None:
    """The pose's description, or ``None`` when it has none or it is empty."""
    return get_text(prim, POSE_DESCRIPTION_ATTRIBUTE) or None


def authored_pose_description(prim: Usd.Prim | None) -> str | None:
    """The description as the prim holds it: None when it never had one, "" when the
    user cleared it in the Property window."""
    return get_text(prim, POSE_DESCRIPTION_ATTRIBUTE)


def set_pose_description(prim: Usd.Prim | None, description: str | None) -> None:
    """Write the description; ``None`` or an empty text removes it."""
    set_text(prim, POSE_DESCRIPTION_ATTRIBUTE, description)


def resolve_motion_group_prim(prim: Usd.Prim | None) -> Usd.Prim | None:
    """The motion group a pose prim belongs to, or ``None`` for a world pose.

    A ghost object is linked through the TCP it was taught on. A pose marker
    names its motion group in customData. The ancestor walk is the last resort
    for either, for a marker that was simply created under its robot.
    """
    if prim is None or not prim.IsValid():
        return None
    if is_ghost_object(prim):
        linked = GhostObjectUtils.get_linked_motion_group_to_ghost_object_prim(prim)
        if linked is not None:
            return linked
    stamped = _stamped_motion_group_prim(prim)
    if stamped is not None:
        return stamped
    return SchemaUtils.find_parent_motion_group(prim)


def _stamped_motion_group_prim(prim: Usd.Prim) -> Usd.Prim | None:
    stamped_path = get_motion_group_prim_path(prim)
    if not stamped_path:
        return None
    candidate = prim.GetStage().GetPrimAtPath(stamped_path)
    if not candidate.IsValid() or not candidate.HasAPI(wb_schema.MotionGroupAPI):
        return None
    return candidate


def resolve_tcp_name(prim: Usd.Prim | None) -> str | None:
    """The NOVA TCP name a pose prim was taught with, if it names one."""
    kind = pose_prim_kind(prim)
    if prim is None or kind is None:
        return None
    if kind is PosePrimKind.GHOST_OBJECT:
        return GhostObjectUtils.get_nova_tcp_name(prim)
    return get_pose_tcp_name(prim)


def make_tcp_matcher(prim: Usd.Prim) -> Callable[[dict], str | None]:
    """A ``TcpSelector`` matcher that picks the TCP the pose prim was taught with.

    A ghost object can also fall back to matching its geometry offset. A pose
    marker only has the stored name, so an unknown name matches nothing and
    the selector's own fallback applies.
    """
    if is_ghost_object(prim):
        return make_ghost_tcp_matcher(prim)
    stored_name = get_pose_tcp_name(prim)

    def matcher(nova_tcps: dict) -> str | None:
        if stored_name is not None and stored_name in nova_tcps:
            return stored_name
        return None

    return matcher


def tcp_offset_from_stage(prim: Usd.Prim | None) -> WSPose | None:
    """The flange-to-TCP offset the stage knows for a pose prim.

    Only a ghost object carries one, baked into its geometry. A pose marker has
    just a TCP name, and its offset comes from the motion group description.
    """
    if prim is None or not is_ghost_object(prim):
        return None
    return GhostObjectUtils.get_ghost_object_tcp_offset(prim)


def read_pose_prim(
    prim: Usd.Prim | None, relative_to_prim: str | None = None
) -> PosePrim | None:
    """Describe a pose prim, or ``None`` for any other prim.

    ``pose`` is relative to *relative_to_prim* when given, else to the robot the
    prim belongs to, else it is the world pose. A ghost object is only readable
    through the robot its source TCP links it to; a pose marker without a robot
    is a world pose.
    """
    kind = pose_prim_kind(prim)
    if prim is None or kind is None:
        return None
    if kind is PosePrimKind.GHOST_OBJECT:
        return GhostObjectUtils.get_ghost_object_from_prim(prim, relative_to_prim)
    motion_group_prim = resolve_motion_group_prim(prim)
    robot_prim_path = (
        motion_group_prim.GetPath().pathString if motion_group_prim else None
    )
    preferred = GhostObjectUtils.read_preferred_configuration(prim)
    return PosePrim(
        name=prim.GetName(),
        prim_path=prim.GetPath().pathString,
        kind=PosePrimKind.MARKER,
        robot_prim_path=robot_prim_path,
        pose=_pose_relative_to(prim, relative_to_prim or robot_prim_path),
        tcp_name=resolve_tcp_name(prim),
        preferred_joint_values=preferred.joint_values,
        preferred_kinematic_configuration=(
            preferred.kinematic_configuration.to_dict()
            if preferred.kinematic_configuration is not None
            else None
        ),
    )


def _pose_relative_to(prim: Usd.Prim, reference_prim_path: str | None) -> WSPose:
    prim_path = prim.GetPath().pathString
    if reference_prim_path is None:
        return PrimUtils.get_prim_pose(
            prim_path, coordinate_system="world", stage=prim.GetStage()
        )
    return PrimUtils.get_relative_prim_pose(reference_prim_path, prim_path)


def list_pose_prims(
    motion_group_prim_path: str | None = None, relative_to_prim: str | None = None
) -> list[PosePrim]:
    """Every pose prim on the stage, or only those of one motion group."""
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return []
    pose_prims: list[PosePrim] = []
    for prim in stage_utils.traverse_stage():
        pose_prim = read_pose_prim(prim, relative_to_prim)
        if pose_prim is None:
            continue
        if (
            motion_group_prim_path is not None
            and pose_prim.robot_prim_path != motion_group_prim_path
        ):
            continue
        pose_prims.append(pose_prim)
    return pose_prims


def pose_prim_paths() -> list[str]:
    """Paths of every pose prim, read without touching physics.

    Safe on stage-event hot paths for the same reason as
    ``GhostObjectUtils.get_ghost_object_prim_paths``: no pose is read, so no
    physics view is built while PhysX may be rebuilding its simulation view.
    """
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return []
    return [
        prim.GetPath().pathString
        for prim in stage_utils.traverse_stage()
        if is_pose_prim(prim)
    ]


def selected_pose_prim() -> Usd.Prim | None:
    """The single selected prim, if it is a pose prim."""
    stage = omni.usd.get_context().get_stage()
    selection = cast(omni.usd.Selection, omni.usd.get_context().get_selection())
    selected_prim_paths = selection.get_selected_prim_paths()
    if stage is None or len(selected_prim_paths) != 1:
        return None
    prim = stage.GetPrimAtPath(selected_prim_paths[0])
    return prim if is_pose_prim(prim) else None


def selected_pose_prim_from(pose_prims: dict[str, PosePrim]) -> PosePrim | None:
    """The entry of *pose_prims* the stage selection points at, if any."""
    prim = selected_pose_prim()
    if prim is None:
        return None
    return pose_prims.get(prim.GetPath().pathString)


def create_pose_prim_watcher(
    prim: Usd.Prim, pose_changed_fn: Callable[[WSPose], None]
) -> PrimPoseWatcher | None:
    """Watch the pose relative to its robot's base link; ``None`` without a robot."""
    motion_group_prim = resolve_motion_group_prim(prim)
    if motion_group_prim is None:
        carb.log_verbose(
            f"No motion group for the pose prim at {prim.GetPath()}; nothing to watch."
        )
        return None
    return PrimPoseWatcher(
        prim=prim,
        pose_changed_fn=pose_changed_fn,
        relative_prim=get_link_0_from_motion_group_prim(motion_group_prim),
    )


# -- creating pose prims ------------------------------------------------------


def get_pose_parent_path(stage: Usd.Stage) -> str:
    """Determine the parent path for a new pose prim based on the current selection."""
    selected = omni.usd.get_context().get_selection().get_selected_prim_paths()
    if selected:
        prim = stage.GetPrimAtPath(selected[0])
        while prim and prim.IsValid() and prim.GetPath() != Sdf.Path("/"):
            if not UsdGeom.Gprim(prim):
                parent_path: str = prim.GetPath().pathString
                return parent_path
            prim = prim.GetParent()
    return "/World"


def next_pose_name(stage: Usd.Stage, parent_path: str) -> str:
    """Generate the next available Pose_XX name under the given parent."""
    return first_free_child_name(
        stage, parent_path, (f"Pose_{number:02d}" for number in count(1))
    )


#: The shared gizmo template is kept under an invisible Scope. Ancestor visibility is
#: not composed through a reference, so hiding the Scope hides the template without
#: hiding the poses that reference it.
GIZMO_PROTOTYPE_SCOPE = NOVA_SCOPE_PATH.AppendChild("Prototypes").pathString
GIZMO_PROTOTYPE_PATH = f"{GIZMO_PROTOTYPE_SCOPE}/PoseGizmo"
#: Where versions up to 2.90 kept the template. A layer that has it gets it moved.
LEGACY_GIZMO_PROTOTYPE_SCOPE = "/World/Prototypes/Wandelbots"
LEGACY_GIZMO_PROTOTYPE_PATH = f"{LEGACY_GIZMO_PROTOTYPE_SCOPE}/PoseGizmo"


def ensure_gizmo_prototype(stage: Usd.Stage) -> str | None:
    """Copy gizmo.usd into the current edit target once and return the template path.

    The template is materialized per layer rather than per stage. Trajectory markers
    are authored into the session layer, which is dropped on reload, so a pose in the
    root layer that reused that template would lose its geometry when the scene is
    reopened.
    """
    target_layer = stage.GetEditTarget().GetLayer()
    if target_layer.GetPrimAtPath(GIZMO_PROTOTYPE_PATH) is not None:
        return GIZMO_PROTOTYPE_PATH
    if target_layer.GetPrimAtPath(LEGACY_GIZMO_PROTOTYPE_PATH) is not None:
        _define_prototype_scope(stage)
        if move_legacy_gizmo_prototype(stage, target_layer):
            return GIZMO_PROTOTYPE_PATH

    gizmo_layer = Sdf.Layer.FindOrOpen(GIZMO_USD_FILE)
    if not gizmo_layer:
        carb.log_warn(f"Could not open gizmo layer: {GIZMO_USD_FILE}")
        return None
    root_prim = gizmo_layer.rootPrims[0] if gizmo_layer.rootPrims else None
    if root_prim is None:
        carb.log_warn("Gizmo USD has no root prim to copy.")
        return None

    _define_prototype_scope(stage)
    if not Sdf.CopySpec(
        gizmo_layer, root_prim.path, target_layer, Sdf.Path(GIZMO_PROTOTYPE_PATH)
    ):
        carb.log_warn(f"Could not copy gizmo template to {GIZMO_PROTOTYPE_PATH}")
        return None
    return GIZMO_PROTOTYPE_PATH


def _define_prototype_scope(stage: Usd.Stage) -> None:
    if not stage.GetPrimAtPath(NOVA_SCOPE_PATH):
        UsdGeom.Scope.Define(stage, NOVA_SCOPE_PATH)
    scope = UsdGeom.Scope.Define(stage, GIZMO_PROTOTYPE_SCOPE)
    scope.CreateVisibilityAttr(UsdGeom.Tokens.invisible)


def move_legacy_gizmo_prototype(stage: Usd.Stage, layer: Sdf.Layer) -> bool:
    """Move the template *layer* holds at the place of version 2.90 and earlier into
    the NOVA scope, and point every pose of the stage's editable layers at it.

    The old template stays while a layer that cannot be edited still points at it,
    so no pose loses its gizmo. Returns whether the template is at the new place.
    """
    old_path = Sdf.Path(LEGACY_GIZMO_PROTOTYPE_PATH)
    new_path = Sdf.Path(GIZMO_PROTOTYPE_PATH)
    if not Sdf.CopySpec(layer, old_path, layer, new_path):
        carb.log_warn(f"Could not move the gizmo template to {GIZMO_PROTOTYPE_PATH}")
        return False
    still_used = False
    with Sdf.ChangeBlock():
        for stack_layer in stage.GetLayerStack():
            if stack_layer.permissionToEdit:
                repoint_internal_references(stack_layer, old_path, new_path)
            else:
                still_used = still_used or has_internal_reference_to(
                    stack_layer, old_path
                )
        if not still_used:
            remove_prim_spec(layer, Sdf.Path(LEGACY_GIZMO_PROTOTYPE_SCOPE))
            # The folder the template sat in, once nothing else is in it.
            remove_prim_spec_if_empty(
                layer, Sdf.Path(LEGACY_GIZMO_PROTOTYPE_SCOPE).GetParentPath()
            )
    return True


def embed_gizmo(stage: Usd.Stage, prim_path: str) -> None:
    """Point *prim_path* at the shared gizmo template as a scene-graph instance.

    The reference is internal rather than a reference to gizmo.usd, so a saved stage
    bakes in no absolute install path. Whatever the prim was before is dropped from
    the edit target: "Convert to Pose" relies on that to shed the old type, the old
    children and any applied API such as ``UsdPhysics.RigidBodyAPI``.
    """
    prototype_path = ensure_gizmo_prototype(stage)
    if prototype_path is None:
        return
    if Sdf.Path(prim_path).HasPrefix(Sdf.Path(GIZMO_PROTOTYPE_SCOPE)):
        # Never let the template reference itself.
        return

    stage.RemovePrim(prim_path)
    prim = UsdGeom.Xform.Define(stage, prim_path).GetPrim()
    prim.GetReferences().AddInternalReference(Sdf.Path(prototype_path))
    prim.SetInstanceable(True)


def add_pose_xform_ops(xformable: UsdGeom.Xformable) -> None:
    """Give a pose the translate, orient and scale ops ``set_prim_pose`` writes.

    The scale op gives a reparent operation a place to write the compensating
    local scale; without it, moving the pose into a scaled parent cannot preserve
    its transform and the gizmo jumps or loses its appearance.
    """
    prim = xformable.GetPrim()
    if not prim.HasAttribute("xformOp:translate"):
        xformable.AddTranslateOp()
    if not prim.HasAttribute("xformOp:orient"):
        xformable.AddOrientOp()
    if not prim.HasAttribute("xformOp:scale"):
        xformable.AddScaleOp()


def unique_child_name(stage: Usd.Stage, parent_path: str, name: str) -> str:
    """*name*, or *name*_2, *name*_3, ... when a sibling already has it."""
    candidates = chain([name], (f"{name}_{number}" for number in count(2)))
    return first_free_child_name(stage, parent_path, candidates)


def first_free_child_name(
    stage: Usd.Stage, parent_path: str, candidates: Iterable[str]
) -> str:
    """The first of *candidates* no child of *parent_path* has."""
    parent_prim = stage.GetPrimAtPath(parent_path)
    existing = (
        {child.GetName() for child in parent_prim.GetChildren()}
        if parent_prim and parent_prim.IsValid()
        else set()
    )
    return next(name for name in candidates if name not in existing)


def create_pose_prim(
    stage: Usd.Stage, parent_path: str | None = None, name: str | None = None
) -> str | None:
    """Create a new trajectory pose prim with embedded gizmo and return its path.

    If *parent_path* is ``None`` the parent is derived from the current selection.
    Without *name* the prim is called Pose_XX with the next free number.
    """
    if parent_path is None:
        parent_path = get_pose_parent_path(stage)
    parent_prim = stage.GetPrimAtPath(parent_path)
    if not parent_prim or not parent_prim.IsValid():
        UsdGeom.Xform.Define(stage, parent_path)

    pose_name = (
        unique_child_name(stage, parent_path, name)
        if name
        else next_pose_name(stage, parent_path)
    )
    prim_path = f"{parent_path}/{pose_name}"

    embed_gizmo(stage, prim_path)

    xform = UsdGeom.Xform.Get(stage, prim_path)
    if not xform:
        xform = UsdGeom.Xform.Define(stage, prim_path)
    add_pose_xform_ops(xform)
    prim = xform.GetPrim()
    mark_as_pose_marker(prim)
    prim.SetMetadata("kind", "assembly")
    return prim_path

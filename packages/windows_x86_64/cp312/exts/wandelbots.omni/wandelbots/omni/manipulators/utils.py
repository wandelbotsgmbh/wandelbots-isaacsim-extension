import carb
import isaacsim.core.utils.stage as stage_utils
import omni.usd
import wandelbots.usd as wb_schema
from pxr import Sdf, Tf, UsdPhysics, Usd
import math
import wandelbots_api_client.v2 as wb
import numpy as np
from .motion_group import MotionGroup
from .articulation_cache import (
    find_physx_articulation_path,
    get_articulation_cache,
    get_root_articulation_path,
)
from usd.schema.isaac import robot_schema
from usd.schema.isaac.robot_schema import utils as robot_schema_utils


# ---------------------------------------------------------------------------
# Scene motion-group prim cache
#
# get_scene_motion_group_prim_paths runs a full-stage traverse that costs
# hundreds of ms on large scenes, and the connect UI calls it once or twice per
# motion-group section per rebuild (measured: ~60 traverses / ~25 s of blocked
# main thread on one window open). The prim set only changes when a prim is
# added or removed or an API schema is applied, so the result is cached and
# only those edits invalidate it.
# ---------------------------------------------------------------------------
_scene_mg_prim_cache: dict[bool, list[str]] = {}
_scene_mg_tf_listener = None
# Strong reference to the tracked root layer. Compared by object identity:
# anonymous layers (in-memory stages) embed their memory address in the
# identifier, which the allocator reuses across stages, so an identifier
# comparison can wrongly keep the cache of a previous stage. The strong
# reference also keeps the tracked address from being recycled.
_scene_mg_cache_root_layer: Sdf.Layer | None = None
_scene_mg_stage_event_sub = None


def _resync_can_change_prim_set(notice: Usd.Notice.ObjectsChanged) -> bool:
    """Whether a notice can change which prims carry the motion-group APIs.

    Only a prim resync can: a prim added or removed, an API schema applied.
    Creating an xform op resyncs the property path instead, so a viewport
    gizmo drag that adds a scale or rotate op must not clear the cache and
    force another full-stage traverse on the main thread for every mouse
    sample. A full-stage resync reports the absolute root, which is not a
    prim path, so it needs the wider check.
    """
    return any(path.IsAbsoluteRootOrPrimPath() for path in notice.GetResyncedPaths())


def _invalidate_scene_mg_prim_cache(notice=None, sender=None):
    if notice is not None and not _resync_can_change_prim_set(notice):
        return
    _scene_mg_prim_cache.clear()


def _on_scene_mg_cache_stage_event(event):
    # A (re)opened or closed stage invalidates both the cache and the Tf
    # listener (which is bound to the previous stage object; reopening the same
    # file yields a new stage under the same identifier, so the layer-id check
    # alone would not catch it).
    global _scene_mg_tf_listener, _scene_mg_cache_root_layer
    if event.type in (
        int(omni.usd.StageEventType.OPENED),
        int(omni.usd.StageEventType.CLOSED),
    ):
        _scene_mg_prim_cache.clear()
        if _scene_mg_tf_listener is not None:
            _scene_mg_tf_listener.Revoke()
            _scene_mg_tf_listener = None
        _scene_mg_cache_root_layer = None


def _ensure_scene_mg_cache_tracks(stage: Usd.Stage) -> None:
    global _scene_mg_tf_listener, _scene_mg_cache_root_layer, _scene_mg_stage_event_sub
    if _scene_mg_stage_event_sub is None:
        _scene_mg_stage_event_sub = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(
                _on_scene_mg_cache_stage_event,
                name="wandelbots scene motion-group prim cache",
            )
        )
    root_layer = stage.GetRootLayer()
    if _scene_mg_tf_listener is not None and root_layer == _scene_mg_cache_root_layer:
        return
    if _scene_mg_tf_listener is not None:
        _scene_mg_tf_listener.Revoke()
    _scene_mg_prim_cache.clear()
    _scene_mg_tf_listener = Tf.Notice.Register(
        Usd.Notice.ObjectsChanged, _invalidate_scene_mg_prim_cache, stage
    )
    _scene_mg_cache_root_layer = root_layer


def release_scene_motion_group_prim_cache() -> None:
    """Drop the cache and both of its listeners. Called on extension shutdown.

    The Tf listener and the stage-event subscription live at module scope, so
    without this they outlive the extension: after an unload/reload the
    subscription keeps firing into the stale module. Idempotent, since Kit calls
    on_shutdown again on reload.
    """
    global _scene_mg_tf_listener, _scene_mg_cache_root_layer, _scene_mg_stage_event_sub
    _scene_mg_prim_cache.clear()
    if _scene_mg_tf_listener is not None:
        _scene_mg_tf_listener.Revoke()
        _scene_mg_tf_listener = None
    _scene_mg_stage_event_sub = None
    _scene_mg_cache_root_layer = None


def scene_motion_group_prim_cache_is_warm() -> bool:
    """Whether the cached prim list survived the last stage change.

    get_scene_motion_group_prim_paths returns the same answer either way, so
    this is the only way to tell a kept cache from a re-traversed one.
    """
    return bool(_scene_mg_prim_cache)


def get_scene_motion_group_prim_paths(
    include_prims_without_api: bool = True,
) -> list[str]:
    """Returns all prim paths with articulation root or motion group api.
    Can be used to discover potential robots

    Returns:
        list[str]: Paths to prims with articulation root or motion group api
    """
    stage: Usd.Stage = stage_utils.get_current_stage()
    if stage is None:
        return []

    _ensure_scene_mg_cache_tracks(stage)
    cached = _scene_mg_prim_cache.get(include_prims_without_api)
    if cached is not None:
        return list(cached)

    def _filter(prim: Usd.Prim) -> bool:
        if prim.HasAPI(wb_schema.MotionGroupAPI):
            return True
        if prim.HasAPI(wb_schema.ToolAPI):
            return False
        if include_prims_without_api and prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return True
        return False

    result = [
        prim.GetPrimPath().pathString for prim in stage.Traverse() if _filter(prim)
    ]
    _scene_mg_prim_cache[include_prims_without_api] = result
    return list(result)


def dh_transform_matrix(
    a: float, alpha: float, d: float, theta: float, unit_factor: float
) -> np.ndarray:
    """Compute DH transformation matrix as a 4x4 numpy array.

    Standard DH convention: T = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)

    Args:
        a: Link length (mm)
        alpha: Link twist (radians)
        d: Link offset (mm)
        theta: Joint angle (radians)
        unit_factor: Conversion factor from mm to stage units

    Returns:
        4x4 homogeneous transformation matrix.
    """
    ca = math.cos(alpha)
    sa = math.sin(alpha)
    ct = math.cos(theta)
    st = math.sin(theta)

    # Apply unit conversion to distance parameters
    a_scaled = a * unit_factor
    d_scaled = d * unit_factor

    return np.array(
        [
            [ct, -st * ca, st * sa, a_scaled * ct],
            [st, ct * ca, -ct * sa, a_scaled * st],
            [0.0, sa, ca, d_scaled],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def kinematic_chain_offset_matrix(
    kinematic_chain_offset: wb.models.Pose | None,
    translation_scale: float = 1.0,
) -> np.ndarray | None:
    """4x4 matrix for a NOVA ``Pose``-like kinematic_chain_offset (position in
    mm, orientation as rotation vector in rad), or None when absent.

    This is the fixed transform from the motion group's mount frame (the
    motion-group prim / ``link_0``) to the start of the DH chain — see the NOVA
    MotionGroupDescription doc: [world] -> mounting -> [base frame] ->
    kinematic_chain_offset + DH chain -> ... For robots whose DH chain starts
    at the mount (all standard 6-axis arms today) the field is null and this
    returns None.
    """
    if kinematic_chain_offset is None:
        return None
    pos = list(getattr(kinematic_chain_offset, "position", None) or [0.0, 0.0, 0.0])
    rv = np.asarray(
        list(getattr(kinematic_chain_offset, "orientation", None) or [0.0, 0.0, 0.0]),
        dtype=float,
    )
    T = np.eye(4)
    angle = float(np.linalg.norm(rv))
    if angle > 1e-12:
        k = rv / angle
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        T[:3, :3] = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)
    T[:3, 3] = np.asarray(pos, dtype=float) * translation_scale
    return T


def compute_forward_kinematics_chain(
    dh_parameters: list[wb.models.DHParameter],
    joint_values_rad: list[float],
    dh_unit_to_stage_unit_factor: float,
    kinematic_chain_offset: wb.models.Pose | None = None,
) -> list[np.ndarray]:
    # The DH chain does NOT necessarily start at the motion-group prim: NOVA's
    # kinematic_chain_offset (when present) is the fixed mount->DH-base
    # transform (e.g. the Manus arms' shoulder sits 107.6 mm / 90 deg from the
    # mount). Anchoring at identity for such robots misplaces every link_i and
    # everything rendered in the "base frame" by exactly that offset.
    base = kinematic_chain_offset_matrix(
        kinematic_chain_offset, translation_scale=dh_unit_to_stage_unit_factor
    )
    world_T = base if base is not None else np.eye(4)
    results = [world_T.copy()]

    for i, dh_param in enumerate(dh_parameters):
        theta = joint_values_rad[i] if i < len(joint_values_rad) else 0.0
        theta = -theta if dh_param.reverse_rotation_direction else theta
        if dh_param.theta is not None:
            theta += dh_param.theta

        Ti = dh_transform_matrix(
            dh_param.a if dh_param.a is not None else 0.0,
            dh_param.alpha if dh_param.alpha is not None else 0.0,
            dh_param.d if dh_param.d is not None else 0.0,
            theta,
            dh_unit_to_stage_unit_factor,
        )
        world_T = world_T @ Ti
        results.append(world_T.copy())

    return results


def get_link_0_from_motion_group_prim(
    motion_group_prim: Usd.Prim,
    fallback_to_motion_group: bool = True,
) -> Usd.Prim | None:
    if not motion_group_prim or not motion_group_prim.IsValid():
        return motion_group_prim if fallback_to_motion_group else None

    if not motion_group_prim.HasAPI(wb_schema.MotionGroupAPI):
        return motion_group_prim if fallback_to_motion_group else None

    link_0_path = motion_group_prim.GetPath().AppendPath("link_0")
    link_0_prim = motion_group_prim.GetStage().GetPrimAtPath(link_0_path)

    if link_0_prim.IsValid() and link_0_prim.HasAPI(UsdPhysics.RigidBodyAPI):
        carb.log_verbose(
            f"Using link_0 at {link_0_path} for motion group pose updates."
        )
        return link_0_prim

    carb.log_verbose(
        f"link_0 at {link_0_path} is unavailable or missing RigidBodyAPI, "
        f"using motion group {motion_group_prim.GetPath()}"
    )
    return motion_group_prim if fallback_to_motion_group else None


def _get_articulation_group_joints(
    articulation_root: Usd.Prim,
) -> list[str]:
    articulation_handle = get_articulation_cache().get_articulation(
        find_physx_articulation_path(articulation_root)
    )
    dof_paths: list[str] = (
        articulation_handle.articulation._articulation_view._dof_paths[0]
    )
    return dof_paths


def _apply_isaac_robot_schema(motion_group_prim: Usd.Prim) -> None:
    carb.log_info(
        f"IsaacRobotAPI not found on {motion_group_prim.GetPath()}, "
        "auto-applying Isaac robot schema (IsaacRobotAPI / IsaacLinkAPI / IsaacJointAPI)."
    )
    robot_schema.ApplyRobotAPI(motion_group_prim)

    links_rel = motion_group_prim.GetRelationship(
        robot_schema.Relations.ROBOT_LINKS.name
    )
    joints_rel = motion_group_prim.GetRelationship(
        robot_schema.Relations.ROBOT_JOINTS.name
    )

    for prim in Usd.PrimRange(motion_group_prim):
        if prim == motion_group_prim:
            continue
        if UsdPhysics.RigidBodyAPI(prim) and "link_" in prim.GetPrimPath().pathString:
            robot_schema.ApplyLinkAPI(prim)
            links_rel.AddTarget(prim.GetPath())
        if UsdPhysics.Joint(prim) and "joint_" in prim.GetPrimPath().pathString:
            robot_schema.ApplyJointAPI(prim)
            joints_rel.AddTarget(prim.GetPath())


def get_flange_from_motion_group_prim(
    motion_group_prim: Usd.Prim,
) -> Usd.Prim | None:
    """The ``tcp_flange`` prim of a motion group, or ``None``.

    This is the frame NOVA reports motion-group poses in, so it is the frame to
    compare against when checking scene geometry against a NOVA model.
    """
    if not motion_group_prim or not motion_group_prim.IsValid():
        return None
    for prim in Usd.PrimRange(motion_group_prim):
        if prim.GetName() == "tcp_flange":
            return prim
    return None


def get_motion_group_current_joint_positions(
    motion_group_prim: Usd.Prim,
) -> list[float] | None:
    """This motion group's measured joint positions, in its own joint order.

    The articulation reports every dof it owns. Once several motion groups
    share one articulation that vector also carries the other groups' joints,
    and callers that rank IK solutions against it would compare unrelated
    joints, so it is narrowed to this group here.
    """
    try:
        handle = get_articulation_cache().get_articulation_for_motion_group(
            motion_group_prim
        )
        articulation = handle.articulation
        if not articulation or not articulation.is_valid():
            return None
        # Without a live physics handle (timeline stopped, or never played
        # since the handle was created) get_joint_positions only logs
        # "Articulation needs to be initialized" and returns None.
        # SingleArticulation does not expose the check, its view does.
        if not articulation._articulation_view.is_physics_handle_valid():
            return None
        positions = [float(x) for x in articulation.get_joint_positions()]
        return joint_positions_in_motion_group_order(
            positions, motion_group_dof_indices(motion_group_prim)
        )
    except Exception:
        pass
    return None


def joint_positions_in_motion_group_order(
    articulation_positions: list[float], joint_indices: list[int]
) -> list[float]:
    """The positions `joint_indices` selects, in the order they are given.

    An empty index list means the mapping could not be built (no robot joints
    authored, no stage). The full articulation vector is returned then, which
    is what callers saw before groups could share an articulation - narrowing
    it to nothing would silently hand them an empty pose.
    """
    if not joint_indices:
        return articulation_positions
    return [
        articulation_positions[index]
        for index in joint_indices
        if index < len(articulation_positions)
    ]


def get_articulation_joint_indices(motion_group: MotionGroup) -> list[int]:
    stage = stage_utils.get_current_stage()
    if stage is None:
        # Empty is what joint_positions_in_motion_group_order reads as "use the
        # whole articulation", which is the sequential order meant here.
        carb.log_warn("No stage available, using the whole articulation")
        return []

    motion_group_prim = stage.GetPrimAtPath(motion_group.configuration.prim_path)
    return motion_group_dof_indices(motion_group_prim)


def motion_group_dof_indices(motion_group_prim: Usd.Prim) -> list[int]:
    """Articulation dof index for each joint of this motion group, in its order.

    Empty when there is no stage or the group states no joints; callers fall
    back to the whole articulation then.
    """
    stage = motion_group_prim.GetStage()
    if stage is None:
        return []

    articulation_root = stage.GetPrimAtPath(
        get_root_articulation_path(motion_group_prim)
    )
    return joint_indices_in_motion_group_order(
        _get_articulation_group_joints(articulation_root),
        motion_group_joint_paths(motion_group_prim),
    )


def motion_group_joint_paths(motion_group_prim: Usd.Prim) -> list[str]:
    """The joints this motion group states, in the order the asset states them.

    NOVA sends joint values in that order, so the order is what pairs a value
    with a dof. GetAllRobotJoints does not preserve it on its own: joints the
    robotJoints relationship leaves out are discovered by walking the
    articulation and appended at the end, where they line up with whichever dof
    happens to sit at that position. Nothing in the scene says where they
    belong, so this reports them instead of guessing.
    """
    robot_joints = robot_schema_utils.GetAllRobotJoints(
        motion_group_prim.GetStage(), motion_group_prim
    )
    if not robot_joints:
        _apply_isaac_robot_schema(motion_group_prim)
        robot_joints = robot_schema_utils.GetAllRobotJoints(
            motion_group_prim.GetStage(), motion_group_prim
        )

    joint_paths = [joint.GetPrimPath().pathString for joint in robot_joints]
    _warn_about_unauthored_joints(motion_group_prim, joint_paths)
    return joint_paths


def _warn_about_unauthored_joints(
    motion_group_prim: Usd.Prim, joint_paths: list[str]
) -> None:
    relationship = motion_group_prim.GetRelationship(
        robot_schema.Relations.ROBOT_JOINTS.name
    )
    authored = (
        {target.pathString for target in relationship.GetTargets()}
        if relationship
        else set()
    )
    if not authored:
        return
    appended = [path for path in joint_paths if path not in authored]
    if not appended:
        return
    carb.log_warn(
        f"{motion_group_prim.GetPath()} does not name {appended} in "
        f"{robot_schema.Relations.ROBOT_JOINTS.name}. They were found by walking the "
        "articulation and appended after the authored joints, so their joint values "
        "may reach the wrong dof. Author every joint of the motion group, in the "
        "order NOVA reports them."
    )


def joint_indices_in_motion_group_order(
    articulation_dof_paths: list[str], motion_group_joint_paths: list[str]
) -> list[int]:
    """Articulation dof index for each of the motion group's joints, in the
    motion group's own order.

    apply_action pairs joint_positions[k] with joint_indices[k], and the
    positions arrive in the order the motion group states its joints in. Walking
    the articulation's dof order instead gives the same answer only while the
    motion group IS the articulation; once several groups share one, its dof
    order interleaves them and every joint would receive another joint's target.

    Joints with no degree of freedom - a group's root_joint, its link_0 weld -
    are not in the dof list and simply contribute no index.
    """
    dof_index_of = {path: index for index, path in enumerate(articulation_dof_paths)}
    return [
        dof_index_of[path] for path in motion_group_joint_paths if path in dof_index_of
    ]

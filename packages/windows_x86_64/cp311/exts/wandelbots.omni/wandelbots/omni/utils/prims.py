from typing import Callable, Literal, cast, overload
import weakref
import carb.events
import numpy as np
import isaacsim.core.utils.prims as prims_utils
import isaacsim.core.utils.stage as stage_utils
from wandelbots.omni.datatypes import (
    CAMERA_AXES,
    COORDINATE_SYSTEM,
    ISAAC_CAMERA_AXES,
    ROTATION_TYPES,
    Pose,
    QuatPose,
    WSPose,
    RelativePoseMode,
)
from wandelbots.omni.environment import host_database
from isaacsim.core.prims import RigidPrim
from isaacsim.sensors.camera import Camera
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics
import carb
import omni.usd
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.utils.math import (
    quat_to_rotvec,
    rotvec_to_quat,
    pose_to_matrix as math_pose_to_matrix,
    matrix_to_pose as math_matrix_to_pose,
    relative_pose,
)
from omni.usd import get_watcher
import omni.timeline
from wandelbots.omni.manipulators.utils import get_link_0_from_motion_group_prim


_POSE_OP_NAMES = ("xformOp:translate", "xformOp:orient", "xformOp:scale")
#: What reading a prim's pose can raise. Tf.CppException is the error USD raises from
#: its C++ calls, which pose_prim reads through.
POSE_READ_ERRORS = (Tf.ErrorException, Tf.CppException, RuntimeError, ValueError)


class PrimUtils:
    # Constructing a RigidPrim view is expensive: its init classifies the
    # prim via a full-subtree scan (is_prim_non_root_articulation_link),
    # ~17ms for a robot link. The views are designed to be long-lived (they
    # track prim deletion via is_valid and re-attach to the physics sim
    # view through SimulationManager callbacks), so reuse one per prim path
    # instead of rebuilding per pose access.
    _rigid_prim_cache: dict[str, RigidPrim] = {}
    _rigid_prim_cache_stop_subscription = None

    @staticmethod
    def _get_rigid_prim(prim_path: str) -> RigidPrim:
        view = PrimUtils._rigid_prim_cache.get(prim_path)
        # A cached view is only reusable while its prim is alive and belongs
        # to the stage a fresh RigidPrim would bind to: isaacsim's current
        # stage, which stage changes and the use_stage context swap without
        # touching the omni.usd context. A same-named prim on another stage
        # must never reuse it.
        if (
            view is None
            or not view.is_valid()
            or not view.prims
            or not view.prims[0].IsValid()
            or view.prims[0].GetStage() != stage_utils.get_current_stage()
        ):
            # Both defaults author on the prim. Contact sensor preparation applies
            # PhysxRigidBodyAPI, and the schema change resyncs the prim, which drops
            # it from the RTX segmentation and bounding box outputs. The xform reset
            # rewrites the xformOps, which makes PhysX rebuild the body's shapes while
            # it simulates. A pose read or write needs neither.
            view = RigidPrim(
                prim_path, reset_xform_properties=False, prepare_contact_sensors=False
            )
            PrimUtils._rigid_prim_cache[prim_path] = view
            PrimUtils._clear_rigid_prim_cache_on_stop()
        return view

    @staticmethod
    def _clear_rigid_prim_cache_on_stop() -> None:
        """Drop the cached views when the timeline stops.

        A cached view re-attaches to the physics scene on every Play, so its
        tensor view over the prim outlives the pose read that created it.
        physics.tensors invalidates the whole stage's simulation view when a
        shape one of its views references is rebuilt, so a view left over from
        an earlier cycle can take the robot's articulation view down later.
        """
        if PrimUtils._rigid_prim_cache_stop_subscription is not None:
            return
        timeline = omni.timeline.get_timeline_interface()
        PrimUtils._rigid_prim_cache_stop_subscription = (
            timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(
                int(omni.timeline.TimelineEventType.STOP),
                lambda _event: PrimUtils._rigid_prim_cache.clear(),
            )
        )

    @staticmethod
    def get_prim(prim_path: str, stage: Usd.Stage = None) -> Usd.Prim:
        if stage is None:
            stage = omni.usd.get_context().get_stage()
        return stage.GetPrimAtPath(prim_path)

    @staticmethod
    def is_prim_valid(prim_path: str) -> bool:
        is_valid: bool = prims_utils.is_prim_path_valid(prim_path)
        return is_valid

    @staticmethod
    def prim_has_transform(prim: Usd.Prim) -> bool:
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return True
        if prim.GetTypeName() == "Camera":
            return True
        has_transform: bool = prim.HasAttribute("xformOp:translate") and (
            prim.HasAttribute("xformOp:orient") or prim.HasAttribute("xformOp:rotate")
        )
        return has_transform

    @staticmethod
    def _get_xformable_prim_pose(
        prim: Usd.Prim,
        coordinate_system: COORDINATE_SYSTEM = "local",
        rotation_type: ROTATION_TYPES = "cartesian",
        stage: Usd.Stage = None,
    ) -> Pose:
        if not prim.IsA(UsdGeom.Xformable):
            raise ValueError(f"Prim {prim.GetPath()} is not Xformable.")

        xform = UsdGeom.Xformable(prim)
        time = Usd.TimeCode.Default()
        transformation: Gf.Matrix4d = (
            xform.ComputeLocalToWorldTransform(time)
            if coordinate_system == "world"
            else xform.GetLocalTransformation()
        )

        # Orthonormalize the transformation matrix to avoid scaling issues
        if not transformation.Orthonormalize():
            carb.log_warn(f"Transform for prim {prim.GetPath()} orthonormalize failed.")
        position = np.array(transformation.ExtractTranslation())

        if rotation_type == "cartesian":
            # Extract quaternion and convert to rotation vector (axis-angle representation)
            # Wandelbots poses use rotation vectors: [rx, ry, rz] = axis.normalized * angle (radians)
            quat = transformation.ExtractRotation().GetQuaternion()
            w, (x, y, z) = quat.GetReal(), quat.GetImaginary()
            rotation = quat_to_rotvec(x, y, z, w)
        else:
            orientation = transformation.ExtractRotation().GetQuaternion()
            w, (x, y, z) = orientation.GetReal(), orientation.GetImaginary()
            rotation = [w, x, y, z]

        pose = [
            SceneUtils.value_to_millimeters(value, stage) for value in position
        ] + rotation

        return (
            WSPose(pose=pose) if rotation_type == "cartesian" else QuatPose(pose=pose)
        )

    @overload
    @staticmethod
    def get_prim_pose(
        prim_path: str,
        coordinate_system: COORDINATE_SYSTEM = ...,
        rotation_type: Literal["cartesian"] = ...,
        stage: Usd.Stage = ...,
        camera_axes: CAMERA_AXES = ...,
    ) -> WSPose: ...

    @overload
    @staticmethod
    def get_prim_pose(
        prim_path: str,
        coordinate_system: COORDINATE_SYSTEM = ...,
        rotation_type: Literal["quaternions"] = ...,
        stage: Usd.Stage = ...,
        camera_axes: CAMERA_AXES = ...,
    ) -> QuatPose: ...

    @staticmethod
    def get_prim_pose(
        prim_path: str,
        coordinate_system: COORDINATE_SYSTEM = "local",
        rotation_type: ROTATION_TYPES = "cartesian",
        stage: Usd.Stage = None,
        camera_axes: CAMERA_AXES = "isaac",
    ) -> Pose:
        """The prim's pose in millimetres. camera_axes only applies to a camera."""
        prim = PrimUtils.get_prim(prim_path, stage)
        if prim is None or not prim.IsValid():
            raise ValueError(f"Prim at path {prim_path} is not valid.")
        if prim.HasAPI(UsdPhysics.RigidBodyAPI) and prim.GetAttribute(
            "physics:rigidBodyEnabled"
        ).Get(Usd.TimeCode.Default()):
            # RigidPrim throws when "physics:rigidBodyEnabled" is false
            # since its static then we can just get the pose via the xformable method
            try:
                rigid_prim = PrimUtils._get_rigid_prim(prim_path)
                poses = (
                    rigid_prim.get_world_poses()
                    if coordinate_system == "world"
                    else rigid_prim.get_local_poses()
                )
                position = poses[0][0]
                quat = poses[1][0]
            except Exception as error:
                # The physics simulation view can be invalidated out from under
                # us -- e.g. an articulation link prim deleted/recreated during
                # restructuring, or any stage edit while the timeline plays.
                # Constructing/querying a RigidPrim then raises "Simulation view
                # object is invalidated". Several callers run on stage-event and
                # async paths (ghost tool bar, teaching overlay) and must not
                # crash, so drop the stale cached view and fall back to the
                # authored USD xform pose, which is the best available transform
                # while physics has no valid state.
                carb.log_verbose(
                    f"Physics pose for {prim_path} unavailable ({error}); "
                    "falling back to USD xform pose."
                )
                PrimUtils._rigid_prim_cache.pop(prim_path, None)
                if prim.IsA(UsdGeom.Xformable):
                    return PrimUtils._get_xformable_prim_pose(
                        prim, coordinate_system, rotation_type, stage
                    )
                raise

        elif prim.GetTypeName() == "Camera":
            camera = Camera(prim.GetPrimPath().pathString)
            axes = ISAAC_CAMERA_AXES[camera_axes]
            position, quat = (
                camera.get_world_pose(camera_axes=axes)
                if coordinate_system == "world"
                else camera.get_local_pose(camera_axes=axes)
            )

        elif prim.IsA(UsdGeom.Xformable):
            return PrimUtils._get_xformable_prim_pose(
                prim, coordinate_system, rotation_type, stage
            )
        else:
            parent = prim.GetParent()
            if not parent:
                raise ValueError(
                    f"Prim {prim_path} has no transform definition and has no parent to get the pose from."
                )
            return PrimUtils.get_prim_pose(
                parent.GetPrimPath().pathString,
                coordinate_system=coordinate_system,
                rotation_type=rotation_type,
                stage=stage,
            )

        rotation = (
            quat_to_rotvec(quat[1], quat[2], quat[3], quat[0])
            if rotation_type == "cartesian"
            else quat.tolist()
        )
        # Stage units to millimetres is a multiplication by metersPerUnit, not a
        # division: dividing only happens to agree on a metre stage, and reads a
        # 200 mm offset as 2 million mm on a centimetre one.
        pose = [SceneUtils.value_to_millimeters(value, stage) for value in position] + (
            rotation if isinstance(rotation, list) else rotation.tolist()
        )

        return (
            WSPose(pose=pose) if rotation_type == "cartesian" else QuatPose(pose=pose)
        )

    @staticmethod
    def set_prim_pose(
        prim_path: str, input_pose: WSPose, stage: Usd.Stage = None
    ) -> None:
        # The inverse of the conversion in get_prim_pose, so a pose read back
        # lands where it was written on any stage, not only a metre one.
        position = tuple(
            SceneUtils.millimeters_to_stage_value(each, stage)
            for each in input_pose.pose[:3]
        )
        rot = tuple(input_pose.pose[3:])
        # Convert rotation vector to quaternion [x, y, z, w]
        quat_xyzw = rotvec_to_quat(*rot)
        # Reorder to [w, x, y, z] for USD
        rotation = [quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]]

        prim = PrimUtils.get_prim(prim_path, stage)
        rigid_prim = (
            PrimUtils._get_rigid_prim(prim_path)
            if PrimUtils._is_simulated_rigid_body(prim)
            else None
        )
        # Without a physics handle, as right after play, the view would write the
        # xform ops itself; the USD write below normalizes them first.
        if rigid_prim is not None and rigid_prim.is_physics_handle_valid():
            # (IsaacSim +5.0)
            if hasattr(rigid_prim, "set_local_poses"):
                rigid_prim.set_local_poses(
                    translations=np.array([position]), orientations=np.array([rotation])
                )
            else:
                rigid_prim.set_local_pose(translation=position, orientation=rotation)
            return
        if prim.GetTypeName() == "Camera":
            camera = Camera(prim.GetPrimPath().pathString)
            camera.set_local_pose(position, rotation)
            return
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PrimUtils._ensure_translate_orient_ops(prim)

        xformable = UsdGeom.Xformable(prim)
        translate_op, orient_op = PrimUtils._translate_and_orient_ops(xformable)
        # An op keeps the precision it was authored with, so the value has to match it.
        if translate_op is not None:
            double = translate_op.GetPrecision() == UsdGeom.XformOp.PrecisionDouble
            translate_op.Set((Gf.Vec3d if double else Gf.Vec3f)(*position))
        if orient_op is not None:
            double = orient_op.GetPrecision() == UsdGeom.XformOp.PrecisionDouble
            orient_op.Set((Gf.Quatd if double else Gf.Quatf)(*rotation))

    @staticmethod
    def _translate_and_orient_ops(
        xformable: UsdGeom.Xformable,
    ) -> tuple[UsdGeom.XformOp | None, UsdGeom.XformOp | None]:
        """The translate and orient ops a pose is written to, added when missing.

        Ops are only added in front of scale ops. A prim that carries a matrix or
        an Euler rotation keeps its stack, and only the ops it already has are set,
        because a new op next to them would compound with the old transform.
        """
        ops = xformable.GetOrderedXformOps()
        by_name = {op.GetOpName(): op for op in ops}
        translate_op = by_name.get("xformOp:translate")
        orient_op = by_name.get("xformOp:orient")
        if translate_op is not None and orient_op is not None:
            return translate_op, orient_op
        if any(name not in _POSE_OP_NAMES for name in by_name):
            return translate_op, orient_op
        if translate_op is None:
            translate_op = xformable.AddTranslateOp()
        if orient_op is None:
            orient_op = xformable.AddOrientOp()
        scale_op = by_name.get("xformOp:scale")
        order = [translate_op, orient_op] + ([scale_op] if scale_op else [])
        # Setting the order alone would clear a reset marker and make the prim
        # inherit its parent's transform.
        xformable.SetXformOpOrder(order, xformable.GetResetXformStack())
        return translate_op, orient_op

    @staticmethod
    def _is_simulated_rigid_body(prim: Usd.Prim) -> bool:
        """Whether PhysX owns the pose of *prim*: an enabled rigid body, not stopped.

        While the timeline is stopped a rigid body's pose is its USD transform, so it
        is written there like any other prim's.
        """
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return False
        if not prim.GetAttribute("physics:rigidBodyEnabled").Get(
            Usd.TimeCode.Default()
        ):
            return False
        return not omni.timeline.get_timeline_interface().is_stopped()

    @staticmethod
    def _ensure_translate_orient_ops(prim: Usd.Prim) -> None:
        """Give *prim* a translate, orient, scale stack unless its active ops are one.

        A rigid body may be authored with other ops, such as rotateXYZ, or carry
        translate and orient attributes outside its op order, and a pose is written to
        translate and orient only. The local transform is kept.
        """
        xformable = UsdGeom.Xformable(prim)
        active_ops = tuple(op.GetOpName() for op in xformable.GetOrderedXformOps())
        if active_ops in _POSE_OP_STACKS:
            return
        transform = Gf.Transform(xformable.GetLocalTransformation())
        # Attributes that already exist are reused rather than removed: on a
        # referenced asset they live in the reference, out of the edit target's reach,
        # and may be float where a new op would be double.
        ops = [
            _xform_op(prim, "xformOp:translate", transform.GetTranslation()),
            _xform_op(prim, "xformOp:orient", transform.GetRotation().GetQuat()),
            _xform_op(prim, "xformOp:scale", transform.GetScale()),
        ]
        # Setting the order alone would clear !resetXformStack! and let the body
        # inherit its parent's transform.
        xformable.SetXformOpOrder(ops, xformable.GetResetXformStack())

    @staticmethod
    def pose_to_matrix(pose: list[float]) -> np.ndarray:
        return math_pose_to_matrix(pose)

    @staticmethod
    def matrix_to_pose(mat: np.ndarray) -> np.ndarray:
        return np.array(math_matrix_to_pose(mat))

    @staticmethod
    def get_motion_group_base_world_pose(
        motion_group_prim: Usd.Prim,
    ) -> WSPose | None:
        """World pose of a robot's kinematic base (link_0).

        This is the frame NOVA calls the mounting, and the frame link-relative
        collider poses are built on.
        """
        base_prim = get_link_0_from_motion_group_prim(motion_group_prim)
        if base_prim is None or not base_prim.IsValid():
            return None
        return PrimUtils.get_prim_pose(
            base_prim.GetPath().pathString,
            coordinate_system="world",
            stage=base_prim.GetStage(),
        )

    @staticmethod
    def get_mounting_world_pose(motion_group_prim: Usd.Prim) -> WSPose | None:
        """World pose to send to NOVA as the robot's mounting.

        Without a link_0 rigid body the motion group prim stands in for the
        base. That is off whenever the asset places link_0 away from the
        robot prim, so the fallback is logged.
        """
        if (
            get_link_0_from_motion_group_prim(
                motion_group_prim, fallback_to_motion_group=False
            )
            is None
        ):
            carb.log_warn(
                f"{motion_group_prim.GetPath()} has no link_0 rigid body; "
                "its mounting is the world pose of the motion group prim."
            )
        return PrimUtils.get_motion_group_base_world_pose(motion_group_prim)

    @overload
    @staticmethod
    def get_relative_prim_pose(
        prim_path_a: str,
        prim_path_b: str,
        mode: RelativePoseMode = ...,
        rotation_type: Literal["cartesian"] = ...,
    ) -> WSPose: ...

    @overload
    @staticmethod
    def get_relative_prim_pose(
        prim_path_a: str,
        prim_path_b: str,
        mode: RelativePoseMode = ...,
        rotation_type: Literal["quaternions"] = ...,
    ) -> QuatPose: ...

    @staticmethod
    def get_relative_prim_pose(
        prim_path_a: str,
        prim_path_b: str,
        mode: RelativePoseMode = RelativePoseMode.NORMAL,
        rotation_type: ROTATION_TYPES = "cartesian",
    ) -> Pose:
        pose_a = PrimUtils.get_prim_pose(
            prim_path=prim_path_a, coordinate_system="world"
        )
        pose_b = PrimUtils.get_prim_pose(
            prim_path=prim_path_b, coordinate_system="world"
        )
        return PrimUtils.get_relative_pose(pose_a, pose_b, mode, rotation_type)

    @overload
    @staticmethod
    def get_relative_pose(
        pose_a: Pose,
        pose_b: Pose,
        mode: RelativePoseMode = ...,
        rotation_type: Literal["cartesian"] = ...,
    ) -> WSPose: ...

    @overload
    @staticmethod
    def get_relative_pose(
        pose_a: Pose,
        pose_b: Pose,
        mode: RelativePoseMode = ...,
        rotation_type: Literal["quaternions"] = ...,
    ) -> QuatPose: ...

    @staticmethod
    def get_relative_pose(
        pose_a: Pose,
        pose_b: Pose,
        mode: RelativePoseMode = RelativePoseMode.NORMAL,
        rotation_type: ROTATION_TYPES = "cartesian",
    ) -> Pose:
        matrix1 = PrimUtils.pose_to_matrix(pose_a.pose)
        matrix2 = PrimUtils.pose_to_matrix(pose_b.pose)

        if mode == RelativePoseMode.NORMAL:
            result_matrix = np.linalg.inv(matrix1) @ matrix2
        elif mode == RelativePoseMode.INVERSE_FIRST:
            result_matrix = matrix1 @ matrix2
        elif mode == RelativePoseMode.INVERSE_SECOND:
            result_matrix = np.linalg.inv(matrix1) @ np.linalg.inv(matrix2)
        elif mode == RelativePoseMode.INVERSE_BOTH:
            result_matrix = np.linalg.inv(matrix2) @ matrix1
        else:
            raise ValueError(f"Invalid mode: {mode}")

        result_pose = np.round(PrimUtils.matrix_to_pose(result_matrix), 3)
        if rotation_type == "cartesian":
            return WSPose(pose=result_pose.tolist())
        else:
            quat = rotvec_to_quat(*result_pose[3:])
            return QuatPose(pose=result_pose[:3].tolist() + quat)

    @staticmethod
    def pose_below(
        parent_path: str, world_pose: WSPose, stage: Usd.Stage | None = None
    ) -> list[float]:
        """*world_pose* relative to the prim at *parent_path*: the local pose a
        child of that prim needs to stand there."""
        if parent_path == "/":
            return list(world_pose.pose)
        parent_world = PrimUtils.get_prim_pose(
            prim_path=parent_path, coordinate_system="world", stage=stage
        )
        return relative_pose(list(parent_world.pose), list(world_pose.pose))

    @staticmethod
    def set_relative_pose(
        prim_path: str,
        relative_pose: WSPose,
        object_first: bool = False,
        stage: Usd.Stage = None,
    ) -> None:
        current_pose = PrimUtils.get_prim_pose(
            prim_path, rotation_type="cartesian", stage=stage
        )
        # Compose as SE(3) transforms via homogeneous matrices so the relative
        # translation is rotated into the correct frame (rather than being added
        # in raw world coordinates), mirroring get_relative_pose.
        T_current = PrimUtils.pose_to_matrix(current_pose.pose)
        T_relative = PrimUtils.pose_to_matrix(relative_pose.pose)

        if object_first:
            # Relative transform expressed in the object's local frame: T_obj ∘ T_rel.
            T_new = T_current @ T_relative
        else:
            # Relative transform expressed in the world frame, applied first: T_rel ∘ T_obj.
            T_new = T_relative @ T_current

        new_pose = PrimUtils.matrix_to_pose(T_new).tolist()
        PrimUtils.set_prim_pose(prim_path, WSPose(pose=new_pose), stage)

    @staticmethod
    def reset_objects(prim_path: str) -> None:
        children_prims = prims_utils.get_all_matching_child_prims(
            prim_path, lambda _: True
        )
        if not children_prims:
            raise ValueError(f"No children found for {prim_path}")

        for child_prim in children_prims:
            child_prim_path = child_prim.GetPrimPath().pathString
            default_poses = host_database.get("default_poses", {})
            if child_prim_path in default_poses:
                default_pose = host_database[f"default_poses.{child_prim_path}"]
                PrimUtils.set_prim_pose(child_prim_path, default_pose)
            else:
                carb.log_warn(f"Default pose not set for prim: {child_prim_path}")

    @staticmethod
    def get_world_transform_xform(
        prim: Usd.Prim,
    ) -> tuple[Gf.Vec3d, Gf.Rotation, Gf.Vec3d]:
        """
        Get the world transform of a prim.
        Returns translation, rotation, and scale.
        """

        world_transform: Gf.Matrix4d = omni.usd.get_world_transform_matrix(prim)
        scale: Gf.Vec3d = Gf.Vec3d(
            *(
                cast(Gf.Vec3d, v).GetLength()
                for v in world_transform.ExtractRotationMatrix()
            )
        )

        if not world_transform.Orthonormalize():
            carb.log_warn(
                f"Warning: World transform for prim {prim.GetPath()} is not orthonormal."
            )

        translation: Gf.Vec3d = world_transform.ExtractTranslation()
        rotation: Gf.Rotation = world_transform.ExtractRotation()

        return translation, rotation, scale


def is_pose_xform_op(path: Sdf.Path) -> bool:
    """Whether a changed property path is an xform op that moves the prim.

    Matching whole op names missed xformOp:rotateXYZ, the op the viewport
    gizmo writes when a prim uses Euler rotation, and xformOp:scale, which
    moves every descendant. Both left consumers holding a stale pose.
    """
    if path is None or not path.IsPropertyPath():
        return False
    is_xform_op: bool = path.name.startswith("xformOp:") or path.name == "xformOpOrder"
    return is_xform_op


def xform_op_carries_rotation(path: Sdf.Path) -> bool:
    """Whether a changed xform op can have turned the prim.

    ``xformOp:transform`` is a full matrix, so it carries a rotation as much as
    a translation; the same goes for a reordered op stack. Matching only
    ``orient`` and ``rotate*`` left a prim posed through a matrix looking as if
    it had merely been moved.
    """
    if not is_pose_xform_op(path):
        return False
    name = path.name
    if name == "xformOpOrder":
        return True
    op = name.split(":", 1)[1].split(":", 1)[0]
    return op in ("orient", "transform") or op.startswith("rotate")


class PrimPoseWatcher:
    def __init__(
        self,
        prim: Usd.Prim,
        pose_changed_fn: Callable[[WSPose], None],
        relative_prim: Usd.Prim = None,
        max_rotation_dif_rad: float = 0.01,  # radians
        max_translation_dif_m: float = 0.001,  # meters
    ):
        self._stage: Usd.Stage = prim.GetStage()
        self._prim = prim
        self._pose_changed_fn = pose_changed_fn
        self._relative_prim = relative_prim
        self._change_subscriptions: list[carb.Subscription] = []
        self._last_pose: Pose | None = None
        self._timeline_sub: carb.Subscription | None = None
        self._stage_event_sub: carb.Subscription | None = None
        self._max_rotation_dif = max_rotation_dif_rad  # radians
        self._max_translation_dif = max_translation_dif_m * SceneUtils.get_stage_units(
            self._stage
        )

        self._timeline = omni.timeline.get_timeline_interface()
        self._timeline_stop_reset_applied = False
        carb.log_verbose(f"{self} listening to timeline events")
        weak_self = weakref.ref(self)

        def _on_stage_events(event: carb.events.IEvent) -> None:
            instance = weak_self()
            if not instance:
                return

            if event.type in (
                int(omni.usd.StageEventType.OPENED),
                int(omni.usd.StageEventType.CLOSED),
            ):
                instance._cleanup()

        self._stage_event_sub = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(_on_stage_events)
        )

        def _on_timeline_events(event: carb.events.IEvent) -> None:
            instance = weak_self()
            if not instance:
                return

            # Check if prims are still valid, cleanup if not
            if not instance.is_valid:
                carb.log_verbose(
                    f"PrimPoseWatcher: Prims for {instance._prim.GetPath()} are no longer valid, cleaning up"
                )
                instance._cleanup()
                return

            is_play_or_stop = event.type in (
                omni.timeline.TimelineEventType.PLAY.value,
                omni.timeline.TimelineEventType.STOP.value,
            )
            needs_stop_reset = (
                instance._timeline.is_stopped()
                and not instance._timeline_stop_reset_applied
            )
            # The pose read is expensive and timeline ticks arrive every
            # frame while playing; only compute it for events that fire the
            # callback (PLAY/STOP, plus one tick after a stop).
            if not is_play_or_stop and not needs_stop_reset:
                return

            current_pose = instance.current_pose

            if is_play_or_stop:
                instance._pose_changed_fn(current_pose)
                instance._timeline_stop_reset_applied = False
            else:
                # The timeline stops, but the position reset happens one frame later so we wait for the next tick.
                instance._pose_changed_fn(current_pose)
                instance._timeline_stop_reset_applied = True

        self._timeline_sub = (
            self._timeline.get_timeline_event_stream().create_subscription_to_pop(
                _on_timeline_events
            )
        )

        carb.log_verbose(f"Subscribing to {prim} prim changes.")

        def _on_prim_changed(path: Sdf.Path = None) -> None:
            if not is_pose_xform_op(path):
                return

            instance = weak_self()
            if not instance:
                return

            # A parent transform notice still arrives after the prim was
            # deleted, and current_pose raises on invalid prims. Raising from
            # inside the USD watcher callback would spam an asyncio task
            # exception on every later stage change; the timeline and stage
            # handlers do the teardown.
            if not instance.is_valid:
                return

            current_pose = instance.current_pose

            if instance._last_pose:
                translation_dif = np.linalg.norm(
                    np.array(current_pose.pose[:3])
                    - np.array(instance._last_pose.pose[:3])
                )
                no_translation_dif = translation_dif <= instance._max_translation_dif

                rotation_dif = np.linalg.norm(
                    np.array(current_pose.pose[3:])
                    - np.array(instance._last_pose.pose[3:])
                )
                no_rotation_dif = rotation_dif <= instance._max_rotation_dif

                if no_translation_dif and no_rotation_dif:
                    return

            instance._pose_changed_fn(current_pose)
            instance._last_pose = current_pose

        subscribe_prim = get_link_0_from_motion_group_prim(self._prim)

        while subscribe_prim:
            carb.log_verbose(f"Subscribing to prim changes for {subscribe_prim}.")
            self._change_subscriptions.append(
                get_watcher().subscribe_to_change_info_path(
                    subscribe_prim.GetPath(),
                    _on_prim_changed,
                )
            )
            subscribe_prim = subscribe_prim.GetParent()

        if self._relative_prim:
            carb.log_verbose(
                f"Subscribing to relative prim changes for {self._relative_prim}."
            )
            self._change_subscriptions.append(
                get_watcher().subscribe_to_change_info_path(
                    self._relative_prim.GetPath(),
                    _on_prim_changed,
                )
            )

    @property
    def is_valid(self) -> bool:
        # An expired prim is falsy, so a truthiness test would pass a deleted
        # relative prim as "not set".
        return self._prim.IsValid() and (
            self._relative_prim is None or self._relative_prim.IsValid()
        )

    def _cleanup(self):
        """Unsubscribe from all watcher events."""
        carb.log_verbose(f"Cleaning up PrimPoseWatcher for {self._prim.GetPath()}")

        # Unsubscribe from all prim change subscriptions
        for subscription in self._change_subscriptions:
            subscription.unsubscribe()
        self._change_subscriptions.clear()

        # Unsubscribe from timeline events
        if self._timeline_sub:
            self._timeline_sub.unsubscribe()
            self._timeline_sub = None

        # Unsubscribe from stage events
        if self._stage_event_sub:
            self._stage_event_sub.unsubscribe()
            self._stage_event_sub = None

    @property
    def current_pose(self) -> WSPose:
        # Check if prims are still valid, cleanup if not
        if not self.is_valid:
            self._cleanup()
            raise RuntimeError(
                f"Cannot get pose: prims for {self._prim.GetPath()} are no longer valid"
            )

        if self._relative_prim:
            return PrimUtils.get_relative_prim_pose(
                self._relative_prim.GetPrimPath().pathString,
                self._prim.GetPath().pathString,
            )
        return PrimUtils.get_prim_pose(
            self._prim.GetPrimPath().pathString,
            coordinate_system="world",
        )

    def __del__(self):
        self._cleanup()


_FLOAT_TYPES = {
    "float3": Gf.Vec3f,
    "quatf": Gf.Quatf,
    "half3": Gf.Vec3h,
    "quath": Gf.Quath,
}
# A new op is double precision, like the ops Isaac Sim authors.
_NEW_OP_TYPES = {"xformOp:orient": Sdf.ValueTypeNames.Quatd}
# Active op stacks a pose can be written to as they are.
_POSE_OP_STACKS = (
    ("xformOp:translate", "xformOp:orient"),
    ("xformOp:translate", "xformOp:orient", "xformOp:scale"),
)


def _xform_op(prim: Usd.Prim, name: str, value: Gf.Vec3d | Gf.Quatd) -> UsdGeom.XformOp:
    """The xform op *name* on *prim* holding *value*, in the precision it already has."""
    attribute = prim.GetAttribute(name)
    if not attribute:
        attribute = prim.CreateAttribute(
            name, _NEW_OP_TYPES.get(name, Sdf.ValueTypeNames.Double3)
        )
    cast = _FLOAT_TYPES.get(str(attribute.GetTypeName()))
    attribute.Set(cast(value) if cast else value)
    return UsdGeom.XformOp(attribute)

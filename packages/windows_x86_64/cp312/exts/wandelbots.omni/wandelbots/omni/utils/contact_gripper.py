import fnmatch
import time
from collections.abc import Callable
from dataclasses import dataclass

import carb
import carb.events
import omni.kit.app
import omni.timeline
import omni.usd
from omni.physx import get_physx_simulation_interface
from pxr import Gf, PhysicsSchemaTools, Sdf, Tf, Usd, UsdGeom, UsdPhysics

_RECOVERY_KEY = "wandelbotsGripperRecovery"
_RELEASE_GRACE_S = 0.2
_BOUNDS_PURPOSES = [
    UsdGeom.Tokens.default_,
    UsdGeom.Tokens.render,
    UsdGeom.Tokens.proxy,
]
_GRIPPER_OP_SUFFIX = "wandelbotsGripper"
_GRIPPER_OP_NAME = f"xformOp:transform:{_GRIPPER_OP_SUFFIX}"
_VECTOR_TYPES = {
    UsdGeom.XformOp.PrecisionDouble: Gf.Vec3d,
    UsdGeom.XformOp.PrecisionFloat: Gf.Vec3f,
    UsdGeom.XformOp.PrecisionHalf: Gf.Vec3h,
}
_QUAT_TYPES = {
    UsdGeom.XformOp.PrecisionDouble: Gf.Quatd,
    UsdGeom.XformOp.PrecisionFloat: Gf.Quatf,
    UsdGeom.XformOp.PrecisionHalf: Gf.Quath,
}
# The stack PhysX writes a dynamic body's pose back to, by op name.
_PHYSX_POSE_STACKS = (
    [UsdGeom.XformOp.TypeTranslate, UsdGeom.XformOp.TypeOrient],
    [
        UsdGeom.XformOp.TypeTranslate,
        UsdGeom.XformOp.TypeOrient,
        UsdGeom.XformOp.TypeScale,
    ],
)


def _local_transform(
    xformable: UsdGeom.Xformable,
    time_code: Usd.TimeCode,
    ops: list[UsdGeom.XformOp] | None = None,
) -> Gf.Matrix4d:
    """Local transform of the given ops, or of the whole stack.

    Some bindings return the matrix together with the resetXformStack flag.
    """
    if ops is None:
        local = xformable.GetLocalTransformation(time_code)
    else:
        local = xformable.GetLocalTransformation(ops, time_code)
    return local[0] if isinstance(local, tuple) else local


def _current_time_code(stage: Usd.Stage) -> Usd.TimeCode:
    """Time code the viewport shows right now.

    Physics writes default values, animation writes time samples. Reading at
    the current time covers both, reading at Default would test an animated
    prim at its rest pose.
    """
    timeline = omni.timeline.get_timeline_interface()
    if timeline is None:
        return Usd.TimeCode.Default()
    return Usd.TimeCode(timeline.get_current_time() * stage.GetTimeCodesPerSecond())


@dataclass
class _PendingRelease:
    deadline: float
    restore_kinematic_enabled: bool | None


class ContactGripperModel:
    """Contact-gripper logic decoupled from any OmniGraph node.

    Call attach() to grab the first candidate prim inside the helper volume,
    or every candidate with attach_all, release() to let go of all of them,
    and restore_all() to reset all touched prims (e.g. on simulation stop).
    Register on_attached / on_released callbacks to react to state changes
    from any consumer (UI, tests, ...).
    """

    def __init__(self) -> None:
        # held prims in attach order, each with its offset to the helper
        self.attached_offsets: dict[str, Gf.Matrix4d] = {}
        self.restore_kinematic_by_path: dict[str, bool | None] = {}

        # released prims waiting out the grace period before their rigid
        # body state is restored
        self.pending_releases: dict[str, _PendingRelease] = {}

        # every prim that still carries the gripper op or a changed physics flag
        self.touched_prim_paths: set[str] = set()

        # candidates already reported as skipped, so Fix All does not
        # repeat the warning on every scan
        self._reported_blocked_candidates: set[str] = set()

        # configuration kept between calls
        self.helper_prim_path: str = ""

        # edge-detection flag used by the OGN controller
        self.prev_stick: bool = False

        # optional callbacks fired on state transitions
        self.on_attached: Callable[[str], None] | None = None
        self.on_released: Callable[[str], None] | None = None

        self._timeline_sub = None
        self._update_sub = None
        self._subscribe_timeline_stop()

    # -------------------------------------------------------------------------
    # Properties
    # -------------------------------------------------------------------------

    @property
    def is_attached(self) -> bool:
        return bool(self.attached_offsets)

    @property
    def attached_prim_paths(self) -> list[str]:
        return list(self.attached_offsets)

    @property
    def attached_prim_path(self) -> str:
        """Path of the most recently attached prim, empty when nothing is held."""
        if not self.attached_offsets:
            return ""
        return next(reversed(self.attached_offsets))

    # -------------------------------------------------------------------------
    # Public API
    # -------------------------------------------------------------------------

    def attach(
        self,
        helper_path: str,
        candidate_paths: list[str],
        exclude_paths: list[str],
        attach_all: bool = False,
    ) -> bool:
        """Attach candidate prims inside the helper volume.

        Attaches the first overlapping candidate, or with attach_all every
        overlapping candidate that is not held yet. Returns True if at least
        one prim was attached. Fires on_attached once per prim.
        """
        if self.attached_offsets and not attach_all:
            return False

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False

        self._update_pending_releases(stage)

        helper_prim = stage.GetPrimAtPath(helper_path)
        if not helper_prim.IsValid():
            carb.log_error(
                f"Contact Gripper: helper prim does not exist: {helper_path}"
            )
            return False

        self.helper_prim_path = helper_path

        candidate_prims = self._find_candidate_prims(
            stage,
            helper_prim,
            candidate_paths,
            exclude_paths,
            limit=None if attach_all else 1,
        )
        for candidate_prim in candidate_prims:
            self._do_attach(helper_prim, candidate_prim)
            if self.on_attached:
                self.on_attached(candidate_prim.GetPath().pathString)
        return bool(candidate_prims)

    def release(self) -> bool:
        """Release every attached prim.

        Returns True if at least one prim was released. Fires on_released once
        per prim.
        """
        if not self.attached_offsets:
            return False

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False

        self._update_pending_releases(stage)

        helper_prim = stage.GetPrimAtPath(self.helper_prim_path)
        if not helper_prim.IsValid():
            return False

        released_paths = []
        for prim_path, offset in list(self.attached_offsets.items()):
            attached_prim = stage.GetPrimAtPath(prim_path)
            if not attached_prim.IsValid():
                carb.log_error(
                    f"Contact Gripper: attached prim no longer exists: {prim_path}"
                )
                self._forget_prim(prim_path)
                continue
            self._snap_attached_prim(helper_prim, attached_prim, offset)
            self._release_prim(stage, prim_path)
            released_paths.append(prim_path)

        for prim_path in released_paths:
            if self.on_released:
                self.on_released(prim_path)
        return bool(released_paths)

    def restore_all(self) -> None:
        """Restore all touched prims to their original state and clear all held state."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        self._restore_all_touched_objects(stage)

    def destroy(self) -> None:
        """Clean up event subscriptions."""
        self._stop_frame_updates()
        self._timeline_sub = None

    # -------------------------------------------------------------------------
    # Timeline / frame subscriptions
    # -------------------------------------------------------------------------

    def _subscribe_timeline_stop(self) -> None:
        timeline = omni.timeline.get_timeline_interface()
        if timeline is None:
            return
        self._timeline_sub = (
            timeline.get_timeline_event_stream().create_subscription_to_pop(
                self._on_timeline_event
            )
        )

    def _on_timeline_event(self, event: carb.events.IEvent) -> None:
        if event.type != int(omni.timeline.TimelineEventType.STOP):
            return
        self._stop_frame_updates()
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        self._restore_all_touched_objects(stage)

    def _start_frame_updates(self) -> None:
        if self._update_sub is not None:
            return
        app = omni.kit.app.get_app()
        if app is None:
            return
        self._update_sub = app.get_update_event_stream().create_subscription_to_pop(
            self._on_frame_update
        )

    def _stop_frame_updates(self) -> None:
        self._update_sub = None

    def _on_frame_update(self, _event: carb.events.IEvent) -> None:
        timeline = omni.timeline.get_timeline_interface()
        if timeline is not None and not timeline.is_playing():
            return

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return

        self._update_pending_releases(stage)

        if not self.attached_offsets or not self.helper_prim_path:
            if not self.pending_releases:
                self._stop_frame_updates()
            return

        helper_prim = stage.GetPrimAtPath(self.helper_prim_path)
        if not helper_prim.IsValid():
            return

        for prim_path, offset in list(self.attached_offsets.items()):
            attached_prim = stage.GetPrimAtPath(prim_path)
            if not attached_prim.IsValid():
                carb.log_warn(
                    f"Contact Gripper: attached prim no longer exists: {prim_path}"
                )
                self._forget_prim(prim_path)
                continue
            self._snap_attached_prim(helper_prim, attached_prim, offset)

    # -------------------------------------------------------------------------
    # Attachment helpers
    # -------------------------------------------------------------------------

    def _do_attach(self, helper_prim: Usd.Prim, candidate_prim: Usd.Prim) -> None:
        candidate_path = candidate_prim.GetPath().pathString
        self._ensure_recovery_metadata(candidate_prim)
        metadata = self._get_recovery_metadata(candidate_prim) or {}

        self._increment_active_holders(candidate_prim)
        self._cancel_pending_release(candidate_path)
        offset = self._compute_attach_offset(helper_prim, candidate_prim)
        self.attached_offsets[candidate_path] = offset
        self.touched_prim_paths.add(candidate_path)

        # PhysX takes a kinematic body's pose from USD; a dynamic body would
        # be written back over on the next step.
        restore_kinematic_enabled: bool | None = metadata.get("kinematic_enabled")
        if restore_kinematic_enabled is not None:
            self._set_kinematic_enabled(candidate_prim, True)
        self.restore_kinematic_by_path[candidate_path] = restore_kinematic_enabled

        self._add_gripper_op(candidate_prim)
        self._snap_attached_prim(helper_prim, candidate_prim, offset)
        self._start_frame_updates()

    def _release_prim(self, stage: Usd.Stage, prim_path: str) -> None:
        restore_kinematic_enabled = self.restore_kinematic_by_path.get(prim_path)
        self._forget_prim(prim_path)

        released_prim = stage.GetPrimAtPath(prim_path)
        if not released_prim.IsValid():
            return
        if restore_kinematic_enabled is False:
            self._fold_gripper_op(released_prim)
        remaining_holders = self._decrement_active_holders(released_prim)
        if remaining_holders <= 0:
            self._schedule_pending_release(released_prim, restore_kinematic_enabled)

    def _forget_prim(self, prim_path: str) -> None:
        self.attached_offsets.pop(prim_path, None)
        self.restore_kinematic_by_path.pop(prim_path, None)

    def _restore_all_touched_objects(self, stage: Usd.Stage) -> None:
        self._stop_frame_updates()

        self.touched_prim_paths.update(self.attached_offsets)

        for prim_path in list(self.touched_prim_paths):
            prim = stage.GetPrimAtPath(prim_path)
            if not prim.IsValid():
                continue
            metadata = self._get_recovery_metadata(prim)
            self._remove_gripper_op(prim, metadata)
            self._restore_pose_ops(prim, metadata)
            self._restore_original_physics_state(prim, metadata)
            self._clear_recovery_metadata(prim)

        self.attached_offsets.clear()
        self.restore_kinematic_by_path.clear()
        self.pending_releases.clear()
        self.touched_prim_paths.clear()
        self._reported_blocked_candidates.clear()

    # -------------------------------------------------------------------------
    # Pending release helpers
    # -------------------------------------------------------------------------

    def _schedule_pending_release(
        self, prim: Usd.Prim, restore_kinematic_enabled: bool | None
    ) -> None:
        if prim is None or not prim.IsValid():
            return
        self.pending_releases[prim.GetPath().pathString] = _PendingRelease(
            deadline=time.monotonic() + _RELEASE_GRACE_S,
            restore_kinematic_enabled=restore_kinematic_enabled,
        )

    def _cancel_pending_release(self, prim_path: str) -> None:
        self.pending_releases.pop(prim_path, None)

    def _update_pending_releases(self, stage: Usd.Stage) -> None:
        now = time.monotonic()
        for prim_path, pending in list(self.pending_releases.items()):
            prim = stage.GetPrimAtPath(prim_path)
            if not prim.IsValid():
                self._cancel_pending_release(prim_path)
                continue

            metadata = self._get_recovery_metadata(prim)
            active_holders = int(metadata.get("active_holders", 0)) if metadata else 0
            if active_holders > 0:
                self._cancel_pending_release(prim_path)
                continue

            if now < pending.deadline:
                continue

            self._reset_rigid_body_after_release(
                prim, pending.restore_kinematic_enabled
            )
            self._cancel_pending_release(prim_path)

    # -------------------------------------------------------------------------
    # Candidate selection
    # -------------------------------------------------------------------------

    def _find_candidate_prims(
        self,
        stage: Usd.Stage,
        helper_prim: Usd.Prim,
        candidate_paths: list[str],
        exclude_paths: list[str],
        limit: int | None,
    ) -> list[Usd.Prim]:
        # One cache for the whole scan, instead of a new one per prim, which
        # caches nothing.
        bbox_cache = self._make_bbox_cache(stage)

        helper_bounds = self._compute_world_aligned_bounds(helper_prim, bbox_cache)
        if helper_bounds.IsEmpty():
            carb.log_error(
                "Contact Gripper: helper prim has no world bounds. Use a helper prim with "
                f"geometry or bounded children: {helper_prim.GetPath().pathString}"
            )
            return []

        helper_path = helper_prim.GetPath()
        exclude_patterns = self._normalize_patterns(exclude_paths)
        candidate_patterns = self._normalize_patterns(candidate_paths)
        found = []

        # A prim's bound covers its whole subtree, so if it does not touch the
        # helper, nothing inside it can either and the scan skips it. Prims are
        # still visited in the same order, so the same ones get returned. A
        # subtree with no bound of its own, such as an empty Scope, is never
        # skipped.
        it = iter(Usd.PrimRange.Stage(stage))
        for candidate_prim in it:
            candidate_path = candidate_prim.GetPath()

            # Ancestors of the helper are never candidates, and their bounds
            # enclose the whole branch (computing /World's bound means unioning
            # the entire stage), so reject them before touching bounds.
            if helper_path.HasPrefix(candidate_path):
                # The sensor usually sits on a robot, and none of that
                # robot may be attached.
                if self._is_articulation_root(candidate_prim):
                    it.PruneChildren()
                continue
            # The helper's own subtree is excluded wholesale.
            if candidate_path.HasPrefix(helper_path):
                it.PruneChildren()
                continue
            # A held prim already follows the helper, and so does everything
            # below it, so none of that may be attached a second time.
            if candidate_path.pathString in self.attached_offsets:
                it.PruneChildren()
                continue

            # An excluded prim takes everything below it along. So does an
            # articulation: its links move by their joints, and PhysX cannot
            # make them kinematic.
            if self._is_articulation_root(candidate_prim) or (
                exclude_patterns
                and self._matches_patterns(candidate_prim, exclude_patterns)
            ):
                it.PruneChildren()
                continue

            # An ancestor of a held prim would drag the held prim, and every
            # sibling still lying elsewhere, along a second time. Its other
            # children stay candidates, so the subtree is not pruned.
            if self._holds_descendant_of(candidate_path):
                continue

            subtree_bounds = self._compute_world_aligned_bounds(
                candidate_prim, bbox_cache
            )
            if not subtree_bounds.IsEmpty() and not self._ranges_intersect(
                helper_bounds, subtree_bounds
            ):
                it.PruneChildren()
                continue

            if candidate_patterns and not self._matches_patterns(
                candidate_prim, candidate_patterns
            ):
                continue
            if not self._is_attachable_candidate(
                helper_path, candidate_prim, helper_bounds, bbox_cache
            ):
                continue
            # Holding this prim would carry an excluded prim or an
            # articulation along. Its other children stay candidates.
            blocking_path = self._find_blocking_descendant(
                candidate_prim, exclude_patterns
            )
            if blocking_path is not None:
                if candidate_patterns:
                    self._report_blocked_candidate(candidate_path, blocking_path)
                continue

            found.append(candidate_prim)
            if limit is not None and len(found) >= limit:
                break
            # Descendants follow their parent already.
            it.PruneChildren()

        return found

    @staticmethod
    def _is_articulation_root(prim: Usd.Prim) -> bool:
        return bool(prim.HasAPI(UsdPhysics.ArticulationRootAPI))

    @staticmethod
    def _find_blocking_descendant(
        prim: Usd.Prim, exclude_patterns: list[str]
    ) -> Sdf.Path | None:
        for descendant in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
            if descendant == prim:
                continue
            if ContactGripperModel._is_articulation_root(descendant) or (
                exclude_patterns
                and ContactGripperModel._matches_patterns(descendant, exclude_patterns)
            ):
                blocking_path: Sdf.Path = descendant.GetPath()
                return blocking_path
        return None

    def _report_blocked_candidate(
        self, candidate_path: Sdf.Path, blocking_path: Sdf.Path
    ) -> None:
        if candidate_path.pathString in self._reported_blocked_candidates:
            return
        self._reported_blocked_candidates.add(candidate_path.pathString)
        carb.log_warn(
            f"Contact Gripper: {candidate_path} touches the sensor but is not "
            f"attached, because {blocking_path} below it is excluded or an "
            "articulation and would move with it. Name the parts to attach "
            "instead."
        )

    def _holds_descendant_of(self, prim_path: Sdf.Path) -> bool:
        return any(
            Sdf.Path(held_path).HasPrefix(prim_path)
            for held_path in self.attached_offsets
        )

    @staticmethod
    def _normalize_patterns(filters: list[str]) -> list[str]:
        """Strip and drop empty patterns once, instead of per candidate prim."""
        return [p for p in (f.strip() for f in filters or []) if p]

    @staticmethod
    def _matches_patterns(
        candidate_prim: Usd.Prim, normalized_patterns: list[str]
    ) -> bool:
        candidate_path = candidate_prim.GetPath().pathString
        candidate_path_without_root = candidate_path.lstrip("/")

        for normalized in normalized_patterns:
            if (
                candidate_path == normalized
                or candidate_path_without_root == normalized
                or fnmatch.fnmatchcase(candidate_path, normalized)
                or fnmatch.fnmatchcase(candidate_path_without_root, normalized)
                or fnmatch.fnmatchcase(candidate_path, f"*/{normalized}")
                or fnmatch.fnmatchcase(candidate_path_without_root, f"*/{normalized}")
            ):
                return True

        return False

    @staticmethod
    def _is_attachable_candidate(
        helper_path: Sdf.Path,
        candidate_prim: Usd.Prim,
        helper_bounds: Gf.Range3d,
        bbox_cache: UsdGeom.BBoxCache,
    ) -> bool:
        if not candidate_prim.IsValid():
            return False
        if not candidate_prim.IsActive():
            return False
        if candidate_prim.IsInstanceProxy():
            return False

        candidate_path = candidate_prim.GetPath()
        if candidate_path == helper_path:
            return False
        if candidate_path.HasPrefix(helper_path) or helper_path.HasPrefix(
            candidate_path
        ):
            return False

        if not UsdGeom.Xformable(candidate_prim) or not UsdGeom.Imageable(
            candidate_prim
        ):
            return False

        return ContactGripperModel._geometry_touches(
            candidate_prim, helper_bounds, bbox_cache
        )

    @staticmethod
    def _geometry_touches(
        prim: Usd.Prim, helper_bounds: Gf.Range3d, bbox_cache: UsdGeom.BBoxCache
    ) -> bool:
        """True when a geometry prim at or below the prim overlaps the helper.

        A group's bound is the hull of everything below it, which can span the
        helper with no geometry anywhere near it, so the hull alone does not
        count. Hidden geometry below the prim does not count either; only the
        prim itself may be hidden, so a hidden part named by a filter is still
        found. Instance proxies are visited so an instanceable asset can be
        attached by its root.
        """
        it = iter(Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))
        for descendant in it:
            if descendant != prim and ContactGripperModel._is_invisible(
                descendant, bbox_cache.GetTime()
            ):
                it.PruneChildren()
                continue
            bounds = ContactGripperModel._compute_world_aligned_bounds(
                descendant, bbox_cache
            )
            if bounds.IsEmpty() or not ContactGripperModel._ranges_intersect(
                helper_bounds, bounds
            ):
                it.PruneChildren()
                continue
            if UsdGeom.Boundable(descendant):
                return True
        return False

    @staticmethod
    def _is_invisible(prim: Usd.Prim, time_code: Usd.TimeCode) -> bool:
        imageable = UsdGeom.Imageable(prim)
        if not imageable:
            return False
        return bool(imageable.ComputeVisibility(time_code) == UsdGeom.Tokens.invisible)

    @staticmethod
    def _make_bbox_cache(stage: Usd.Stage) -> UsdGeom.BBoxCache:
        # Extents hints stay off. A model prim reports its authored extentsHint
        # as its bound, and an out-of-date hint can be smaller than the
        # geometry below it, so the scan would skip prims it should have found.
        # Visibility is ignored so that a hidden part is still found and a
        # hidden sensor volume still has a bound.
        return UsdGeom.BBoxCache(
            _current_time_code(stage),
            includedPurposes=_BOUNDS_PURPOSES,
            useExtentsHint=False,
            ignoreVisibility=True,
        )

    @staticmethod
    def _compute_world_aligned_bounds(
        prim: Usd.Prim, bbox_cache: UsdGeom.BBoxCache
    ) -> Gf.Range3d:
        return bbox_cache.ComputeWorldBound(prim).ComputeAlignedBox()

    @staticmethod
    def _ranges_intersect(a: Gf.Range3d, b: Gf.Range3d) -> bool:
        a_min, a_max = a.GetMin(), a.GetMax()
        b_min, b_max = b.GetMin(), b.GetMax()
        intersects: bool = (
            a_min[0] <= b_max[0]
            and a_max[0] >= b_min[0]
            and a_min[1] <= b_max[1]
            and a_max[1] >= b_min[1]
            and a_min[2] <= b_max[2]
            and a_max[2] >= b_min[2]
        )
        return intersects

    # -------------------------------------------------------------------------
    # Transform helpers
    # -------------------------------------------------------------------------

    @staticmethod
    def _compute_attach_offset(
        helper_prim: Usd.Prim, attached_prim: Usd.Prim
    ) -> Gf.Matrix4d:
        time_code = _current_time_code(helper_prim.GetStage())
        helper_world = omni.usd.get_world_transform_matrix(helper_prim, time_code)
        attached_world = omni.usd.get_world_transform_matrix(attached_prim, time_code)
        return attached_world * helper_world.GetInverse()

    @staticmethod
    def _snap_attached_prim(
        helper_prim: Usd.Prim, attached_prim: Usd.Prim, attached_to_helper: Gf.Matrix4d
    ) -> None:
        xformable = UsdGeom.Xformable(attached_prim)
        gripper_op = ContactGripperModel._gripper_op(attached_prim)
        if not xformable or gripper_op is None:
            return
        time_code = _current_time_code(helper_prim.GetStage())
        helper_world = omni.usd.get_world_transform_matrix(helper_prim, time_code)
        target_world = attached_to_helper * helper_world
        parent_world = UsdGeom.XformCache(time_code).GetParentToWorldTransform(
            attached_prim
        )
        target_local = target_world * parent_world.GetInverse()
        authored_local = ContactGripperModel._authored_local_transform(
            xformable, time_code
        )
        gripper_op.Set(authored_local.GetInverse() * target_local)

    @staticmethod
    def _authored_local_transform(
        xformable: UsdGeom.Xformable, time_code: Usd.TimeCode
    ) -> Gf.Matrix4d:
        """Local transform of the prim's own xformOps, without the gripper op."""
        authored_ops = [
            op
            for op in xformable.GetOrderedXformOps()
            if op.GetName() != _GRIPPER_OP_NAME
        ]
        return _local_transform(xformable, time_code, authored_ops)

    @staticmethod
    def _gripper_op(prim: Usd.Prim) -> UsdGeom.XformOp | None:
        attribute = prim.GetAttribute(_GRIPPER_OP_NAME)
        if not attribute:
            return None
        return UsdGeom.XformOp(attribute)

    @staticmethod
    def _add_gripper_op(prim: Usd.Prim) -> None:
        """Put the gripper's own transform op in front of the prim's xformOps.

        The first op in xformOpOrder is applied last, so this op moves the
        prim in its parent's frame on top of whatever the authored ops say,
        and those stay untouched. Removing an xformOp from a rigid body makes
        PhysX rebuild its shapes, and physics.tensors then invalidates every
        view on the stage, the robot's articulation view included.
        """
        xformable = UsdGeom.Xformable(prim)
        if not xformable:
            return
        ordered_ops = list(xformable.GetOrderedXformOps())
        if any(op.GetName() == _GRIPPER_OP_NAME for op in ordered_ops):
            return
        gripper_op = xformable.AddTransformOp(
            UsdGeom.XformOp.PrecisionDouble, _GRIPPER_OP_SUFFIX
        )
        gripper_op.Set(Gf.Matrix4d(1.0))
        xformable.SetXformOpOrder(
            [gripper_op] + ordered_ops, xformable.GetResetXformStack()
        )

    @staticmethod
    def _remove_gripper_op(prim: Usd.Prim, metadata: dict | None) -> None:
        xformable = UsdGeom.Xformable(prim)
        if not xformable or ContactGripperModel._gripper_op(prim) is None:
            return
        authored_ops = [
            op
            for op in xformable.GetOrderedXformOps()
            if op.GetName() != _GRIPPER_OP_NAME
        ]
        if metadata and not metadata.get("xform_op_order_authored", True):
            # The order came from a weaker layer, e.g. the referenced asset.
            # Dropping the override brings it back unchanged.
            prim.RemoveProperty(UsdGeom.Tokens.xformOpOrder)
        else:
            xformable.SetXformOpOrder(authored_ops, xformable.GetResetXformStack())
        prim.RemoveProperty(_GRIPPER_OP_NAME)

    @staticmethod
    def _fold_gripper_op(prim: Usd.Prim) -> None:
        """Move the held pose into translate and orient, gripper op back to identity.

        PhysX writes a dynamic body's pose into xformOp:translate and
        xformOp:orient by name and ignores the other ops. A released body
        whose gripper op still carried the grip would therefore show up
        displaced by exactly that grip as soon as it moves. PhysX turns a
        dynamic body's stack into translate, orient, scale when Play starts,
        so only a stack it did not convert ends up in the warning below.
        """
        xformable = UsdGeom.Xformable(prim)
        gripper_op = ContactGripperModel._gripper_op(prim)
        if not xformable or gripper_op is None:
            return
        local = _local_transform(xformable, _current_time_code(prim.GetStage()))
        if not ContactGripperModel._write_pose_ops(xformable, local):
            carb.log_warn(
                f"Contact Gripper: {prim.GetPath()} has no translate and orient "
                "ops, PhysX will show it displaced once it moves"
            )
            return
        gripper_op.Set(Gf.Matrix4d(1.0))
        metadata = ContactGripperModel._get_recovery_metadata(prim)
        if metadata is not None:
            metadata["pose_ops_written"] = True
            ContactGripperModel._set_recovery_metadata(prim, metadata)

    @staticmethod
    def _restore_pose_ops(prim: Usd.Prim, metadata: dict | None) -> None:
        if not metadata or not metadata.get("pose_ops_written"):
            return
        xformable = UsdGeom.Xformable(prim)
        original = metadata.get("original_local_transform")
        if not xformable or original is None:
            return
        ContactGripperModel._write_pose_ops(xformable, Gf.Matrix4d(original))

    @staticmethod
    def _write_pose_ops(xformable: UsdGeom.Xformable, local: Gf.Matrix4d) -> bool:
        """Author a local transform into the translate and orient ops.

        Only the translate, orient, scale stack is handled, in that order,
        because the decomposition below assumes it. The scale stays as
        authored; the gripper never scales.
        """
        authored_ops = [
            op
            for op in xformable.GetOrderedXformOps()
            if op.GetName() != _GRIPPER_OP_NAME
        ]
        if [op.GetOpType() for op in authored_ops] not in _PHYSX_POSE_STACKS:
            return False
        translate_op, orient_op = authored_ops[0], authored_ops[1]
        translate_type = _VECTOR_TYPES[translate_op.GetPrecision()]
        translate_op.Set(translate_type(local.ExtractTranslation()))
        rotation = local.RemoveScaleShear().ExtractRotation().GetQuat()
        orient_op.Set(_QUAT_TYPES[orient_op.GetPrecision()](rotation))
        return True

    @staticmethod
    def _xform_op_order_authored_here(prim: Usd.Prim) -> bool:
        order_path = prim.GetPath().AppendProperty(UsdGeom.Tokens.xformOpOrder)
        edit_target = prim.GetStage().GetEditTarget()
        return edit_target.GetPropertySpecForScenePath(order_path) is not None

    # -------------------------------------------------------------------------
    # Physics helpers
    # -------------------------------------------------------------------------

    @staticmethod
    def _set_kinematic_enabled(prim: Usd.Prim, enabled: bool) -> None:
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return
        try:
            UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Set(enabled)
        except Tf.ErrorException as error:
            carb.log_warn(
                f"Contact Gripper: cannot set kinematicEnabled on {prim.GetPath()}: {error}"
            )

    @staticmethod
    def _reset_rigid_body_after_release(prim: Usd.Prim, enabled: bool | None) -> None:
        if enabled is None:
            return
        ContactGripperModel._set_kinematic_enabled(prim, enabled)
        if not enabled:
            ContactGripperModel._wake_rigid_body(prim)

    @staticmethod
    def _restore_original_physics_state(prim: Usd.Prim, metadata: dict | None) -> None:
        if not metadata or "kinematic_enabled" not in metadata:
            return
        ContactGripperModel._set_kinematic_enabled(
            prim, bool(metadata["kinematic_enabled"])
        )

    @staticmethod
    def _wake_rigid_body(prim: Usd.Prim) -> None:
        """A body kept kinematic while held may be asleep and would hang in the air."""
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return
        stage_id = omni.usd.get_context().get_stage_id()
        body_id = PhysicsSchemaTools.sdfPathToInt(prim.GetPath())
        get_physx_simulation_interface().wake_up(stage_id, body_id)

    # -------------------------------------------------------------------------
    # Recovery metadata helpers
    # -------------------------------------------------------------------------

    def _ensure_recovery_metadata(self, prim: Usd.Prim) -> None:
        if self._get_recovery_metadata(prim):
            return

        metadata: dict = {
            "active_holders": 0,
            "xform_op_order_authored": self._xform_op_order_authored_here(prim),
        }
        xformable = UsdGeom.Xformable(prim)
        if xformable:
            metadata["original_local_transform"] = Gf.Matrix4d(
                _local_transform(xformable, _current_time_code(prim.GetStage()))
            )
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            kinematic_enabled = (
                UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Get()
            )
            metadata["kinematic_enabled"] = bool(kinematic_enabled)
        prim.SetCustomDataByKey(_RECOVERY_KEY, metadata)

    @staticmethod
    def _get_recovery_metadata(prim: Usd.Prim) -> dict | None:
        metadata = prim.GetCustomDataByKey(_RECOVERY_KEY)
        return metadata if metadata else None

    @staticmethod
    def _set_recovery_metadata(prim: Usd.Prim, metadata: dict) -> None:
        prim.SetCustomDataByKey(_RECOVERY_KEY, metadata)

    @staticmethod
    def _increment_active_holders(prim: Usd.Prim) -> int:
        metadata = ContactGripperModel._get_recovery_metadata(prim)
        if metadata is None:
            return 0
        holder_count = int(metadata.get("active_holders", 0)) + 1
        metadata["active_holders"] = holder_count
        ContactGripperModel._set_recovery_metadata(prim, metadata)
        return holder_count

    @staticmethod
    def _decrement_active_holders(prim: Usd.Prim) -> int:
        metadata = ContactGripperModel._get_recovery_metadata(prim)
        if metadata is None:
            return 0
        holder_count = max(0, int(metadata.get("active_holders", 0)) - 1)
        metadata["active_holders"] = holder_count
        ContactGripperModel._set_recovery_metadata(prim, metadata)
        return holder_count

    @staticmethod
    def _clear_recovery_metadata(prim: Usd.Prim) -> None:
        if prim.HasCustomDataKey(_RECOVERY_KEY):
            prim.ClearCustomDataByKey(_RECOVERY_KEY)

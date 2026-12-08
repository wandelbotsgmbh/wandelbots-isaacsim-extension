import carb.events
from typing import Any, Callable, cast
from wandelbots.omni.utils.pose_prim import pose_prim_paths
import omni.usd
import weakref


class PosePrimsSubscription:
    """Calls back when the set of pose prims on the stage changes."""

    def __init__(
        self,
        pose_prims_changed_fn: Callable[[], Any],
    ):
        self.pose_prims_changed_fn = pose_prims_changed_fn
        self._pose_prim_paths = self._load_pose_prim_paths()
        self._stage_event_subscription = (
            cast(
                omni.usd.UsdContext,
                omni.usd.get_context(),
            )
            .get_stage_event_stream()
            .create_subscription_to_pop(
                lambda event, weak_self=weakref.proxy(self): weak_self._on_stage_event(
                    event
                ),
                name="PosePrimsSubscription_stage_event",
            )
        )

    def _load_pose_prim_paths(self) -> set[str]:
        # Only the prim paths are needed here, and this runs on every
        # HIERARCHY_CHANGED event (including ghost creation itself). The
        # physics-free enumeration never constructs RigidPrim views over robot
        # links while PhysX is rebuilding the simulation view; that rescan was
        # the source of the "Simulation view object is invalidated" spam and a
        # likely trigger of the sim-view rebuild that drops the arm.
        return set(pose_prim_paths())

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type != int(omni.usd.StageEventType.HIERARCHY_CHANGED):
            return
        updated_paths: set[str] = self._load_pose_prim_paths()
        if self._pose_prim_paths != updated_paths:
            self._pose_prim_paths = updated_paths
            self.pose_prims_changed_fn()

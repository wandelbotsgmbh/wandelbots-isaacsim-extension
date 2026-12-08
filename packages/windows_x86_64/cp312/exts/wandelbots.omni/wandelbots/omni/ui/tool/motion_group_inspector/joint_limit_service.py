"""Per-robot joint limits: read from NOVA, drawn on demand, kept on the robot."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Optional

import carb.settings
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Tf, Usd, UsdPhysics

from wandelbots.omni.core.joint_limits.fetch import fetch_joint_limits
from wandelbots.omni.core.joint_limits.limits import JointLimit
from wandelbots.omni.instances.events import push_joint_limits_changed
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.manipulators.utils import (
    get_motion_group_current_joint_positions,
    motion_group_joint_paths,
)
from wandelbots.omni.ui.overlay.joint_labels import JointLabelsOverlay
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.visualization.joint_limits import (
    JOINT_LABELS_SETTING,
    author_joint_limits,
    joint_label_placements,
    joint_limit_visible,
    joint_limits_owner,
    joint_limits_visible,
    read_joint_position,
    set_joint_limit_visible,
    set_joint_limits_visible,
    update_joint_limits,
)

__all__ = [
    "JointLimitService",
    "JointLimitSet",
    "get_joint_limit_service",
    "is_simulation_running",
    "release_joint_limit_service",
]

# The rings are not children of the robot's links, so they are moved onto their
# joints by hand; this is often enough to look attached without costing a frame.
_FOLLOW_INTERVAL_S = 1.0 / 15.0


@dataclass(frozen=True)
class JointLimitSet:
    """The limits of one motion group, with the joint prim each one belongs to."""

    joint_paths: tuple[str, ...]
    limits: tuple[JointLimit, ...]


@dataclass(frozen=True)
class _Followed:
    """What a robot's rings were drawn for: the stage opening and the connection
    its limits were read for."""

    opening: str
    owner: str
    limit_set: JointLimitSet


class JointLimitService:
    """Keeps the limits of each connected robot, keyed by its motion group prim."""

    def __init__(self, labels: Optional[JointLabelsOverlay] = None) -> None:
        # Made when the first label is asked for, so a service that never draws
        # one never touches the viewport.
        self._labels = labels
        self._sets: dict[tuple[str, ...], Optional[JointLimitSet]] = {}
        self._followed: dict[str, _Followed] = {}
        self._subscription: Any = None
        self._last_follow = 0.0

    def limit_set(self, config: MotionGroupConfiguration) -> Optional[JointLimitSet]:
        return self._sets.get(self.identity(config))

    def has_loaded(self, config: MotionGroupConfiguration) -> bool:
        return self.identity(config) in self._sets

    async def load(
        self, config: MotionGroupConfiguration, refresh: bool = False
    ) -> Optional[JointLimitSet]:
        """The robot's limits, read from NOVA the first time or on *refresh*."""
        identity = self.identity(config)
        if identity in self._sets and not refresh:
            return self._sets[identity]
        stage = _stage()
        motion_group = stage.GetPrimAtPath(config.prim_path) if stage else None
        if not motion_group or not motion_group.IsValid():
            return None
        # NOVA states one range per movable joint; the fixed joints of an asset
        # (its root, a flange weld) have none, so they must not take a name.
        joint_paths = [
            path
            for path in motion_group_joint_paths(motion_group)
            if _is_movable(stage, path)
        ]
        names = [path.rsplit("/", 1)[-1] for path in joint_paths]
        limits = await fetch_joint_limits(config.motion_stream_configuration, names)
        limit_set = JointLimitSet(tuple(joint_paths), tuple(limits)) if limits else None
        self._sets[identity] = limit_set
        return limit_set

    async def show(self, config: MotionGroupConfiguration, visible: bool) -> bool:
        """Show or hide the robot's joint limits; the first show draws them.

        Returns False when there is nothing to show.
        """
        stage = _stage()
        if stage is None:
            return False
        opening = SceneUtils.stage_identity()
        owner = self.owner(config)
        if visible and (
            joint_limits_visible(stage, config.prim_path) is None
            or joint_limits_owner(stage, config.prim_path) != owner
        ):
            limit_set = await self.load(config)
            # The answer may have taken long enough for the robot to be connected
            # elsewhere or the stage to be replaced; drawing it then would
            # overwrite what the newer connection drew.
            if not self._is_current(opening, config):
                return False
            if limit_set is None:
                return False
            if (
                author_joint_limits(
                    stage,
                    config.prim_path,
                    limit_set.joint_paths,
                    limit_set.limits,
                    owner,
                )
                is None
            ):
                return False
        changed = set_joint_limits_visible(stage, config.prim_path, visible)
        if visible:
            self.resume(config)
        if changed:
            push_joint_limits_changed(config.prim_path)
        return changed

    async def redraw(self, config: MotionGroupConfiguration) -> None:
        """Read the limits again and redraw them, for a changed robot setup."""
        opening = SceneUtils.stage_identity()
        limit_set = await self.load(config, refresh=True)
        stage = _stage()
        if (
            stage is None
            or not self._is_current(opening, config)
            or joint_limits_visible(stage, config.prim_path) is None
        ):
            return
        if limit_set is None:
            # Rings of limits that no longer fit would show a range nothing
            # states any more; the card offers the refresh to bring them back.
            set_joint_limits_visible(stage, config.prim_path, False)
            self._followed.pop(config.prim_path, None)
            self._clear_labels(config.prim_path)
        else:
            author_joint_limits(
                stage,
                config.prim_path,
                limit_set.joint_paths,
                limit_set.limits,
                self.owner(config),
            )
        push_joint_limits_changed(config.prim_path)

    def is_shown(self, config: MotionGroupConfiguration) -> bool:
        """Whether this connection's limits are drawn and visible."""
        stage = _stage()
        if stage is None:
            return False
        if joint_limits_owner(stage, config.prim_path) != self.owner(config):
            return False
        return bool(joint_limits_visible(stage, config.prim_path))

    def is_joint_shown(
        self, config: MotionGroupConfiguration, index: int
    ) -> Optional[bool]:
        """Whether joint *index* of this connection's limits is shown on its own;
        None while that joint is not drawn for this connection."""
        stage = _stage()
        if stage is None or joint_limits_owner(stage, config.prim_path) != self.owner(
            config
        ):
            return None
        return joint_limit_visible(stage, config.prim_path, index)

    def set_joint_shown(
        self, config: MotionGroupConfiguration, index: int, visible: bool
    ) -> bool:
        """Show or hide one joint's limit; False where it is not drawn for this
        connection. The rest of the limits keep what they have."""
        stage = _stage()
        if self.is_joint_shown(config, index) is None or stage is None:
            return False
        set_joint_limit_visible(stage, config.prim_path, index, visible)
        if visible:
            # A hidden joint is not moved, so it sits where it was hidden until
            # the next follow; put it on the robot before it is seen.
            update_joint_limits(stage, config.prim_path, self.angles(config))
        push_joint_limits_changed(config.prim_path)
        return True

    def is_following(self, config: MotionGroupConfiguration) -> bool:
        return config.prim_path in self._followed

    def angles(self, config: MotionGroupConfiguration) -> list[Optional[float]]:
        """The current angle of each joint of the robot's limit set, in radians."""
        limit_set = self.limit_set(config)
        stage = _stage()
        if limit_set is None or stage is None:
            return []
        return _angles(stage, config.prim_path, limit_set)

    def resume(self, config: MotionGroupConfiguration) -> None:
        """Keep the drawn limits of the robot on its joints while it moves.

        A stage that was saved with the limits drawn needs this once the limits
        are read again: nothing moves them until then. Rings drawn for another
        connection are drawn again for this one first.
        """
        limit_set = self.limit_set(config)
        stage = _stage()
        if (
            limit_set is None
            or stage is None
            or joint_limits_visible(stage, config.prim_path) is None
        ):
            return
        if joint_limits_owner(stage, config.prim_path) != self.owner(config):
            author_joint_limits(
                stage,
                config.prim_path,
                limit_set.joint_paths,
                limit_set.limits,
                self.owner(config),
            )
        self._followed[config.prim_path] = _Followed(
            SceneUtils.stage_identity(), self.owner(config), limit_set
        )
        if self._subscription is None:
            self._subscription = (
                omni.kit.app.get_app()
                .get_update_event_stream()
                .create_subscription_to_pop(
                    weak_cb(self, "_on_update"),
                    name="wandelbots.omni.motion_group_inspector.joint_limits",
                )
            )

    def _on_update(self, _event: Any) -> None:
        now = time.monotonic()
        if now - self._last_follow < _FOLLOW_INTERVAL_S:
            return
        self._last_follow = now
        stage = _stage()
        for prim_path, followed in list(self._followed.items()):
            try:
                keep = self._follow_once(stage, prim_path, followed)
            except (Tf.CppException, RuntimeError, TypeError):
                # The stage was closed or replaced while this tick ran, so its
                # prims are expired. A call into a stage that died meanwhile
                # fails with Boost.Python.ArgumentError, a TypeError. Nothing is
                # left to follow on it.
                keep = False
            if not keep:
                del self._followed[prim_path]
                self._clear_labels(prim_path)
        if not self._followed:
            self._subscription = None

    def following(self, prim_path: str) -> bool:
        return prim_path in self._followed

    def stop_following(self) -> None:
        """Stop following every robot, for a service that is no longer used."""
        for prim_path in self._followed:
            self._clear_labels(prim_path)
        self._followed.clear()
        self._subscription = None

    def destroy(self) -> None:
        """Stop following and take the labels out of the viewport."""
        self.stop_following()
        if self._labels is not None:
            self._labels.destroy()
            self._labels = None

    def _follow_once(
        self, stage: Optional[Usd.Stage], prim_path: str, followed: _Followed
    ) -> bool:
        """Move one robot's rings onto its joints; False once there is nothing
        to follow, which includes rings that were drawn for another stage or
        connection than the limits held here."""
        if stage is None or SceneUtils.stage_identity() != followed.opening:
            return False
        if joint_limits_owner(stage, prim_path) != followed.owner:
            return False
        visible = joint_limits_visible(stage, prim_path)
        if visible is None:
            return False
        if not visible:
            self._clear_labels(prim_path)
            return True
        angles = _angles(stage, prim_path, followed.limit_set)
        update_joint_limits(stage, prim_path, angles)
        self._draw_labels(stage, prim_path, angles)
        return True

    def _draw_labels(
        self, stage: Usd.Stage, prim_path: str, angles: list[Optional[float]]
    ) -> None:
        """Name the shown joints of a robot while the setting asks for it. It is
        read on every follow, so a change in the Preferences takes effect at once."""
        if not carb.settings.get_settings().get_as_bool(JOINT_LABELS_SETTING):
            self._clear_labels(prim_path)
            return
        if self._labels is None:
            self._labels = JointLabelsOverlay()
        self._labels.set_labels(
            prim_path, joint_label_placements(stage, prim_path, angles)
        )

    def _clear_labels(self, prim_path: str) -> None:
        if self._labels is not None:
            self._labels.clear(prim_path)

    def _is_current(self, opening: str, config: MotionGroupConfiguration) -> bool:
        """Whether *config* is still how its robot is connected, in the stage
        opening that was current when *opening* was taken."""
        stage = _stage()
        if stage is None or SceneUtils.stage_identity() != opening:
            return False
        stored = get_motion_group_configuration_from_prim(
            stage.GetPrimAtPath(config.prim_path)
        )
        return stored is not None and self.owner(stored) == self.owner(config)

    @classmethod
    def owner(cls, config: MotionGroupConfiguration) -> str:
        """The identity of a connection as it is stored with the drawn rings."""
        return "/".join(cls.identity(config))

    @staticmethod
    def identity(config: MotionGroupConfiguration) -> tuple[str, ...]:
        stream = config.motion_stream_configuration
        return (
            SceneUtils.stage_identity(),
            config.prim_path,
            stream.host or "",
            stream.cell or "",
            stream.controller or "",
            stream.motion_group or "",
        )


def _is_movable(stage: Usd.Stage, joint_path: str) -> bool:
    prim = stage.GetPrimAtPath(joint_path)
    return bool(
        prim
        and (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint))
    )


def is_simulation_running() -> bool:
    return bool(omni.timeline.get_timeline_interface().is_playing())


def _angles(
    stage: Usd.Stage, motion_group_path: str, limit_set: JointLimitSet
) -> list[Optional[float]]:
    motion_group = stage.GetPrimAtPath(motion_group_path)
    measured = get_motion_group_current_joint_positions(motion_group)
    # A measured vector of another length is a different joint order, so it
    # cannot be paired with these joints.
    if measured is not None and len(measured) == len(limit_set.joint_paths):
        return list(measured)
    running = is_simulation_running()
    return [
        read_joint_position(stage, path, limit, trust_joint_state=running)
        for path, limit in zip(limit_set.joint_paths, limit_set.limits)
    ]


def _stage() -> Optional[Usd.Stage]:
    """The open stage; None once it is closing, because the context still hands
    out the stage then and any call into it fails with a misleading Boost.Python
    ArgumentError."""
    stage = omni.usd.get_context().get_stage()
    return None if stage is None or stage.expired else stage


_service: Optional[JointLimitService] = None


def get_joint_limit_service() -> JointLimitService:
    global _service
    if _service is None:
        _service = JointLimitService()
    return _service


def release_joint_limit_service() -> None:
    """Drop the shared service with its follower and its labels in the viewport."""
    global _service
    if _service is not None:
        _service.destroy()
        _service = None

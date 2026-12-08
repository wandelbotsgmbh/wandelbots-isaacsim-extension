"""Per-robot safety zones: fetched once, drawn on demand, checked against the robot."""

from __future__ import annotations

import time
from typing import Any, Optional

import carb.settings
import omni.kit.app
import omni.usd
from pxr import Gf, Tf, Usd

from wandelbots.omni.core.safety.fetch import SafetyZoneSet, fetch_safety_zones
from wandelbots.omni.core.safety.zones import ZoneStatus, zone_alert, zone_status
from wandelbots.omni.instances.events import push_safety_zones_changed
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.visualization.safety_zones import (
    apply_zone_display,
    recolor_safety_zones,
    author_safety_zones,
    controller_frame,
    robot_points_in_zone_frame,
    safety_zones_owner,
    safety_zones_visible,
    set_safety_zones_visible,
    set_zone_alerts,
    set_zone_visible,
    sync_safety_zones_frame,
    zone_visible,
)
from wandelbots.omni.visualization.zone_display import ZONE_DISPLAY_SETTING

__all__ = [
    "SafetyZoneService",
    "connection_owner",
    "get_safety_zone_service",
    "release_safety_zone_service",
]

_ZoneSetKey = tuple[str, str, str]

# The base of a robot moves with the simulation; ten times a second keeps the
# drawn zones on it without editing the stage every frame.
_FOLLOW_INTERVAL_S = 0.1


def connection_owner(config: MotionGroupConfiguration) -> str:
    """The NOVA connection a robot's zones come from, as stored with them."""
    stream = config.motion_stream_configuration
    return f"{stream.host}|{stream.cell}|{stream.controller}|{stream.motion_group}"


class SafetyZoneService:
    """Keeps the zones of each connected robot.

    A set belongs to a stage, a motion group prim and the connection it was read
    from: the same prim connected to another controller, or the same path in
    another stage, has other zones.
    """

    def __init__(self) -> None:
        self._zone_sets: dict[_ZoneSetKey, SafetyZoneSet] = {}
        self._followed: dict[str, MotionGroupConfiguration] = {}
        self._follow_subscription: Any = None
        self._last_follow = 0.0
        # The Preferences page and the inspector write the same setting; the
        # drawn zones follow it from here whichever of them changed it.
        self._display_subscription: Any = (
            carb.settings.get_settings().subscribe_to_node_change_events(
                ZONE_DISPLAY_SETTING, weak_cb(self, "_on_display_changed")
            )
        )

    def zone_set(self, config: MotionGroupConfiguration) -> Optional[SafetyZoneSet]:
        return self._zone_sets.get(_key(config))

    async def load(
        self, config: MotionGroupConfiguration, refresh: bool = False
    ) -> SafetyZoneSet:
        """The robot's zones, read from NOVA the first time or on *refresh*.

        The set is filed under the connection it was asked for, so an answer
        that arrives after the robot was connected elsewhere never stands in for
        the new connection.
        """
        key = _key(config)
        cached = self._zone_sets.get(key)
        if cached is not None and not refresh:
            return cached
        zone_set = await fetch_safety_zones(config.motion_stream_configuration)
        self._zone_sets[key] = zone_set
        return zone_set

    async def show(self, config: MotionGroupConfiguration, visible: bool) -> bool:
        """Show or hide the robot's zones; the first show draws them.

        Zones drawn for another connection are drawn again for this one.
        Returns False when there is nothing to show.
        """
        stage = _stage()
        if stage is None:
            return False
        opening = SceneUtils.stage_identity()
        owner = connection_owner(config)
        if visible and safety_zones_owner(stage, config.prim_path) != owner:
            zone_set = await self.load(config)
            # The answer may have taken long enough for the robot to be
            # connected elsewhere or the stage to be replaced; drawing it then
            # would overwrite what the newer connection drew.
            if not _is_current(opening, config):
                return False
            if not zone_set.zones:
                return False
            if author_safety_zones(stage, config.prim_path, zone_set, owner) is None:
                return False
        changed = set_safety_zones_visible(stage, config.prim_path, visible)
        if visible:
            self.follow(config)
        else:
            self._followed.pop(config.prim_path, None)
        push_safety_zones_changed(config.prim_path)
        return changed

    async def redraw(self, config: MotionGroupConfiguration) -> Optional[SafetyZoneSet]:
        """Read the zones again and redraw them, for a changed safety setup."""
        stage = _stage()
        opening = SceneUtils.stage_identity()
        zone_set = await self.load(config, refresh=True)
        if stage is None or not _is_current(opening, config):
            return zone_set
        if safety_zones_owner(stage, config.prim_path):
            author_safety_zones(
                stage, config.prim_path, zone_set, connection_owner(config)
            )
        push_safety_zones_changed(config.prim_path)
        return zone_set

    def follow(self, config: MotionGroupConfiguration) -> None:
        """Keep the drawn zones of *config* on the robot base while it moves.

        This runs for as long as the zones are shown, whichever window showed
        them, so the zones listed in Connect to NOVA follow the base too.
        """
        self._followed[config.prim_path] = config
        # Zones a saved stage brought keep the display and the colors they were
        # saved with, not what the settings say now.
        stage = _stage()
        if stage is not None:
            apply_zone_display(stage)
            recolor_safety_zones(stage)
        if self._follow_subscription is None:
            self._follow_subscription = (
                omni.kit.app.get_app()
                .get_update_event_stream()
                .create_subscription_to_pop(
                    weak_cb(self, "_on_update"),
                    name="wandelbots.omni.safety_zones.follow",
                )
            )

    def resume(self, config: MotionGroupConfiguration) -> None:
        """Follow zones that a saved stage brought with it, once they are read."""
        stage = _stage()
        if (
            stage is not None
            and self.zone_set(config) is not None
            and safety_zones_owner(stage, config.prim_path) == connection_owner(config)
        ):
            self.follow(config)

    def follow_bases(self) -> None:
        """Move every followed zone group onto the current base of its robot."""
        stage = _stage()
        for prim_path, config in list(self._followed.items()):
            try:
                keep = self._follow_once(stage, prim_path, config)
            except (Tf.CppException, RuntimeError):
                # The stage was closed or replaced while this tick ran, so its
                # prims are expired. Nothing is left to follow on it.
                keep = False
            if not keep:
                del self._followed[prim_path]
        if not self._followed:
            self._follow_subscription = None

    def following(self, prim_path: str) -> bool:
        return prim_path in self._followed

    def stop_following(self) -> None:
        """Stop following every robot, for a service that is no longer used."""
        self._followed.clear()
        self._follow_subscription = None

    def destroy(self) -> None:
        """Stop following and stop listening to the setting."""
        self.stop_following()
        if self._display_subscription is not None:
            carb.settings.get_settings().unsubscribe_to_change_events(
                self._display_subscription
            )
            self._display_subscription = None

    def _on_display_changed(self, *_arguments: Any) -> None:
        stage = _stage()
        if stage is None:
            return
        for prim_path in apply_zone_display(stage):
            push_safety_zones_changed(prim_path)

    def _follow_once(
        self,
        stage: Optional[Usd.Stage],
        prim_path: str,
        config: MotionGroupConfiguration,
    ) -> bool:
        """Move one robot's zone group onto its base; False once there is nothing to follow."""
        zone_set = self._zone_sets.get(_key(config))
        if stage is None or zone_set is None:
            return False
        if safety_zones_owner(stage, prim_path) != connection_owner(config):
            return False
        if not safety_zones_visible(stage, prim_path):
            return True
        frame = controller_frame(stage, prim_path, zone_set.mounting)
        if frame is None:
            return True
        sync_safety_zones_frame(stage, prim_path, frame)
        # The zones answer the robot in the viewport too, with no window open.
        statuses = _zone_statuses(stage, prim_path, zone_set, frame)
        set_zone_alerts(
            stage,
            prim_path,
            {
                zone.zone_id: zone_alert(zone, statuses[zone.zone_id])
                for zone in zone_set.zones
            },
        )
        return True

    def _on_update(self, _event: Any) -> None:
        now = time.monotonic()
        if now - self._last_follow < _FOLLOW_INTERVAL_S:
            return
        self._last_follow = now
        self.follow_bases()

    def is_shown(self, config: MotionGroupConfiguration) -> bool:
        """Whether this connection's zones are drawn and visible."""
        stage = _stage()
        if stage is None:
            return False
        if safety_zones_owner(stage, config.prim_path) != connection_owner(config):
            return False
        return bool(safety_zones_visible(stage, config.prim_path))

    def is_zone_shown(self, prim_path: str, zone_id: str) -> bool:
        stage = _stage()
        return bool(stage is not None and zone_visible(stage, prim_path, zone_id))

    def set_zone_shown(self, prim_path: str, zone_id: str, visible: bool) -> bool:
        stage = _stage()
        if stage is None or not set_zone_visible(stage, prim_path, zone_id, visible):
            return False
        push_safety_zones_changed(prim_path)
        return True

    def statuses(self, config: MotionGroupConfiguration) -> dict[str, ZoneStatus]:
        """Where the robot is now relative to each of its zones.

        The drawn zones are moved along when the base moved, so they show the
        frame the status is computed in.
        """
        zone_set = self._zone_sets.get(_key(config))
        stage = _stage()
        if zone_set is None or stage is None:
            return {}
        frame = controller_frame(stage, config.prim_path, zone_set.mounting)
        if frame is None:
            return {zone.zone_id: ZoneStatus.UNKNOWN for zone in zone_set.zones}
        if safety_zones_owner(stage, config.prim_path) == connection_owner(config):
            sync_safety_zones_frame(stage, config.prim_path, frame)
        return _zone_statuses(stage, config.prim_path, zone_set, frame)


def _zone_statuses(
    stage: Usd.Stage, prim_path: str, zone_set: SafetyZoneSet, frame: Gf.Matrix4d
) -> dict[str, ZoneStatus]:
    points = robot_points_in_zone_frame(stage, prim_path, frame)
    return {zone.zone_id: zone_status(zone, points) for zone in zone_set.zones}


def _is_current(opening: str, config: MotionGroupConfiguration) -> bool:
    """Whether *config* is still how its robot is connected, in the stage opening
    that was current when *opening* was taken."""
    now = _stage()
    if now is None or SceneUtils.stage_identity() != opening:
        return False
    stored = get_motion_group_configuration_from_prim(
        now.GetPrimAtPath(config.prim_path)
    )
    return stored is not None and connection_owner(stored) == connection_owner(config)


def _key(config: MotionGroupConfiguration) -> _ZoneSetKey:
    return (SceneUtils.stage_identity(), config.prim_path, connection_owner(config))


def _stage() -> Optional[Usd.Stage]:
    """The open stage; None once it is closing, because the context still hands
    out the stage then and any call into it fails with a misleading Boost.Python
    ArgumentError."""
    stage = omni.usd.get_context().get_stage()
    return None if stage is None or stage.expired else stage


_service: Optional[SafetyZoneService] = None


def get_safety_zone_service() -> SafetyZoneService:
    global _service
    if _service is None:
        _service = SafetyZoneService()
    return _service


def release_safety_zone_service() -> None:
    """Drop the shared service with its follower and its listener of the setting."""
    global _service
    if _service is not None:
        _service.destroy()
        _service = None

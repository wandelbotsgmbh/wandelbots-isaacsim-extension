"""Stand-ins for everything the Motion Group Inspector reaches out to.

A visible inspector subscribes to the controller state over NATS and reads
zones and limits over REST. Kit fails a test run on an error log line, and an
unreachable host logs one for every connection attempt, so a test that shows
the inspector must not open a socket.
"""

from __future__ import annotations

from collections.abc import Awaitable, Callable, Iterator
from contextlib import ExitStack, contextmanager
from typing import Any, Optional, Sequence
from unittest.mock import patch

import wandelbots.omni.ui.instances.safety.safety_zone_service as safety_zone_service_module
import wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service as joint_limit_service_module
import wandelbots.omni.ui.tool.motion_group_inspector.safety_zones_section as safety_zones_section_module
from wandelbots.omni.core.joint_limits.limits import JointLimit
from wandelbots.omni.core.safety.fetch import SafetyZoneSet

__all__ = ["SilentSafetyState", "hermetic_inspector_io"]

ZoneFetch = Callable[[Any], Awaitable[SafetyZoneSet]]
LimitFetch = Callable[[Any, Sequence[str]], Awaitable[Optional[list[JointLimit]]]]


class SilentSafetyState:
    """A controller safety state that never connects and never receives."""

    def __init__(self, _config: Any, **_options: Any) -> None:
        self.safety_state: Optional[str] = None

    async def start(self) -> bool:
        return True

    async def stop(self) -> None:
        return None


async def _no_zones(_configuration: Any) -> SafetyZoneSet:
    return SafetyZoneSet()


async def _no_limits(
    _configuration: Any, _joint_names: Sequence[str]
) -> Optional[list[JointLimit]]:
    return None


@contextmanager
def hermetic_inspector_io(
    zones: Optional[ZoneFetch] = None, limits: Optional[LimitFetch] = None
) -> Iterator[None]:
    """Answer the inspector's NOVA requests locally: no zones and no limits
    unless a test passes its own fetch."""
    with ExitStack() as stack:
        stack.enter_context(
            patch.object(
                safety_zone_service_module, "fetch_safety_zones", zones or _no_zones
            )
        )
        stack.enter_context(
            patch.object(
                joint_limit_service_module, "fetch_joint_limits", limits or _no_limits
            )
        )
        stack.enter_context(
            patch.object(
                safety_zones_section_module, "ControllerSafetyState", SilentSafetyState
            )
        )
        yield

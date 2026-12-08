"""The controller-wide safety state, read from the controller's NATS state stream."""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Optional

import carb

from wandelbots.omni.core.networks.nats_connector import NatsSubscriptionService
from wandelbots.omni.manipulators.motion_stream_configuration import (
    MotionStreamConfiguration,
)

__all__ = ["ControllerSafetyState", "safety_state_label"]

# The controller publishes about 125 times a second; a state older than this
# means the stream stopped, and the last word is no longer the live one.
_STALE_AFTER_S = 2.0


class ControllerSafetyState:
    """Latest ``safety_state`` of one controller.

    The controller publishes its state about 125 times a second. Only the newest
    message is kept, and it is parsed when someone asks, not on arrival. A state
    that stopped arriving reads as unknown.
    """

    def __init__(
        self,
        config: MotionStreamConfiguration,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        api_configuration = config.get_api_configuration()
        self._clock = clock
        self._latest: Optional[bytes] = None
        self._received_at = 0.0
        self._service = NatsSubscriptionService(
            base_url=api_configuration.base_url,
            subject=f"nova.v2.cells.{config.cell}.controllers.{config.controller}.state",
            message_handler=self._on_message,
            access_token=api_configuration.access_token,
            context_name=f"safety state of {config.controller}",
        )

    async def start(self) -> bool:
        return await self._service.connect()

    async def stop(self) -> None:
        self._latest = None
        await self._service.disconnect()

    def receive(self, data: bytes) -> None:
        """Keep *data* as the newest state message."""
        self._latest = data
        self._received_at = self._clock()

    @property
    def safety_state(self) -> Optional[str]:
        if not self._latest or self._clock() - self._received_at > _STALE_AFTER_S:
            return None
        try:
            state = json.loads(self._latest).get("safety_state")
        except (ValueError, AttributeError) as exc:
            carb.log_verbose(f"Unreadable controller state message: {exc}")
            return None
        return str(state) if state is not None else None

    async def _on_message(self, message: Any) -> None:
        self.receive(message.data)


def safety_state_label(safety_state: Optional[str]) -> str:
    """``SAFETY_STATE_PROTECTIVE_STOP`` as ``Protective stop``."""
    if not safety_state:
        return "Unknown"
    words = safety_state.removeprefix("SAFETY_STATE_").replace("_", " ").lower()
    return words[:1].upper() + words[1:]

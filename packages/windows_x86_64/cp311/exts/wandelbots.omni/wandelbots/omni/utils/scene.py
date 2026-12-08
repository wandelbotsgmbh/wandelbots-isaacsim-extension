import asyncio
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from typing import Optional, TypeVar, cast

import carb.events
import numpy as np

import omni.timeline
import omni.usd
from pxr import UsdGeom, Usd


# The conversions are called with single values and with whole point
# arrays, which numpy broadcasts over.
ScalarOrArray = TypeVar("ScalarOrArray", float, np.ndarray)

# Counts every stage that is opened or closed. It tells apart two openings of the
# same file, which share their root layer.
_stage_openings = 0
_stage_events_subscription: Optional[carb.events.ISubscription] = None


def _count_stage_openings(event: carb.events.IEvent) -> None:
    global _stage_openings
    if event.type in (
        int(omni.usd.StageEventType.OPENED),
        int(omni.usd.StageEventType.CLOSED),
    ):
        _stage_openings += 1


def _track_stage_openings() -> None:
    """Start counting, once. A push subscription is called as the event is sent,
    so the count is right the moment a stage is replaced."""
    global _stage_events_subscription
    if _stage_events_subscription is None:
        _stage_events_subscription = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_push(
                _count_stage_openings, name="wandelbots.omni.stage_openings"
            )
        )


class SceneUtils:
    @staticmethod
    def check_simulation() -> tuple[omni.timeline.Timeline, bool]:
        """
        Checks if the simulation is still played in the scene
        Returns:
            Timeline from the scene and a bool status variable which tells if the simulation is played or not
        """
        timeline = omni.timeline.get_timeline_interface()
        is_playing = timeline.is_playing()
        return timeline, is_playing

    @staticmethod
    @asynccontextmanager
    async def playing_timeline(
        stabilization_wait_time: float = 0.0,
    ) -> AsyncIterator[omni.timeline.Timeline]:
        """Run the body with the timeline playing, then restore it.

        PhysX only reports collider hits while the simulation runs, so sweeps
        start the timeline. A timeline that was paused or stopped before is put
        back afterwards, otherwise detecting colliders would leave the
        simulation running.
        """
        timeline = omni.timeline.get_timeline_interface()
        was_playing = timeline.is_playing()
        was_stopped = timeline.is_stopped()
        try:
            if not was_playing:
                timeline.play()
                while timeline.is_stopped():
                    await asyncio.sleep(0.1)
                if stabilization_wait_time:
                    await asyncio.sleep(stabilization_wait_time)
            yield timeline
        finally:
            if not was_playing:
                if was_stopped:
                    timeline.stop()
                else:
                    timeline.pause()

    @staticmethod
    def stage_identity(stage: Usd.Stage | None = None) -> str:
        """What tells one opening of a stage from another, also when both come
        from the same file: the number of stages opened or closed so far plus the
        session layer, which every stage instance has for itself. Empty without a
        stage.

        Capture it before an await and compare it with a new call afterwards. It
        names the stage that is current when called, so an older stage object
        gives the identity of the stage that replaced it."""
        _track_stage_openings()
        if stage is None:
            stage = omni.usd.get_context().get_stage()
        if stage is None:
            return ""
        return f"{_stage_openings}:{stage.GetSessionLayer().identifier}"

    @staticmethod
    def get_stage_units(stage: Usd.Stage | None = None) -> float:
        """Metres per stage unit; 1.0 while no stage is open, as when a window
        builds before the first stage, where USD would raise."""
        if stage is None:
            stage = omni.usd.get_context().get_stage()
        if stage is None:
            return 1.0
        stage_unit = cast(float, UsdGeom.GetStageMetersPerUnit(stage))
        return stage_unit

    @staticmethod
    def value_to_millimeters(
        stage_value: ScalarOrArray, stage: Usd.Stage | None = None
    ) -> ScalarOrArray:
        return stage_value * SceneUtils.get_stage_units(stage) * 1000.0

    @staticmethod
    def millimeters_to_stage_value(
        mm: ScalarOrArray, stage: Usd.Stage | None = None
    ) -> ScalarOrArray:
        return (mm / 1000.0) / SceneUtils.get_stage_units(stage)

    _UNIT_LABELS = {1.0: "m", 0.01: "cm", 0.001: "mm"}

    @staticmethod
    def get_unit_label(stage: Usd.Stage | None = None) -> str:
        mpu = SceneUtils.get_stage_units(stage)
        return SceneUtils._UNIT_LABELS.get(mpu, f"{mpu}m")

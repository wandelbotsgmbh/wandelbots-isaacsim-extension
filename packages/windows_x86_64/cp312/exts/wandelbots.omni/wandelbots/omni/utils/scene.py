import asyncio
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from typing import TypeVar, cast

import numpy as np

import omni.timeline
import omni.usd
from pxr import UsdGeom, Usd


# The conversions are called with single values and with whole point
# arrays, which numpy broadcasts over.
ScalarOrArray = TypeVar("ScalarOrArray", float, np.ndarray)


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
    def get_stage_units(stage: Usd.Stage | None = None) -> float:
        if stage is None:
            stage = omni.usd.get_context().get_stage()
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
    def get_unit_label() -> str:
        mpu = SceneUtils.get_stage_units()
        return SceneUtils._UNIT_LABELS.get(mpu, f"{mpu}m")

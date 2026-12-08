"""The blending form keeps what the API stored and what the server accepts."""

from __future__ import annotations

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.widgets.blending_form import (
    BlendingForm,
    clamp_zone_value,
)


def _auto(min_velocity_in_percent: int | None) -> wb_v2_models.MotionCommandBlending:
    return wb_v2_models.MotionCommandBlending(
        wb_v2_models.BlendingAuto(
            min_velocity_in_percent=min_velocity_in_percent,
            blending_name="BlendingAuto",
        )
    )


class TestBlendingForm(omni.kit.test.AsyncTestCase):
    async def test_a_stored_zero_minimum_velocity_stays_zero(self):
        form = BlendingForm(_auto(0), on_changed=lambda _: None)

        self.assertEqual(0, form.value.actual_instance.min_velocity_in_percent)

    async def test_an_unset_minimum_velocity_shows_the_default(self):
        form = BlendingForm(_auto(None), on_changed=lambda _: None)

        self.assertEqual(50, form.value.actual_instance.min_velocity_in_percent)

    async def test_a_percentage_zone_stops_at_one_hundred(self):
        self.assertAlmostEqual(
            100.0, clamp_zone_value("position_zone_percentage", 250.0)
        )
        self.assertAlmostEqual(40.0, clamp_zone_value("joints_zone_percentage", 40.0))

    async def test_a_radius_zone_is_not_clamped(self):
        self.assertAlmostEqual(250.0, clamp_zone_value("position_zone_radius", 250.0))

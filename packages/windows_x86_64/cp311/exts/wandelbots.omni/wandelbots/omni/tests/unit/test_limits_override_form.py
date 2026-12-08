"""The limits form never sends a limit the planner would misread."""

from __future__ import annotations

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.widgets.limits_override_form import (
    JointLimitsRow,
    LimitsOverrideForm,
    usable_joint_limits,
)

JOINT_COUNT = 3


def _row(values, defaults=None) -> JointLimitsRow:
    return JointLimitsRow(
        "Joint Velocities",
        "",
        values=values,
        defaults=defaults,
        joint_count=JOINT_COUNT,
        on_changed=lambda _: None,
    )


class TestJointLimitsRow(omni.kit.test.AsyncTestCase):
    async def test_an_empty_list_from_the_api_is_not_enabled(self):
        row = _row([])

        self.assertFalse(row.enabled_model.get_value_as_bool())
        self.assertIsNone(row.value)

    async def test_a_list_for_every_joint_is_enabled_and_kept(self):
        row = _row([1.0, 2.0, 3.0])

        self.assertTrue(row.enabled_model.get_value_as_bool())
        self.assertEqual(JOINT_COUNT, len(row.value))
        for want, got in zip([1.0, 2.0, 3.0], row.value):
            self.assertAlmostEqual(want, got, places=6)

    async def test_a_list_of_the_wrong_length_is_not_enabled(self):
        self.assertFalse(_row([1.0, 2.0]).enabled_model.get_value_as_bool())

    async def test_new_rows_start_from_the_robot_defaults(self):
        row = _row(None, defaults=[1.5, 2.5, 3.5])
        row.enabled_model.set_value(True)

        for want, got in zip([1.5, 2.5, 3.5], row.value):
            self.assertAlmostEqual(want, got, places=6)

    async def test_a_row_without_defaults_sends_nothing_until_filled(self):
        row = _row(None)
        row.enabled_model.set_value(True)

        self.assertIsNone(row.value)


class TestLimitsOverrideForm(omni.kit.test.AsyncTestCase):
    def _form(self, limits) -> LimitsOverrideForm:
        return LimitsOverrideForm(limits, {}, JOINT_COUNT, on_changed=lambda _: None)

    async def test_zero_limits_are_dropped(self):
        form = self._form(
            wb_v2_models.LimitsOverride(
                tcp_velocity_limit=0.0, joint_velocity_limits=[1.0, 0.0, 1.0]
            )
        )

        self.assertIsNone(form.value)

    async def test_a_positive_limit_is_kept(self):
        form = self._form(wb_v2_models.LimitsOverride(tcp_velocity_limit=250.0))

        self.assertAlmostEqual(250.0, form.value.tcp_velocity_limit, places=6)

    async def test_usable_joint_limits_rejects_negative_values(self):
        self.assertIsNone(usable_joint_limits([1.0, -1.0, 1.0], JOINT_COUNT))

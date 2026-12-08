"""Construction and result tests for the segment settings dialog."""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.app
import omni.kit.test

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures import RecordedEnterKey
from wandelbots.omni.ui.tool.command_routine_planner.cells import MOTION_TYPES
from wandelbots.omni.ui.tool.command_routine_planner.segment_settings import (
    SegmentSettings,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_controller import (
    helper_pose_between,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.limits_override_form import (
    JOINT_LIMIT_FIELDS,
    TCP_LIMIT_FIELDS,
)
import wandelbots.omni.ui.utils as ui_utils
from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_settings_dialog import (
    MISSING_SUFFIX,
    MotionSettingsDialog,
)

_MOTION_GROUP_LIMITS = {
    "tcp_velocity": 250.0,
    "tcp_acceleration": 1000.0,
    "joint_velocity_limits": [1.0] * 6,
    "joint_acceleration_limits": [2.0] * 6,
}


def _select(combo, index: int) -> None:
    combo.model.get_item_value_model().set_value(index)


def _item_count(combo) -> int:
    return len(combo.model.get_item_children(None))


async def _settle() -> None:
    for _ in range(2):
        await omni.kit.app.get_app().next_update_async()


class TestMotionSettingsDialog(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._applied: list[SegmentSettings] = []
        self._dialog: MotionSettingsDialog | None = None

    async def tearDown(self):
        if self._dialog is not None:
            self._dialog.close()

    def _open(self, settings: SegmentSettings | None = None, **kwargs):
        self._dialog = MotionSettingsDialog(
            title="Segment Settings - test",
            settings=settings or SegmentSettings(),
            on_apply=self._applied.append,
            motion_group_limits=_MOTION_GROUP_LIMITS,
            **kwargs,
        )
        return self._dialog

    async def test_only_the_planned_path_types_are_offered(self):
        dialog = self._open()
        self.assertEqual(_item_count(dialog.motion_type_combo), len(MOTION_TYPES))
        self.assertNotIn("PathCubicSpline", MOTION_TYPES)

    async def test_an_unsupported_type_stays_what_it_is(self):
        dialog = self._open(SegmentSettings(motion_type="PathCubicSpline"))
        self.assertEqual(_item_count(dialog.motion_type_combo), len(MOTION_TYPES) + 1)
        self.assertEqual(
            dialog.motion_type_combo.model.get_item_value_model().as_int, 0
        )

        dialog.apply()

        self.assertEqual(self._applied[0].motion_type, "PathCubicSpline")

    async def test_values_older_files_stored_pass_through(self):
        dialog = self._open(
            SegmentSettings(
                tcp_name="gripper", payload_name="box", collision_setup="cs"
            )
        )

        dialog.apply()

        applied = self._applied[0]
        self.assertEqual(applied.tcp_name, "gripper")
        self.assertEqual(applied.payload_name, "box")
        self.assertEqual(applied.collision_setup, "cs")

    async def test_reset_keeps_the_path_and_drops_every_override(self):
        dialog = self._open(
            SegmentSettings(
                motion_type="PathLine",
                blending={
                    "blending_name": "BlendingAuto",
                    "min_velocity_in_percent": 30,
                },
                limits_override={"tcp_velocity_limit": 100.0},
                collision_check=False,
                payload_name="p2",
                tcp_name="a",
            )
        )

        dialog.reset_to_defaults()

        applied = self._applied[0]
        self.assertEqual(applied.motion_type, "PathLine")
        self.assertIsNone(applied.blending)
        self.assertIsNone(applied.limits_override)
        self.assertTrue(applied.collision_check)
        self.assertIsNone(applied.payload_name)
        self.assertIsNone(applied.tcp_name)

    async def test_a_collision_free_segment_keeps_blending_and_limits(self):
        dialog = self._open(default_collision_setup="cs")

        self.assertTrue(dialog.collision_free)
        self.assertIsNone(dialog.motion_type_combo)
        self.assertIsNotNone(dialog.blending_form)
        self.assertIsNotNone(dialog.limits_form)

    async def test_a_segment_can_opt_out_of_the_routine_scene(self):
        dialog = self._open(default_collision_setup="cs")

        dialog.collision_free_checkbox.model.set_value(False)
        await _settle()

        self.assertFalse(dialog.collision_free)
        self.assertIsNotNone(dialog.motion_type_combo)
        dialog.apply()
        self.assertFalse(self._applied[0].collision_check)

    async def test_a_segment_with_its_own_scene_is_collision_free(self):
        dialog = self._open(SegmentSettings(collision_setup="cs"))

        self.assertTrue(dialog.collision_free)
        self.assertTrue(dialog.collision_free_checkbox.enabled)

    async def test_without_any_scene_no_segment_is_collision_free(self):
        dialog = self._open()

        self.assertFalse(dialog.collision_free)
        self.assertFalse(dialog.collision_free_checkbox.enabled)

    async def test_a_segment_picks_its_own_collision_setup_and_payload(self):
        dialog = self._open(
            default_collision_setup="approach",
            collision_setup_choices=["approach", "transfer"],
            payload_choices=["part"],
        )

        _select(dialog.collision_setup_combo, 2)
        await _settle()
        _select(dialog.payload_combo, 1)
        dialog.apply()

        self.assertEqual("transfer", self._applied[0].collision_setup)
        self.assertEqual("part", self._applied[0].payload_name)

    async def test_a_setup_the_instance_lacks_is_marked(self):
        dialog = self._open(
            SegmentSettings(collision_setup="with part"),
            collision_setup_choices=["empty gripper"],
        )
        model = dialog.collision_setup_combo.model
        labels = [
            model.get_item_value_model(item).as_string
            for item in model.get_item_children(None)
        ]

        self.assertEqual("with part" + MISSING_SUFFIX, labels[-1])

    async def test_a_segment_picks_its_own_tcp(self):
        dialog = self._open(
            default_tcp_name="Flange", tcp_choices=["Flange", "gripper"]
        )
        model = dialog.tcp_combo.model
        labels = [
            model.get_item_value_model(item).as_string
            for item in model.get_item_children(None)
        ]

        _select(dialog.tcp_combo, 2)
        dialog.apply()

        self.assertEqual(["Routine default (Flange)", "Flange", "gripper"], labels)
        self.assertEqual("gripper", self._applied[0].tcp_name)

    async def test_the_routine_default_drops_the_tcp_override(self):
        dialog = self._open(
            SegmentSettings(tcp_name="gripper"),
            default_tcp_name="Flange",
            tcp_choices=["Flange", "gripper"],
        )
        self.assertEqual(2, dialog.tcp_combo.model.get_item_value_model().as_int)

        _select(dialog.tcp_combo, 0)
        dialog.apply()

        self.assertIsNone(self._applied[0].tcp_name)

    async def test_only_the_collision_setup_combo_marks_a_missing_setup(self):
        dialog = self._open(
            SegmentSettings(collision_setup="tool"),
            collision_setup_choices=["empty gripper"],
            tcp_choices=["tool"],
        )
        model = dialog.tcp_combo.model
        labels = [
            model.get_item_value_model(item).as_string
            for item in model.get_item_children(None)
        ]

        self.assertEqual("tool", labels[-1])

    async def test_the_routine_default_drops_the_override(self):
        dialog = self._open(
            SegmentSettings(collision_setup="transfer", payload_name="part"),
            default_collision_setup="approach",
            collision_setup_choices=["approach", "transfer"],
            payload_choices=["part"],
        )
        self.assertEqual(
            2, dialog.collision_setup_combo.model.get_item_value_model().as_int
        )

        _select(dialog.collision_setup_combo, 0)
        await _settle()
        _select(dialog.payload_combo, 0)
        dialog.apply()

        self.assertIsNone(self._applied[0].collision_setup)
        self.assertIsNone(self._applied[0].payload_name)

    async def test_limits_form_covers_every_limits_override_field(self):
        dialog = self._open()
        expected = {name for name, *_ in TCP_LIMIT_FIELDS} | {
            name for name, *_ in JOINT_LIMIT_FIELDS
        }
        self.assertEqual(set(dialog.limits_form.rows), expected)

        dialog.limits_form.rows["tcp_velocity_limit"].enabled_model.set_value(True)
        dialog.limits_form.rows["joint_velocity_limits"].enabled_model.set_value(True)
        dialog.apply()

        limits = self._applied[0].limits_override
        self.assertEqual(limits["tcp_velocity_limit"], 250.0)
        self.assertEqual(limits["joint_velocity_limits"], [1.0] * 6)
        self.assertIsNone(limits.get("tcp_jerk_limit"))

    async def test_circle_takes_the_created_via_pose(self):
        created: list[str] = []

        def create(kind: str) -> str:
            created.append(kind)
            return f"/World/{kind}"

        dialog = self._open(create_helper_pose_fn=create)
        _select(dialog.motion_type_combo, MOTION_TYPES.index("PathCircle"))
        dialog.create_helper_pose("via")
        dialog.apply()

        self.assertEqual(created, ["via"])
        applied = self._applied[0]
        self.assertEqual(applied.motion_type, "PathCircle")
        self.assertEqual(applied.path_options.via_pose_prim_path, "/World/via")


class TestHelperPoseBetween(omni.kit.test.AsyncTestCase):
    async def test_sits_beside_the_middle_of_the_chord(self):
        start = WSPose(pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        target = WSPose(pose=[400.0, 0.0, 0.0, 0.1, 0.2, 0.3])

        helper = helper_pose_between(start, target)

        x, y, z = helper.pose[:3]
        self.assertAlmostEqual(x, 200.0)
        self.assertAlmostEqual(abs(y), 100.0)
        self.assertAlmostEqual(z, 0.0)
        self.assertEqual(helper.pose[3:], [0.1, 0.2, 0.3])

    async def test_vertical_chord_uses_another_axis(self):
        start = WSPose(pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        target = WSPose(pose=[0.0, 0.0, 200.0, 0.0, 0.0, 0.0])

        helper = helper_pose_between(start, target)

        x, y, z = helper.pose[:3]
        self.assertAlmostEqual(z, 100.0)
        self.assertAlmostEqual((x * x + y * y) ** 0.5, 50.0)

    async def test_coinciding_poses_get_a_fixed_offset(self):
        pose = WSPose(pose=[10.0, 20.0, 30.0, 0.0, 0.0, 0.0])

        helper = helper_pose_between(pose, pose)

        self.assertEqual(helper.pose[:3], [110.0, 20.0, 30.0])


class TestMotionSettingsDialogEnter(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        RecordedEnterKey.made = []
        self._patch = patch.object(ui_utils, "EnterKey", RecordedEnterKey)
        self._patch.start()
        self._applied: list[SegmentSettings] = []

    async def tearDown(self):
        self._patch.stop()

    def _open(self) -> MotionSettingsDialog:
        return MotionSettingsDialog(
            title="Segment Settings - enter",
            settings=SegmentSettings(motion_type="PathLine"),
            on_apply=self._applied.append,
        )

    async def test_enter_applies_like_the_apply_button(self):
        # Kept: the dialog's buttons and keys only hold it weakly.
        self._dialog = self._open()

        RecordedEnterKey.made[0].press()

        self.assertEqual(["PathLine"], [s.motion_type for s in self._applied])
        self.assertTrue(RecordedEnterKey.made[0].closed)

    async def test_enter_after_cancel_does_nothing(self):
        dialog = self._open()
        dialog.close()

        RecordedEnterKey.made[0].press()

        self.assertEqual([], self._applied)
        self.assertTrue(RecordedEnterKey.made[0].closed)
